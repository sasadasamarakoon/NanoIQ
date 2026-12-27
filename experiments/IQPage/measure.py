"""Collect three passes on an nRF52840 running IQPage and validate controls."""
import argparse
import csv
from pathlib import Path
import time

import serial
from serial.tools.list_ports import comports

EXPECTED = set(range(0xA00, 0xA10, 4)) | set(range(0xA64, 0xB00, 4))
CONTROLS = {0xA38: 0xFFFF, 0xA3C: 0}


def read_pass(port):
    port.write(b"readback-page\n")
    if port.readline().strip() != b"BEGIN":
        raise RuntimeError("IQPage did not respond")
    records = {}
    for _ in range(len(EXPECTED) + len(CONTROLS)):
        fields = port.readline().decode("ascii").split()
        if len(fields) != 5:
            raise RuntimeError(f"Measure stopped after {len(records)} fields: {fields}")
        kind, address, initial, retained, other = fields
        offset = int(address, 16)
        if kind != ("CONTROL" if offset in CONTROLS else "FIELD") or offset in records:
            raise ValueError(fields)
        records[offset] = tuple(int(value, 16) for value in (initial, retained, other))
    if port.readline().strip() != b"DONE" or set(records) != EXPECTED | CONTROLS.keys():
        raise ValueError("Incomplete pass")
    for offset, expected in CONTROLS.items():
        if records[offset][1] != expected:
            raise ValueError(f"Control 0x{offset:X} failed")
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    boards = [d.device for d in comports() if (d.vid, d.pid) == (0x2341, 0x805A)]
    if args.port not in boards:
        parser.error("Expected Nano 33 BLE on the selected port")
    with serial.Serial(args.port, 115200, timeout=4, write_timeout=2) as port:
        time.sleep(0.5)
        port.reset_input_buffer()
        passes = [read_pass(port) for _ in range(3)]
    if not passes[0] == passes[1] == passes[2]:
        raise ValueError("Results varied between passes")
    with args.output.open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["offset", "role", "initial", "retained_mask", "other_changes", "passes"])
        for offset, values in sorted(passes[0].items()):
            role = "control" if offset in CONTROLS else "candidate"
            writer.writerow([f"0x{offset:X}", role, *(f"0x{v:08X}" for v in values), len(passes)])
            if values[1] or values[2]:
                print(f"{role} 0x{offset:X}: {values}")
    print(f"{len(EXPECTED)} candidates verified over {len(passes)} passes")


if __name__ == "__main__":
    main()
