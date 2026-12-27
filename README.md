# NanoIQ

<img align="right" width="235" src="docs/nanoiq-board.png" alt="Arduino Nano 33 BLE Sense Rev2 on a breadboard, powered over USB">

**A receive-only LTE TDD scanner for the Arduino Nano 33 BLE.**

NanoIQ uses the nRF52840’s built-in radio to read LTE broadcasts. The board searches for cells, decodes the Master Information Block (MIB) and reads network identifiers from System Information Block 1 (SIB1). It runs on USB power without a computer, SIM card or external radio.

The onboard LED flashes when the receiver verifies a broadcast from the reference cell. Connect the USB dashboard to inspect individual frames, compare cells and export a CSV log.

[Try a recording](#try-a-recording) · [Set up the board](#set-up-the-board) · [Read the results](#read-the-results) · [Technical notes](TECHNICAL.md)

<br clear="right">

## Try a recording

You can check the decoder without hardware. With Python 3 installed, run these commands in PowerShell from the project folder.

```powershell
py -3 -m pip install numpy pyserial
py -3 mib.py --replay results/mib-example.npy
```

The [sample recording](results/mib-example.npy) produces this output.

```text
PCI 47 | MIB 8AFC00 | CRC-16 AA37 PASS (unmasked)
Downlink 15 MHz | 75 RB | 2 antenna ports | SFN 766
PHICH duration normal | Ng = 1
```

The 15 MHz value describes the cell’s advertised channel width. The receiver uses only the central six resource blocks to decode the MIB.

## Set up the board

1. **Open the sketch.** Keep the [firmware](NanoIQ.ino) and its C++ source and header files together in a folder named `NanoIQ`. Open `NanoIQ.ino` in Arduino IDE.
2. **Select the board.** Install **Arduino Mbed OS Nano Boards** in Boards Manager. The tested version is **4.6.0**. Choose **Arduino Nano 33 BLE** and select its USB port. No external Arduino libraries are required.
3. **Upload the sketch.** Scanning starts automatically. For text output, open Serial Monitor at **115200 baud** with **Newline** selected.
4. **Open the dashboard** for a live view. Close Serial Monitor first, then run the commands below from the project folder on Windows.

```powershell
py -3 -m pip install numpy pyserial pycrate==0.8.1
py -3 ui/dashboard.py
```

On subsequent runs, double-click [Dashboard.cmd](Dashboard.cmd). If the browser stays closed, open [the local dashboard](http://127.0.0.1:8748/). Select your board’s port and click **Connect**. Only one application can use the serial port at a time.

## Read the results

NanoIQ alternates between a reference cell and a sweep of **400 carrier centers** from **2360.0 to 2399.9 MHz** in 100 kHz steps. A sweep takes several minutes. Short captures can miss a cell, so a quiet scan is inconclusive.

| Dashboard result | What the receiver established |
| --- | --- |
| Candidate | Synchronization suggests a physical cell ID (PCI). The broadcast still needs verification. |
| MIB verified | A CRC-16 check passed. The board can report downlink bandwidth, antenna ports and system frame number. |
| SIB1 verified | A separate CRC-24A check passed. The board can read the mobile country and network codes (MCC and MNC). The dashboard looks up the operator name locally. |

### Recorded results

| Test | Observation |
| --- | --- |
| [Onboard replay](results/cell-replay.txt) | The board decoded PCI 47 and PCI 46 in the same recording and rejected an all-zero buffer. |
| [Live SIB1 log](results/sib1-live.txt) | PCI 47 broadcast MCC `413` and MNC `11`. The [operator lookup](results/operator.json) identifies Dialog in Sri Lanka. |
| [MIB validation](results/mib-validation.csv) | Of 360 snapshots, 14 passed the initial timing and synchronization checks. Of those, 13 passed decoding and CRC checks. |

## Receiver limits

- **Coverage depends on location.** The reference profile uses PCI 47 with a 2393 MHz radio setting and a +500 kHz digital offset. The targeted SIB1 decoder expects a two-port cell with 75 resource blocks.
- **Reception is intermittent.** The board processes short bursts. It does not attach to a network or provide mobile data.
- **The radio needs exclusive access.** NanoIQ relies on an undocumented capture mode that may vary across chips. Avoid running ArduinoBLE or other code that controls the radio alongside the scanner.

## Design and credits

See the [technical notes](TECHNICAL.md) for the signal processing pipeline, serial commands, validation procedures and separate bench experiments. The [dashboard](ui/) also includes an experimental computer-assisted SIB2 decoder for the reference cell.

NanoIQ adapts the capture method from [nrf52-iqcap](https://github.com/iracigt/nrf52-iqcap) by iracigt and biemster. See the [MIT notice](LICENSE.txt). [NoModem](https://github.com/jonathanmuller/NoModem) inspired the experiment.
