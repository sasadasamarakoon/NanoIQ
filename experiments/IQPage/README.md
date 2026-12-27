# nRF52840 IQ register readback

I tested 43 additional word offsets relative to the RADIO base on an Arduino Nano 33 BLE. All three passes gave identical results. None of these candidates retained a changed bit while the radio was disabled. This leaves IQ playback unverified.

| Offsets | Count | Readback |
| --- | ---: | --- |
| 0xA00 through 0xA0C | 4 | Zero |
| 0xA64 through 0xAFC | 39 | Zero |
| 0xA38, IQ length control | 1 | Low 16 bits writable |
| 0xA3C, IQ amount control | 1 | Zero |

See [fields.csv](fields.csv) for the per-offset masks. The sketch resets the RADIO peripheral before toggling each bit individually, reads it back and restores the prior value. It checks that the radio stays disabled. The 43 candidates account for 4,128 individual bit tests. This experiment uses no transmit task. A write-only trigger or a field gated by another hardware state could escape detection.

## Reproducing the measurement

The standalone sketch replaces the active application when flashed. I used Arduino Mbed Nano 4.6.0, the nano33ble target, Python 3 and pyserial. The reader checks for USB VID 2341 and PID 805A. Close the scanner before opening the serial port. With IQPage flashed, run the following from this directory, substituting your board port.

    py -3 measure.py COM12 repeat.csv

The reader checks both controls and requires matching passes before writing the CSV. Reflash NanoIQ to resume reception.

The capture pointer and length assignments come from [nrf52-iqcap](https://github.com/iracigt/nrf52-iqcap). See the [license](../../LICENSE.txt).
