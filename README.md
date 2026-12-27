# NanoIQ | Standalone LTE MIB and SIB1 receiver for Nano 33 BLE

Power up the flashed Nano and open **Dashboard.cmd**. It automatically listens for LTE TDD broadcasts. The board alternates between a reference channel and a search of 400 possible carrier centers from 2360.0 through 2399.9 MHz. The reference is PCI 47, tuned at 2393 MHz with a +500 kHz digital offset. The onboard LED flashes on verified reference broadcasts. All radio processing runs on the Nano and works without a PC. The dashboard uses USB. The sketch never transmits.

## Single 2.4 GHz radio test

The results/radio-event.json report records a separate one-shot hardware test with temporary firmware. The board sent one private GFSK test packet on 2440 MHz at the minimum configured power of -40 dBm. Its 226-byte payload matched all 1,808 binary modulation decisions from the saved numerical model. The radio reported END and DISABLED. The measured software interval of 938 microseconds includes polling overhead. No separate receiver or RF meter was used. This was outside the measured LTE carrier and did not request network access. The NanoIQ scanner was restored and checked after the burst. The scanner sketch in this archive does not contain the temporary transmitter.

## Onboard modulation experiment

Open results/uplink-test.html for a comparison of three numerical waveforms. The model command disables live reception while it runs, checks RADIO is idle and computes a Gaussian FSK approximation of the reference preamble in RAM. It sends the result to USB only. It never sets a radio transmission frequency or enables the transmitter.

The search uses a 16-state trellis for quadrant and sign history and tests four starting phase offsets. The pulse model assumes BT 0.5 and h 0.5. It omits hardware packet framing and all RF impairments. The output file results/model.iq contains 14,464 simulated I/Q pairs at 16 MS/s in signed little-endian 16-bit format. The comparison uses the last 12,800 samples, corresponding to the useful 800 microseconds. The USB capture matched the same computation on the PC byte for byte.

Run `py -3 test_model.py` to replay the stored model in the Python detector. The original results/model.json includes the measured processing time on COM12. To rerun on hardware, disconnect the UI and use `py -3 test_model.py --port COM12`. This restarts live reception when it finishes. Reconnect the UI afterward.

The detector looks for the strongest of 8 x 839 normalized correlations, accepting peaks above 0.20. Tests use a known signal window, uniform cyclic shifts and phase, and seeded complex Gaussian noise at the indicated in-band SNR. A separate frequency sweep assumes zero noise and no frequency correction. The digital scores do not predict public cell reception or establish compliance with an RF standard.

## Built-in radio feasibility check

Run `py -3 radio_check.py` to compare the saved Nano waveform against a nominal Bluetooth LE 2M modulation model. The script reads the 800 microsecond useful body from results/prach.iq, verifies the capture hash, and interpolates to 16 MS/s. It never accesses the board. Results are saved in results/radio-check.json.

The comparison uses normalized sample RMS error after adjusting one overall gain and phase. A constant-amplitude signal with freely adjustable phase has a best-case error of 29.064% for this unfiltered reference. One illustrative Gaussian FSK approximation yielded 72.898% error. The simulation omits packet framing and does not measure actual RF behavior, assess receiver detection, or exclude undocumented hardware modes.

The documented [Nordic radio](https://docs.nordicsemi.com/r/bundle/ps_nrf52840/page/radio.html) accepts packets. The [IQ capture project](https://github.com/iracigt/nrf52-iqcap) supplies sample reception. I found no verified transmit equivalent for the Nano to reproduce the raw waveforms as [NoModem](https://github.com/jonathanmuller/NoModem/blob/main/docs/how-it-works.md) does. The Bluetooth example uses nominal [LE physical layer](https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Core-60/out/en/low-energy-controller/physical-layer-specification.html) parameters.

## One-shot wired output on Arduino D1

The **pin1** USB command sends the same PRACH I/Q vector as digital UART data. Use Arduino pin index **D1**, marked **RX** on the Nano 33 BLE (P1.10). The firmware temporarily assigns the UART transmitter to that pad. The header marked TX is a different pin. See the [Arduino pinout](https://docs.arduino.cc/resources/pinouts/ABX00030-full-pinout.pdf).

- Connect D1 only to a high-impedance 3.3 V logic input and share ground with the receiver. Leave it open for the onboard readback test. Never tie it to another output.
- Configure the receiver for 115200 baud, 8 data bits, no parity, one stop bit. Capture 7,680 raw bytes without a text header. Each pair occupies four bytes with signed 16-bit little-endian I followed by signed 16-bit little-endian Q.
- Disconnect the live USB dashboard, start capture on the external receiver if used, and run `py -3 send_d1.py --port COM12 --send-once` from this folder. This sends one copy, releases D1 and resumes scanning. Reconnect the dashboard afterward. Nothing is sent on D1 at startup.
- The Nano checks the input with both weak pulls before enabling the output. It samples the pad concurrently using its own UART receiver. The script checks a successful readback against results/prach.iq and records results/d1-test.json. An external instrument is needed to measure voltage levels independently.

This carries a 1 ms test vector as about 0.67 seconds of serialized data. There is no RF output, analog waveform, network registration or mobile data.

## Digital LTE uplink test

The optional **prach** serial command computes a format 0 physical random access preamble entirely on the Nano. The test uses a synthetic six-RB grid, logical root 0 (physical root 129), zero shift and a 1.92 MS/s sample rate. It follows [TS 36.211 section 5.7](https://www.etsi.org/deliver/etsi_ts/136200_136299/136211/18.00.02_60/ts_136211v180002p.pdf). The prach command uses only RAM and USB. The pin1 command separately provides wired serial output. The receiver never switches to RF transmit mode. This test has no link to a live cell, subscriber identity or network registration.

The file results/prach.iq contains 1,920 signed little-endian 16-bit I,Q pairs. The 198-sample cyclic prefix is followed by 1,536 useful samples and 186 zeros. Generation on COM12 took 18.207 ms for a 1 ms buffer. The stored plot in results/prach.svg and the dashboard records that run. The software comparison in results/prach.json measures digital error against an independently calculated NumPy reference before any RF hardware.

Run `py -3 verify_prach.py --file results/prach.iq` from this folder to repeat the offline check. For a new hardware capture, disconnect the dashboard first and run `py -3 verify_prach.py --port COM12`. It uses pyserial and NumPy, saves a new verified .iq and .json pair, and resumes the receive loop. Reconnect the dashboard afterward.

## Live SIB1 attempts for PCI 46 and PCI 188

Open **Dashboard.cmd** or visit http://127.0.0.1:8748/ while the service runs. The two target cards show attempts and accepted sample bursts even if the board has yet to verify either cell. An attempt is a group of up to 14 timed samples. A burst can include noise or the reference cell. A target card alone provides no evidence of reception.

The Nano tries the targets at an estimated 2392.5 MHz. It alternates direct PCI 46 and PCI 188 searches on reference snapshots that missed PCI 47. If it decodes a target MIB it can use that cell's own clock. As a fallback, it also tests the shared frame timing hypothesis after a valid PCI 47 MIB. PCI 46 shared the reference frame number in an earlier recording. For PCI 188 the fallback rotates through frame offsets 0, 0, 4, 2 and 6 modulo 8.

Both targets have their own pilot locations and scrambling sequences. Each attempt starts with an empty combining buffer. When a verified live PCI 47 SIB1 is available, a second decoding path estimates and subtracts its waveform. The reduced count includes only bursts where subtraction removed over 18% of data-symbol energy. That measure cannot identify the target. The board uses a 176-bit SIB1 allocation previously measured for PCI 47. Another allocation, different timing or insufficient signal can prevent a decode even if a cell is present.

A network appears only after a valid SIB1 CRC-24A and a parsed PLMN. Without a separate target MIB the dashboard also requires the same PLMN from two independent attempts. The network names are local lookups. No identity is inferred from frequency, timing, PCI or another cell's message. The results/focus-live.json snapshot records the measured state at packaging time. Counts are per session.

## Automatic cell search

- **Live cells** groups each session by estimated carrier center and physical cell ID (PCI). The scan visits 2.5 MHz centers first, then the 500 kHz gaps and finally the remaining 100 kHz steps. Each center gets 14 snapshots. A complete pass takes many minutes and repeats continuously. Brief snapshots can miss cells. Rescan restarts the search and updates the separate RSSI plot.
- **Sync only** requires two matching primary and secondary synchronization detections. It is provisional. The board checks the three PSS roots, 168 SSS groups per root and both half-frames. It schedules up to three additional captures at the predicted PBCH time.
- **MIB verified** requires a valid broadcast channel CRC-16. On the reference carrier the receiver can also subtract the verified cell's broadcast and check for a weaker time-aligned cell with a separate CRC and matching frame number. It never copies an operator identity from another cell.
- **SIB1 verified** requires an independent transport CRC-24A. The operator list groups verified identities by MCC and MNC. The reference summary and CSV frame log still describe PCI 47. Extra timed captures count toward the detected cell's MIB total but are outside the reference log.
- Coverage is limited to the tested upper portion of the 2300 MHz LTE TDD band, normal cyclic prefix and one or two transmit ports for MIB. This is an experimental receiver. It cannot inventory all networks that a phone can see.

## Network operator from SIB1

The reference panel shows the first PLMN identity it verified for PCI 47. The network list shows every decoded PLMN in the session. It starts empty on each connection. After the board validates a SIB1 transport block, it prints the MCC, MNC, CRC-24A and number of combined bursts. The dashboard maps the received digits to a brand locally. It retains the last successful time and CRC in that session. The captured PLMN **413-11** is [Dialog, Sri Lanka](https://mcc-mnc.org/networks/413_11). The [local lookup](https://en.wikipedia.org/wiki/Mobile_network_codes_in_ITU_region_4xx_(Asia)) also includes 413-02, 413-01, 413-12 and 413-08. Unknown codes are displayed numerically. A broadcast identity does not establish that a device is subscribed or attached to the operator.

The Nano attempts SIB1 for verified two-port cells with 75 RB. It generates pilots and descrambling sequences from the detected PCI and retunes to the upper seven resource blocks. For the reference signal this means a 2400 MHz setting for SIB1 and 2393 MHz for MIB. These are receiver settings. Leave it listening if there is no immediate lock. The board retries failed checks after later MIBs and refreshes a successful result on the next MIB after one minute. Monitor timestamps use the computer clock. A rescan briefly pauses decoding and requests a fresh reading.

### How the targeted decoder works

The Nano's instantaneous receive window is much narrower than this 15 MHz carrier. During development the computer combined timed control-channel captures at adjacent tuning settings to identify the public SI-RNTI grant. The DCI 1A result was 100010000001100001100000000100. This gives localized RIV 518, seven RBs starting at RB 68, MCS 3, RV 0 and a 176-bit transport block. The standalone build uses this measured allocation as a preset. It does not search for new scheduling grants. A change of cell or allocation can prevent reception.

The onboard code uses the MIB frame number and subframe-zero synchronization time to target subframe 5 when SFN modulo 8 is zero. It captures the upper seven resource blocks, corrects timing and phase using the pilots, combines the two antenna ports, descrambles SI-RNTI QPSK and reverses rate matching. The max-log-MAP turbo decoder uses both constituent codes and checks the CRC after each half-iteration. It combines up to eight RV0 bursts for reference reception and up to fourteen for the focused targets. It requires a valid transport CRC-24A, a SIB1 message choice and decimal MCC/MNC digits before reporting a result. It parses up to six advertised PLMNs, including inherited MCCs and leading zeros. See [TS 36.331](https://www.etsi.org/deliver/etsi_ts/136300_136399/136331/11.17.00_60/ts_136331v111700p.pdf) and [TS 36.213](https://www.etsi.org/deliver/etsi_ts/136200_136299/136213/12.13.00_60/ts_136213v121300p.pdf).

## Live dashboard

On this Windows PC, double-click Dashboard.cmd. It starts a local Python service at http://127.0.0.1:8748/ and opens the browser. Automatic search requires the included firmware. On a fresh Windows machine install Python 3 with the Windows launcher and run `py -3 -m pip install pyserial`. You can also start it in a terminal with `py -3 ui/dashboard.py`.

The dashboard automatically connects to the Nano 33 BLE on COM12 when available. For another port, select the board and click Connect. Only one application can hold the port. Use Disconnect before opening another monitor or uploading a sketch. Closing all dashboard tabs lets the local server exit after about 150 seconds.

- Radio spectrum is a snapshot of seven RSSI sweeps, showing the peak and the mean of dBm readings at each tuning setting. Hover for values. The levels are uncalibrated. Connecting or using Rescan briefly pauses decoding, then resumes it automatically.
- Reference cell details and the frame log use CRC-verified LIVE messages from the board. The tuning marker is a radio setting, not the carrier center frequency. Several seconds or longer can pass between decoded frames. Timestamps show when the PC received each message.
- Pause log freezes only the table. Click a frame to inspect it. Export CSV downloads the most recent 5,000 verified frames in the current session with UTC timestamps. Reconnecting or stopping the service resets the session. The data stays local.

## Other ways to see the results

Open Arduino Serial Monitor at 115200 baud with Newline enabled, or double-click **Onboard.cmd** on this computer. Use only one monitor at a time. The optional monitor uses pyserial to print text. All radio processing and MIB decoding happen on the nRF52840. There is no sample transfer in this mode.

- **LIVE** reports a fresh onboard decode. CRC is the unmasked CRC-16. MHz is the advertised downlink width, not the radio tuning. SFN advances with each 10 ms radio frame. The score is normalized secondary synchronization correlation scaled by 1000. The us value measures processing after capture.
- **PROBE** reports target PCI, capture progress, cumulative burst counts within an attempt, interference reduction count and the tested frame offset.
- **SEARCH** reports the current center in 100 kHz units. **CELL** carries a candidate or verified broadcast. **SIB1** supplies one identity per line after a successful check. **MISS** signals an unsuccessful SIB1 attempt.
- **RX** gives running totals every 100 reference bursts. If there are no matches, check for the original cell and adequate reception. Antenna placement matters.
- Send **stop** to pause, **mib** to resume and reset the counters. A reset also resumes standalone operation. The old host commands pause standalone decoding so text cannot interfere with binary samples.

## Implementation

Open NanoIQ.ino in Arduino IDE with the whole folder present. Select Nano 33 BLE under Arduino Mbed OS Nano Boards. The project includes pbch.cpp, pbch.h and references.h. Recompiling does not require Python. The table generator coefficients.py is only for development. The tables contain standard reference sequences, filter taps and other constants. No recorded payloads are compiled into the sketch.

The board removes ADC offset, shifts the IF, filters and decimates to 2 MS/s, then searches for the known subframe-zero secondary synchronization signal. It computes 72 OFDM subcarriers, estimates the channel from reference symbols, tries one and two antenna ports, and decodes the PBCH using circular Viterbi and CRC-16 checks. It tests all four frame phases. The automatic search uses the same OFDM and MIB decoder with dynamically generated pilots. The board cannot register or provide mobile data.

## Verified on COM12

The targeted build uses 217,544 bytes of program storage and 203,920 bytes of static RAM (77%). The Arduino compiler warns about low memory with 58,224 bytes remaining for local variables and runtime use. The live test ran with both target decoders enabled. The two decoders reuse the baseband buffer. The live development trace in results/sib1-live.txt shows three successful decodes. The final dashboard reading is in results/operator.json. The numeric time is seconds since the Unix epoch. A CRC can change between valid messages because other fields in the broadcast can change.

The earlier MIB-only build used 105,144 bytes of flash and 160,808 bytes of static RAM with Arduino Mbed OS Nano Boards 4.6.0. Six fresh broadcasts passed CRC in one 8.87-second monitoring run. See results/onboard-live.txt. Successful blocks took about 161 ms to process. This is intermittent burst reception, so the board skips many 10 ms LTE frames. Time to a valid result varies with timing and signal quality.

The board decoded PCI 47 and a weaker PCI 46 in the archived example (results/mib-example.npy). Both had MIB 8AFC00, CRC AA37 and SFN 766. The board also rejected a zero buffer. See results/cell-replay.txt for the actual USB output. The expandable replay note in the dashboard records this test separately from live observations. Run `py -3 replay_on_board.py` to repeat those checks with USB. It sends raw samples to the microcontroller, then restarts live mode. The optional Python reference decoder below uses a different filtering and timing search method. Its validation CSV belongs to that reference run.

## Optional computer decoder

Double-click Read-MIB.cmd with the board on COM12 and Serial Monitor closed. This mode sends samples over USB and runs the reference decoder on the computer. For a repeatable offline test, run the first command below from this folder. The second command listens live.

    py -3 mib.py --replay results/mib-example.npy
    py -3 mib.py --port COM12 --pci 47 --tune 2393 --offset 500000 -n 240 --hits 2

The recording returns MIB 8AFC00, unmasked CRC AA37, 15 MHz, 75 resource blocks, two antenna ports, PHICH normal with Ng = 1, and system frame number 766. The live frame number changes every 10 ms and wraps after 1023. The 15 MHz field is the cell's nominal channel width. The receiver needs only the central six resource blocks for this broadcast. The physical cell ID is input from the sync check. The MIB does not identify the carrier operator or the exact radio frequency.

The live decoder stops at two valid frames or 240 attempts. A burst covers about 1 ms, and the desired broadcast appears once per 10 ms frame. Many captures will miss it. If the board moves, check the local PCI and offset again. The older results/example.npy is for synchronization only and starts too late for MIB decoding.

### Verification

Of 360 fresh snapshots, 14 passed the preliminary subframe-zero timing and sync screen. Of these, 13 passed the decoder's tail-biting and CRC checks with matching bandwidth, PHICH configuration and port count. See results/mib-validation.csv for zero-based capture indices. The ambiguous or invalid frame is left blank. Neither a different PCI (46) nor a digital offset 1 MHz away yielded a valid decode on those 14 records. An independent live run produced two more valid payloads, 8B2800 and 8BCC00, in 120 attempts.

### Decoder scope

mib.py matches the known subframe-zero SSS and transforms the preceding slot into OFDM symbols. Cell-specific pilots estimate channel response and residual phase. It tests one and two antenna ports, removes scrambling, combines repetitions within one burst, undoes interleaving, and uses a circular Viterbi decoder. Only a unique closed path with a valid antenna-masked CRC-16 and supported bandwidth is reported. The antenna port count comes from that mask, not a count of physical antennas. This experimental receiver assumes LTE TDD, normal cyclic prefix, a known PCI and digital frequency, and one or two transmit ports. Only the two-port case was verified on air. It does not decode SIBs.

Standards used include [TS 36.211 sections 6.6 and 6.10](https://www.etsi.org/deliver/etsi_ts/136200_136299/136211/18.00.02_60/ts_136211v180002p.pdf), [TS 36.212 BCH coding](https://www.etsi.org/deliver/etsi_ts/136200_136299/136212/14.15.00_60/ts_136212v141500p.pdf), [TS 36.331 MIB fields](https://www.etsi.org/deliver/etsi_TS/136300_136399/136331/10.20.00_60/ts_136331v102000p.pdf) and [TS 36.101 channel widths](https://www.etsi.org/deliver/etsi_TS/136100_136199/136101/18.12.00_60/ts_136101v181200p.pdf).

## Optional computer synchronization test

The connected Nano on COM12 already has this sketch. Close the Arduino Serial Monitor before running the Python tool. On this Windows PC double-click Listen.cmd, or open a terminal in this folder. Python 3, NumPy and pyserial are installed here. On a fresh PC run `py -3 -m pip install numpy pyserial` first.

    py -3 nano.py lte -n 30
    py -3 nano.py replay results/example.npy
    py -3 nano.py test

Use `py -3 nano.py --port COM7 lte` if the board moves to COM7. Ctrl+C stops the host. After using a computer decoder, send mib or reset the board to resume onboard decoding. Disconnecting USB stops the experiment. Upload another Arduino sketch when you want to repurpose the board.

**Expected replay** gives PSS 0.832, root 34, SSS 0.738, PCI 47, subframe 5 on the targeted check. The first replay line is a coarser wide search. Its grid and score differ. Live results depend on location and timing. Most 1.024 ms snapshots miss at least one sync symbol, which is normal.

## Measurements on this board

- The 60 sweeps in results/sweep.csv summarize 32 RSSI readings per tuning setting per sweep. Values are uncalibrated dBm readings. Mean is an arithmetic average of dBm, peak is the strongest sample. Energy alone cannot identify a protocol.
- The exploratory run in results/pss.csv searched 200 bursts at 12 tune settings inside the upper part of Band 40. A wide search tested digital offsets out to about +/-1.3 MHz. A primary peak is a candidate only. Secondary checking was done separately.
- At settings 2393 and 2394 MHz, the same PSS root 34 appeared around +500 and -500 kHz respectively. This is consistent with an LTE carrier near 2392.5 MHz given an estimated +1 MHz receiver IF. A 2480 MHz Bluetooth advertising preamble and fixed access address appeared near +1 MHz in a separate check. This is an estimate, not a calibrated RF measurement. The working live command uses the measured digital offset directly.
- In a fresh run at 2393 MHz, 9 of 50 bursts passed the primary threshold. Eight passed both thresholds, all PCI 47. The other secondary score was 0.162. See results/validation.csv. The saved example is burst 7. A later 15-burst live run had 3 joint matches, also PCI 47.
- Moving the secondary check 40 microseconds late on those nine candidates produced no scores above 0.15. A primary search 1 MHz away on the same 50 bursts peaked at 0.191. The thresholds are experimental, not a measured false-alarm probability.
- PCI identifies a physical-layer sequence combination, is reused by many cells and does not identify an operator or location. The sync check alone does not read system information. Use the separate MIB decoder above.

## Other commands

    py -3 nano.py scan -n 5 --csv new-sweep.csv
    py -3 nano.py iq 2393 new-burst.npy
    py -3 nano.py replay new-burst.npy --offset 500000
    py -3 nano.py pss 2393 2394 -n 20 --wide
    py -3 nano.py lte --tune 2394 --offset -500000 -n 30

Use the wide PSS search to find repeated peaks, then pass the approximate digital IF in Hz to lte. A different region may have no compatible LTE carrier. The fast pss command without --wide searches around -1, 0 and +1 MHz only and misses the local half-MHz offset. The RSSI sweep is also available by sending scan with a newline in Serial Monitor at 115200. The iq command uses binary USB data, so run it from Python.

## How it works

1. NanoIQ.ino selects the nRF52840 low or normal radio map, starts RX and uses undocumented test registers for each DMA capture. The chip reports 16384 packed 12-bit I/Q pairs. The nominal 16 MS/s rate implies 1.024 ms of data. Trigger to completion on this board was about 1.08 ms. The USB transfer happens after RX stops, with gaps between bursts.
2. nano.py removes DC, shifts and filters the spectrum, decimates to 2 MS/s and correlates against LTE PSS roots 25, 29 and 34. Template 38 tests conjugate orientation for 25. It is excluded from the joint decoder. The search uses normalized squared correlation. The synthetic tests use an independently synthesized waveform, nine root/offset cases and ten noise controls.
3. lte_sync.py assumes LTE TDD with normal cyclic prefix. It checks the SSS 214.58 microseconds earlier using the PSS channel estimate over 62 tones. It tests all 168 groups and both half-frames. Root 34 maps to NID2 = 2. Group 15 gives PCI = 3 x 15 + 2 = 47. Thresholds are 0.35 primary and 0.25 secondary. Repeat observations matter more than an isolated peak.

## Build and provenance

Arduino IDE board Arduino Nano 33 BLE, Arduino Mbed OS Nano Boards 4.6.0. Open NanoIQ.ino. Compiled with `arduino-cli compile -b arduino:mbed_nano:nano33ble NanoIQ` from the parent directory. No external Arduino libraries. The Arduino build includes the .cpp and .h files automatically. The Python files stay on the host. Do not combine this sketch with ArduinoBLE or other code controlling RADIO. The undocumented capture feature may vary with silicon. Use only where passive reception is permitted.

- [iracigt and biemster, nrf52-iqcap](https://github.com/iracigt/nrf52-iqcap/tree/d5c970bc9c4245ea23bbb2e5657fb1d51b477a35) supplied the register sequence, packed sample format and nominal rate. MIT notice in LICENSE.txt. Adapted to Arduino USB serial with timeouts and on-demand receive only.
- [Nordic nRF52840 RADIO](https://docs.nordicsemi.com/r/bundle/ps_nrf52840/page/radio.html) documents the two frequency maps and RSSI.
- [ETSI TS 136 211 section 6.11](https://www.etsi.org/deliver/etsi_ts/136200_136299/136211/08.07.00_60/ts_136211v080700p.pdf) defines LTE synchronization.
- [NoModem](https://github.com/jonathanmuller/NoModem) inspired the experiment. No ESP32 firmware is used.
