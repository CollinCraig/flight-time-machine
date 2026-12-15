# FTM HIL bridge

Firmware and host tooling for an Arduino UNO R4 WiFi serial fault-injection target (HIL
groundwork) for [Flight Time-Machine](../README.md). The firmware has **not** yet run on a
physical board, and no flight controller interface is implemented in this repository: the sketch
is designed to talk only to the PC over USB serial. When running on a board or mock, the PC
streams recorded flight samples and commands faults over a CRC-protected binary serial protocol;
incoming replay samples replace the local LSM6DSOX readings (falling back to the local sensor
after 500 ms without samples), any active IMU fault injection is applied on top, and the
resulting state is reported back to the PC.

| Part | Where |
| --- | --- |
| Arduino sketch | [firmware/ftm_hil_bridge/ftm_hil_bridge.ino](firmware/ftm_hil_bridge/ftm_hil_bridge.ino) (hardware I/O only) |
| Protocol and device logic | [firmware/ftm_hil_bridge/ftm_protocol.h](firmware/ftm_hil_bridge/ftm_protocol.h), [firmware/ftm_hil_bridge/ftm_core.h](firmware/ftm_hil_bridge/ftm_core.h) (plain C99, no dependencies) |
| PC test harness for the device logic | [firmware/host_test/ftm_core_harness.c](firmware/host_test/ftm_core_harness.c) |
| Host library | `src/flight_time_machine/hil/` (`protocol`, `bridge`, `feeder`, `device`, `selftest`, `parity`) |
| Commands | `ftm hil selftest`, `ftm hil feed`, `ftm hil monitor` |

Status: the firmware compiles for `arduino:renesas_uno:unor4wifi` (64,444 bytes, 24 percent of
flash, 10,148 bytes of RAM with core 1.6.0 and `Servo` 1.3.0). The PC tests compare the device
logic's output byte for byte with the Python model (see [Tests](#tests)). Complete the bring-up
checks below before trusting it on a bench.

## What the bridge does

- **Replay source.** `REPLAY_SAMPLE` frames carry accelerometer, gyro, pack voltage, current and
  GPS fix from a recorded flight. While they arrive, the bridge reports them in place of its own
  LSM6DSOX readings. When they stop for 500 ms it falls back to the real sensor. SIM STOP and the
  host watchdog stop the replay source at once.
- **IMU bias, noise and clip injection.** `IMU_INJECT` adds a constant bias per axis, uniform
  noise from a seeded xorshift32 generator, and a saturation level. Clipped samples are counted.
  The same seed gives identical noise in the host-compiled C99 core and the Python mock (the
  sketch uses the same C99 core).
- **GPS fault trigger.** `GPS_FAULT` starts a dropout or a glitch (with a north and east offset),
  for a set time or until cleared. The board announces the start and the end with `FAULT_EVENT`.
  Set `PIN_GPS_FAULT_OUT` in the sketch to drive a spare pin high during the fault, for example
  to gate a GPS module through a load switch. It is off by default: the shield has no such circuit.
- **Battery sag simulation.** `BATT_SIM` models a pack as `V = rest - I * R - extra sag`. Resting
  voltage precedence is: host `rest_mv` when `BATT_SIM` is active with flags bit 0 set; else
  active nonzero `REPLAY_SAMPLE` `batt_mv`; else the A0 potentiometer (12.80 V to 16.80 V, a 4S
  span). Load current uses `load_ca` when nonzero, else the replayed current. `cells` (1 to 12) is
  validated and stored without rescaling the voltage or potentiometer range.
- **Heartbeat, status and acknowledgments.** Fault and clear commands (`IMU_INJECT`, `GPS_FAULT`,
  `BATT_SIM`, `CLEAR_FAULTS`) and rejected frames are answered with `ACK` (`OK`, `BAD_LENGTH`,
  `UNSUPPORTED`, `DENIED` or `BAD_VALUE`). `REQUEST_STATUS` is answered with `STATUS`;
  `HEARTBEAT` and `REPLAY_SAMPLE` take no reply. `STATUS` also goes out at 2 Hz with the active
  faults, pack voltage and receive counters, and `IMU_STATE` goes out at 50 Hz.

## Wiring

The pin map matches a separate custom UNO R4 HIL shield (Rev 1.1; schematics, BOM and build status
are not in this repository). You can wire the same pins on a breadboard from the table below.

| Signal | UNO pin | Shield part | Notes |
| --- | --- | --- | --- |
| SIM STOP button | pin D2 | SW1, J6 (J_STOP), R4, R5, C2 | Button or external dry contact to GND; `INPUT_PULLUP`, active low, on an interrupt. A direct breadboard button to GND reads ~0 ohm pressed. |
| Battery potentiometer | A0 | RV1, C3 | 10 k, clockwise raises the voltage. 0 V to 5 V maps to 12.80 V to 16.80 V. |
| Red LED | pin D8 | LED D1 through R1 (680R) | Solid: SIM STOP latched. Blinking: host watchdog expired. |
| Green LED | pin D9 | LED D2 through R2 (680R) | Solid: host link alive. Blinking: replay stream active. |
| Servo signal | pin D10 | J7 (J_SERVO) | Held at the safe angle (0 degrees). The bridge never moves it. |
| IMU | SDA, SCL, 5V, GND | J5 (J_IMU), Adafruit LSM6DSOX #4438 | Powered from 5V/GND; I2C at 100 kHz, address 0x6A or 0x6B. `Wire` is tried first, then `Wire1` (Qwiic). |
| Built-in LED | pin D13 | on the UNO | On while any injection is active. |
| Reset button | RESET | SW2 (on UNO) | Double-tap to enter the bootloader if upload fails. |
| Host link | USB-C | on the UNO | USB serial, 115200 baud, 8N1. |

Shield-only power and jumper notes (Rev 1.1 custom shield):

- Fit the LSM6DSOX breakout chip side up with pin 1 (VIN) at the left of J5. Its STEMMA QT
  ports carry 5 V in this position: do not plug a 3.3 V-only board into them.
- Servo power comes from `V_SERVO` through `JP1` on the external Rev 1.1 shield (no schematic is
  in this repository): for a loaded servo put the shunt on `2-3` and feed 5 V into `J9`, leave the
  shunt off if no servo is fitted, and never move the shunt onto `1-2` while USB is live.
- Power the UNO from USB-C only.

## Packet format

All multi-byte fields are little endian. One frame:

| Offset | Size | Field | Value |
| --- | --- | --- | --- |
| 0 | 1 | SYNC1 | `0xA5` |
| 1 | 1 | SYNC2 | `0x5A` |
| 2 | 1 | VERSION | `0x01` |
| 3 | 1 | TYPE | message type; host to device below `0x80`, device to host from `0x80` |
| 4 | 2 | SEQ | per-sender counter, wraps at 65535; a jump is counted as a gap |
| 6 | 4 | TIME_MS | sender clock in ms (host: stream time, device: `millis()`) |
| 10 | 1 | LEN | payload length, 0 to 64 |
| 11 | LEN | PAYLOAD | see below |
| 11+LEN | 2 | CRC | CRC-16/CCITT-FALSE over bytes 2 to 10+LEN (everything after the sync) |

CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final XOR.
The check value for the ASCII string `123456789` is `0x29B1`.

A receiver that sees a bad version, an impossible length or a wrong CRC drops one byte and looks
for the next sync, so it recovers from garbage, a truncated frame or a corrupted length byte
without losing the frames behind it.

Units: acceleration in milli-g (mg), angular rate in tenths of a degree per second, voltage in
millivolts, current in centiamps, resistance in milliohms, glitch offsets in decimeters.

### Host to device

| Type | Name | Payload (bytes) | Fields |
| --- | --- | --- | --- |
| `0x01` | HEARTBEAT | 2 | `u8 host_state` (0 idle, 1 replay running), `u8 reserved`. No reply. |
| `0x10` | IMU_INJECT | 20 | `i16[3] bias_accel_mg`, `i16[3] bias_gyro`, `u16 noise_accel_mg`, `u16 noise_gyro`, `u16 clip_accel_mg` (0 = off), `u16 seed` |
| `0x11` | GPS_FAULT | 8 | `u8 mode` (0 ok, 1 dropout, 2 glitch), `u8 reserved`, `i16 glitch_north_dm`, `i16 glitch_east_dm`, `u16 duration_ms` (0 = until cleared) |
| `0x12` | BATT_SIM | 10 | `u8 flags` (bit 0: use `rest_mv` instead of replay voltage or potentiometer), `u8 cells` (1 to 12, validated and stored without scaling), `u16 rest_mv`, `u16 resistance_mohm`, `u16 load_ca` (0 = use the replayed current), `u16 extra_sag_mv` |
| `0x13` | REPLAY_SAMPLE | 18 | `i16[3] accel_mg`, `i16[3] gyro`, `u16 batt_mv`, `u16 batt_ca`, `u8 gps_fix`, `u8 flags` (bit 0 armed, bit 1 inside the fault window). No reply when accepted; `ACK DENIED` while SIM STOP is latched. |
| `0x1F` | CLEAR_FAULTS | 0 | Drops every injection and releases the SIM STOP latch. Refused while the button is held. |
| `0x20` | REQUEST_STATUS | 0 | Answered with STATUS. |

### Device to host

| Type | Name | Payload (bytes) | Fields |
| --- | --- | --- | --- |
| `0x80` | ACK | 4 | `u8 acked_type`, `u16 acked_seq`, `u8 result` (0 OK, 1 BAD_LENGTH, 2 UNSUPPORTED, 3 DENIED, 4 BAD_VALUE) |
| `0x81` | STATUS | 14 | `u8 flags`, `u8 gps_mode`, `u16 batt_mv`, `u16 pot_mv`, `u16 rx_ok`, `u16 rx_crc_errors`, `u16 rx_seq_gaps`, `u8 fw_major`, `u8 fw_minor` |
| `0x82` | IMU_STATE | 16 | `i16[3] accel_mg`, `i16[3] gyro`, `u16 clip_count`, `u8 flags` (bit 0 clipped, bit 1 from replay), `u8 reserved` |
| `0x83` | FAULT_EVENT | 4 | `u8 kind`, `u8 detail`, `u16 reserved` |

`STATUS` flags: bit 0 IMU present, bit 1 SIM STOP latched, bit 2 watchdog expired, bit 3 replay
active, bit 4 GPS fault active, bit 5 battery simulation active, bit 6 IMU injection active.

`FAULT_EVENT` kinds: 1 GPS fault began (detail = mode), 2 GPS fault ended, 3 SIM STOP pressed,
4 host watchdog expired, 5 SIM STOP released, 6 host is back after a watchdog expiry.

### Timing

| Item | Value |
| --- | --- |
| IMU_STATE period | 20 ms (50 Hz) |
| STATUS period | 500 ms |
| Minimum gap between device frames | 6 ms (conservative pacing for the UNO R4 WiFi USB bridge; confirm during bring-up) |
| Host watchdog | 1500 ms without a valid frame |
| Replay source timeout | 500 ms without a REPLAY_SAMPLE |
| Transmit queue | 16 frames; when full, incoming IMU_STATE frames are dropped, while ACK, STATUS and FAULT_EVENT frames evict the oldest queued frame (including an older ACK if more than 16 arrive before draining) |

## Safety behavior

The bridge injects faults on purpose, so the ways out are simple and local to the board.

1. **SIM STOP latches.** One press on SW1 (or a contact closure on J6) drops every injection and
   the replay source in the same pass of the main loop, turns the red LED on and makes the board
   refuse `IMU_INJECT`, `GPS_FAULT`, `BATT_SIM` and `REPLAY_SAMPLE` with `DENIED`. While it is
   latched the board reports its own sensor and potentiometer readings only. Only
   `CLEAR_FAULTS`, sent with the button released, unlatches it, and the replay source stays off
   until a new sample arrives. A press shorter than a loop pass is still caught by the interrupt.
   `ftm hil feed` counts every refusal and exits 1, so a stopped board is never reported as a
   clean feed. Note that `ftm hil feed` sends `CLEAR_FAULTS` when a feed finishes, so the latch
   clears once the button is released and the feed exits. This is firmware 1.1; a board that
   reports 1.0 in `STATUS` keeps replaying after SIM STOP and should be reflashed.
2. **Host watchdog.** If no valid frame arrives for 1500 ms (host stops sending, PC asleep, or
   program crashed) the board drops every injection and the replay source and blinks the red LED.
   It reports again as soon as the host is back. `ftm hil` sends a heartbeat every 500 ms.
3. **The servo output stays fixed at the safe angle.** With `ENABLE_SERVO_HOLD` enabled by default,
   `setup()` attaches D10 and holds it at 0 degrees (`SAFE_ANGLE`); no host command moves it.
4. **SIM STOP is a firmware input.** It is not a hardwired power cutoff. Do not use this bridge
   as the safety device for anything that can hurt someone.

## Bench bring-up

Expected readings below come from the circuit design, firmware source and Python mock; this
checklist has not yet been executed on hardware. Work through it once per board and stop at the
first step that does not behave as written.

1. **Shield or breadboard first, no firmware.** With the servo and IMU unplugged (and `JP1` shunt
   removed on the external Rev 1.1 shield), verify +5 V and GND are not shorted and A0 sweeps from
   0 V to 5 V. On a breadboard with a direct button to GND, verify the button shorts pin D2 to GND
   only when pressed (pin D2 has no external pull-up on a bare breadboard and pulls high only once
   the sketch enables `INPUT_PULLUP`). On the external Rev 1.1 shield, also check `V_SERVO`
   isolation from +5 V, pin D2 pulled high when released, and ~330 ohm to GND when pressed.
2. **Install prerequisites and build without uploading.** `Wire.h` comes from the
   `arduino:renesas_uno` core, and `Servo.h` comes from the Arduino `Servo` library (no Adafruit
   IMU library is required):

   ```sh
   arduino-cli core install arduino:renesas_uno
   arduino-cli lib install Servo
   arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi hil_bridge/firmware/ftm_hil_bridge
   ```

3. **Upload** with the servo unplugged and nothing connected to J6:

   ```sh
   arduino-cli upload -p <PORT> --fqbn arduino:renesas_uno:unor4wifi hil_bridge/firmware/ftm_hil_bridge
   ```

   If the board stops answering, double-tap RESET (SW2) to enter the bootloader and upload again.
4. **Open the port at 115200 baud only.** Opening a UNO R4 port at 1200 baud is the bootloader
   touch: the sketch stops and the board waits for an upload. `ftm hil` always opens at 115200.
   Do not point a serial monitor that probes baud rates at this port.
5. **Connect the IMU and watch the telemetry.** Unplug USB-C, fit the LSM6DSOX breakout on J5 (or
   connect SDA/SCL/5V/GND), reconnect USB-C, and run `ftm hil monitor --port <PORT>`. Expect about
   1000 mg on the axis that points up, a pack voltage that follows the potentiometer between
   12800 mV and 16800 mV, `imu` in the flag list, and zero CRC errors. With the IMU unplugged the
   `imu` flag goes away and the readings are zero; that is a clean failure, not a hang.
6. **Run the self-test:** `ftm hil selftest --port <PORT>`. It runs the 10 hardware-safe steps:
   status, telemetry rate, bias, noise and clip injection, a timed GPS fault, the battery model,
   the three refusal codes, the host watchdog and the final clear. (The loopback-only CRC-flip
   and simulated SIM STOP steps are skipped on serial ports.) The built-in LED is on while an
   injection is active.
7. **Check SIM STOP by hand.** Start an injection (`ftm hil feed <log> --port <PORT> --imu-noise-mg 50`),
   press SW1: the red LED must turn on at once and the built-in LED must go off. The feed keeps
   running but the device now reports the plain replay data. Release the button; the latch holds
   until the feed ends and sends `CLEAR_FAULTS`.
8. **Check the watchdog by hand.** During a feed, stop the host program with Ctrl+C (leaving USB-C
   connected so the board stays powered): the red LED blinks after about 1.5 s.
9. **Only then connect anything else** (servo power through JP1 on the shield, an external stop
   contact on J6).

## Using it

```sh
ftm hil selftest                                   # mock device, no hardware
ftm hil selftest --port COM5                       # real board (Linux: /dev/ttyACM0)
ftm hil monitor --port COM5 --seconds 10
ftm hil feed flight.bin --dry-run                  # build the stream, print its SHA-256
ftm hil feed flight.bin --port COM5                # replay the whole flight at 50 Hz
ftm hil feed flight.bin --port COM5 --max-seconds 30 --imu-noise-mg 40 --imu-clip-mg 900 --seed 5
```

`ftm hil feed` resamples the flight between arming and disarming at 50 Hz. If the log holds a
fault window (a log made by `ftm inject`), a GPS dropout is triggered on the board over the same
window. The stream depends only on the log and the options, so its SHA-256 is the same on every
run. Without `--port` everything runs against `MockDevice`, a Python model of the firmware with a
simulated clock, useful for a dry run and for tests.

From Python:

```python
from flight_time_machine.hil import HilBridge, SerialTransport, build_feed, run_feed
from flight_time_machine.hil import protocol as p
from flight_time_machine.ingest import load_log

bridge = HilBridge(SerialTransport("COM5"))
try:
    bridge.inject_imu(p.ImuInject(bias_accel_mg=(0, 0, 80), noise_accel_mg=30, seed=7))
    bridge.battery_sim(p.BattSim(use_host_rest=True, cells=4, rest_mv=16800, resistance_mohm=24))
    result = run_feed(bridge, build_feed(load_log("flight.bin"), max_seconds=60))
finally:
    try:
        bridge.clear_faults()
    finally:
        bridge.close()
```

## Tests

`pytest tests/test_hil_protocol.py tests/test_hil_loopback.py` covers:

- the CRC check value, the frame layout byte by byte, every payload round trip, rejection of
  every single-bit flip in a frame, and resynchronization after garbage, truncation and a split
  sync;
- the full host stack against the mock over an in-memory serial link: acknowledgment and resend,
  a dead link, corrupted telemetry, exact noise and clip values, timed GPS faults, the battery
  model, the SIM STOP latch, the watchdog, queue overflow, and a replay of a tracked SITL log;
- that the constants in `ftm_protocol.h` and `ftm_core.h` match the Python side;
- **firmware parity:** `ftm_core.h` is compiled on the PC (`cc`, `gcc` or `clang`; on Windows
  `gcc` inside WSL) and driven with the exact byte and clock sequence of the self-test, of a
  replay with injection, and of 6000 random operations with corrupted, truncated and nonsense
  frames, and of a replay that is cut by SIM STOP. Its output must equal the mock's, byte for
  byte. These tests are skipped when no C compiler is found (set `FTM_REQUIRE_COMPILER=1` to
  fail instead);
- **a safety property on top of parity:** equal output only shows that the two implementations
  agree, so every `IMU_STATE` and `STATUS` frame queued while SIM STOP is latched must report
  the real sensor and potentiometer values with no replay, injection or fault flag. The fuzz run
  must reach that state, and a test checks that a model which keeps replaying is caught;
- **sanitizers:** with `FTM_HARNESS_SANITIZE=1` the harness is built with
  `-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer`, and any
  report fails the test. CI runs the parity tests this way.

The hardware I/O in the `.ino` file (I2C, ADC, LEDs, the interrupt) is not covered by any
automated test. That is what the bring-up list is for.
