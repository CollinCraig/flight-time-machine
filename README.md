# Flight Time-Machine

[![CI](https://github.com/CollinCraig/flight-time-machine/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/flight-time-machine/actions/workflows/ci.yml)

Take a flight log, score its health, fly it again in a simulator with a fault switched on, and
get a pass/fail card that says whether the vehicle coped.

`ftm` is one command line tool with three jobs:

1. **Scorecard.** `ftm analyze` reads an ArduPilot DataFlash log (`.bin`) or a PX4 ULog (`.ulg`),
   plus an optional companion computer timeline, and grades vibration, estimator health, battery,
   control tracking, landing accuracy and companion sync. Output: a JSON scorecard and one offline
   HTML report.
2. **Replay and fault injection.** `ftm replay` extracts the command timeline from a recorded
   flight and flies it again in headless ArduCopter SITL. `ftm inject` does the same with a fault:
   GPS dropout, optical flow dropout, compass interference, battery sag, or a degraded MAVLink
   link. `ftm diff` compares two flights and applies regression gates.
3. **HIL bridge.** The Arduino UNO R4 WiFi firmware and Python package use a CRC-protected serial
   protocol to replay logged samples and inject IMU, GPS and battery faults. The firmware core
   has been checked against a Python mock device on a PC. Board bring-up is pending, and the
   project has yet to be verified on a real aircraft. See [hil_bridge/README.md](hil_bridge/README.md).

Everything runs offline. The HTML reports are single files with inline SVG charts and no
external resources.

## Install

Python 3.10 or newer.

```
git clone <this repository>
cd flight-time-machine
uv venv
uv pip install -e ".[dev]"
```

Without `uv`: `python -m venv .venv`, activate it, then `pip install -e ".[dev]"`.

`ftm analyze`, `ftm diff` and `ftm hil` need nothing else. `ftm replay` and `ftm inject` need an
ArduCopter SITL binary (see "Simulator setup").

## Quick start

A real simulator flight is tracked in the repository, so this works right after the install:

```
$ ftm analyze tests/fixtures/sitl_hover.bin --battery-profile lipo-4s --html-out report.html
sitl_hover.bin: ardupilot log, 0.68 MB, 79.1 s, ArduCopter V4.8.0-dev (44d4d68b)
flight: armed 43.9 s, airborne 31.0 s, max altitude 5.0 m

  PASS   96.7  IMU vibration     IMU 0 at 25 Hz: RMS x/y/z 0.117/0.067/0.333 m/s^2, strongest line 10.2 Hz (0.140 m/s^2), 0 clips
  PASS   95.8  Estimator health  EKF3 (XKF4): max innovation ratio 0.07, 0 lane switches, 0 EKF failsafe events
  PASS   80.1  Battery           4S lipo (lipo-4s): IR 23.9 mOhm, sag 0.77 V, min 16.03 V (4.01 V/cell), peak 30.4 A, 194 mAh
  PASS   86.6  Control tracking  RMSE roll 0.44 deg, pitch 0.34 deg, yaw 2.23 deg, altitude 0.028 m
  PASS   84.9  Landing accuracy  1 landing(s), CEP50 3.5 cm against takeoff point, touchdown at 0.50 m/s
  NA      n/a  Companion sync    no companion timeline given

overall: PASS  (score 80.1)
```

The simulated pack in that flight has 24 mOhm of internal resistance; the analysis finds 23.9 mOhm
from the voltage and current records alone.

With a simulator available, the whole loop is four commands:

```
ftm replay --mission nominal-box --out runs/nominal.bin
ftm inject --log runs/nominal.bin --profile gps-dropout --out runs/gps_dropout.bin
ftm analyze runs/gps_dropout.bin --json-out runs/gps_dropout_scorecard.json --html-out runs/gps_dropout_report.html
ftm diff runs/nominal.bin runs/gps_dropout_scorecard.json --json-out runs/regression_diff.json --html-out runs/regression_diff.html
```

Use the candidate scorecard only after a successful analysis with unchanged inputs
and settings. If the log, adjacent run record, thresholds or analysis options
change, supply the log again. A JSON scorecard is already graded.

The last command prints the diff card and exits with status 1 when a gate fails:

```
baseline:  nominal.bin  (PASS, score 76.2)
candidate: gps_dropout.bin  (FAIL, score 0.0)

  PASS  EKF stability       Highest innovation test ratio                    0.060 ->     0.060 ratio
  FAIL  EKF stability       EKF failsafe or divergence events                    0 ->         2 count
        candidate 2 count is above the limit 0 count
  FAIL  EKF stability       Airborne time without an absolute position       0.000 ->     5.200 s
        candidate 5.2 s is above the limit 0.5 s
  PASS  Recovery time       Recovery time after the fault clears               n/a ->     1.210 s
  PASS  Altitude overshoot  Highest altitude above target                    0.070 ->     0.070 m
  PASS  Landing CEP         Landing CEP50                                    2.400 ->     3.460 cm

verdict: FAIL  (2 of 6 gates failed: ...)
```

## Commands

| Command | What it does |
| --- | --- |
| `ftm analyze LOG` | Score one flight. `--json-out`, `--html-out`, `--companion-jsonl`, `--strict`. |
| `ftm replay --log LOG --out NEW.bin` | Fly the recorded timeline again in SITL. `--mission NAME_OR_FILE` flies a mission instead. `--fault` adds a fault. |
| `ftm inject --log LOG --profile NAME_OR_FILE --out NEW.bin` | Replay with a fault profile. |
| `ftm diff BASELINE CANDIDATE` | Regression diff card. Each side is a log or a scorecard JSON. |
| `ftm diff-batch BASELINE CANDIDATE ...` | Compare several candidates in order with one baseline analysis. |
| `ftm replay --baseline A --candidate B` | Compare mode: the same diff card. A candidate log that does not exist yet is flown first. |
| `ftm plan LOG` | Print the replay timeline extracted from a log. |
| `ftm trim LOG --out SMALL.bin` | Shrink an ArduPilot log to the records the analysis reads. |
| `ftm profiles` | List fault profiles, missions and battery profiles. |
| `ftm hil selftest`, `feed`, `monitor` | The HIL bridge (mock device by default, `--port` for a board). |

Exit status: 0 success, 1 a regression gate failed (or, with `ftm analyze --strict`, the flight
graded FAIL), 2 an error. Errors are one line on stderr; add `--debug` for the traceback.

## The scorecard

Each subsystem gets PASS, WARN, FAIL or NA and a score from 0 to 100, where 100 is ideal, 70 sits
exactly at the warn threshold and 40 at the fail threshold. A subsystem takes the status and score
of its worst check; the flight takes those of its worst subsystem. A subsystem with no data in the
log is NA and does not count against the flight.

| Subsystem | What is measured | Default warn / fail |
| --- | --- | --- |
| IMU vibration | AC RMS of the raw accelerometer per axis and per IMU while airborne, peak, amplitude spectrum (Welch, Hann window) with the strongest lines, autopilot vibration level, clip count | RMS 3 / 6 m/s^2, vibration level 30 / 60 m/s^2, clips 1 / 100 |
| Estimator health | Innovation test ratios (velocity, position, height, compass), time above the limits, lane switches, EKF failsafe events, airborne time without an absolute position | ratio 0.5 / 1.0, failsafes 1 / 1, position lost 0.5 / 2 s |
| Battery | Internal resistance from dV/dI by three methods (regression of V on I and consumed charge, load steps, binned slope), sag, lowest cell voltage under load, peak current, consumed capacity | set by the battery profile |
| Control tracking | RMSE of roll, pitch and yaw against the attitude targets, RMSE of altitude against its target, highest overshoot above the target | roll and pitch 3 / 6 deg, yaw 5 / 10 deg, altitude 0.5 / 1.5 m |
| Landing accuracy | Radial error of each touchdown against the landing target, the home position or the takeoff point; CEP50 (median radial error); touchdown speed | CEP50 100 / 300 cm, touchdown 1 / 2 m/s |
| Companion sync | Clock offset, drift and jitter between the companion and the autopilot, capture latency, dropped frames, landing target detections | jitter 20 / 100 ms, latency p95 150 / 400 ms, dropped 2 / 10 percent |

When the log holds a fault window, the scorecard also reports **fault recovery**: time until the
estimator is healthy again and stays so for one second, time to the first failsafe, time until the
failsafe is withdrawn, mode changes, and position drift against simulator truth.

### Battery profiles

`--battery-profile` picks the limits. The measurement does not change.

| Profile | Pack | Pack IR warn / fail | Lowest cell under load warn / fail |
| --- | --- | --- | --- |
| `lipo-4s` | 4S LiPo pouch pack, 3300 to 5200 mAh class | 36 / 64 mOhm | 3.5 / 3.3 V |
| `liion-4s-21700` | 4S1P 21700 Li-ion, 4500 mAh class | 124 / 184 mOhm | 3.0 / 2.75 V |
| `lipo`, `liion` | generic, cell count from `--cells` or detected | scaled per cell | as above |
| `auto` (default) | LiPo limits, cell count detected from the log | scaled per cell | as above |

`--cells` and `--capacity-mah` override the profile. Run `ftm profiles` for the list.

### Threshold overrides

`--thresholds FILE` lays a YAML or JSON file over the defaults. Only the listed values change.
See [examples/thresholds/small_quad.yaml](examples/thresholds/small_quad.yaml):

```yaml
vibration:
  accel_rms_ms2: {warn: 2.0, fail: 4.0}
landing:
  cep50_cm: {warn: 30, fail: 100}
```

### Companion timeline

`--companion-jsonl FILE` takes one JSON object per line. Every key but a timestamp is optional.

| Key | Meaning |
| --- | --- |
| `t` (or `t_us`, `t_ms`) | companion clock, monotonic or UNIX epoch |
| `type` | `frame`, `detection`, `landing_target`, or free text |
| `fc_boot_ms` (or `fc_time_us`, `time_boot_ms`) | autopilot boot time captured at the same instant, for example from TIMESYNC or SYSTEM_TIME. These pairs make the clock fit possible. |
| `frame_id` | camera frame counter, used to count dropped frames |
| `t_capture` | companion clock at image capture, for the capture-to-publish latency |
| `latency_ms` | latency reported by the companion itself |
| `x`, `y` | landing target offset from the vehicle in metres (north, east) |
| `confidence` | detector confidence, 0 to 1 |

Sample: [examples/companion/timeline_sample.jsonl](examples/companion/timeline_sample.jsonl).
Without any `fc_boot_ms` pairs, pass `--companion-offset SECONDS` to align the clocks by hand.

### Outputs

`--json-out` writes the scorecard (schema `ftm.scorecard/1`): log identity with its SHA-256,
flight phases, every check with its value, thresholds, status and score, the full metrics tree,
the fault window, and four downsampled time series that diff cards overlay.

`--html-out` writes one self-contained page: a verdict header, one tile per subsystem, charts for
vibration spectra, innovation ratios, battery voltage and current, attitude and altitude tracking,
and a landing scatter plot, with a hover readout on every chart, followed by the full check table.
Dark styling, responsive layout, no scripts or styles loaded from anywhere else.

## Simulator setup

`ftm replay` and `ftm inject` drive a headless ArduCopter SITL binary. Build one from the
ArduPilot sources (`./waf configure --board sitl && ./waf copter`), then tell `ftm` where it is.
The path is never stored in this repository:

```
ftm replay --mission hover --out hover.bin --arducopter-bin /path/to/ardupilot/build/sitl/bin/arducopter
```

or set it once:

| Variable | Meaning |
| --- | --- |
| `FTM_ARDUCOPTER_BIN` | Path of the SITL binary. `--arducopter-bin` wins when both are given. |
| `FTM_WSL_DISTRO` | Windows only: the WSL distribution that holds the binary (`--wsl-distro`). |
| `FTM_SITL_DEFAULTS` | Optional vehicle defaults file (`--sitl-defaults`). Default: `copter.parm` in the ArduPilot tree next to the binary, else built-in values. |

On Linux the binary runs as a normal process. On Windows the default backend is WSL: the binary
path is the path inside the distribution, and `ftm` talks to it over localhost TCP. From Git Bash
set `MSYS_NO_PATHCONV=1` so the shell does not rewrite that Linux path.

Each run:

- gets its own temporary directory named `ftm-sitl-XXXXXXXX` and a free instance number from 70
  to 99, so it stays clear of simulators on the default ports;
- starts in its own session, with no console window and no MAVProxy;
- is stopped, and its directory deleted, in a `finally` block, on success, on error and on
  Ctrl+C. Cleanup targets only the processes whose command line carries that run's directory
  name. It never kills by program name. `--keep-workdir` and `--console-log FILE` keep the
  evidence when you need it.

Next to each new log, `ftm` writes `<log>.run.json` (schema `ftm.run/1`): the plan, the fault and
its measured window, the simulator version and the cleanup result.

## Replay

`ftm replay --log flight.bin` reads the timeline from the log: home position, takeoff altitude,
GUIDED position targets with their times relative to arming, the final LAND or RTL, and the
airframe parameters of a simulated flight (pack voltage, resistance, vibration, logging mask).
`ftm plan flight.bin` prints it; `--save-plan` writes it as YAML to edit and fly with `--mission`.
A log without GUIDED targets (an AUTO mission, a manual flight, a PX4 log) replays the flown
trajectory, resampled every 2 seconds, as position targets.

Built-in missions: `hover` (5 m, land after 20 s) and `nominal-box` (15 m, a 20 m box, RTL after
60 s). A mission file looks like
[examples/missions/hover_small_log.yaml](examples/missions/hover_small_log.yaml).

All mission and fault timing runs on the autopilot's boot clock, read from the MAVLink stream, not
on the PC clock. A replay at `--speedup 5` therefore issues each command at the same simulated
instant as a replay at `--speedup 1`.

## Fault injection

| Profile | Effect |
| --- | --- |
| `gps-dropout` | The only GPS stops sending data mid-flight, then comes back. |
| `optical-flow-dropout` | The optical flow sensor stops producing data, then comes back. |
| `compass-interference` | A 200 mGauss offset appears on the X axis of every compass. |
| `compass-failure` | Every compass stops updating (stale readings), then recovers. |
| `battery-sag` | The resting pack voltage steps down by 1.6 V, then steps back. |
| `battery-resistance-sag` | Pack internal resistance rises to 120 mOhm. |
| `link-degraded` | 30 percent packet loss and 400 ms of added latency, both directions. |
| `link-blackout` | Total MAVLink loss, both directions, with the ground station failsafe armed. |

`--onset SECONDS` (after arming) and `--duration SECONDS` move the window. A custom profile is a
YAML or JSON file, see
[examples/faults/compass_offset_lossy_link.yaml](examples/faults/compass_offset_lossy_link.yaml):

```yaml
description: Compass X offset of 150 mGauss with 40 percent packet loss and 300 ms of latency.
onset_after_arm_s: 25
duration_s: 10
alternatives:                       # the first set whose parameters exist on the vehicle is used
  - delta: {SIM_MAG1_OFS_X: 150, SIM_MAG2_OFS_X: 150, SIM_MAG3_OFS_X: 150}
  - delta: {SIM_MAG_OFS_X: 150}
link: {drop_rate: 0.4, latency_ms: 300, seed: 42, direction: both}
resume_guided: true
```

Sensor and battery faults change simulator parameters (`SIM_*`) at the onset and restore the
original values at the end, so the fault window is recorded in the log itself and `ftm analyze`
finds it without being told. Link faults are applied in `ftm`, between its own MAVLink endpoint
and the vehicle: messages are dropped by a seeded generator, delayed in order, or blocked, and the
window is recorded in `<log>.run.json`. For a log from another source, give the window with
`--fault-window START END`.

Optical flow needs a vehicle that has the sensor enabled; the profile turns it on at startup.

## Regression diff cards

`ftm diff BASELINE CANDIDATE` (or `ftm replay --baseline ... --candidate ...`) grades six gates in
four groups. Each gate has an absolute limit on the candidate (`max`) and, where a baseline value
exists, a limit on how much worse than the baseline it may be (`max_increase`).

| Group | Gate | Default |
| --- | --- | --- |
| EKF stability | `ekf_max_innovation_ratio` | max 1.0, increase 0.5 |
| EKF stability | `ekf_failsafes` | max 0 |
| EKF stability | `ekf_position_lost_s` | max 0.5 s |
| Recovery time | `recovery_time_s` | max 10 s; fails if the vehicle never recovers |
| Altitude overshoot | `alt_overshoot_m` | max 1.0 m, increase 0.5 m |
| Landing CEP | `landing_cep_cm` | max 100 cm, increase 50 cm |

`--gates FILE` overrides them ([examples/gates/strict.yaml](examples/gates/strict.yaml)). A gate
with no data on the candidate side is NA, not a pass. `--json-out` writes the card (schema
`ftm.diff/1`); `--html-out` writes one offline page with the verdict, the gate table, a
side-by-side metric table and overlaid charts of both flights. `--report-only` keeps the exit
status at 0 for use in a pipeline that should not stop.

### Comparing several candidates

For a set of existing logs, run one command from the repository root.

```
ftm diff-batch runs/nominal.bin runs/gps_dropout.bin runs/sag.bin --json-out "runs/diff-{index}.json" --html-out "runs/diff-{index}.html"
```

This writes `diff-1.json` and `diff-1.html` for the first candidate, then
`diff-2.json` and `diff-2.html` for the second. Include `{index}` in each
requested output path. Repeated candidates get separate results. The command
prints the usual cards in order and exits 1 if any gate fails, or 0 with
`--report-only`. An error stops the batch with exit 2. Earlier reports remain.

Use the same analysis and gate options as for `ftm diff`. Each side can be a
log or a scorecard. The process keeps one baseline in memory and reads each
candidate afresh. It checks baseline contents, the log's adjacent `.run.json`,
options, thresholds and gates before reuse. A change between comparisons
starts a fresh analysis. Keep files stable during each comparison. Nothing
is cached across commands.

## HIL bridge

`hil_bridge/` holds the Arduino sketch for the UNO R4 WiFi; `flight_time_machine.hil` is the host
side. The protocol is framed, versioned, and checked with CRC-16/CCITT-FALSE. The device logic is
plain C99 shared by the sketch and a PC test harness. The tests compare the harness output
byte for byte with the Python model for the same inputs. Try it without hardware:

```
$ ftm hil selftest
$ ftm hil feed tests/fixtures/sitl_hover.bin --max-seconds 10 --imu-noise-mg 40 --imu-clip-mg 900
stream: ardupilot log, IMU 0, 500 samples at 50 Hz, 10.0 s, 0 scheduled commands
stream sha256: 1ac4a388d6a8337a746ffa1c95f23ebc11987576ba94dee81833738e06686cc7
bridge: loopback (mock device)
sent 500 frames; device accepted 524, CRC errors 0, sequence gaps 0; host saw 510 IMU_STATE frames, 443 clipped samples, 0 fault events
```

Wiring, the packet format and the bench bring-up safety checks are in
[hil_bridge/README.md](hil_bridge/README.md).

## What "deterministic" means here

- The **analysis** is a pure function of its inputs: the same log and options give the same
  scorecard, byte for byte.
- The **replay stimulus** is deterministic: the same plan, the same fault window on the autopilot
  clock, and the same seeded link impairment every time. The HIL stream has a fixed SHA-256.
- The **simulated flight is not bit-identical** from run to run. The simulator adds sensor noise
  and is paced by the host scheduler, so two replays of one timeline differ slightly.
  Measured on one pair (the `nominal-box` mission, then a no-fault replay of its own log,
  ArduCopter V4.8.0-dev, speedup 5): the two log files are not identical, air time 88.88 s on
  both, roll RMSE 0.399 and 0.397 deg, yaw RMSE 1.755 and 1.746 deg, pack resistance 25.20 and
  25.19 mOhm, charge 555.4 and 554.9 mAh, landing CEP50 2.4 cm on both, all gates PASS. Treat
  differences of that size as noise and keep gate limits well above them.

## Limits

- Replay drives ArduCopter SITL. PX4 logs are analysed and compared, not re-flown.
- Replay reproduces the commands, not the original disturbances. Wind, real vibration and
  hardware faults from a real flight are not in the simulation unless a fault profile adds them.
- The timeline is taken from logged GUIDED targets. Without them it is the flown trajectory
  resampled every 2 seconds, which follows the path, not the pilot's stick inputs.
- The HIL firmware compiles for the UNO R4 WiFi and its logic is tested on a PC against the
  Python model, but this repository has no automated test on a physical board.
- The PX4 test log is synthetic, written by `flight_time_machine.ingest.ulog_writer` with known
  ground truth, so the PX4 path is checked against exact values and against `pyulog`, not against
  a real PX4 flight.

## Tests

```
pytest
```

| Group | Needs |
| --- | --- |
| Metrics, reports, diff, CLI, replay planning, fault and link models | nothing |
| ArduPilot parsing on a real SITL flight (`tests/fixtures/sitl_hover.bin`) | nothing |
| PX4 parsing on a synthetic `.ulg` built by the tests | nothing |
| HIL protocol, CRC and loopback | nothing |
| HIL firmware parity (C core against the Python mock) | a C compiler (`cc`, `gcc`, `clang`, or `gcc` in WSL); skipped without one |
| Live simulator runs (`-m sitl`) | `FTM_ARDUCOPTER_BIN`; skipped without it |
| Checks on `runs/nominal.bin` and `runs/gps_dropout.bin` | those two files; skipped until you produce them |
| Hygiene: no U+2014 character, no personal paths, addresses or secrets in any tracked file | nothing |

`pytest -m "not sitl"` leaves the simulator out.

## Layout

```
src/flight_time_machine/
  cli.py            the ftm command
  ingest/           ArduPilot .bin, PX4 .ulg and companion JSONL readers; a ULog writer for fixtures
  metrics/          flight phases, vibration, estimator, battery, tracking, landing, companion sync
  scorecard.py      grading and the scorecard document
  profiles.py       battery profiles and default thresholds
  replay/           SITL process control, MAVLink vehicle, mission plans, faults, link impairment, runner
  diff.py           regression gates and the diff card document
  report/           offline HTML pages and inline SVG charts
  hil/              HIL protocol, bridge, replay feeder, mock device, self-test
hil_bridge/         Arduino sketch, C core, PC test harness, wiring and protocol docs
examples/           mission, fault, gate and threshold files, a companion timeline
tests/              test suite and the tracked SITL log
runs/               your outputs (ignored by git)
```

## License

MIT. See [LICENSE](LICENSE).
