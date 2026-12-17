# Flight Time-Machine reference

The full detail behind the [README](../README.md): every command and option group, exit codes,
the JSON result, scorecard and diff card contents, simulator setup, replay, fault profiles,
regression gates, batch diffs, the HIL bridge, input limits, tests and releases.

- [Commands](#commands)
- [Exit status](#exit-status)
- [JSON results for scripts and agents](#json-results-for-scripts-and-agents)
- [The scorecard](#the-scorecard)
- [Simulator setup](#simulator-setup)
- [Replay](#replay)
- [Fault injection](#fault-injection)
- [Regression diff cards](#regression-diff-cards)
- [Comparing several candidates](#comparing-several-candidates)
- [HIL bridge](#hil-bridge)
- [Input limits](#input-limits)
- [What "deterministic" means here](#what-deterministic-means-here)
- [Limits](#limits)
- [Tests](#tests)
- [Layout](#layout)
- [Releases](#releases)

## Commands

| Command | What it does |
| --- | --- |
| `ftm analyze LOG` | Score one flight. `--json-out`, `--html-out`, `--companion-jsonl`, `--companion-offset`, `--strict`. |
| `ftm replay --log LOG --out NEW.bin` | Fly the recorded timeline again in SITL. `--mission NAME_OR_FILE` flies a mission instead; `--fault` adds a fault; `--onset`, `--duration` and `--save-plan` as for `inject`. |
| `ftm inject --log LOG --profile NAME_OR_FILE --out NEW.bin` | Replay with a fault profile (or `--mission`). With `--log` and `--json-out`/`--html-out`, also writes the diff card. |
| `ftm diff BASELINE CANDIDATE` | Regression diff card. Each side is a log (`.bin`, `.ulg`) or a scorecard JSON. |
| `ftm diff-batch BASELINE CANDIDATE ...` | Compare several candidates in order against one baseline. |
| `ftm replay --baseline A --candidate B` | Compare mode: the same diff card. A missing candidate log is flown first (`--refly` re-flies an existing one). |
| `ftm review LOG` | Flight Review: check for barometer drift and replay the flight frame by frame. `--json-out`, `--frames-out`, `--html-out`, `--step`, `--min-shift`, `--smooth`, `--hold`. See [Flight Review](#flight-review). |
| `ftm plan LOG` | Print the replay timeline extracted from a log (`--out FILE` writes YAML or JSON). |
| `ftm trim LOG --out SMALL.bin` | Shrink an ArduPilot `.bin` log to the records the analysis reads. |
| `ftm profiles` | List built-in fault profiles, missions and battery profiles. |
| `ftm hil selftest`, `feed`, `monitor` | Exercise or drive the HIL bridge (mock device by default, `--port` for a board). |
| `ftm selftest` | Fast offline check of the installation: mock bridge, fail-closed gates, and the C99 core when a compiler is present. `--skip-firmware`, `--require-firmware`. |

Option groups shared by several commands (`ftm COMMAND --help` lists them all):

| Group | Options | Used by |
| --- | --- | --- |
| Analysis | `--battery-profile`, `--cells`, `--capacity-mah`, `--thresholds FILE`, `--fault-window START END` | `analyze`, `replay`, `inject`, `diff`, `diff-batch` |
| Simulator | `--arducopter-bin`, `--sitl-backend auto/native/wsl`, `--wsl-distro`, `--sitl-defaults`, `--speedup` (default 5), `--console-log FILE`, `--keep-workdir` | `replay`, `inject` |
| Regression gates | `--gates FILE`, `--json-out`, `--html-out`, `--report-only`, `--allow-na`, `--require-graded N` | `replay`, `inject`, `diff`, `diff-batch` |
| Global | `--json`, `--debug`, `--version` | every command (`--json` before or after the command name) |

`hil feed` takes `--rate` (samples per second, default 50), `--max-seconds`, `--fault-window`,
`--no-gps-fault`, `--imu-bias-mg`, `--imu-noise-mg`, `--imu-clip-mg`, `--seed`, `--dry-run` and
`--json-out`. `hil monitor` takes `--seconds` (default 5).

No output file may replace an input: `ftm` refuses to start when `--json-out`, `--html-out`,
`--frames-out`, `--out`, `--console-log` or `--save-plan` names an input log, its `.run.json`, a thresholds,
gates or companion file, or another output (including other spellings of the same path and
links to it).

## Exit status

| Status | Meaning |
| --- | --- |
| 0 | The command ran and every check it makes passed. |
| 1 | A check failed: a regression gate failed or could not be graded, `ftm analyze --strict` graded the flight FAIL, a self-test step failed, or a HIL feed was not clean. |
| 2 | An error: bad arguments, an unreadable or damaged input, a simulator or serial failure. |
| 130 | Interrupted. |

Errors are one line on stderr; add `--debug` for the traceback. The exit status does not depend
on who reads the output: when the reader closes the pipe early (`ftm diff a b | head -1`) the
command still finishes and returns the same status.

## JSON results for scripts and agents

Every command takes `--json`, before or after the command name. Stdout then holds exactly one
JSON object on one line, and the text for people goes to stderr:

```
$ ftm diff runs/nominal.bin runs/gps_dropout.bin --json
{"schema": "ftm.result/1", "version": "0.2.0", "command": "diff", "ok": false, "exit_code": 1,
 "verdict": "FAIL", "data": {"card": {...}, "files": {}}, "error": {"code": "gate_failed", "message": "..."}}
```

`ok` is true only when `exit_code` is 0. `verdict` is `PASS`, `FAIL` or `NO_DATA` for a diff,
the flight status for `analyze`, and `PASS` or `FAIL` for the self-tests and `hil feed`. `error`
is null on success; otherwise `error.code` is one of `gate_failed`, `no_data`, `flight_failed`,
`selftest_failed`, `feed_not_clean`, `usage`, `not_found`, `bad_input`, `io_error`,
`bridge_error`, `runtime_error` or `interrupted`. With `--json`, `ftm analyze` exits 1 when the
flight grades FAIL, as with `--strict`. `data` leaves out the chart series; `--json-out` writes
the complete scorecard or diff card. If the full result object cannot be built, a minimal one
with `exit_code` 2, `data` null and the error is printed instead, so stdout is never empty or a
traceback.

`ftm selftest --json` runs in a few seconds with no hardware, simulator or log, and reports one
row per check with a stable id (`protocol.frames`, `hil.loopback`, `hil.sim_stop_replay`,
`hil.feed_refusal`, `diff.fail_closed`, `firmware.parity`). The firmware check compiles the C99
core that ships inside the package (in an editable install, the `hil_bridge/firmware` folder of
that clone) and compares it with the Python model. It never compiles sources from the current
directory. It is skipped when no C compiler is found; `--require-firmware` makes that a failure.
`FTM_FIRMWARE_DIR` points it at another `hil_bridge/firmware` folder you trust.

## The scorecard

Each subsystem gets `PASS`, `WARN`, `FAIL` or `NA` and a score from 0 to 100, where 100 is ideal,
70 sits at the warn threshold and 40 at the fail threshold. A subsystem takes the status and score
of its worst check; the flight takes those of its worst subsystem. A subsystem with no data in the
log is `NA` and does not count against the flight.

| Subsystem | What is measured | Default warn / fail |
| --- | --- | --- |
| IMU vibration | AC RMS of the raw accelerometer per axis and per IMU while airborne, peak, amplitude spectrum (Welch, Hann window) with the strongest lines, autopilot vibration level, clip count | RMS 3 / 6 m/s^2, vibration level 30 / 60 m/s^2, clips 1 / 100 |
| Estimator health | Innovation test ratios (velocity, position, height, compass), time above rejection limit, lane switches, EKF failsafe events, airborne time without an absolute position | ratio 0.5 / 1.0, time above fail 0.5 / 2 s, lane switches 1 / 3, failsafes 1 / 1, position lost 0.5 / 2 s |
| Battery | Internal resistance from dV/dI by three methods (regression of V on I and consumed charge, load steps, binned slope), sag, lowest cell voltage under load, peak current, consumed capacity | set by the battery profile |
| Control tracking | RMSE of roll, pitch and yaw against the attitude targets, RMSE of altitude against its target, highest overshoot above the target | roll and pitch 3 / 6 deg, yaw 5 / 10 deg, altitude 0.5 / 1.5 m |
| Landing accuracy | Radial error of each touchdown against the landing target, home position or takeoff point; CEP50 (median radial error); touchdown speed | CEP50 100 / 300 cm, touchdown 1 / 2 m/s |
| Companion sync | Clock offset, drift and jitter between companion and autopilot, capture latency, dropped frames, landing target detections | jitter 20 / 100 ms, latency p95 150 / 400 ms, dropped 2 / 10 percent |

When the log holds a fault window, the scorecard also reports **fault recovery**: time until the
estimator is healthy again and stays so for one second, time to the first failsafe, time until the
failsafe is withdrawn, mode changes, and position drift against simulator truth.

The tracked fixture `tests/fixtures/sitl_hover.bin` simulates a pack with 24 mOhm of internal
resistance; the analysis finds 23.9 mOhm from the voltage and current records alone. That fixture
logs IMU at 25 Hz to keep the file small, so its vibration spectrum stops at the 12.5 Hz Nyquist
limit; higher-frequency motor and propeller vibration needs fast IMU logging such as `IMU_FAST`.

### Battery profiles

`--battery-profile` picks the limits. The measurement does not change.

| Profile | Pack | Pack IR warn / fail | Lowest cell under load warn / fail |
| --- | --- | --- | --- |
| `lipo-4s` | 4S LiPo pouch pack, 3300 to 5200 mAh class | 36 / 64 mOhm | 3.5 / 3.3 V |
| `liion-4s-21700` | 4S1P 21700 Li-ion, 4500 mAh class | 124 / 184 mOhm | 3.0 / 2.75 V |
| `lipo`, `liion` | Generic, cell count from `--cells` or detected | scaled per cell | as above |
| `auto` (default) | LiPo limits, cell count detected from the log | scaled per cell | as above |

`--cells` and `--capacity-mah` override the profile. Run `ftm profiles` for the full list.

### Threshold overrides

`--thresholds FILE` lays a YAML or JSON file over the defaults. Only the listed values change, and
a mistyped name or a non-numeric value stops the analysis. See
[examples/thresholds/small_quad.yaml](../examples/thresholds/small_quad.yaml):

```yaml
vibration:
  accel_rms_ms2: {warn: 2.0, fail: 4.0}
landing:
  cep50_cm: {warn: 30, fail: 100}
```

### Companion timeline

`--companion-jsonl FILE` takes one JSON object per line. Every key except a timestamp is optional.

| Key | Meaning |
| --- | --- |
| `t` (or `t_us`, `t_ms`) | Companion clock, monotonic or UNIX epoch |
| `type` | `frame`, `detection`, `landing_target`, or free text |
| `fc_boot_ms` (or `fc_time_us`, `time_boot_ms`) | Autopilot boot time captured at the same instant, for example from TIMESYNC or SYSTEM_TIME. These pairs make the clock fit possible. |
| `frame_id` | Camera frame counter, used to count dropped frames |
| `t_capture` | Companion clock at image capture, for capture-to-publish latency |
| `latency_ms` | Latency reported by the companion itself |
| `x`, `y` | Landing target offset from the vehicle in meters (north, east) |
| `confidence` | Detector confidence, 0 to 1 |

Sample: [examples/companion/timeline_sample.jsonl](../examples/companion/timeline_sample.jsonl).
Without `fc_boot_ms` pairs, pass `--companion-offset SECONDS` to align the clocks manually.

### Outputs

`--json-out` writes the scorecard (schema `ftm.scorecard/1`): log identity with its SHA-256,
flight phases, every check with its value, thresholds, status and score, the full metrics tree,
the fault window, notes about the log (for example skipped damaged bytes), and four downsampled
time series that diff cards overlay.

`--html-out` writes one self-contained page: a verdict header, one tile per subsystem, charts for
vibration spectra, innovation ratios, battery voltage and current, attitude and altitude tracking,
and a landing scatter plot, with a hover readout on every chart, followed by the full check table.
Dark styling, responsive layout, no external scripts or stylesheets. Every value taken from a log
is HTML-escaped.

Reuse a candidate scorecard JSON only when the log, its adjacent `.run.json`, thresholds and
analysis options have not changed. A JSON scorecard is already graded; pass the log again whenever
inputs or settings change.

## Simulator setup

`ftm replay` and `ftm inject` drive a headless ArduCopter SITL binary. Build one from the
ArduPilot sources (`./waf configure --board sitl && ./waf copter`), then tell `ftm` where it is.
Tracked SITL logs and examples in this repository were produced with ArduCopter V4.8.0-dev; other
versions are not verified in CI. The binary path is never stored in this repository:

```sh
ftm replay --mission hover --out hover.bin --arducopter-bin /path/to/ardupilot/build/sitl/bin/arducopter
```

Or set it in the environment:

| Variable | Meaning |
| --- | --- |
| `FTM_ARDUCOPTER_BIN` | Path of the SITL binary. `--arducopter-bin` wins when both are given. |
| `FTM_WSL_DISTRO` | Windows only: the WSL distribution that holds the binary (`--wsl-distro`). |
| `FTM_SITL_DEFAULTS` | Optional vehicle defaults file (`--sitl-defaults`). Default: `Tools/autotest/default_params/copter.parm` in the ArduPilot source tree, else built-in values. |

On Linux the binary runs as a normal child process. On Windows the default backend is WSL
(`--sitl-backend auto`, or force `wsl`/`native`): the binary path is the path inside the
distribution, and `ftm` talks to it over localhost TCP. `ftm` starts `wsl.exe` from the Windows
system folder by its full path, never from the current directory. From Git Bash set
`MSYS_NO_PATHCONV=1` so the shell does not rewrite that Linux path.

Each run:

- gets its own temporary directory named `ftm-sitl-XXXXXXXX` and a free instance number from 70
  to 99, staying clear of simulators on default ports;
- starts in its own session, with no console window and no MAVProxy;
- is stopped, and its directory deleted, in a `finally` block on success, on error and on
  Ctrl+C. Cleanup targets only processes whose command line carries that run's directory name,
  never by program name. After a hard kill (`SIGKILL` or closed terminal), look for leftover
  `ftm-sitl-*` directories in temp storage. Pass `--keep-workdir` or `--console-log FILE` to keep
  artifacts for debugging.

Next to each new log, `ftm` writes `<stem>.run.json` (for example, `nominal.run.json` next to
`nominal.bin`, schema `ftm.run/1`) with the plan, the fault and its measured window, the
simulator version and the cleanup result.

The full simulation and diff loop is four commands (`ftm` creates output directories such as
`runs/` automatically):

```sh
ftm replay --mission nominal-box --out runs/nominal.bin
ftm inject --log runs/nominal.bin --profile gps-dropout --out runs/gps_dropout.bin
ftm analyze runs/gps_dropout.bin --json-out runs/gps_dropout_scorecard.json --html-out runs/gps_dropout_report.html
ftm diff runs/nominal.bin runs/gps_dropout_scorecard.json --json-out runs/regression_diff.json --html-out runs/regression_diff.html
```

One such run printed this diff card and exited with status 1:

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

verdict: FAIL  (2 of 6 gates failed: EKF failsafe or divergence events (candidate 2 count is above the limit 0 count); Airborne time without an absolute position (candidate 5.2 s is above the limit 0.5 s))
```

The failsafe and position-lost gates catch the GPS dropout; peak innovation ratio and altitude
overshoot match the baseline to three decimal places. Default gates require zero EKF failsafes and
at most 0.5 s without an absolute position, so an injected GPS dropout fails them even when
recovery time passes; pass a custom `--gates` file when grading faults expected to trip a failsafe.

## Replay

`ftm replay --log flight.bin --out replay.bin` reads the timeline from the log: home position,
takeoff altitude, GUIDED position targets with their times relative to arming, the final `LAND` or
`RTL`, and the airframe parameters of a simulated flight (pack voltage, resistance, vibration,
logging mask). `ftm plan flight.bin` prints it; `--save-plan FILE` (or `ftm plan flight.bin --out
plan.yaml`) writes it as YAML or JSON to edit and fly with `--mission`. A log without GUIDED
targets (an AUTO mission, a manual flight, a PX4 log) replays the flown trajectory, resampled every
2 seconds, as position targets.

Built-in missions: `hover` (5 m, `LAND` after 20 s) and `nominal-box` (15 m, a 20 m box, `RTL`
after 60 s). See [examples/missions/hover_small_log.yaml](../examples/missions/hover_small_log.yaml)
for a mission file.

All mission and fault timing runs on the autopilot's boot clock, read from the MAVLink stream, not
on the PC clock. A replay at `--speedup 5` therefore schedules each command against the same
simulated timestamps as a replay at `--speedup 1` (subject to telemetry cadence and host
scheduling).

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

Built-in profiles default to 30 s after arming for 12 s. Use `--onset SECONDS` and
`--duration SECONDS` to move the window (for example, pass `--onset 8` on the 20 s `hover`
mission). Custom profiles are YAML or JSON files; see
[examples/faults/battery_step_sag.yaml](../examples/faults/battery_step_sag.yaml) and
[examples/faults/compass_offset_lossy_link.yaml](../examples/faults/compass_offset_lossy_link.yaml):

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

Sensor and battery faults change simulator parameters (`SIM_*`) at onset and restore the original
values at the end, so the fault window is recorded in the log itself and `ftm analyze` finds it
automatically. Link faults are applied in `ftm` between its own MAVLink endpoint and the vehicle:
messages are dropped by a seeded generator, delayed in order, or blocked, and the window is
recorded in `<stem>.run.json`. For a log from another source, pass `--fault-window START END`.
A window from either place is cut to the time the log covers; a `--fault-window` that does not
overlap the log is an error, and a `.run.json` window that does not overlap it is ignored with a
note in the scorecard.

Optical flow needs a vehicle with the sensor enabled; the profile turns it on at startup.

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

`--gates FILE` overrides the defaults ([examples/gates/strict.yaml](../examples/gates/strict.yaml)).
`--json-out` writes the card (schema `ftm.diff/1`); `--html-out` writes one offline page with the
verdict, gate table, side-by-side metric table and overlaid charts of both flights.
`--report-only` keeps exit status at `0` for pipelines that should not stop on a gate failure.

The comparison fails closed. Only `PASS` gives exit status `0`:

- **Unusable input is an error, exit `2`**, even with `--report-only`: a candidate with zero
  gradable gates, unknown or invalid gate keys, a gate limit that is not a finite number
  (`.nan`, `.inf`, text), non-object or non-finite JSON, a scorecard JSON with an unknown status
  or a non-numeric score, and logs with no usable measurements.
- **Missing data in a usable candidate fails the gate, exit `1`.** When some gates have data and
  others do not (a log that was cut short, a flight that never landed), each gate without a
  finite candidate value fails with the reason `no data`. The recovery gate is the one
  exception: it is `NA` when the candidate has no fault window, because there is nothing to
  recover from.
- `--allow-na` turns missing data into `NA` for every gate, and `optional: true` in the gates
  file does so for one gate. `--require-graded N` then sets how many gates must still be graded:
  with fewer, the verdict is `NO_DATA` (exit `1`), never `PASS`.

To check a parameter file or firmware change under the same fault, fly that fault against both
configurations and diff the two faulted logs:

```sh
ftm inject --log runs/nominal.bin --profile battery-sag --sitl-defaults base.parm --out runs/base_sag.bin
ftm inject --log runs/nominal.bin --profile battery-sag --sitl-defaults tuned.parm --out runs/tuned_sag.bin
ftm diff runs/base_sag.bin runs/tuned_sag.bin --html-out runs/sag_regression.html
```

### The bundled diff, and how it was made

`examples/logs/sitl_hover_gps_dropout.bin` came from ArduCopter V4.7.2 SITL and the baseline
`tests/fixtures/sitl_hover.bin` from V4.8.0-dev, so treat the small differences in the passing
gates as run-to-run and version noise, not as findings. The candidate was made with
`ftm inject --log tests/fixtures/sitl_hover.bin --profile gps-dropout --onset 8 --duration 8 --out runs/gps_dropout_raw.bin`,
then shrunk with `ftm trim`. The README image is rendered from the HTML page by
[docs/assets/render_preview.py](assets/render_preview.py).

## Comparing several candidates

Use `ftm diff-batch` to compare one baseline against a sweep of existing candidate logs or
scorecards with one command, one exit status, upfront output-conflict checks, and one in-memory
baseline across the run. For example, after producing `runs/sag.bin` with
`ftm inject --log runs/nominal.bin --profile battery-sag --out runs/sag.bin`:

```sh
ftm diff-batch runs/nominal.bin runs/gps_dropout.bin runs/sag.bin \
  --json-out "runs/diff-{index}.json" --html-out "runs/diff-{index}.html"
```

Include `{index}` (the 1-based candidate number) in each requested output path; the example above
writes `diff-1.json` and `diff-1.html` for the first candidate, then `diff-2.json` and
`diff-2.html` for the second (and exits `1` here if `runs/gps_dropout.bin` fails gates; add
`--report-only` to keep exit `0`). Before running, output templates are checked for `{index}`, for
collisions with each other or with any input, adjacent `.run.json`, `--thresholds` or `--gates`
file, and for directory or parent-file conflicts. Repeated candidates get separate results.

`ftm diff-batch` takes the same analysis and gate options as `ftm diff` (`--companion-jsonl` is
`ftm analyze` only). It prints the diff cards in order and exits `1` if any gate fails, or `0`
with `--report-only`. Preflight output-template errors, an invalid baseline or an invalid first
candidate stop with exit `2` before writing any reports. A later candidate error or write-time
I/O failure (such as a permission error) stops with exit `2` and leaves earlier reports in place.

Within one `ftm diff-batch` process, the baseline stays in memory and each candidate is read
afresh. If the baseline, its adjacent `.run.json`, `--thresholds` or `--gates` change between
candidates, `ftm` reloads the baseline. If the pre-read and post-read snapshots of those files
differ during a comparison, `ftm` exits `2`. Keep inputs stable during a run. Nothing is cached
across separate commands.

## Flight Review

`ftm review LOG` reads an ArduPilot `.bin` or PX4 `.ulg` log, runs the cross-sensor barometer
drift check, and can write three files:

| Option | File | Schema |
| --- | --- | --- |
| `--json-out` | The review: flight, barometer inventory, the check, findings, events | `ftm.flight_review/1` |
| `--frames-out` | Replay frames every `--step` seconds (default 1) | `ftm.flight_review.replay/1` |
| `--html-out` | One offline page: barometer traces, the finding, a replay slider | |

Both JSON schemas ship in the package (`src/flight_time_machine/review/schema/`). The command
checks its own output against them before writing. `contract/flight-review.ts` mirrors them as
TypeScript types with a dependency-free checker; with Node 22.18 or later,
`node contract/check-flight-review.ts review.json frames.json` checks both files.

**Sensor instances keep their IDs.** Barometers are read one stream per sensor (`BARO` records
by their `I` column, `sensor_baro` topics by multi ID) and are keyed by that ID as a string, so
a log with barometers 0 and 2 reports `"0"` and `"2"`. Nothing is merged or overwritten.

**How the check works.** The barometer named by `BARO_PRIMARY` (or the lowest ID) is the
reference. For every other barometer the check takes the difference between the two altitudes
inside the analysis window: armed time, starting after the last `BARO*_GND_PRESS` change, since
a ground calibration alone can move the difference by 0.2 m. The median of the first 10 s is
the baseline. A drift is a 5 s trailing mean that stays at least 0.20 m (and at least six
standard errors) from the baseline for 3 s. The onset and ramp come from a least squares fit of
a level, a linear ramp and a new level. The result says whether the offset stayed until the end
of the window.

**Which sensor moved.** Two barometers only show that they disagree. The check compares each one
with GPS altitude (3D fix) in 20 s windows just before the onset and just after the ramp. When
exactly one barometer moved against GPS, it is named; otherwise `drifting_instance` is null and
the attribution says why.

**Verdicts and exit status.** `DRIFT` (exit 1), `CLEAR` (exit 0), `INSUFFICIENT` (one
barometer, too short a window, too few samples; exit 1) and `UNSUPPORTED` (no barometer data;
exit 1). Only a clear check is exit 0, as with the gates.

**Replay frames.** A frame at time t holds the last barometer samples at or before t, the
trailing mean the check had by then, a state (`outside`, `baseline`, `nominal`, `watch`,
`drift`, or `no_check`), the events since the previous frame and the findings already raised.
Frames never look ahead: a test checks that a frame equals the one computed from the same log
cut off at that time. The last frame is at or after the end of the log, so every event appears
in exactly one frame.

Limits: the check was designed from simulated logs with little barometer noise. Real vehicles
have more noise, temperature effects and GPS altitude error, so the 0.20 m default may need
`--min-shift`, `--smooth` or `--hold` to suit them.

## HIL bridge

`hil_bridge/` holds the Arduino UNO R4 WiFi sketch and plain C99 device core;
`flight_time_machine.hil` is the host side (framed binary serial protocol with CRC-16/CCITT-FALSE,
tested on a PC against the Python mock). Try it without hardware:

```
$ ftm hil selftest
$ ftm hil feed tests/fixtures/sitl_hover.bin --max-seconds 10 --imu-noise-mg 40 --imu-clip-mg 900
stream: ardupilot log, IMU 0, 500 samples at 50 Hz, 10.0 s, 0 scheduled commands
stream sha256: 1ac4a388d6a8337a746ffa1c95f23ebc11987576ba94dee81833738e06686cc7
bridge: loopback (mock device)
  500 of 500 frames
sent 500 frames; device accepted 524, CRC errors 0, sequence gaps 0; host saw 510 IMU_STATE frames, 443 clipped samples, 0 fault events
commands: 0 sent, 0 accepted, 0 refused, 0 unanswered; 0 replay samples refused
```

(`device accepted 524` includes the 500 replay samples plus heartbeats and control frames.)
A feed is clean, and exits 0, only when the link had no CRC errors or sequence gaps and the
device accepted every scheduled command and every replay sample. A board with SIM STOP latched
refuses the stream, and the feed exits 1. A feed is limited to 500,000 samples (2.8 hours at
50 Hz); use `--max-seconds` or a lower `--rate` for longer flights.

Wiring, packet format and bench bring-up safety checks are in
[hil_bridge/README.md](../hil_bridge/README.md).

## Input limits

Logs, scorecards and run records often come from someone else, including in CI. `ftm` treats
them as untrusted:

- **Damaged logs.** A FMT record with a Length under its 3-byte header is an error as soon as
  it is read, and so is any read that does not move forward, so a damaged file cannot hang the
  parser. Bytes that are not records include records that cannot decode (a Length that does
  not match the format string, a type defined twice with different layouts, a record cut off
  at the end). When more than 1 percent of an ArduPilot log (and more than 528 bytes) is not
  valid records, the log is refused; less than that is skipped, with one note in the scorecard
  and a `damage:` line from `analyze`, `diff`, `trim` and `plan`. pymavlink's per-byte warnings
  are silenced.
- **Time span.** A log whose timestamps cover more than 24 hours of autopilot time is refused.
  Every resampled time axis is also capped (2,000,000 points for metrics, 50,000 replay targets,
  500,000 HIL feed samples), so one far-off timestamp cannot ask for gigabytes of memory.
- **Fault windows** from `--fault-window` or a `.run.json` are cut to the time the log covers.
- **Terminal output.** Strings from a log or a scorecard are reduced to printable text before
  they are printed, so escape sequences cannot clear the screen or print a fake verdict.
- **Scorecard JSON** nested more than 32 levels deep is refused, and with `--json` a failure to
  build the result still prints one JSON object.
- **Programs.** `ftm` never runs a program or compiles C found in the current directory: `wsl.exe`
  comes from the Windows system folder, a native compiler from PATH by absolute path (empty,
  relative and current-directory PATH entries are skipped), and `ftm selftest` compiles only the
  firmware shipped with the package. On Windows the CLI also sets
  `NoDefaultCurrentDirectoryInExePath=1` for itself and its child processes.

## What "deterministic" means here

- The **analysis** is a pure function of its inputs: the same log, adjacent `.run.json` (if
  present), options and referenced files (`--thresholds`, `--companion-jsonl`) give the same
  scorecard, byte for byte.
- The **replay inputs** are deterministic: the same plan, scheduled fault timestamps on the
  autopilot clock, and seeded link impairment every time (actual command delivery still depends on
  telemetry cadence and host scheduling). The HIL stream has a fixed SHA-256.
- The **simulated flight is not bit-identical** from run to run. The simulator adds sensor noise
  and is paced by the host scheduler, so two replays of one timeline differ slightly. Measured on
  one pair (the `nominal-box` mission with a 24 mOhm simulated pack, then a no-fault replay of its
  own log, ArduCopter V4.8.0-dev, speedup 5): the two log files are not identical, air time 88.88 s
  on both, roll RMSE 0.399 and 0.397 deg, yaw RMSE 1.755 and 1.746 deg, pack resistance 25.20 and
  25.19 mOhm, charge 555.4 and 554.9 mAh, landing CEP50 2.4 cm on both, all 5 gradable gates PASS
  (recovery time is NA with no fault). One pair only shows the order of magnitude, not a full
  noise floor; run a few no-fault control replays on your setup before tightening gate limits.

## Limits

- All sample outputs and tracked fixtures in this repository come from ArduCopter SITL or
  synthetic logs; `ftm` has not been verified on a real aircraft flight log.
- Replay drives ArduCopter SITL only (not PX4 SITL). A PX4 log can be analyzed, compared, or have
  its flown trajectory replayed in ArduCopter SITL, not on PX4.
- Replay reproduces the commands on the SITL vehicle defaults (carrying over `SIM_*` airframe,
  battery and wind parameters when present in a SITL log, not a real airframe's PID tune). Wind,
  real vibration and hardware faults from a real flight are not in the simulation unless a fault
  profile adds them.
- The timeline is taken from logged GUIDED targets. Without them it is the flown trajectory
  resampled every 2 seconds, which follows the path, not the pilot's stick inputs.
- Default scorecard thresholds and regression gates are heuristic starting points for a small
  multirotor; override them with `--thresholds` and `--gates` for your airframe.
- The HIL bridge is designed as a PC-only USB serial target (no autopilot interface is
  implemented), its C99 logic is tested on a PC against the Python mock, and the firmware has not
  yet run on a physical board.
- The PX4 test log is synthetic, written by `flight_time_machine.ingest.ulog_writer` with known
  ground truth, so the PX4 path is checked against exact values and against `pyulog`, not against
  a real PX4 flight.

## Tests

```sh
pytest -v -k "not sitl_e2e"
```

GitHub Actions runs this offline suite on Ubuntu with Python 3.12 and `gcc`
([.github/workflows/ci.yml](../.github/workflows/ci.yml)). `pytest -m "not sitl"` also skips live
simulator runs.

| Group | Needs |
| --- | --- |
| Metrics, reports, diff, diff-batch, CLI, replay planning, fault and link models | nothing |
| ArduPilot parsing on a tracked SITL flight (`tests/fixtures/sitl_hover.bin`) | nothing |
| PX4 parsing on a synthetic `.ulg` built by the tests | nothing |
| Hostile inputs: damaged and padded logs, far-off timestamps, arm floods, escape sequences, deep JSON, planted programs | nothing |
| HIL protocol, CRC and loopback | nothing |
| HIL firmware parity (C99 core against the Python mock) | a C compiler (`cc`, `gcc`, `clang`, or `gcc` in WSL); skipped without one, or failed when `FTM_REQUIRE_COMPILER` is set |
| Live simulator runs (`-m sitl`) | `FTM_ARDUCOPTER_BIN`; skipped without it |
| Checks on `runs/nominal.bin` and `runs/gps_dropout.bin` | those two files; skipped until you produce them |
| Repository hygiene (no personal paths, addresses or secrets in tracked files) | nothing |

`FTM_HARNESS_SANITIZE=1` builds the C harness with AddressSanitizer and UndefinedBehaviorSanitizer
for the parity tests; CI runs them that way in a second job. A third job builds the sdist and
wheel with hash-pinned tools, runs `twine check`, and runs the installed wheel on Python 3.10 and
3.13, including `ftm selftest --require-firmware` from an empty directory.

## Layout

```
src/flight_time_machine/
  cli.py            the ftm command
  guards.py         limits and filters for untrusted input, and safe program lookup
  ingest/           ArduPilot .bin, PX4 .ulg and companion JSONL readers; a ULog writer for fixtures
  metrics/          flight phases, vibration, estimator, battery, tracking, landing, companion sync
  scorecard.py      grading and the scorecard document
  profiles.py       battery profiles and default thresholds
  replay/           SITL process control, MAVLink vehicle, mission plans, faults, link impairment, runner
  diff.py           regression gates, batch comparison and the diff card document
  report/           offline HTML pages and inline SVG charts
  review/           Flight Review: barometer drift check, replay frames, JSON schemas and their validator
  hil/              HIL protocol, bridge, replay feeder, mock device, self-test, firmware parity
  selfcheck.py      the offline checks behind ftm selftest
hil_bridge/         Arduino sketch, C99 core, PC test harness, wiring and protocol docs
contract/           TypeScript types and checker for the Flight Review JSON schemas
examples/           mission, fault, gate and threshold files, a companion timeline, a faulted SITL log
docs/               this reference; assets/ holds the README preview image and its render script
tests/              test suite and the tracked SITL log
llms.txt            compact repository guide for quick orientation
runs/               your outputs (ignored by git)
```

## Releases

Pushing a tag such as `v0.3.0` that matches the version in `pyproject.toml` runs
[.github/workflows/release.yml](../.github/workflows/release.yml): the offline tests, an sdist and
wheel build with hash-pinned tools (`.github/requirements/build-tools.txt`, built with
`--no-isolation` so the pinned hatchling is the one that builds), `twine check`, a smoke test of
the installed wheel, and a GitHub Release with both files attached. Every workflow action is
pinned to a commit SHA.

`flight-time-machine` is not on PyPI yet. Publishing there uses Trusted Publishing (no API token)
and stays switched off until a Trusted Publisher is registered on pypi.org for this repository
(workflow `release.yml`, environment `pypi`) and the repository variable `PYPI_PUBLISH` is set to
`true`. Changes are listed in [CHANGELOG.md](../CHANGELOG.md).
