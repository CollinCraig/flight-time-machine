# Flight Time-Machine

[![CI](https://github.com/CollinCraig/flight-time-machine/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/flight-time-machine/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](pyproject.toml)

Catch flight-controller regressions before the next flight. `ftm` reads ArduPilot `.bin` and
PX4 `.ulg` logs, grades each flight, and compares a candidate against a baseline with
regression gates. When a gate fails, it exits 1, so it drops straight into CI.

![Regression diff card: baseline sitl_hover.bin passes, candidate sitl_hover_gps_dropout.bin fails 2 of 6 gates (EKF failsafe events 0 to 2, airborne time without an absolute position 0 to 1.2 s)](https://raw.githubusercontent.com/CollinCraig/flight-time-machine/main/docs/assets/scorecard-diff-preview.png)

That card is the top of the page `ftm diff --html-out` writes. The baseline is a hover flown in
ArduCopter SITL. The candidate is the same timeline flown again with the only GPS switched off
for 8 seconds. Both logs ship with the repo, so you can make this exact page in a minute.

## Try it

You need [uv](https://docs.astral.sh/uv/) (or see [Install](#install) for pip).

```sh
git clone --depth 1 https://github.com/CollinCraig/flight-time-machine.git
cd flight-time-machine
uvx --from . ftm analyze tests/fixtures/sitl_hover.bin --battery-profile lipo-4s
uvx --from . ftm diff tests/fixtures/sitl_hover.bin examples/logs/sitl_hover_gps_dropout.bin \
  --battery-profile lipo-4s --html-out diff.html
```

The first command grades the bundled hover flight:

```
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

The second compares it with the GPS-dropout flight, writes `diff.html` (the image above) and
exits 1:

```
baseline:  sitl_hover.bin  (PASS, score 80.1)
candidate: sitl_hover_gps_dropout.bin  (FAIL, score 0.0)

  PASS  EKF stability       Highest innovation test ratio                    0.070 ->     0.050 ratio
  FAIL  EKF stability       EKF failsafe or divergence events                    0 ->         2 count
        candidate 2 count is above the limit 0 count
  FAIL  EKF stability       Airborne time without an absolute position       0.000 ->     1.200 s
        candidate 1.2 s is above the limit 0.5 s
  PASS  Recovery time       Recovery time after the fault clears               n/a ->     1.300 s
  PASS  Altitude overshoot  Highest altitude above target                    0.119 ->     0.074 m
  PASS  Landing CEP         Landing CEP50                                    3.510 ->     4.260 cm

verdict: FAIL  (2 of 6 gates failed: EKF failsafe or divergence events (candidate 2 count is above the limit 0 count); Airborne time without an absolute position (candidate 1.2 s is above the limit 0.5 s))
diff card: diff.html
```

The GPS dropout trips the failsafe and position-lost gates. The two logs came from different
ArduCopter builds (V4.8.0-dev and V4.7.2), so small shifts in the passing gates are noise, not
findings. [How the candidate was made](docs/REFERENCE.md#the-bundled-diff-and-how-it-was-made).

## Install

Python 3.10 or newer. A PyPI release is pending, so install from GitHub for now:

```sh
pip install git+https://github.com/CollinCraig/flight-time-machine.git
# or as an isolated tool
pipx install git+https://github.com/CollinCraig/flight-time-machine.git
# or run once without installing
uvx --from git+https://github.com/CollinCraig/flight-time-machine.git ftm --help
```

Add `@<tag or commit>` to the URL to pin a version. For development, from a clone:

```sh
uv venv && uv pip install -e ".[dev]"        # or: python -m venv .venv, then pip install -e ".[dev]"
ftm selftest                                 # offline health check of the install, a few seconds
```

Everything except `ftm replay` and `ftm inject` works offline with just Python. Those two need
an ArduCopter SITL binary ([simulator setup](docs/REFERENCE.md#simulator-setup)).

## What it does

| Job | Commands | What you get |
| --- | --- | --- |
| Score a flight | `ftm analyze` | Vibration, estimator health, battery, control tracking, landing accuracy and companion sync, each PASS, WARN, FAIL or NA with a 0 to 100 score. JSON scorecard and one offline HTML report. |
| Compare flights | `ftm diff`, `ftm diff-batch` | Six regression gates (EKF stability, recovery time, altitude overshoot, landing CEP). Exit 1 when a gate fails or can't be graded. JSON and HTML diff cards. |
| Replay with faults | `ftm replay`, `ftm inject` | Fly a recorded timeline (or a mission) again in headless ArduCopter SITL, optionally with GPS, optical flow, compass, battery or MAVLink link faults. |
| HIL groundwork | `ftm hil ...` | A serial fault-injection target for an Arduino UNO R4 WiFi, tested on a PC against a Python mock. It hasn't run on a board or been wired to an autopilot yet. |

Helpers: `ftm plan` prints a log's replay timeline, `ftm trim` shrinks a `.bin` to the records
the analysis reads, `ftm profiles` lists faults, missions and battery profiles, and
`ftm selftest` checks the install. Every flag is in the [reference](docs/REFERENCE.md#commands).

```
flight log (.bin / .ulg) ──> ingest ──> metrics ──> scorecard (JSON + HTML)
                                                        │
baseline scorecard ─────────────────────────────────> diff ──> gate verdict, exit status, diff card
                                                        ^
recorded timeline ──> replay in ArduCopter SITL ──> new log (optionally with an injected fault)
```

## Use it as a CI gate

The exit status is the gate:

| Status | Meaning |
| --- | --- |
| 0 | Every check passed. |
| 1 | A gate failed or couldn't be graded (also `analyze --strict` on a FAIL, a failed self-test, an unclean HIL feed). |
| 2 | An error: bad arguments, an unreadable or damaged input, a simulator or serial failure. |
| 130 | Interrupted. |

A GitHub Actions step that compares a new flight with a stored baseline:

```yaml
- run: pipx install git+https://github.com/CollinCraig/flight-time-machine.git
- run: ftm diff baseline.bin candidate.bin --gates gates.yaml --json-out diff.json --html-out diff.html
```

Pin a tag or commit in that URL so the gate doesn't change under you, and keep `diff.html` as a
build artifact to see which gate failed and by how much. `--report-only` keeps exit 0 when you
only want the card.

For scripts and agents, add `--json` to any command. Stdout then holds exactly one JSON object
(schema `ftm.result/1`) with `ok`, `exit_code`, `verdict`, `data` and `error`, and the human text
goes to stderr. Errors are one line on stderr; `--debug` shows the traceback.
[Result fields and error codes](docs/REFERENCE.md#json-results-for-scripts-and-agents).

## Gates fail closed

Default gates, all overridable with `--gates FILE` ([example](examples/gates/strict.yaml)):

| Gate | Default |
| --- | --- |
| `ekf_max_innovation_ratio` | max 1.0, at most 0.5 above the baseline |
| `ekf_failsafes` | max 0 |
| `ekf_position_lost_s` | max 0.5 s |
| `recovery_time_s` | max 10 s; fails if the vehicle never recovers |
| `alt_overshoot_m` | max 1.0 m, at most 0.5 m above the baseline |
| `landing_cep_cm` | max 100 cm, at most 50 cm above the baseline |

Only PASS is exit 0. Missing data in a candidate fails the gate instead of passing it.
Unusable input (nothing gradable, a NaN or infinite limit, a malformed scorecard) is exit 2,
even with `--report-only`. `--allow-na` turns missing data into NA when you mean it, and
`--require-graded N` sets how many gates must still be graded. Score
thresholds and battery limits are tunable too: see
[the scorecard](docs/REFERENCE.md#the-scorecard) and [battery profiles](docs/REFERENCE.md#battery-profiles).

## Replay and fault injection

With `FTM_ARDUCOPTER_BIN` pointing at an ArduCopter SITL binary:

```sh
ftm replay --mission nominal-box --out runs/nominal.bin
ftm inject --log runs/nominal.bin --profile gps-dropout --out runs/gps_dropout.bin
ftm diff runs/nominal.bin runs/gps_dropout.bin --html-out runs/regression_diff.html
```

Built-in faults: `gps-dropout`, `optical-flow-dropout`, `compass-interference`,
`compass-failure`, `battery-sag`, `battery-resistance-sag`, `link-degraded` and `link-blackout`.
Custom faults are small YAML files ([example](examples/faults/compass_offset_lossy_link.yaml)).
Timing runs on the autopilot's clock, so a replay at `--speedup 5` schedules commands at the same
simulated times as one at `--speedup 1`.
Each run gets its own temp folder and port, and is cleaned up on success, error or Ctrl+C.
Details: [replay](docs/REFERENCE.md#replay), [fault injection](docs/REFERENCE.md#fault-injection).

## Safe with logs from other people

`ftm` expects to be handed files it didn't make, including in CI. A damaged log is exit 2, not
a hang or a silent PASS, and a lightly damaged one gets a note in the scorecard. Logs covering
more than 24 hours of autopilot time are refused, so one bad timestamp can't eat your RAM.
Strings from a log or scorecard can't drive your terminal. `ftm` never runs a compiler,
`wsl.exe` or C source from the current directory. [Input limits](docs/REFERENCE.md#input-limits).

## Limits

- Everything here was checked in ArduCopter SITL or on synthetic logs. Nothing has been verified
  on a real aircraft log yet.
- Replay drives ArduCopter SITL only. PX4 logs can be analyzed, compared and replayed as a
  trajectory in ArduCopter SITL, but not in PX4 SITL.
- Replay reproduces commands on SITL vehicle defaults, not a real airframe's tune, wind or
  vibration.
- Default thresholds and gates are starting points for a small multirotor. Tune them for yours.
- Simulated flights aren't bit-identical run to run, so run a few no-fault replays before
  tightening gates. [What "deterministic" means here](docs/REFERENCE.md#what-deterministic-means-here).

## Tests

```sh
pytest -v -k "not sitl_e2e"
```

CI runs the offline suite on Ubuntu with Python 3.12 and `gcc`, the C99 firmware core under
AddressSanitizer and UndefinedBehaviorSanitizer, and the built wheel on Python 3.10 and 3.13.
Live simulator tests run when `FTM_ARDUCOPTER_BIN` is set.
[Test groups and what they need](docs/REFERENCE.md#tests).

## More

- [docs/REFERENCE.md](docs/REFERENCE.md): every command, the JSON result, scorecard and diff card
  contents, simulator setup, batch diffs, HIL bridge, input limits, layout and releases.
- [hil_bridge/README.md](hil_bridge/README.md): wiring, wire protocol and bench bring-up.
- [CHANGELOG.md](CHANGELOG.md) and [llms.txt](llms.txt) (a compact guide for tools and agents).

## License

MIT. See [LICENSE](LICENSE).
