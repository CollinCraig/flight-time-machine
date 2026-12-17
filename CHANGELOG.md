# Changelog

All notable changes to this project are listed here. Versions follow the tags in this
repository; the format is loosely based on [Keep a Changelog](https://keepachangelog.com/).

## Unreleased

### Added

- `ftm review LOG`: Flight Review. A cross-sensor barometer drift check with onset, ramp and
  persistence, GPS attribution of the sensor that moved, and explicit `INSUFFICIENT` and
  `UNSUPPORTED` verdicts. Writes a review JSON (`ftm.flight_review/1`), fixed-step replay frames
  that never look ahead (`ftm.flight_review.replay/1`) and an offline HTML page with a replay
  slider. Both schemas ship in the package; `contract/flight-review.ts` mirrors them for
  TypeScript with a dependency-free checker.
- The ArduPilot reader keeps every `BARO` instance (`baro<N>` streams) and the PX4 reader every
  `sensor_baro` instance, each under the ID the log gives it.

### Security

Fixes for a December 2026 security audit. Each finding has a regression test in
`tests/test_hardening.py`.

- A FMT record with a Length under the 3-byte header no longer hangs `analyze`, `trim`, `diff`
  and `plan`: the reader refuses any record that does not advance and the command exits 2.
- Logs whose timestamps cover more than 24 hours are refused, every resampled time axis is
  capped, and fault windows from `--fault-window` or a `.run.json` are cut to the log. A 1.3 KB
  log or a 49-byte run record can no longer allocate 8 to 16 GB or print PASS after doing so.
- `ftm selftest` compiles only the firmware sources shipped in the package (they are now in the
  wheel), never C from the current directory.
- `wsl.exe` comes from the Windows system folder and compilers from PATH by absolute path, never
  from the current directory; the CLI also sets `NoDefaultCurrentDirectoryInExePath=1` on Windows.
- Strings from `.ulg` files and scorecard JSON can no longer write terminal escape sequences;
  every printed line is filtered, and a scorecard JSON with an unknown status or a non-numeric
  score is refused.
- `--json` always prints one JSON object, even when the result is nested too deeply to build;
  scorecard JSON nested more than 32 levels is refused.
- Flight detection is linear in the number of arm and disarm events (16,000 pairs: 113 s before,
  about 2 s now).
- A damaged ArduPilot log no longer floods stderr: pymavlink is silenced, a log with more than
  1 percent unparseable bytes is exit 2, and smaller damage is noted in the scorecard.
- A FMT Length under 3 is refused when the definition is read, on every reader path, even when
  its format string names fields: such a type with the format "I" still hung the legacy indexer.
  pymavlink's retry after an undecodable record is a loop that must move forward, not one stack
  frame per record (a run of them ended in a RecursionError), and a record read twice is refused.
- Records that never decode no longer count as valid: a type whose Length does not match its
  format string, a type defined twice with different layouts, and a record cut off by the end of
  the file are damage. A 692,468-byte log with 8,000 such bytes is exit 2 for `analyze`, `diff`,
  `trim` and `plan` (it used to PASS with no note); smaller damage is printed as a `damage:` line
  by `analyze`, `diff`, `trim` and `plan`, and is in the diff card and the `trim` result.
- Release and CI builds install `build`, `twine` and `hatchling` from a hash-pinned requirements
  file and build without isolation; `hatchling` is pinned to 1.33.0; every CI action is pinned to
  a commit SHA; the CI wheel job runs `ftm selftest --require-firmware` from an empty directory.

### Added

- `examples/logs/sitl_hover_gps_dropout.bin`: the tracked SITL hover timeline flown again in
  ArduCopter SITL with the `gps-dropout` fault, so `ftm diff` can be tried without a simulator.
- README preview image rendered from a real `ftm diff --html-out` report, and the script that
  renders it (`docs/assets/render_preview.py`).
- PyPI metadata (license expression, classifiers, project URLs) and a tag-triggered release
  workflow that tests, builds, checks and attaches the sdist and wheel to a GitHub Release, with
  optional PyPI publishing through Trusted Publishing.
- CI job that builds the sdist and wheel, runs `twine check`, and smoke-tests the installed wheel
  on Python 3.10 and 3.13.
- `--json` on every command (schema `ftm.result/1`) and a sanitizer CI job for the C99 core.

### Changed

- README rewritten as a short landing page; the full detail moved to `docs/REFERENCE.md`. Install
  instructions point at GitHub until the PyPI release is published.
- Regression gates fail on missing data instead of passing; exit status is kept when stdout is
  closed early; replay stops on SIM STOP.
- Reports, outputs and input checks were hardened, with 101 added regression tests.
- Tests build the scorecard from the tracked SITL fixture instead of `runs/`.

## 0.2.0 (2026-12-12)

### Added

- `ftm diff-batch`: compare several candidates against one baseline in a single process.

### Changed

- Unusable comparison inputs are rejected (non-finite values, ungradable candidates, invalid gate
  keys and limits); batch output paths are checked for collisions and traversal before writing.
- Package and CLI versions aligned; README, HIL bridge docs and `llms.txt` revised, and claims
  that had not been verified were removed.

## 0.1.0 (2026-12-08)

### Added

- `ftm analyze` scorecard for ArduPilot `.bin` and PX4 `.ulg` logs, ArduCopter SITL replay with
  fault injection, regression diff cards, the HIL bridge groundwork, and offline CI.
