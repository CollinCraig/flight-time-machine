# Changelog

All notable changes to this project are listed here. Versions follow the tags in this
repository; the format is loosely based on [Keep a Changelog](https://keepachangelog.com/).

## Unreleased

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
