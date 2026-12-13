"""The ``ftm`` command line."""
from __future__ import annotations

import argparse
import json
import os
import sys
import unicodedata
from pathlib import Path, PureWindowsPath

from . import __version__

EXIT_OK, EXIT_GATE, EXIT_ERROR = 0, 1, 2

EPILOG = """examples:
  ftm analyze flight.bin --json-out scorecard.json --html-out report.html --battery-profile lipo-4s
  ftm replay --mission nominal-box --out runs/nominal.bin
  ftm inject --log runs/nominal.bin --profile gps-dropout --out runs/gps_dropout.bin
  ftm diff runs/nominal.bin runs/gps_dropout.bin --json-out diff.json --html-out diff.html
  ftm diff-batch runs/nominal.bin runs/gps_dropout.bin runs/sag.bin --json-out "diff-{index}.json"
  ftm replay --baseline runs/nominal.bin --candidate runs/gps_dropout.bin --html-out diff.html
  ftm hil selftest

The simulator path comes from --arducopter-bin or the FTM_ARDUCOPTER_BIN environment variable.
"""


def say(text: str = "") -> None:
    print(text, flush=True)


# ---- shared option groups ---------------------------------------------------------------------------
def _add_analysis_options(parser: argparse.ArgumentParser) -> None:
    group = parser.add_argument_group("analysis")
    group.add_argument("--battery-profile", default="auto", metavar="NAME",
                       help="battery chemistry profile: auto, lipo-4s, liion-4s-21700, lipo, liion (default: auto)")
    group.add_argument("--cells", type=int, metavar="N", help="series cell count (overrides the profile)")
    group.add_argument("--capacity-mah", type=float, metavar="MAH", help="rated pack capacity (overrides the profile)")
    group.add_argument("--thresholds", metavar="FILE", help="YAML or JSON file with threshold overrides")
    group.add_argument("--fault-window", nargs=2, type=float, metavar=("START", "END"),
                       help="fault window in log seconds, when the log itself does not record one")


def _add_sitl_options(parser: argparse.ArgumentParser) -> None:
    group = parser.add_argument_group("simulator")
    group.add_argument("--arducopter-bin", metavar="PATH",
                       help="ArduCopter SITL binary (or set FTM_ARDUCOPTER_BIN). With the WSL backend this is "
                            "the path inside WSL.")
    group.add_argument("--sitl-backend", choices=("auto", "native", "wsl"), default="auto",
                       help="auto picks WSL on Windows and a native process elsewhere (default: auto)")
    group.add_argument("--wsl-distro", metavar="NAME", help="WSL distribution (or set FTM_WSL_DISTRO)")
    group.add_argument("--sitl-defaults", metavar="FILE",
                       help="vehicle defaults file for the simulator (or set FTM_SITL_DEFAULTS); "
                            "default: Tools/autotest/default_params/copter.parm in the ArduPilot source tree, "
                            "else built-in values")
    group.add_argument("--speedup", type=float, default=5.0, help="simulation speed multiplier (default: 5)")
    group.add_argument("--console-log", metavar="FILE", help="keep the simulator console output in this file")
    group.add_argument("--keep-workdir", action="store_true", help="do not delete the simulator's temporary directory")


def _add_gate_options(parser: argparse.ArgumentParser, *, batch=False) -> None:
    group = parser.add_argument_group("regression gates")
    group.add_argument("--gates", metavar="FILE", help="YAML or JSON file with gate limits")
    suffix = " (include {index} for the 1-based candidate number)" if batch else ""
    group.add_argument("--json-out", metavar="FILE", help="write the diff card as JSON" + suffix)
    group.add_argument("--html-out", metavar="FILE", help="write the diff card as one offline HTML file" + suffix)
    group.add_argument("--report-only", action="store_true", help="exit 0 even when a gate fails")


def _analyze_options(args) -> "AnalyzeOptions":
    from .scorecard import AnalyzeOptions
    return AnalyzeOptions(
        battery_profile=args.battery_profile, cells=args.cells, capacity_mah=args.capacity_mah,
        thresholds_path=args.thresholds, companion_jsonl=getattr(args, "companion_jsonl", None),
        companion_offset_s=getattr(args, "companion_offset", None),
        fault_window=tuple(args.fault_window) if args.fault_window else None)


def _run_options(args):
    from .replay.runner import RunOptions
    from .replay.sitl import resolve_binary
    return RunOptions(
        binary=resolve_binary(args.arducopter_bin), backend=args.sitl_backend, wsl_distro=args.wsl_distro,
        defaults=args.sitl_defaults, speedup=args.speedup,
        console_log=Path(args.console_log) if args.console_log else None, keep_workdir=args.keep_workdir)


# ---- analyze ----------------------------------------------------------------------------------------
def _print_scorecard(scorecard: dict) -> None:
    log = scorecard["log"]
    size = f"{log['bytes'] / 1e6:.2f} MB" if log.get("bytes") else "unknown size"
    say(f"{log['file']}: {log['autopilot']} log, {size}, {log['duration_s']:.1f} s"
        + (f", {log['firmware']}" if log.get("firmware") else ""))
    flight = scorecard.get("flight")
    if flight:
        say(f"flight: armed {flight['t_arm']:.1f} s, airborne {flight['air_time_s']:.1f} s, "
            f"max altitude {flight['max_alt_m']:.1f} m")
    else:
        say("flight: no flight found in this log")
    if scorecard.get("fault_window"):
        start, end = scorecard["fault_window"]
        say(f"fault window: {start:.1f} s to {end:.1f} s")
    say()
    for sub in scorecard["subsystems"].values():
        score = "  n/a" if sub["score"] is None else f"{sub['score']:5.1f}"
        say(f"  {sub['status']:<4}  {score}  {sub['title']:<17} {sub['summary']}")
        for check in sub["checks"]:
            if check["status"] in ("WARN", "FAIL"):
                say(f"              {check['status']}: {check['label']} = {check['value']} {check['unit']} "
                    f"(warn {check['warn']}, fail {check['fail']})")
    say()
    score = "n/a" if scorecard["score"] is None else f"{scorecard['score']:.1f}"
    say(f"overall: {scorecard['status']}  (score {score})")


def cmd_analyze(args) -> int:
    from .report import flight as flight_report
    from .scorecard import analyze_file, write_json
    analysis = analyze_file(args.log, _analyze_options(args))
    scorecard = analysis.scorecard
    _print_scorecard(scorecard)
    if args.json_out:
        say(f"scorecard: {write_json(scorecard, args.json_out)}")
    if args.html_out:
        say(f"report:    {flight_report.write(analysis, args.html_out)}")
    if args.strict and scorecard["status"] == "FAIL":
        return EXIT_GATE
    return EXIT_OK


# ---- replay, inject, diff ---------------------------------------------------------------------------
def _plan_for(args):
    """The mission plan for a replay: extracted from a log, or a preset or plan file."""
    from .ingest import load_log
    from .replay.mission import load_plan, plan_from_log
    if args.log:
        plan = plan_from_log(load_log(args.log))
        say(f"timeline from {Path(args.log).name}: {len(plan.waypoints)} targets ({plan.source}), "
            f"takeoff to {plan.takeoff_alt_m:g} m, {plan.end_action.upper()} at {plan.end_t:.1f} s after arming")
    else:
        plan = load_plan(args.mission)
        say(f"mission {plan.name}: {len(plan.waypoints)} targets, takeoff to {plan.takeoff_alt_m:g} m, "
            f"{plan.end_action.upper()} at {plan.end_t:.1f} s after arming")
    if getattr(args, "save_plan", None):
        say(f"plan: {plan.save(args.save_plan)}")
    return plan


def _fault_for(args, name: str | None):
    from .replay.faults import load_profile
    if not name:
        return None
    fault = load_profile(name, onset_s=args.onset, duration_s=args.duration)
    say(f"fault {fault.name}: {fault.description or 'custom profile'} "
        f"(from {fault.onset_after_arm_s:g} s after arming, for {fault.duration_s:g} s)")
    return fault


def _fly(args, plan, fault, out: Path) -> dict:
    from .replay.runner import fly, run_record_path
    record = fly(plan, out, _run_options(args), fault=fault, log=lambda text: say(f"  {text}"))
    cleanup = record.get("cleanup", {})
    say(f"log:        {out} ({record.get('log_bytes', 0):,} bytes), outcome {record['outcome']}, "
        f"{record.get('wall_s', 0):.0f} s wall time")
    say(f"run record: {run_record_path(out)}")
    say(f"cleanup:    simulator {'terminated' if cleanup.get('terminated') else 'killed' if cleanup.get('killed') else 'gone'}"
        f", orphan processes: {'YES' if cleanup.get('orphans_after') else 'none'}")
    if record["outcome"] != "landed":
        raise RuntimeError(f"the flight did not end with a normal landing (outcome: {record['outcome']})")
    return record


def _diff(args, baseline: str, candidate: str) -> int:
    from . import diff
    options = _analyze_options(args)
    gates = diff.load_gates(args.gates)
    card = diff.compare(diff.load_side(baseline, options), diff.load_side(candidate, options), gates)
    return _report_diff(card, args.json_out, args.html_out, args.report_only)


def _report_diff(card, json_out, html_out, report_only) -> int:
    from . import diff
    from .report import diffcard
    say(f"baseline:  {card['baseline']['file']}  ({card['baseline']['status']}, score {card['baseline']['score']})")
    say(f"candidate: {card['candidate']['file']}  ({card['candidate']['status']}, score {card['candidate']['score']})")
    say()
    for gate in card["gates"]:
        digits = 0 if gate["unit"] == "count" else 3
        base = "n/a" if gate["baseline"] is None else f"{gate['baseline']:.{digits}f}"
        cand = "n/a" if gate["candidate"] is None else f"{gate['candidate']:.{digits}f}"
        say(f"  {gate['status']:<4}  {gate['group']:<19} {gate['label']:<44} {base:>9} -> {cand:>9} {gate['unit']}")
        if gate["status"] == "FAIL":
            say(f"        {gate['reason']}")
    say()
    say(f"verdict: {card['verdict']}  ({card['summary']})")
    if json_out:
        say(f"diff card: {diff.write_json(card, json_out)}")
    if html_out:
        say(f"diff card: {diffcard.write(card, html_out)}")
    return EXIT_GATE if card["verdict"] == "FAIL" and not report_only else EXIT_OK


def cmd_replay(args) -> int:
    compare = bool(args.baseline or args.candidate)
    if compare:
        if not (args.baseline and args.candidate):
            raise ValueError("--baseline and --candidate go together")
        if args.log or args.mission or args.out:
            raise ValueError("--baseline/--candidate cannot be combined with --log, --mission or --out")
        candidate = Path(args.candidate)
        if args.refly or not candidate.is_file():
            if candidate.suffix.lower() == ".json":
                raise ValueError("the candidate must be a log file name when it has to be flown")
            args.log, args.mission = args.baseline, None
            say(f"candidate {candidate.name} "
                f"{'is flown again' if candidate.is_file() else 'does not exist yet'}: replaying the baseline timeline")
            _fly(args, _plan_for(args), _fault_for(args, args.fault), candidate)
            say()
        elif args.fault:
            say(f"note: {candidate.name} already exists, so --fault is not used (add --refly to fly it again)")
        return _diff(args, args.baseline, args.candidate)
    if bool(args.log) == bool(args.mission):
        raise ValueError("give exactly one of --log (replay a recorded flight) or --mission (a preset or plan file)")
    if not args.out:
        raise ValueError("--out is required: the file the replayed flight log is written to")
    _fly(args, _plan_for(args), _fault_for(args, args.fault), Path(args.out))
    return EXIT_OK


def cmd_inject(args) -> int:
    if bool(args.log) == bool(args.mission):
        raise ValueError("give exactly one of --log (replay a recorded flight) or --mission (a preset or plan file)")
    _fly(args, _plan_for(args), _fault_for(args, args.profile), Path(args.out))
    if args.log and (args.json_out or args.html_out):
        say()
        return _diff(args, args.log, args.out)
    return EXIT_OK


def cmd_diff(args) -> int:
    return _diff(args, args.baseline, args.candidate)


def _case_insensitive(path: Path) -> bool:
    import tempfile

    directory = next((parent for parent in path.parents if parent.is_dir()), None)
    if directory is None:
        return True
    try:
        with tempfile.NamedTemporaryFile(dir=directory, prefix="ftm-") as probe:
            alias = directory / Path(probe.name).name.upper()
            return alias.exists() and alias.samefile(probe.name)
    except OSError:
        return True  # Cannot establish that the two spellings are distinct.


def _ambiguous_windows_path(path: PureWindowsPath) -> bool:
    parts = path.parts[1:] if path.anchor else path.parts
    return (path.drive.startswith(("\\\\?\\", "\\\\.\\"))
            or any(part != ".." and (part.endswith((" ", ".")) or ":" in part) for part in parts))


def _batch_path(path: Path) -> Path:
    if isinstance(path, PureWindowsPath) and _ambiguous_windows_path(path):
        raise ValueError(f"batch output conflicts with an input or another output: {path}")
    return path.resolve()


def _path_key(path: Path) -> Path:
    # Reserve canonical equivalents even when neither output exists yet.
    return Path(unicodedata.normalize("NFC", str(path)))


def _batch_outputs(args):
    """Resolve all output names before writing, including aliases of later inputs."""
    if args.json_out is None and args.html_out is None:
        for _ in args.candidates:
            yield [None, None]
        return
    inputs = [Path(p) for p in [args.baseline, *args.candidates]]
    inputs.extend([p.with_suffix(".run.json") for p in inputs if p.name and p.suffix.lower() != ".json"])
    inputs.extend(Path(p) for p in (args.thresholds, args.gates) if p)
    reserved = {_batch_path(p) for p in inputs}
    files = {_path_key(p) for p in reserved}
    directories = {parent for path in files for parent in path.parents}
    folded_files = {str(p).casefold() for p in files}
    folded_dirs = {str(p).casefold() for p in directories}
    for index in range(1, len(args.candidates) + 1):
        pair = []
        for pattern in (args.json_out, args.html_out):
            if pattern is None:
                pair.append(None)
                continue
            if "{index}" not in pattern:
                raise ValueError("batch output paths must include {index}")
            name = pattern.replace("{index}", str(index))
            original = Path(name)
            path = _batch_path(original)
            key = _path_key(path)
            folded = str(key).casefold()
            required = set(key.parents)
            if ".." in original.parts:
                # Writers traverse even the components removed by resolve().
                required.update(_path_key(p.resolve()) for p in original.parents)
            parents = {str(p).casefold() for p in required}
            conflict = key in files or key in directories or not required.isdisjoint(files)
            case_alias = folded in folded_files or folded in folded_dirs or not parents.isdisjoint(folded_files)
            if (conflict or path.is_dir() or any(p.is_file() for p in path.parents)
                    or any(p.exists() and not p.is_dir() for p in original.parents)
                    or (case_alias and _case_insensitive(path))
                    or (path.exists() and any(p.exists() and p.samefile(path) for p in reserved))):
                raise ValueError(f"batch output conflicts with an input or another output: {name}")
            reserved.add(path)
            files.add(key)
            directories.update(required)
            folded_files.add(folded)
            folded_dirs.update(parents)
            pair.append(name)
        yield pair


def cmd_diff_batch(args) -> int:
    from . import diff
    outputs = list(_batch_outputs(args))
    cards = diff.compare_many(args.baseline, args.candidates, _analyze_options(args), args.gates)
    status = EXIT_OK
    for card, (json_out, html_out) in zip(cards, outputs, strict=True):
        status = max(status, _report_diff(card, json_out, html_out, args.report_only))
    return status


def cmd_plan(args) -> int:
    from .ingest import load_log
    from .replay.mission import plan_from_log
    plan = plan_from_log(load_log(args.log))
    if args.out:
        say(f"plan: {plan.save(args.out)} ({len(plan.waypoints)} targets, {plan.source})")
    else:
        say(json.dumps(plan.as_dict(), indent=2))
    return EXIT_OK


def cmd_trim(args) -> int:
    from .ingest import ardupilot
    result = ardupilot.trim(args.log, args.out)
    biggest = ", ".join(f"{name} {size / 1e6:.2f} MB" for name, size in list(result["dropped"].items())[:4])
    say(f"{args.out}: {result['bytes_out']:,} bytes (from {result['bytes_in']:,}); "
        f"dropped {len(result['dropped'])} record types" + (f", largest: {biggest}" if biggest else ""))
    return EXIT_OK


def cmd_profiles(args) -> int:
    from .profiles import BATTERY_PROFILES
    from .replay import faults, mission
    say("fault profiles (ftm inject --profile NAME, ftm replay --fault NAME):")
    for name in faults.preset_names():
        say(f"  {name:<24} {faults.PRESETS[name]['description']}")
    say()
    say("missions (ftm replay --mission NAME):")
    for name in mission.preset_names():
        preset = mission.PRESETS[name]
        say(f"  {name:<24} takeoff to {preset['takeoff_alt_m']:g} m, {len(preset['waypoints'])} targets, "
            f"{preset['end']['action'].upper()} at {preset['end']['t']:g} s")
    say()
    say("battery profiles (ftm analyze --battery-profile NAME):")
    for name, profile in BATTERY_PROFILES.items():
        say(f"  {name:<24} {profile.description}")
    return EXIT_OK


# ---- hil --------------------------------------------------------------------------------------------
def _open_bridge(args):
    from .hil import HilBridge, LoopbackTransport, SerialTransport
    transport = SerialTransport(args.port) if args.port else LoopbackTransport()
    say(f"bridge: {transport.label}")
    return HilBridge(transport)


def cmd_hil_selftest(args) -> int:
    from .hil import run_selftest
    bridge = _open_bridge(args)
    try:
        rows = run_selftest(bridge, say)
    finally:
        bridge.close()
    failed = [row for row in rows if not row["ok"]]
    say(f"selftest: {len(rows) - len(failed)} of {len(rows)} steps passed")
    return EXIT_GATE if failed else EXIT_OK


def cmd_hil_feed(args) -> int:
    from .hil import build_feed, protocol, run_feed
    from .ingest import load_log
    plan = build_feed(load_log(args.log), rate_hz=args.rate, max_seconds=args.max_seconds,
                      gps_fault=not args.no_gps_fault,
                      fault_window=tuple(args.fault_window) if args.fault_window else None)
    say(f"stream: {plan.source}, {plan.duration_ms / 1000:.1f} s, {len(plan.commands)} scheduled commands")
    say(f"stream sha256: {plan.digest()}")
    if args.dry_run:
        return EXIT_OK
    bridge = _open_bridge(args)
    try:
        if args.imu_noise_mg or args.imu_clip_mg or args.imu_bias_mg:
            bridge.heartbeat()
            bridge.wait(60)
            bridge.inject_imu(protocol.ImuInject(bias_accel_mg=(args.imu_bias_mg, 0, 0),
                                                 noise_accel_mg=args.imu_noise_mg, clip_accel_mg=args.imu_clip_mg,
                                                 seed=args.seed))
        result = run_feed(bridge, plan, progress=lambda done, total: say(f"  {done} of {total} frames"))
        bridge.clear_faults()
    finally:
        bridge.close()
    say(f"sent {result['frames_sent']} frames; device accepted {result['device_rx_ok']}, CRC errors "
        f"{result['device_crc_errors']}, sequence gaps {result['device_seq_gaps']}; host saw "
        f"{result['imu_states_received']} IMU_STATE frames, {result['clip_count']} clipped samples, "
        f"{len(result['events'])} fault events")
    if args.json_out:
        Path(args.json_out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json_out).write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        say(f"result: {args.json_out}")
    clean = result["device_crc_errors"] == 0 and result["host_crc_errors"] == 0 and result["device_seq_gaps"] == 0
    return EXIT_OK if clean else EXIT_GATE


def cmd_hil_monitor(args) -> int:
    from .hil import protocol
    bridge = _open_bridge(args)
    try:
        elapsed = 0
        while elapsed < args.seconds * 1000:
            bridge.wait(500)
            elapsed += 500
            status, imu = bridge.status, bridge.last_imu
            if status is None or imu is None:
                say("  (no telemetry yet)")
                continue
            names = [name for bit, name in ((protocol.ST_IMU_OK, "imu"), (protocol.ST_SIM_STOP, "SIM-STOP"),
                                            (protocol.ST_WATCHDOG, "watchdog"), (protocol.ST_REPLAY, "replay"),
                                            (protocol.ST_GPS_FAULT, "gps-fault"), (protocol.ST_BATT_SIM, "batt-sim"),
                                            (protocol.ST_IMU_INJECT, "imu-inject")) if status.flags & bit]
            say(f"  accel {imu.accel_mg} mg  gyro {imu.gyro_ddps} x0.1 dps  pack {status.batt_mv} mV  "
                f"[{' '.join(names)}]  crc errors {bridge.parser.crc_errors}")
    finally:
        bridge.close()
    return EXIT_OK


# ---- parser -----------------------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ftm", description="Flight Time-Machine: post-flight health scorecards, repeatable ArduCopter SITL replay "
                                "with fault injection, regression diff cards, and an UNO R4 serial fault-injection target.",
        epilog=EPILOG, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--version", action="version", version=f"flight-time-machine {__version__}")
    parser.add_argument("--debug", action="store_true", help="show a full traceback when a command fails")
    commands = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")

    p = commands.add_parser("analyze", help="score one flight log (ArduPilot .bin or PX4 .ulg)")
    p.add_argument("log", help="flight log: ArduPilot DataFlash .bin or PX4 .ulg")
    p.add_argument("--json-out", metavar="FILE", help="write the scorecard as JSON")
    p.add_argument("--html-out", metavar="FILE", help="write the report as one offline HTML file")
    p.add_argument("--companion-jsonl", metavar="FILE", help="companion computer timeline (JSON lines)")
    p.add_argument("--companion-offset", type=float, metavar="SECONDS",
                   help="companion clock minus flight controller clock, when the timeline has no sync records")
    p.add_argument("--strict", action="store_true", help="exit 1 when the overall status is FAIL")
    _add_analysis_options(p)
    p.set_defaults(run=cmd_analyze)

    p = commands.add_parser("replay", help="fly a recorded timeline or a mission in headless SITL; "
                                           "or compare a baseline with a candidate")
    p.add_argument("--log", metavar="FILE", help="recorded flight whose timeline is replayed")
    p.add_argument("--mission", metavar="NAME_OR_FILE", help="mission preset or plan file (see: ftm profiles)")
    p.add_argument("--out", metavar="FILE", help="where the new flight log (.bin) is written")
    p.add_argument("--fault", metavar="NAME_OR_FILE", help="fault profile to inject during the replay")
    p.add_argument("--onset", type=float, metavar="SECONDS", help="fault start, seconds after arming")
    p.add_argument("--duration", type=float, metavar="SECONDS", help="fault length in seconds")
    p.add_argument("--save-plan", metavar="FILE", help="also write the mission plan (YAML or JSON)")
    p.add_argument("--baseline", metavar="FILE", help="compare mode: baseline log or scorecard")
    p.add_argument("--candidate", metavar="FILE",
                   help="compare mode: candidate log or scorecard. A log that does not exist yet is produced by "
                        "replaying the baseline timeline (with --fault, if given)")
    p.add_argument("--refly", action="store_true", help="compare mode: fly the candidate again even if it exists")
    _add_sitl_options(p)
    _add_analysis_options(p)
    _add_gate_options(p)
    p.set_defaults(run=cmd_replay)

    p = commands.add_parser("inject", help="replay with a fault profile (GPS, optical flow, compass, battery, link)")
    p.add_argument("--log", metavar="FILE", help="recorded flight whose timeline is replayed")
    p.add_argument("--mission", metavar="NAME_OR_FILE", help="mission preset or plan file")
    p.add_argument("--profile", required=True, metavar="NAME_OR_FILE", help="fault preset or YAML/JSON profile")
    p.add_argument("--out", required=True, metavar="FILE", help="where the new flight log (.bin) is written")
    p.add_argument("--onset", type=float, metavar="SECONDS", help="fault start, seconds after arming")
    p.add_argument("--duration", type=float, metavar="SECONDS", help="fault length in seconds")
    p.add_argument("--save-plan", metavar="FILE", help="also write the mission plan (YAML or JSON)")
    _add_sitl_options(p)
    _add_analysis_options(p)
    _add_gate_options(p)
    p.set_defaults(run=cmd_inject)

    p = commands.add_parser("diff", help="regression diff card: baseline against candidate, with pass/fail gates")
    p.add_argument("baseline", help="baseline log (.bin, .ulg) or scorecard (.json)")
    p.add_argument("candidate", help="candidate log (.bin, .ulg) or scorecard (.json)")
    _add_analysis_options(p)
    _add_gate_options(p)
    p.set_defaults(run=cmd_diff)

    p = commands.add_parser("diff-batch", help="compare several candidates against one shared baseline")
    p.add_argument("baseline", help="baseline log or scorecard")
    p.add_argument("candidates", nargs="+", metavar="CANDIDATE", help="candidate logs or scorecards in order")
    _add_analysis_options(p)
    _add_gate_options(p, batch=True)
    p.set_defaults(run=cmd_diff_batch)

    p = commands.add_parser("plan", help="extract the replay timeline from a log")
    p.add_argument("log")
    p.add_argument("--out", metavar="FILE", help="write the plan as YAML or JSON (default: print JSON)")
    p.set_defaults(run=cmd_plan)

    p = commands.add_parser("trim", help="shrink an ArduPilot .bin to the records the analysis reads")
    p.add_argument("log", help="ArduPilot DataFlash .bin")
    p.add_argument("--out", required=True, metavar="FILE", help="where the smaller log is written")
    p.set_defaults(run=cmd_trim)

    p = commands.add_parser("profiles", help="list fault profiles, missions and battery profiles")
    p.set_defaults(run=cmd_profiles)

    hil = commands.add_parser("hil", help="Arduino UNO R4 HIL serial bridge")
    hil_commands = hil.add_subparsers(dest="hil_command", required=True, metavar="HIL_COMMAND")
    port_help = "serial port of the bridge, for example COM5 or /dev/ttyACM0 (default: the built-in mock device)"

    p = hil_commands.add_parser("selftest", help="exercise every message type")
    p.add_argument("--port", metavar="PORT", help=port_help)
    p.set_defaults(run=cmd_hil_selftest)

    p = hil_commands.add_parser("feed", help="stream a recorded flight to the bridge")
    p.add_argument("log", help="flight log to replay")
    p.add_argument("--port", metavar="PORT", help=port_help)
    p.add_argument("--rate", type=float, default=50.0, help="replay samples per second (default: 50)")
    p.add_argument("--max-seconds", type=float, metavar="SECONDS", help="stop after this much of the flight")
    p.add_argument("--fault-window", nargs=2, type=float, metavar=("START", "END"),
                   help="fault window in log seconds (default: the one recorded in the log)")
    p.add_argument("--no-gps-fault", action="store_true", help="do not trigger the GPS fault at the fault window")
    p.add_argument("--imu-bias-mg", type=int, default=0, help="constant X accelerometer bias to inject")
    p.add_argument("--imu-noise-mg", type=int, default=0, help="uniform accelerometer noise amplitude to inject")
    p.add_argument("--imu-clip-mg", type=int, default=0, help="accelerometer clip level to inject")
    p.add_argument("--seed", type=int, default=1, help="noise generator seed (default: 1)")
    p.add_argument("--dry-run", action="store_true", help="build the stream and print its digest, send nothing")
    p.add_argument("--json-out", metavar="FILE", help="write the feed result as JSON")
    p.set_defaults(run=cmd_hil_feed)

    p = hil_commands.add_parser("monitor", help="print bridge telemetry")
    p.add_argument("--port", metavar="PORT", help=port_help)
    p.add_argument("--seconds", type=float, default=5.0, help="how long to listen (default: 5)")
    p.set_defaults(run=cmd_hil_monitor)
    return parser


def _stdout_is_closed() -> bool:
    """True when the program reading our output has closed the pipe. Output is then discarded quietly."""
    try:
        sys.stdout.flush()
        return False
    except (OSError, ValueError):
        try:
            sys.stdout = open(os.devnull, "w", encoding="utf-8")   # keeps the interpreter's exit flush quiet
        except OSError:
            pass
        return True


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):   # log text can hold bytes the console code page cannot print
        if hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(errors="replace")
            except (ValueError, OSError):
                pass
    args = build_parser().parse_args(argv)
    try:
        return args.run(args)
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except Exception as error:  # one clean line for the user; the traceback is noise for a CLI
        if isinstance(error, OSError) and _stdout_is_closed():
            return EXIT_OK     # the reader went away (ftm ... | head): not an error
        if getattr(args, "debug", False):
            raise
        print(f"ftm: error: {error}", file=sys.stderr)
        return EXIT_ERROR


if __name__ == "__main__":
    sys.exit(main())
