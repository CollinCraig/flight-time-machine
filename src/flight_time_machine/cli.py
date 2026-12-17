"""The ``ftm`` command line."""
from __future__ import annotations

import argparse
import json
import os
import sys
import unicodedata
from pathlib import Path, PureWindowsPath

from . import __version__
from .guards import printable

EXIT_OK, EXIT_GATE, EXIT_ERROR = 0, 1, 2
RESULT_SCHEMA = "ftm.result/1"

EPILOG = """examples:
  ftm analyze flight.bin --json-out scorecard.json --html-out report.html --battery-profile lipo-4s
  ftm replay --mission nominal-box --out runs/nominal.bin
  ftm inject --log runs/nominal.bin --profile gps-dropout --out runs/gps_dropout.bin
  ftm diff runs/nominal.bin runs/gps_dropout.bin --json-out diff.json --html-out diff.html
  ftm diff-batch runs/nominal.bin runs/gps_dropout.bin runs/sag.bin --json-out "diff-{index}.json"
  ftm replay --baseline runs/nominal.bin --candidate runs/gps_dropout.bin --html-out diff.html
  ftm review flight.bin --json-out review.json --frames-out frames.json --html-out review.html
  ftm hil selftest
  ftm selftest --json

exit status:
  0  success: the command ran and every check it makes passed
  1  a check failed: a regression gate failed or could not be graded, ftm analyze --strict graded
     the flight FAIL, ftm review found a drift or had too little evidence to clear the flight,
     a self-test step failed, or a HIL feed was not clean
  2  an error: bad arguments, an unreadable input, a simulator or serial failure
  130 interrupted

--json (any command) prints exactly one JSON object on stdout, schema ftm.result/1:
  {"schema", "version", "command", "ok", "exit_code", "verdict", "data", "error"}
ok is true only when exit_code is 0. The text a person reads goes to stderr instead.

The simulator path comes from --arducopter-bin or the FTM_ARDUCOPTER_BIN environment variable.
"""


class _Run:
    """What one invocation produced: where its text goes and the result an agent reads."""

    def __init__(self, json_mode: bool = False):
        self.json_mode = json_mode
        self.stdout_lost = False
        self.command = None
        self.verdict = None
        self.data: dict = {}
        self.error = None


_RUN = _Run()


def _lose_stdout() -> None:
    """The reader closed our output (``ftm ... | head``). Stop writing, but keep working:
    the command still finishes, so its exit status still tells the truth."""
    _RUN.stdout_lost = True
    try:
        sys.stdout = open(os.devnull, "w", encoding="utf-8")   # keeps the interpreter's exit flush quiet
    except OSError:
        pass


def say(text: str = "") -> None:
    """Text for a person. With --json it goes to stderr, so stdout holds the result object only.

    Text read from a log or a scorecard can hold terminal escape sequences, so every line is
    filtered here: nothing a file contains can clear the screen or print a fake verdict.
    """
    text = printable(text)
    if _RUN.json_mode:
        try:
            print(text, file=sys.stderr, flush=True)
        except (OSError, ValueError):
            pass
        return
    if _RUN.stdout_lost:
        return
    try:
        print(text, flush=True)
    except (OSError, ValueError):
        _lose_stdout()


def _finish(code: int, verdict: str | None = None, error_code: str | None = None, message: str = "") -> int:
    """Record the verdict (and why the command is not exit 0) and return the exit status."""
    _RUN.verdict = verdict if verdict is not None else _RUN.verdict
    if code != EXIT_OK and error_code:
        _RUN.error = {"code": error_code, "message": message}
    return code


def _envelope(code: int) -> dict:
    from .scorecard import sanitize
    return sanitize({"schema": RESULT_SCHEMA, "version": __version__, "command": _RUN.command,
                     "ok": code == EXIT_OK, "exit_code": code, "verdict": _RUN.verdict,
                     "data": _RUN.data or None, "error": _RUN.error})


def _emit_result(code: int) -> int:
    """Print the result object and return the exit status, which only changes when that object cannot be built.

    --json promises exactly one JSON object on stdout. When the full object cannot be made
    (data nested too deeply, a value JSON cannot hold), a minimal one with the error is printed
    instead and the status becomes 2.
    """
    try:
        text = json.dumps(_envelope(code), allow_nan=False, default=str)
    except Exception as error:     # RecursionError, ValueError, TypeError: never a traceback instead of JSON
        code = EXIT_ERROR
        message = _error_message(error)
        _complain(f"ftm: error: {message}")
        text = json.dumps({"schema": RESULT_SCHEMA, "version": __version__, "command": _RUN.command,
                           "ok": False, "exit_code": code, "verdict": None, "data": None,
                           "error": {"code": _error_code(error), "message": message}})
    try:
        print(text, flush=True)
    except (OSError, ValueError):
        _lose_stdout()
    return code


def _positive(text: str) -> float:
    value = float(text)
    if not 0 < value < float("inf"):
        raise argparse.ArgumentTypeError(f"must be a number above zero, got {text}")
    return value


def _seconds(text: str) -> float:
    """A finite number of seconds (``nan`` and ``inf`` parse as floats but are no time)."""
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"must be a number of seconds, got {text}") from None
    if value != value or value in (float("inf"), float("-inf")):
        raise argparse.ArgumentTypeError(f"must be a finite number of seconds, got {text}")
    return value


def _fault_window_arg(args):
    """``--fault-window START END`` as a tuple, or None. START must come before END."""
    window = getattr(args, "fault_window", None)
    if not window:
        return None
    start, end = window
    if not start < end:
        raise ValueError(f"--fault-window: START ({start:g}) must be before END ({end:g})")
    return (float(start), float(end))


# ---- shared option groups ---------------------------------------------------------------------------
def _add_analysis_options(parser: argparse.ArgumentParser) -> None:
    group = parser.add_argument_group("analysis")
    group.add_argument("--battery-profile", default="auto", metavar="NAME",
                       help="battery chemistry profile: auto, lipo-4s, liion-4s-21700, lipo, liion (default: auto)")
    group.add_argument("--cells", type=int, metavar="N", help="series cell count (overrides the profile)")
    group.add_argument("--capacity-mah", type=float, metavar="MAH", help="rated pack capacity (overrides the profile)")
    group.add_argument("--thresholds", metavar="FILE", help="YAML or JSON file with threshold overrides")
    group.add_argument("--fault-window", nargs=2, type=_seconds, metavar=("START", "END"),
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
    group.add_argument("--report-only", action="store_true",
                       help="exit 0 even when a gate fails or nothing could be graded")
    group.add_argument("--allow-na", action="store_true",
                       help="a gate with no candidate data is skipped (NA) instead of failing")
    group.add_argument("--require-graded", type=int, metavar="N",
                       help="the verdict is NO_DATA, never PASS, when fewer than N gates were graded (default: 1)")


def _analyze_options(args):
    """The analysis options (``scorecard.AnalyzeOptions``) given on the command line."""
    from .scorecard import AnalyzeOptions
    return AnalyzeOptions(
        battery_profile=args.battery_profile, cells=args.cells, capacity_mah=args.capacity_mah,
        thresholds_path=args.thresholds, companion_jsonl=getattr(args, "companion_jsonl", None),
        companion_offset_s=getattr(args, "companion_offset", None),
        fault_window=_fault_window_arg(args))


def _run_options(args):
    from .replay.runner import RunOptions
    from .replay.sitl import resolve_binary
    return RunOptions(
        binary=resolve_binary(args.arducopter_bin), backend=args.sitl_backend, wsl_distro=args.wsl_distro,
        defaults=args.sitl_defaults, speedup=args.speedup,
        console_log=Path(args.console_log) if args.console_log else None, keep_workdir=args.keep_workdir)


# ---- outputs never replace inputs --------------------------------------------------------------------
def _same_file(a: Path, b: Path) -> bool:
    """True when two names reach one file: the same path, another spelling of it, or a link to it."""
    try:
        if a.exists() and b.exists():
            return os.path.samefile(a, b)
    except OSError:
        return True     # it cannot be shown that they differ, so nothing is written
    def key(path: Path) -> str:
        try:
            path = path.resolve()
        except OSError:
            path = Path(os.path.abspath(path))
        return os.path.normcase(unicodedata.normalize("NFC", str(path)))
    return key(a) == key(b)


def _guard_outputs(inputs: dict, outputs: dict) -> None:
    """Refuse to run when an output file is an input, or two outputs are one file.

    Both arguments map an option name to a path or None. Every writer here replaces its file,
    so ``ftm analyze flight.bin --json-out flight.bin`` used to end with exit 0 and a flight log
    that held a scorecard. A log's run record (``NAME.run.json``) is read with the log, so it is
    protected like the log. This runs before any analysis, simulation or write.
    """
    sources = {}
    for name, value in inputs.items():
        if not value:
            continue
        path = Path(value)
        sources[name] = path
        if path.name and path.suffix.lower() not in (".json", ".yaml", ".yml", ".jsonl"):
            sources[f"the run record of {name}"] = path.with_suffix(".run.json")
    targets = {name: Path(value) for name, value in outputs.items() if value}
    for name, target in targets.items():
        if target.is_dir():
            raise ValueError(f"{name}: {target} is a directory, give a file name")
        for source_name, source in sources.items():
            if _same_file(target, source):
                raise ValueError(f"{name} would overwrite {source_name} ({source}): choose another output file")
    names = list(targets)
    for i, first in enumerate(names):
        for second in names[i + 1:]:
            if _same_file(targets[first], targets[second]):
                raise ValueError(f"{first} and {second} name the same file ({targets[first]}): give two files")


def _mission_file(args):
    """``--mission`` when it names a plan file. A preset name is not a file and cannot be overwritten."""
    mission = getattr(args, "mission", None)
    return mission if mission and Path(mission).is_file() else None


def _analysis_inputs(args) -> dict:
    return {"--thresholds": getattr(args, "thresholds", None), "--gates": getattr(args, "gates", None),
            "--companion-jsonl": getattr(args, "companion_jsonl", None)}


def _flight_outputs(args, out) -> dict:
    """Everything one simulated flight writes: the log, its run record and the console log."""
    from .replay.runner import run_record_path
    return {"the flight log": out, "the run record": run_record_path(Path(out)) if out else None,
            "--console-log": getattr(args, "console_log", None), "--save-plan": getattr(args, "save_plan", None)}


# ---- analyze ----------------------------------------------------------------------------------------
def _print_scorecard(scorecard: dict) -> None:
    from .report.page import fnum   # a metric that came out as NaN is null here: print "n/a", do not raise
    log = scorecard["log"]
    size = f"{log['bytes'] / 1e6:.2f} MB" if log.get("bytes") else "unknown size"
    say(f"{log['file']}: {log['autopilot']} log, {size}, {fnum(log['duration_s'], '.1f')} s"
        + (f", {log['firmware']}" if log.get("firmware") else ""))
    _say_damage(log.get("notes"))
    flight = scorecard.get("flight")
    if flight:
        say(f"flight: armed {fnum(flight['t_arm'], '.1f')} s, airborne {fnum(flight['air_time_s'], '.1f')} s, "
            f"max altitude {fnum(flight['max_alt_m'], '.1f')} m")
    else:
        say("flight: no flight found in this log")
    if scorecard.get("fault_window"):
        start, end = scorecard["fault_window"]
        say(f"fault window: {fnum(start, '.1f')} s to {fnum(end, '.1f')} s")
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


def _say_damage(notes, indent: str = "") -> None:
    """Name the damage a reader found in a log, so a grade is never shown without it."""
    from .ingest.model import damage_notes
    for note in damage_notes(notes):
        say(f"{indent}damage: {note}")


def cmd_analyze(args) -> int:
    from .report import flight as flight_report
    from .scorecard import analyze_file, write_json
    _guard_outputs({"the log": args.log, **_analysis_inputs(args)},
                   {"--json-out": args.json_out, "--html-out": args.html_out})
    analysis = analyze_file(args.log, _analyze_options(args))
    scorecard = analysis.scorecard
    _print_scorecard(scorecard)
    files = _RUN.data.setdefault("files", {})
    if args.json_out:
        files["json"] = str(write_json(scorecard, args.json_out))
        say(f"scorecard: {files['json']}")
    if args.html_out:
        files["html"] = str(flight_report.write(analysis, args.html_out))
        say(f"report:    {files['html']}")
    _RUN.data["scorecard"] = {key: value for key, value in scorecard.items() if key != "series"}
    # An agent reads the exit status, so with --json a FAIL grade is never exit 0.
    if (args.strict or _RUN.json_mode) and scorecard["status"] == "FAIL":
        return _finish(EXIT_GATE, "FAIL", "flight_failed", f"the flight graded FAIL (score {scorecard['score']})")
    return _finish(EXIT_OK, scorecard["status"])


# ---- review -----------------------------------------------------------------------------------------
def cmd_review(args) -> int:
    from .review import FlightReplay, review_file
    from .review import page as review_page
    from .review.baro import BaroDriftOptions
    from .review.contract import validate
    from .scorecard import write_json
    _guard_outputs({"the log": args.log}, {"--json-out": args.json_out, "--frames-out": args.frames_out,
                                           "--html-out": args.html_out})
    options = BaroDriftOptions(min_shift_m=args.min_shift, smooth_s=args.smooth, hold_s=args.hold)
    review = review_file(args.log, options)
    doc = review.document
    validate(doc, "review")                     # the contract holds before anything is written
    flight, check = doc["flight"], doc["checks"][0]
    say(f"{flight['file']}: {flight['autopilot']} log, {fnum_s(flight['duration_s'])} s"
        + (f", {flight['firmware']}" if flight["firmware"] else ""))
    _say_damage(doc["notes"])
    sensors = doc["sensors"]["baro"]
    if sensors["instances"]:
        say("barometers: " + ", ".join(f"{sid} ({info['samples']} samples, {info['rate_hz']:g} Hz)"
                                       for sid, info in sensors["instances"].items())
            + (f"; reference {sensors['reference']} ({sensors['reference_source']})" if sensors["reference"] else ""))
    if doc["window"]:
        say(f"window: {fnum_s(doc['window']['t_start'])} s to {fnum_s(doc['window']['t_end'])} s "
            f"({doc['window']['source']})")
    say()
    say(f"  {check['status']}: {check['summary']}")
    for finding in doc["findings"]:
        say(f"  finding: {finding['text']}")
        say(f"           {finding['evidence']}")
    say()
    say(f"verdict: {doc['verdict']}")
    files = _RUN.data.setdefault("files", {})
    if args.json_out:
        files["json"] = str(write_json(doc, args.json_out))
        say(f"review: {files['json']}")
    if args.frames_out:
        frames = FlightReplay(review).document(args.step)
        validate(frames, "replay")
        files["frames"] = str(write_json(frames, args.frames_out))
        say(f"frames: {files['frames']} ({frames['frame_count']} frames every {args.step:g} s)")
    if args.html_out:
        files["html"] = str(review_page.write(review, args.html_out, args.step))
        say(f"page:   {files['html']}")
    _RUN.data["review"] = doc
    if doc["verdict"] == "CLEAR":
        return _finish(EXIT_OK, "CLEAR")
    if doc["verdict"] == "DRIFT":
        return _finish(EXIT_GATE, "DRIFT", "drift_found", check["summary"])
    return _finish(EXIT_GATE, doc["verdict"], "insufficient_evidence", check["summary"])


def fnum_s(value) -> str:
    from .report.page import fnum
    return fnum(value, ".1f")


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
    _RUN.data["run"] = {"log": str(out), "run_record": str(run_record_path(out)), "outcome": record["outcome"],
                        "log_bytes": record.get("log_bytes", 0), "cleanup": cleanup}
    say(f"cleanup:    simulator {'terminated' if cleanup.get('terminated') else 'killed' if cleanup.get('killed') else 'gone'}"
        f", orphan processes: {'YES' if cleanup.get('orphans_after') else 'none'}")
    if record["outcome"] != "landed":
        raise RuntimeError(f"the flight did not end with a normal landing (outcome: {record['outcome']})")
    return record


def _diff(args, baseline: str, candidate: str) -> int:
    from . import diff
    _guard_outputs({"the baseline": baseline, "the candidate": candidate, **_analysis_inputs(args)},
                   {"--json-out": args.json_out, "--html-out": args.html_out})
    options = _analyze_options(args)
    gates = diff.load_gates(args.gates)
    card = diff.compare(diff.load_side(baseline, options), diff.load_side(candidate, options), gates,
                        allow_na=args.allow_na, require_graded=args.require_graded)
    code, files = _report_diff(card, args.json_out, args.html_out, args.report_only)
    _RUN.data.update(card=_card_data(card), files=files)
    return _finish_diff(code, [card])


def _card_data(card: dict) -> dict:
    """The diff card for the result object: everything but the chart series (use --json-out for those)."""
    return {key: value for key, value in card.items() if key != "series"}


def _finish_diff(code: int, cards: list) -> int:
    verdicts = [card["verdict"] for card in cards]
    worst = next((v for v in ("FAIL", "NO_DATA") if v in verdicts), "PASS")
    summary = next((card["summary"] for card in cards if card["verdict"] == worst), "")
    _RUN.verdict = worst
    if worst != "PASS":      # also recorded with --report-only, where the exit status stays 0
        _RUN.error = {"code": "gate_failed" if worst == "FAIL" else "no_data", "message": summary}
    return code


def _report_diff(card, json_out, html_out, report_only) -> tuple[int, dict]:
    """Print one card, write its files, and return (exit status, files written). Only PASS is exit 0."""
    from . import diff
    from .report import diffcard
    files = {}
    say(f"baseline:  {card['baseline']['file']}  ({card['baseline']['status']}, score {card['baseline']['score']})")
    _say_damage(card["baseline"].get("damage"), "           ")
    say(f"candidate: {card['candidate']['file']}  ({card['candidate']['status']}, score {card['candidate']['score']})")
    _say_damage(card["candidate"].get("damage"), "           ")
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
        files["json"] = str(diff.write_json(card, json_out))
        say(f"diff card: {files['json']}")
    if html_out:
        files["html"] = str(diffcard.write(card, html_out))
        say(f"diff card: {files['html']}")
    return (EXIT_OK if card["verdict"] == "PASS" or report_only else EXIT_GATE), files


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
            _guard_outputs({"the baseline": args.baseline, **_analysis_inputs(args)},
                           {**_flight_outputs(args, candidate), "--json-out": args.json_out,
                            "--html-out": args.html_out})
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
    _guard_outputs({"--log": args.log, "--mission": _mission_file(args)}, _flight_outputs(args, args.out))
    _fly(args, _plan_for(args), _fault_for(args, args.fault), Path(args.out))
    return EXIT_OK


def cmd_inject(args) -> int:
    if bool(args.log) == bool(args.mission):
        raise ValueError("give exactly one of --log (replay a recorded flight) or --mission (a preset or plan file)")
    _guard_outputs({"--log": args.log, "--mission": _mission_file(args), **_analysis_inputs(args)},
                   {**_flight_outputs(args, args.out), "--json-out": args.json_out, "--html-out": args.html_out})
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
    cards = diff.compare_many(args.baseline, args.candidates, _analyze_options(args), args.gates,
                              allow_na=args.allow_na, require_graded=args.require_graded)
    status, seen = EXIT_OK, []
    results = _RUN.data.setdefault("cards", [])
    for card, (json_out, html_out) in zip(cards, outputs, strict=True):
        code, files = _report_diff(card, json_out, html_out, args.report_only)
        status = max(status, code)
        seen.append(card)
        results.append({"card": _card_data(card), "files": files})
        _finish_diff(status, seen)       # kept current, so an error in a later candidate still reports these
    return _finish_diff(status, seen)


def cmd_plan(args) -> int:
    from .ingest import load_log
    from .ingest.model import damage_notes
    from .replay.mission import plan_from_log
    _guard_outputs({"the log": args.log}, {"--out": args.out})
    log = load_log(args.log)
    plan = plan_from_log(log)
    _RUN.data["plan"] = plan.as_dict()
    damage = damage_notes(log.notes)
    if damage:
        _RUN.data["damage"] = damage
        for note in damage:         # stderr: without --out the plan itself is the output
            _complain(f"ftm: damage: {note}")
    if args.out:
        _RUN.data["files"] = {"plan": str(plan.save(args.out))}
        say(f"plan: {_RUN.data['files']['plan']} ({len(plan.waypoints)} targets, {plan.source})")
    elif not _RUN.json_mode:
        say(json.dumps(plan.as_dict(), indent=2))
    return EXIT_OK


def cmd_trim(args) -> int:
    from .ingest import ardupilot
    _guard_outputs({"the log": args.log}, {"--out": args.out})
    result = ardupilot.trim(args.log, args.out)
    biggest = ", ".join(f"{name} {size / 1e6:.2f} MB" for name, size in list(result["dropped"].items())[:4])
    say(f"{args.out}: {result['bytes_out']:,} bytes (from {result['bytes_in']:,}); "
        f"dropped {len(result['dropped'])} record types" + (f", largest: {biggest}" if biggest else ""))
    if result["unparsed_bytes"]:
        say(f"damage: {result['unparsed_bytes']:,} bytes of the log are not valid records and were not copied")
    _RUN.data.update(trim=result, files={"log": str(args.out)})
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
    _RUN.data.update(
        fault_profiles=[{"name": n, "description": faults.PRESETS[n]["description"]} for n in faults.preset_names()],
        missions=[{"name": n, "takeoff_alt_m": mission.PRESETS[n]["takeoff_alt_m"],
                   "targets": len(mission.PRESETS[n]["waypoints"])} for n in mission.preset_names()],
        battery_profiles=[{"name": n, "description": profile.description} for n, profile in BATTERY_PROFILES.items()])
    return EXIT_OK


def cmd_selftest(args) -> int:
    from .selfcheck import run_checks
    rows = run_checks(firmware=not args.skip_firmware, log=say, require_firmware=args.require_firmware)
    failed = [row["id"] for row in rows if row["status"] == "fail"]
    skipped = [row["id"] for row in rows if row["status"] == "skip"]
    say(f"selftest: {len(rows) - len(failed) - len(skipped)} passed, {len(failed)} failed, {len(skipped)} skipped")
    _RUN.data["checks"] = rows
    if failed:
        return _finish(EXIT_GATE, "FAIL", "selftest_failed", "failed checks: " + ", ".join(failed))
    return _finish(EXIT_OK, "PASS")


# ---- hil --------------------------------------------------------------------------------------------
def _open_bridge(args):
    from .hil import HilBridge, LoopbackTransport, SerialTransport
    transport = SerialTransport(args.port) if args.port else LoopbackTransport()
    say(f"bridge: {transport.label}")
    _RUN.data["transport"] = transport.label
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
    _RUN.data["steps"] = rows
    if failed:
        return _finish(EXIT_GATE, "FAIL", "selftest_failed",
                       "failed steps: " + ", ".join(row["step"] for row in failed))
    return _finish(EXIT_OK, "PASS")


def cmd_hil_feed(args) -> int:
    from .hil import build_feed, protocol, run_feed
    from .ingest import load_log
    _guard_outputs({"the log": args.log}, {"--json-out": args.json_out})
    plan = build_feed(load_log(args.log), rate_hz=args.rate, max_seconds=args.max_seconds,
                      gps_fault=not args.no_gps_fault, fault_window=_fault_window_arg(args))
    say(f"stream: {plan.source}, {plan.duration_ms / 1000:.1f} s, {len(plan.commands)} scheduled commands")
    say(f"stream sha256: {plan.digest()}")
    _RUN.data["stream"] = {"source": plan.source, "stream_ms": plan.duration_ms, "samples": len(plan.samples),
                           "commands": len(plan.commands), "stream_sha256": plan.digest()}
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
    say(f"commands: {result['commands_sent']} sent, {result['commands_acked']} accepted, "
        f"{result['commands_denied']} refused, {result['commands_unacked']} unanswered; "
        f"{result['samples_refused']} replay samples refused")
    _RUN.data["feed"] = result
    if args.json_out:
        Path(args.json_out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json_out).write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        _RUN.data["files"] = {"json": str(args.json_out)}
        say(f"result: {args.json_out}")
    if result["clean"]:
        return _finish(EXIT_OK, "PASS")
    problems = [f"{result[key]} {label}" for key, label in (
        ("commands_denied", "commands refused by the device"), ("commands_unacked", "commands not acknowledged"),
        ("samples_refused", "replay samples refused"), ("device_crc_errors", "CRC errors at the device"),
        ("host_crc_errors", "CRC errors at the host"), ("device_seq_gaps", "sequence gaps")) if result[key]]
    say("feed: NOT CLEAN (" + ", ".join(problems) + ")")
    return _finish(EXIT_GATE, "FAIL", "feed_not_clean", ", ".join(problems))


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
            _RUN.data.setdefault("samples", []).append(
                {"t_ms": elapsed, "accel_mg": list(imu.accel_mg), "gyro_ddps": list(imu.gyro_ddps),
                 "batt_mv": status.batt_mv, "flags": names, "host_crc_errors": bridge.parser.crc_errors})
            say(f"  accel {imu.accel_mg} mg  gyro {imu.gyro_ddps} x0.1 dps  pack {status.batt_mv} mV  "
                f"[{' '.join(names)}]  crc errors {bridge.parser.crc_errors}")
    finally:
        bridge.close()
    return EXIT_OK


# ---- parser -----------------------------------------------------------------------------------------
class _Parser(argparse.ArgumentParser):
    """Usage errors keep argparse's text and exit status 2; with --json they also give a result object."""

    def error(self, message):
        if _RUN.json_mode:
            _RUN.error = {"code": "usage", "message": message}
            _emit_result(EXIT_ERROR)
        super().error(message)


def build_parser() -> argparse.ArgumentParser:
    parser = _Parser(
        prog="ftm", description="Flight Time-Machine: post-flight health scorecards, repeatable ArduCopter SITL replay "
                                "with fault injection, regression diff cards, and an UNO R4 serial fault-injection target.",
        epilog=EPILOG, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--version", action="version", version=f"flight-time-machine {__version__}")
    parser.add_argument("--debug", action="store_true", help="show a full traceback when a command fails")
    parser.add_argument("--json", action="store_true",
                        help="print one JSON result object on stdout (schema ftm.result/1); text goes to stderr")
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

    p = commands.add_parser("review", help="Flight Review: replay one log frame by frame and check for "
                                           "barometer drift, with a fixed JSON contract")
    p.add_argument("log", help="flight log: ArduPilot DataFlash .bin or PX4 .ulg")
    p.add_argument("--json-out", metavar="FILE", help="write the review (schema ftm.flight_review/1)")
    p.add_argument("--frames-out", metavar="FILE", help="write the replay frames (schema ftm.flight_review.replay/1)")
    p.add_argument("--html-out", metavar="FILE", help="write one offline HTML page with a replay scrubber")
    p.add_argument("--step", type=_positive, default=1.0, metavar="SECONDS",
                   help="replay frame step (default: 1)")
    p.add_argument("--min-shift", type=_positive, default=0.20, metavar="METRES",
                   help="smallest sustained change between two barometers reported as drift (default: 0.20)")
    p.add_argument("--smooth", type=_positive, default=5.0, metavar="SECONDS",
                   help="trailing mean length for the barometer difference (default: 5)")
    p.add_argument("--hold", type=_positive, default=3.0, metavar="SECONDS",
                   help="how long the change must stay above the threshold (default: 3)")
    p.set_defaults(run=cmd_review)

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

    p = commands.add_parser("selftest", help="fast offline check of this installation: the mock HIL bridge, the "
                                             "fail-closed gates and, with a C compiler, the firmware core")
    p.add_argument("--skip-firmware", action="store_true",
                   help="do not compile the C99 firmware core for the differential check")
    p.add_argument("--require-firmware", action="store_true",
                   help="fail, instead of skipping, when the firmware check cannot run (for CI)")
    p.set_defaults(run=cmd_selftest)

    hil = commands.add_parser("hil", help="Arduino UNO R4 HIL serial bridge")
    hil_commands = hil.add_subparsers(dest="hil_command", required=True, metavar="HIL_COMMAND")
    port_help = "serial port of the bridge, for example COM5 or /dev/ttyACM0 (default: the built-in mock device)"

    p = hil_commands.add_parser("selftest", help="exercise every message type")
    p.add_argument("--port", metavar="PORT", help=port_help)
    p.set_defaults(run=cmd_hil_selftest)

    p = hil_commands.add_parser("feed", help="stream a recorded flight to the bridge")
    p.add_argument("log", help="flight log to replay")
    p.add_argument("--port", metavar="PORT", help=port_help)
    p.add_argument("--rate", type=_positive, default=50.0, help="replay samples per second (default: 50)")
    p.add_argument("--max-seconds", type=_positive, metavar="SECONDS", help="stop after this much of the flight")
    p.add_argument("--fault-window", nargs=2, type=_seconds, metavar=("START", "END"),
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

    def leaves(node):
        groups = [a for a in node._actions if isinstance(a, argparse._SubParsersAction)]
        if not groups:
            yield node
        for group in groups:
            for child in dict.fromkeys(group.choices.values()):
                yield from leaves(child)
    for leaf in leaves(parser):      # --json works before or after the command name
        leaf.add_argument("--json", action="store_true", default=argparse.SUPPRESS,
                          help="print one JSON result object on stdout; text goes to stderr")
    return parser


def _error_code(error: BaseException) -> str:
    from .hil import BridgeError
    if isinstance(error, FileNotFoundError):
        return "not_found"
    if isinstance(error, BridgeError):
        return "bridge_error"
    if isinstance(error, OSError):
        return "io_error"
    if isinstance(error, (ValueError, KeyError, TypeError, RecursionError)):
        return "bad_input"
    return "runtime_error"


def _error_message(error: BaseException) -> str:
    if isinstance(error, RecursionError):
        return "an input file is nested too deeply to process"
    return str(error) or type(error).__name__


def main(argv: list[str] | None = None) -> int:
    global _RUN
    if os.name == "nt":
        # Windows looks for a program in the current directory before PATH unless this is set. The
        # tool names its own programs by absolute path; this also covers anything a library starts.
        os.environ.setdefault("NoDefaultCurrentDirectoryInExePath", "1")
    for stream in (sys.stdout, sys.stderr):   # log text can hold bytes the console code page cannot print
        if hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(errors="replace")
            except (ValueError, OSError):
                pass
    argv = list(sys.argv[1:] if argv is None else argv)
    _RUN = _Run(json_mode="--json" in argv)    # known before parsing, so a usage error is reported the same way
    args = build_parser().parse_args(argv)
    _RUN.json_mode = bool(args.json)
    _RUN.command = " ".join(filter(None, (args.command, getattr(args, "hil_command", None))))
    try:
        code = args.run(args)
    except KeyboardInterrupt:
        code, _RUN.error = 130, {"code": "interrupted", "message": "interrupted"}
        _complain("interrupted")
    except Exception as error:  # one clean line for the user; the traceback is noise for a CLI
        # A closed stdout never lands here (say() absorbs it), and no failure is ever reported as success.
        if getattr(args, "debug", False):
            raise
        message = _error_message(error)
        code, _RUN.error = EXIT_ERROR, {"code": _error_code(error), "message": message}
        _complain(f"ftm: error: {message}")
    if _RUN.json_mode:
        code = _emit_result(code)
    return code


def _complain(text: str) -> None:
    try:
        print(printable(text), file=sys.stderr)
    except (OSError, ValueError):
        pass


if __name__ == "__main__":
    sys.exit(main())
