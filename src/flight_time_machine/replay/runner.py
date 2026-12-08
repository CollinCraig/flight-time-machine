"""Fly one mission plan in ArduCopter SITL, with an optional scripted fault.

The outcome is a DataFlash log plus a run record (JSON) that lists what was commanded
and when, on the autopilot boot clock, and how the simulator process was cleaned up.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path

from .faults import FaultProfile
from .link import LinkImpairment
from .mission import MissionPlan
from .sitl import Sitl, SitlConfig
from .vehicle import MODES, Vehicle, VehicleError

RUN_RECORD_SCHEMA = "ftm.run/1"

# Logical settings whose parameter names differ between Copter releases: (name, value) candidates.
def _speed_candidates(speed_ms: float) -> list[tuple[str, float]]:
    return [("WP_SPD", speed_ms), ("WPNAV_SPEED", speed_ms * 100.0)]


@dataclass
class RunOptions:
    binary: str
    backend: str = "auto"
    wsl_distro: str | None = None
    defaults: str | None = None
    speedup: float = 5.0
    land_timeout_s: float = 120.0
    console_log: Path | None = None
    keep_workdir: bool = False


def run_record_path(log_path: Path) -> Path:
    return Path(log_path).with_suffix(".run.json")


def fly(plan: MissionPlan, out_log: Path, options: RunOptions, fault: FaultProfile | None = None,
        log=print) -> dict:
    """Fly ``plan`` and write the DataFlash log to ``out_log``. Returns the run record."""
    out_log = Path(out_log)
    startup = dict(plan.startup_params)
    if fault:
        startup.update(fault.startup_params)
    sitl = Sitl(SitlConfig(
        binary=options.binary, backend=options.backend, wsl_distro=options.wsl_distro,
        defaults=options.defaults, speedup=options.speedup, home=plan.home, params=startup,
        console_log=options.console_log, keep_workdir=options.keep_workdir))
    record: dict = {
        "schema": RUN_RECORD_SCHEMA, "plan": plan.as_dict(), "fault": fault.as_dict() if fault else None,
        "speedup": options.speedup, "outcome": "incomplete", "timeline": [], "fault_window": None,
    }
    timeline = record["timeline"]

    def mark(vehicle: Vehicle, what: str, **extra) -> None:
        timeline.append({"t": round(vehicle.boot_s, 3), "event": what, **extra})

    wall_start = time.monotonic()
    vehicle = None
    try:
        sitl.start()
        record["backend"] = sitl.backend.name
        record["defaults"] = sitl.defaults_origin
        log(f"SITL up ({sitl.backend.name}, instance {sitl.instance}, speedup {options.speedup:g})")
        impairment = LinkImpairment(fault.link) if fault and fault.link else None
        vehicle = Vehicle(sitl.address, alive=sitl.alive, impairment=impairment)
        vehicle.start()
        params = vehicle.fetch_all_params()
        record["param_count"] = len(params)
        record["firmware"] = next((t for _s, t in vehicle.texts if "Copter" in t), "")

        speed_name = vehicle.set_first_supported(_speed_candidates(plan.speed_ms))
        record["speed_param"] = speed_name
        preflight = dict(plan.preflight_params)
        if fault:
            preflight.update(fault.preflight_params)
        for name, value in preflight.items():
            vehicle.set_param(name, value)

        fault_values, restore = fault.resolve(params) if fault else ({}, {})
        if fault:
            record["fault_params"] = {"during": fault_values, "restore": restore}
            log(f"fault {fault.name}: parameters on this binary {sorted(fault_values) or '(link only)'}")

        t_arm = vehicle.arm_in_guided()
        mark(vehicle, "armed")
        vehicle.takeoff(plan.takeoff_alt_m)
        mark(vehicle, "takeoff", alt=plan.takeoff_alt_m)
        log(f"armed at {t_arm:.1f} s boot time, climbing to {plan.takeoff_alt_m:g} m")

        events = [(t_arm + w.t, 1, "waypoint", w) for w in plan.waypoints]
        t_end = t_arm + plan.end_t
        resume_at = None
        if fault:
            t_on, t_off = t_arm + fault.onset_after_arm_s, t_arm + fault.end_after_arm_s
            if impairment is not None:
                impairment.window = (t_on, t_off)
            events += [(t_on, 0, "fault_on", None), (t_off, 0, "fault_off", None)]
            if fault.resume_guided:
                resume_at = t_off + fault.recovery_settle_s
                events.append((resume_at, 2, "resume", None))
                t_end = max(t_end, resume_at + 8.0)   # leave time to observe the recovery before going home
        events.sort(key=lambda e: (e[0], e[1]))
        events = [e for e in events if e[0] < t_end or e[2] in ("fault_on", "fault_off", "resume")]

        current_target = None
        fault_active = False
        for when, _rank, kind, arg in events:
            vehicle.wait_until(when)
            if kind == "waypoint":
                current_target = arg
                if vehicle.mode == MODES["GUIDED"]:
                    vehicle.goto_local(arg.north, arg.east, arg.alt)
                    mark(vehicle, "waypoint", north=arg.north, east=arg.east, alt=arg.alt)
                else:
                    # The autopilot left GUIDED (a failsafe). The script does not fight it.
                    mark(vehicle, "waypoint_skipped", mode=vehicle.mode_name(), north=arg.north, east=arg.east)
            elif kind == "fault_on":
                for name, value in fault_values.items():
                    vehicle.set_param(name, value)
                fault_active = True
                mark(vehicle, "fault_on", fault=fault.name)
                log(f"fault on at {vehicle.boot_s:.1f} s")
            elif kind == "fault_off":
                for name, value in restore.items():
                    vehicle.set_param(name, value)
                fault_active = False
                mark(vehicle, "fault_off", fault=fault.name, mode=vehicle.mode_name())
                log(f"fault off at {vehicle.boot_s:.1f} s (mode {vehicle.mode_name()})")
            elif kind == "resume":
                if not vehicle.armed:
                    mark(vehicle, "resume_skipped", reason="disarmed")
                    continue
                tries = 0
                while vehicle.mode != MODES["GUIDED"] and tries < 15 and vehicle.armed:
                    vehicle.set_mode("GUIDED")
                    vehicle.sleep(1.0)
                    tries += 1
                if vehicle.mode == MODES["GUIDED"] and current_target is not None:
                    vehicle.goto_local(current_target.north, current_target.east, current_target.alt)
                mark(vehicle, "resume", mode=vehicle.mode_name(), mode_change_attempts=tries)
        if fault:
            on = next((e["t"] for e in timeline if e["event"] == "fault_on"), None)
            off = next((e["t"] for e in timeline if e["event"] == "fault_off"), None)
            record["fault_window"] = {"start": on, "end": off}
        if fault_active:   # cannot happen with a well-formed plan, but never leave a fault on
            for name, value in restore.items():
                vehicle.set_param(name, value)

        vehicle.wait_until(t_end)
        record["mode_before_end"] = vehicle.mode_name()
        end_mode = "RTL" if plan.end_action == "rtl" else "LAND"
        if vehicle.armed:
            vehicle.set_mode(end_mode)
            mark(vehicle, "end_action", action=end_mode)
        deadline = vehicle.boot_s + options.land_timeout_s
        while vehicle.armed and vehicle.boot_s < deadline:
            vehicle.pump()
            if vehicle.mode not in (MODES["RTL"], MODES["LAND"]):
                vehicle.set_mode(end_mode)
                vehicle.sleep(0.5)
        record["outcome"] = "landed" if not vehicle.armed else "forced_disarm"
        if vehicle.armed:
            vehicle.force_disarm()
        mark(vehicle, "disarmed" if record["outcome"] == "landed" else "forced_disarm")
        vehicle.sleep(2.0)   # let the logger flush the last records
        record.update(t_arm_s=round(t_arm, 3), t_end_s=round(vehicle.boot_s, 3))
        record["statustext"] = [{"t": s, "text": t} for s, t in vehicle.texts[-60:]]
        if impairment is not None:
            record["link_stats"] = impairment.stats.as_dict()
        log(f"{record['outcome']} at {vehicle.boot_s:.1f} s boot time")
    except VehicleError as error:
        record["outcome"] = "error"
        record["error"] = str(error)
        raise
    finally:
        if vehicle is not None:
            vehicle.close()
        record["cleanup"] = sitl.stop()
        try:
            if sitl.workdir:
                sitl.collect_log(out_log)
                record["log"] = out_log.name
                record["log_bytes"] = out_log.stat().st_size
        except Exception as error:  # the run record must still be written
            record.setdefault("error", f"log collection failed: {error}")
        sitl.remove()
        record["wall_s"] = round(time.monotonic() - wall_start, 1)
        out_log.parent.mkdir(parents=True, exist_ok=True)
        run_record_path(out_log).write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return record


def load_run_record(log_path: Path) -> dict | None:
    """The run record written next to a replayed log, if there is one."""
    path = run_record_path(Path(log_path))
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return None
