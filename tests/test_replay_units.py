"""Replay and fault-injection building blocks that need no simulator."""
from __future__ import annotations

import json

import pytest
import yaml

from flight_time_machine.replay import faults, mission, sitl
from flight_time_machine.replay.link import LinkImpairment, LinkProfile


# ---- fault profiles -------------------------------------------------------------------------------
def test_every_required_fault_has_a_preset():
    assert {"gps-dropout", "optical-flow-dropout", "compass-interference", "battery-sag", "link-blackout",
            "link-degraded"} <= set(faults.preset_names())
    for name in faults.preset_names():
        profile = faults.load_profile(name)
        assert profile.name == name and profile.description
        assert profile.duration_s > 0 and profile.end_after_arm_s > profile.onset_after_arm_s


def test_gps_dropout_resolves_to_the_parameter_the_vehicle_has():
    profile = faults.load_profile("gps-dropout")
    # Copter 4.6 and later: SIM_GPS1_ENABLE (this is what a live 4.8 simulator reports).
    values, restore = profile.resolve({"SIM_GPS1_ENABLE": 1.0, "SIM_SPEEDUP": 5.0})
    assert values == {"SIM_GPS1_ENABLE": 0.0} and restore == {"SIM_GPS1_ENABLE": 1.0}
    # Older releases: SIM_GPS_DISABLE.
    values, restore = profile.resolve({"SIM_GPS_DISABLE": 0.0})
    assert values == {"SIM_GPS_DISABLE": 1.0} and restore == {"SIM_GPS_DISABLE": 0.0}
    with pytest.raises(faults.FaultError, match="supports none"):
        profile.resolve({"SIM_SPEEDUP": 5.0})


def test_delta_faults_are_relative_to_the_healthy_value():
    sag = faults.load_profile("battery-sag")
    values, restore = sag.resolve({"SIM_BATT_VOLTAGE": 16.8})
    assert values == {"SIM_BATT_VOLTAGE": pytest.approx(15.2)} and restore == {"SIM_BATT_VOLTAGE": 16.8}
    compass = faults.load_profile("compass-interference")
    healthy = {f"SIM_MAG{i}_OFS_X": 5.0 * i for i in (1, 2, 3)}
    values, restore = compass.resolve(healthy)
    assert values == {"SIM_MAG1_OFS_X": 205.0, "SIM_MAG2_OFS_X": 210.0, "SIM_MAG3_OFS_X": 215.0}
    assert restore == healthy
    flow = faults.load_profile("optical-flow-dropout")
    assert flow.startup_params["SIM_FLOW_ENABLE"] == 1.0 and flow.resolve({"SIM_FLOW_ENABLE": 1.0})[0] == {
        "SIM_FLOW_ENABLE": 0.0}


def test_link_presets_and_window_overrides():
    blackout = faults.load_profile("link-blackout", onset_s=12.5, duration_s=4.0)
    assert blackout.link.blackout and blackout.alternatives == [] and blackout.resolve({}) == ({}, {})
    assert (blackout.onset_after_arm_s, blackout.duration_s, blackout.end_after_arm_s) == (12.5, 4.0, 16.5)
    assert blackout.preflight_params == {"FS_GCS_ENABLE": 1.0} and blackout.resume_guided is False
    degraded = faults.load_profile("link-degraded")
    assert (degraded.link.drop_rate, degraded.link.latency_ms) == (0.3, 400.0)


def test_fault_profile_files_yaml_and_json(tmp_path):
    as_yaml = tmp_path / "mag_and_link.yaml"
    as_yaml.write_text(yaml.safe_dump({
        "description": "compass offset with a lossy link", "onset_after_arm_s": 20, "duration_s": 6,
        "delta": {"SIM_MAG1_OFS_Y": -150}, "params": {"SIM_MAG2_FAIL": 1},
        "link": {"drop_rate": 0.5, "latency_ms": 250, "seed": 11, "direction": "downlink"}}), encoding="utf-8")
    profile = faults.load_profile(str(as_yaml))
    assert profile.name == "mag_and_link" and profile.link.direction == "downlink"
    values, restore = profile.resolve({"SIM_MAG1_OFS_Y": 10.0, "SIM_MAG2_FAIL": 0.0})
    assert values == {"SIM_MAG2_FAIL": 1.0, "SIM_MAG1_OFS_Y": -140.0}
    assert restore == {"SIM_MAG2_FAIL": 0.0, "SIM_MAG1_OFS_Y": 10.0}
    as_json = tmp_path / "copy.json"
    as_json.write_text(json.dumps(profile.as_dict()), encoding="utf-8")
    assert faults.load_profile(str(as_json)).as_dict() == profile.as_dict()


@pytest.mark.parametrize("data, message", [
    ({"name": "x"}, "injects nothing"),
    ({"name": "x", "params": {"A": 1}, "duration_s": 0}, "duration_s must be > 0"),
    ({"name": "x", "params": {"A": 1}, "onset_after_arm_s": -1}, "onset_after_arm_s"),
    ({"name": "x", "alternatives": [{}]}, "empty alternative"),
])
def test_bad_fault_profiles_are_refused(data, message):
    with pytest.raises(faults.FaultError, match=message):
        faults.FaultProfile.from_dict(data)


def test_unknown_fault_name():
    with pytest.raises(faults.FaultError, match="not a preset"):
        faults.load_profile("solar-flare")


# ---- deterministic link impairment ----------------------------------------------------------------
def _run_link(profile: LinkProfile, window=(10.0, 20.0)):
    link = LinkImpairment(profile, window)
    delivered = []
    for i in range(3000):                                     # 100 messages per second for 30 s
        now = i / 100.0
        for item in link.downlink(now, i):
            delivered.append((now, item))
    for item in link.flush(1e9)[1]:
        delivered.append((1e9, item))
    return link, delivered


def test_link_drop_rate_is_deterministic_and_only_inside_the_window():
    profile = LinkProfile(drop_rate=0.3, seed=7)
    link, first = _run_link(profile)
    _link, second = _run_link(profile)
    assert first == second                                    # same seed, same fate for every message
    assert link.stats.downlink_seen == 3000
    assert link.stats.downlink_dropped == pytest.approx(300, abs=45)     # 30 percent of the 1000 in the window
    kept = {item for _now, item in first}
    assert all(i in kept for i in range(0, 1000)) and all(i in kept for i in range(2000, 3000))
    _other, third = _run_link(LinkProfile(drop_rate=0.3, seed=8))
    assert third != first


def test_link_latency_delays_and_keeps_order():
    link, delivered = _run_link(LinkProfile(latency_ms=400.0))
    assert link.stats.downlink_dropped == 0 and link.stats.downlink_delayed == 1000
    assert [item for _now, item in delivered] == list(range(3000))       # nothing reordered, nothing lost
    lag = {item: now - item / 100.0 for now, item in delivered}
    assert lag[500] == pytest.approx(0.0) and lag[2500] == pytest.approx(0.0, abs=0.011)
    assert lag[1500] == pytest.approx(0.4, abs=0.011)
    # Just after the window, messages queue behind the delayed ones instead of overtaking them.
    assert 0.3 < lag[2001] <= 0.4 and lag[2030] == pytest.approx(0.09, abs=0.011)


def test_link_blackout_and_direction():
    link, delivered = _run_link(LinkProfile(blackout=True, direction="downlink"))
    assert link.stats.downlink_dropped == 1000 and len(delivered) == 2000
    assert link.uplink(15.0, "command") == ["command"]        # the uplink is not part of this profile
    both = LinkImpairment(LinkProfile(blackout=True), (10.0, 20.0))
    assert both.uplink(15.0, "command") == [] and both.uplink(25.0, "later") == ["later"]
    assert not both.active(9.99) and both.active(10.0) and not both.active(20.0)
    assert LinkImpairment(LinkProfile(blackout=True)).uplink(15.0, "x") == ["x"]      # no window, no effect


@pytest.mark.parametrize("kwargs", [{"drop_rate": 1.5}, {"latency_ms": -1}, {"direction": "sideways"}])
def test_bad_link_profiles(kwargs):
    with pytest.raises(ValueError):
        LinkProfile(**kwargs)


# ---- mission plans --------------------------------------------------------------------------------
def test_mission_presets():
    box = mission.load_plan("nominal-box")
    assert (box.takeoff_alt_m, box.speed_ms, box.end_action, box.end_t) == (15.0, 5.0, "rtl", 60.0)
    assert [(w.north, w.east) for w in box.waypoints] == [(20.0, 0.0), (20.0, 20.0), (0.0, 20.0), (0.0, 0.0)]
    assert box.startup_params["SIM_FRM_BAT_RES"] == 0.024 and box.startup_params["LOG_BITMASK"] == 442366
    assert box.home == sitl.DEFAULT_HOME
    hover = mission.load_plan("hover")
    assert hover.waypoints == [] and hover.end_action == "land"


def test_mission_plan_round_trip(tmp_path):
    plan = mission.load_plan("nominal-box")
    for name in ("plan.yaml", "plan.json"):
        again = mission.load_plan(str(plan.save(tmp_path / name)))
        assert again.as_dict() == dict(plan.as_dict(), name="nominal-box")


def test_example_mission_file(repo_root):
    plan = mission.load_plan(str(repo_root / "examples" / "missions" / "hover_small_log.yaml"))
    assert plan.name == "hover-small-log" and plan.end_action == "land" and len(plan.waypoints) == 2
    assert plan.startup_params["LOG_BITMASK"] == 662.0


@pytest.mark.parametrize("data, message", [
    ({"takeoff_alt_m": 0}, "takeoff_alt_m"),
    ({"end": {"t": 10, "action": "loiter"}}, "end_action"),
    ({"waypoints": [{"t": 9}, {"t": 4}]}, "time order"),
    ({"waypoints": [{"t": 30}], "end": {"t": 20}}, "after the last waypoint"),
])
def test_bad_mission_plans(data, message):
    with pytest.raises(mission.MissionError, match=message):
        mission.MissionPlan.from_dict(data)
    with pytest.raises(mission.MissionError, match="not a preset"):
        mission.load_plan("moon-landing")


# ---- simulator launcher (no simulator is started here) --------------------------------------------
def test_binary_comes_from_the_option_or_the_environment(monkeypatch):
    monkeypatch.delenv(sitl.ENV_BIN, raising=False)
    with pytest.raises(sitl.SitlError, match="--arducopter-bin"):
        sitl.resolve_binary(None)
    monkeypatch.setenv(sitl.ENV_BIN, "/opt/ardupilot/build/sitl/bin/arducopter")
    assert sitl.resolve_binary(None) == "/opt/ardupilot/build/sitl/bin/arducopter"
    assert sitl.resolve_binary("/srv/other/arducopter") == "/srv/other/arducopter"     # the option wins
    assert sitl.ENV_BIN == "FTM_ARDUCOPTER_BIN"


def test_param_file_format_and_ports():
    assert sitl.format_params({"SIM_GPS1_ENABLE": 0, "SIM_FRM_BAT_RES": 0.024, "LOG_BITMASK": 442366}) == (
        "SIM_GPS1_ENABLE 0\nSIM_FRM_BAT_RES 0.024\nLOG_BITMASK 442366\n")
    assert sitl.format_params({}) == ""
    instance = sitl.pick_instance()
    assert 70 <= instance < 100                               # clear of sim_vehicle.py and common test suites
    assert sitl.BASE_PORT + 10 * instance >= 6460


def test_backend_selection(monkeypatch):
    assert sitl.pick_backend("native").name == "native"
    with pytest.raises(sitl.SitlError, match="unknown SITL backend"):
        sitl.pick_backend("docker")
    monkeypatch.setattr(sitl.shutil, "which", lambda name: None)
    with pytest.raises(sitl.SitlError, match="wsl.exe not found"):
        sitl.pick_backend("wsl")


def test_wsl_command_lines_never_go_through_a_shell(monkeypatch):
    monkeypatch.setattr(sitl.shutil, "which", lambda name: "wsl.exe")
    backend = sitl.WslBackend("Ubuntu-Test")
    assert backend._argv("pgrep", "-f", "ftm-sitl-abc") == ["wsl.exe", "-d", "Ubuntu-Test", "--exec", "pgrep", "-f",
                                                           "ftm-sitl-abc"]
    assert backend._argv("ls", cwd="/tmp/ftm-sitl-abc")[:5] == ["wsl.exe", "-d", "Ubuntu-Test", "--cd",
                                                                "/tmp/ftm-sitl-abc"]
    monkeypatch.delenv(sitl.ENV_DISTRO, raising=False)
    assert sitl.WslBackend()._argv("true") == ["wsl.exe", "--exec", "true"]


def test_workdir_removal_is_guarded(tmp_path):
    backend = sitl.NativeBackend()
    precious = tmp_path / "precious"
    precious.mkdir()
    (precious / "keep.txt").write_text("keep", encoding="utf-8")
    with pytest.raises(sitl.SitlError):
        backend.remove_workdir(str(precious))                 # not a simulator directory: refused
    assert (precious / "keep.txt").is_file()
    workdir = backend.make_workdir()
    assert sitl.WORKDIR_PREFIX in workdir
    backend.write_text(backend.join(workdir, "note.parm"), "A 1\n")
    assert backend.read_text(backend.join(workdir, "note.parm")) == "A 1\n"
    backend.remove_workdir(workdir)
    assert not backend.exists(workdir)


def test_a_missing_binary_fails_before_anything_is_started(tmp_path):
    simulator = sitl.Sitl(sitl.SitlConfig(binary=str(tmp_path / "no-such-arducopter"), backend="native"))
    with pytest.raises(sitl.SitlError, match="not found"):
        simulator.start()
    assert simulator.workdir is None
