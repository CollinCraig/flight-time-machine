"""Headless ArduCopter SITL process management.

Two back ends share one interface:

* ``NativeBackend``: the binary runs on this machine (Linux).
* ``WslBackend``: this machine is Windows and the binary lives inside a WSL
  distribution. Every command goes through ``wsl.exe --exec`` so no shell ever
  re-parses an argument.

Each run gets its own scratch directory (``ftm-sitl-XXXXXXXX``). The directory
name is unique and is part of the simulator's command line (through the
``--defaults`` paths), so cleanup can find and stop exactly the process that
this run started, and nothing else.

The binary location is never stored in the repository. It comes from the
``--arducopter-bin`` CLI option or the ``FTM_ARDUCOPTER_BIN`` environment
variable.
"""
from __future__ import annotations

import os
import posixpath
import secrets
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

from ..guards import windows_system_program

ENV_BIN = "FTM_ARDUCOPTER_BIN"
ENV_DISTRO = "FTM_WSL_DISTRO"
ENV_DEFAULTS = "FTM_SITL_DEFAULTS"
WORKDIR_PREFIX = "ftm-sitl-"
BASE_PORT = 5760
DEFAULT_HOME = (-35.363262, 149.165237, 584.0, 353.0)  # the public ArduPilot CMAC test field

# Used when no copter.parm can be found next to the binary. Enough to arm a plus quad in SITL.
FALLBACK_DEFAULTS = """\
FRAME_CLASS 1
FRAME_TYPE 0
BATT_MONITOR 4
FS_THR_ENABLE 1
INS_ACCOFFS_X 0.001
INS_ACCOFFS_Y 0.001
INS_ACCOFFS_Z 0.001
INS_ACCSCAL_X 1.001
INS_ACCSCAL_Y 1.001
INS_ACCSCAL_Z 1.001
INS_ACC2OFFS_X 0.001
INS_ACC2OFFS_Y 0.001
INS_ACC2OFFS_Z 0.001
INS_ACC2SCAL_X 1.001
INS_ACC2SCAL_Y 1.001
INS_ACC2SCAL_Z 1.001
COMPASS_OFS_X 5
COMPASS_OFS_Y 13
COMPASS_OFS_Z -18
COMPASS_OFS2_X 5
COMPASS_OFS2_Y 13
COMPASS_OFS2_Z -18
COMPASS_OFS3_X 5
COMPASS_OFS3_Y 13
COMPASS_OFS3_Z -18
MOT_THST_EXPO 0.65
MOT_THST_HOVER 0.39
SIM_BARO_RND 0
"""


class SitlError(RuntimeError):
    """The simulator could not be started, driven or stopped cleanly."""


def resolve_binary(cli_value: str | None) -> str:
    """Return the simulator path from the CLI option or the environment."""
    value = cli_value or os.environ.get(ENV_BIN)
    if not value:
        raise SitlError(
            f"no ArduCopter SITL binary given: pass --arducopter-bin or set {ENV_BIN}")
    return value


def format_params(params: dict[str, float]) -> str:
    """Render a parameter dictionary as an ArduPilot defaults file."""
    return "".join(f"{name} {float(value):.9g}\n" for name, value in params.items())


def _run(argv: list[str], *, input_text: str | None = None, timeout: float = 30.0) -> subprocess.CompletedProcess:
    return subprocess.run(argv, input=input_text, capture_output=True, text=True, timeout=timeout,
                          check=False, encoding="utf-8", errors="replace")


class NativeBackend:
    """Run the simulator as a child process of this interpreter."""

    name = "native"

    def exists(self, path: str) -> bool:
        return Path(path).is_file()

    def make_workdir(self) -> str:
        return tempfile.mkdtemp(prefix=WORKDIR_PREFIX)

    def write_text(self, path: str, text: str) -> None:
        Path(path).write_text(text, encoding="ascii", newline="\n")

    def read_text(self, path: str) -> str:
        return Path(path).read_text(encoding="utf-8", errors="replace")

    def join(self, *parts: str) -> str:
        return os.path.join(*parts)

    def spawn(self, argv: list[str], cwd: str, console) -> subprocess.Popen:
        return subprocess.Popen(argv, cwd=cwd, stdin=subprocess.DEVNULL, stdout=console,
                                stderr=subprocess.STDOUT, start_new_session=True)

    def list_logs(self, workdir: str) -> list[str]:
        return sorted(str(p) for p in Path(workdir, "logs").glob("*.BIN"))

    def copy_out(self, source: str, destination: Path) -> None:
        shutil.copyfile(source, destination)

    def stop_marker(self, marker: str, force: bool) -> None:
        """Nothing to do: the child handle is enough on a native host."""

    def marker_alive(self, marker: str) -> bool:
        return False

    def remove_workdir(self, workdir: str) -> None:
        if WORKDIR_PREFIX not in Path(workdir).name:
            raise SitlError(f"refusing to remove a directory this tool did not create: {workdir}")
        shutil.rmtree(workdir, ignore_errors=True)


def find_wsl() -> str | None:
    """``wsl.exe`` in the Windows system folder, by absolute path.

    A PATH search on Windows looks in the current directory first, so a ``wsl.exe`` planted
    next to the user's logs would have run instead of the real one.
    """
    return windows_system_program("wsl.exe") if os.name == "nt" else None


class WslBackend:
    """Run the simulator inside a WSL distribution from a Windows host."""

    name = "wsl"

    def __init__(self, distro: str | None = None):
        self.distro = distro or os.environ.get(ENV_DISTRO)
        self.wsl = find_wsl()
        if not self.wsl:
            raise SitlError("wsl.exe not found in the Windows system folder: WSL is needed to run a Linux SITL "
                            "binary from Windows")

    def _argv(self, *command: str, cwd: str | None = None) -> list[str]:
        argv = [self.wsl]
        if self.distro:
            argv += ["-d", self.distro]
        if cwd:
            argv += ["--cd", cwd]
        return argv + ["--exec", *command]

    def _check(self, *command: str, cwd: str | None = None, input_text: str | None = None) -> str:
        done = _run(self._argv(*command, cwd=cwd), input_text=input_text)
        if done.returncode != 0:
            raise SitlError(f"WSL command {command[0]} failed ({done.returncode}): {done.stderr.strip()}")
        return done.stdout

    def exists(self, path: str) -> bool:
        return _run(self._argv("test", "-f", path)).returncode == 0

    def make_workdir(self) -> str:
        return self._check("mktemp", "-d", f"/tmp/{WORKDIR_PREFIX}XXXXXXXX").strip()

    def write_text(self, path: str, text: str) -> None:
        self._check("tee", path, input_text=text)

    def read_text(self, path: str) -> str:
        return self._check("cat", path)

    def join(self, *parts: str) -> str:
        return posixpath.join(*parts)

    def spawn(self, argv: list[str], cwd: str, console) -> subprocess.Popen:
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        # The simulator exits right after the ground station connects when it is a direct child
        # of the wsl.exe relay. In its own session (setsid) it runs normally; -w keeps wsl.exe
        # attached so the Windows side still sees the exit code.
        argv = ["setsid", "-w", *argv]
        return subprocess.Popen(self._argv(*argv, cwd=cwd), stdin=subprocess.DEVNULL, stdout=console,
                                stderr=subprocess.STDOUT, creationflags=flags)

    def list_logs(self, workdir: str) -> list[str]:
        done = _run(self._argv("find", posixpath.join(workdir, "logs"), "-maxdepth", "1", "-name", "*.BIN"))
        return sorted(line.strip() for line in done.stdout.splitlines() if line.strip())

    def to_wsl_path(self, path: Path) -> str:
        return self._check("wslpath", "-a", "-u", str(path.resolve()).replace("\\", "/")).strip()

    def copy_out(self, source: str, destination: Path) -> None:
        destination.parent.mkdir(parents=True, exist_ok=True)
        self._check("cp", source, self.to_wsl_path(destination))

    def stop_marker(self, marker: str, force: bool) -> None:
        _run(self._argv("pkill", "-KILL" if force else "-TERM", "-f", marker))

    def marker_alive(self, marker: str) -> bool:
        done = _run(self._argv("pgrep", "-f", marker))
        return done.returncode == 0 and bool(done.stdout.strip())

    def remove_workdir(self, workdir: str) -> None:
        name = posixpath.basename(workdir.rstrip("/"))
        if not workdir.startswith("/tmp/") or not name.startswith(WORKDIR_PREFIX):
            raise SitlError(f"refusing to remove a directory this tool did not create: {workdir}")
        _run(self._argv("rm", "-rf", workdir))


def pick_backend(mode: str = "auto", distro: str | None = None):
    """``auto`` picks WSL on Windows and a native child process everywhere else."""
    if mode == "auto":
        mode = "wsl" if sys.platform == "win32" else "native"
    if mode == "wsl":
        return WslBackend(distro)
    if mode == "native":
        return NativeBackend()
    raise SitlError(f"unknown SITL backend {mode!r} (use auto, wsl or native)")


def _port_is_free(port: int) -> bool:
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        probe.settimeout(0.25)
        if probe.connect_ex(("127.0.0.1", port)) == 0:
            return False  # something already listens there (possibly inside WSL)
    finally:
        probe.close()
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        probe.bind(("127.0.0.1", port))
        return True
    except OSError:
        return False
    finally:
        probe.close()


def pick_instance(candidates=range(70, 100)) -> int:
    """Find a simulator instance number whose SERIAL0 TCP port is unused.

    The range sits well above the instance numbers that sim_vehicle.py and common test suites
    use, and the scan starts at a random member, so parallel runs on one machine do not race
    for the same port.
    """
    order = list(candidates)
    start = secrets.randbelow(len(order))
    for instance in order[start:] + order[:start]:
        if _port_is_free(BASE_PORT + 10 * instance):
            return instance
    raise SitlError("no free SITL instance port on 127.0.0.1")


@dataclass
class SitlConfig:
    binary: str
    backend: str = "auto"
    wsl_distro: str | None = None
    defaults: str | None = None
    speedup: float = 5.0
    home: tuple[float, float, float, float] = DEFAULT_HOME
    model: str = "+"
    params: dict[str, float] = field(default_factory=dict)
    console_log: Path | None = None
    keep_workdir: bool = False


class Sitl:
    """One simulator process in one private scratch directory.

    Use as a context manager: the process is stopped and the scratch directory is
    removed on exit, whatever happened inside the block.
    """

    def __init__(self, config: SitlConfig):
        self.config = config
        self.backend = pick_backend(config.backend, config.wsl_distro)
        self.workdir: str | None = None
        self.process: subprocess.Popen | None = None
        self.instance: int | None = None
        self.command: list[str] = []
        self._console = None
        self._console_path: Path | None = None
        self._console_is_temp = False
        self.defaults_origin = ""
        self.cleanup_report: dict = {}

    @property
    def port(self) -> int:
        return BASE_PORT + 10 * int(self.instance)

    @property
    def address(self) -> str:
        return f"tcp:127.0.0.1:{self.port}"

    @property
    def marker(self) -> str:
        return posixpath.basename(str(self.workdir).replace("\\", "/").rstrip("/"))

    def _defaults_text(self) -> tuple[str, str]:
        """Return (text, origin) of the vehicle defaults file."""
        cfg, be = self.config, self.backend
        explicit = cfg.defaults or os.environ.get(ENV_DEFAULTS)
        if explicit:
            return be.read_text(explicit), "explicit"
        # A stock build tree keeps the binary at <tree>/build/sitl/bin/arducopter.
        tree = cfg.binary.replace("\\", "/")
        for _ in range(4):
            tree = posixpath.dirname(tree)
        candidate = posixpath.join(tree, "Tools", "autotest", "default_params", "copter.parm")
        if tree and be.exists(candidate):
            return be.read_text(candidate), "source-tree copter.parm"
        return FALLBACK_DEFAULTS, "built-in fallback"

    def start(self) -> "Sitl":
        cfg, be = self.config, self.backend
        if not be.exists(cfg.binary):
            raise SitlError("ArduCopter SITL binary not found at the given --arducopter-bin path")
        defaults_text, self.defaults_origin = self._defaults_text()
        self.workdir = be.make_workdir()
        try:
            base = be.join(self.workdir, "vehicle_defaults.parm")
            extra = be.join(self.workdir, "ftm_overrides.parm")
            be.write_text(base, defaults_text if defaults_text.endswith("\n") else defaults_text + "\n")
            be.write_text(extra, format_params(cfg.params) or "# no overrides\n")
            self.instance = pick_instance()
            lat, lon, alt, yaw = cfg.home
            self.command = [
                cfg.binary, "-w", "--model", cfg.model, "--speedup", f"{cfg.speedup:g}",
                "--defaults", f"{base},{extra}", "-I", str(self.instance),
                "--home", f"{lat:.7f},{lon:.7f},{alt:.2f},{yaw:.1f}",
            ]
            if cfg.console_log:
                cfg.console_log.parent.mkdir(parents=True, exist_ok=True)
                self._console_path = Path(cfg.console_log)
            else:
                handle, name = tempfile.mkstemp(prefix="ftm-console-", suffix=".log")
                os.close(handle)
                self._console_path, self._console_is_temp = Path(name), True
            self._console = open(self._console_path, "wb")
            self.process = be.spawn(self.command, self.workdir, self._console)
            self._wait_listening()
        except BaseException:
            self.stop()
            raise
        return self

    def _wait_listening(self, timeout: float = 30.0) -> None:
        """Wait until the simulator reports that it listens on SERIAL0.

        The console text is used instead of a trial connection: the simulator treats the first
        TCP client as the ground station, so a probe connection would consume that slot.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise SitlError(f"SITL exited at startup with code {self.process.returncode}: "
                                f"{self.console_tail()}")
            if "Waiting for connection" in self.console_text():
                return
            time.sleep(0.1)
        raise SitlError(f"SITL did not open TCP port {self.port} within {timeout:g} s: {self.console_tail()}")

    def console_text(self) -> str:
        if not self._console_path or not self._console_path.exists():
            return ""
        return self._console_path.read_text(encoding="utf-8", errors="replace")

    def console_tail(self, lines: int = 6) -> str:
        return " | ".join(self.console_text().strip().splitlines()[-lines:])

    def alive(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def collect_log(self, destination: Path) -> Path:
        """Copy the newest DataFlash log of this run to ``destination``. Call after ``stop``."""
        logs = self.backend.list_logs(self.workdir)
        if not logs:
            raise SitlError("SITL wrote no DataFlash log")
        destination = Path(destination)
        destination.parent.mkdir(parents=True, exist_ok=True)
        self.backend.copy_out(logs[-1], destination)
        return destination

    def stop(self) -> dict:
        """Stop the simulator. Safe to call more than once. Returns what was done."""
        report = {"terminated": False, "killed": False, "orphans_after": False}
        be = self.backend
        marker = self.marker if self.workdir else None
        if marker:
            be.stop_marker(marker, force=False)
        if self.process is not None:
            if self.process.poll() is None and be.name == "native":
                self.process.terminate()
            try:
                self.process.wait(timeout=8)
                report["terminated"] = True
            except subprocess.TimeoutExpired:
                if marker:
                    be.stop_marker(marker, force=True)
                self.process.kill()
                self.process.wait(timeout=8)
                report["killed"] = True
        if marker:
            for _ in range(20):
                if not be.marker_alive(marker):
                    break
                be.stop_marker(marker, force=True)
                time.sleep(0.1)
            report["orphans_after"] = be.marker_alive(marker)
        if self._console:
            self._console.close()
            self._console = None
        self.cleanup_report = report
        return report

    def remove(self) -> None:
        if self.workdir and not self.config.keep_workdir:
            self.backend.remove_workdir(self.workdir)
        if self._console_is_temp and self._console_path:
            self._console_path.unlink(missing_ok=True)

    def __enter__(self) -> "Sitl":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()
        self.remove()


def new_run_id() -> str:
    return secrets.token_hex(4)
