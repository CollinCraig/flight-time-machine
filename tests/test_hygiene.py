"""Repository hygiene: every file that git tracks (or would track) must be publishable as is.

The forbidden strings are assembled at run time, so this file never contains one itself.
"""
from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EM_DASH = chr(0x2014)
SKIP_DIRS = {".git", ".venv", "runs", "__pycache__", ".pytest_cache", "build", "dist"}


def _repo_files() -> list[Path]:
    """Tracked files plus untracked files that are not ignored: what the next commit can contain."""
    try:
        out = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"], cwd=ROOT,
                             capture_output=True, check=True).stdout
        names = [name for name in out.decode("utf-8").split("\0") if name]
        files = [ROOT / name for name in names if (ROOT / name).is_file()]
        if files:
            return files
    except (OSError, subprocess.CalledProcessError):
        pass
    # Not a git checkout (for example an unpacked source archive): walk the tree instead.
    return [p for p in ROOT.rglob("*") if p.is_file() and not SKIP_DIRS & set(p.relative_to(ROOT).parts)
            and not any(part.endswith(".egg-info") for part in p.parts)]


FILES = _repo_files()


def _text(path: Path) -> str | None:
    """The file as text, or None for a binary file."""
    data = path.read_bytes()
    if b"\0" in data:
        return None
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return None


def _searchable(path: Path) -> str:
    """Text to scan: the file itself, or the printable ASCII runs of a binary file."""
    text = _text(path)
    if text is not None:
        return text
    return "\n".join(run.decode("ascii") for run in re.findall(rb"[\x20-\x7e]{6,}", path.read_bytes()))


def _hits(pattern: re.Pattern, skip_binary: bool = False) -> list[str]:
    found = []
    for path in FILES:
        if skip_binary and _text(path) is None:
            continue
        for match in pattern.finditer(_searchable(path)):
            found.append(f"{path.relative_to(ROOT).as_posix()}: {match.group(0)[:60]!r}")
    return found


def test_there_are_files_to_check():
    names = {p.relative_to(ROOT).as_posix() for p in FILES}
    assert len(FILES) > 40
    for expected in ("README.md", "LICENSE", "pyproject.toml", ".gitignore", "src/flight_time_machine/cli.py",
                     "hil_bridge/firmware/ftm_hil_bridge/ftm_hil_bridge.ino", "hil_bridge/README.md",
                     "tests/fixtures/sitl_hover.bin"):
        assert expected in names, f"{expected} is not part of the repository"


def test_zero_em_dashes_in_every_file():
    encoded = EM_DASH.encode("utf-8")
    offenders = [p.relative_to(ROOT).as_posix() for p in FILES if encoded in p.read_bytes()]
    assert offenders == [], f"U+2014 found in: {offenders}"


def test_zero_em_dash_escapes_and_entities():
    spellings = ["&" + "mdash;", "&#" + "8212;", "&#x" + "2014;", "\\" + "u2014", "\\" + "N{EM DASH}",
                 "\\" + "xe2" + "\\" + "x80" + "\\" + "x94"]
    pattern = re.compile("|".join(re.escape(s) for s in spellings), re.IGNORECASE)
    assert _hits(pattern) == []


def test_no_runs_or_environment_files_are_tracked():
    for path in FILES:
        parts = path.relative_to(ROOT).parts
        assert parts[0] not in ("runs", ".venv"), f"{path} must not be in the repository"
        assert not path.name.endswith((".pyc", ".log", ".tlog")), f"{path} is build or run output"
    ignore = (ROOT / ".gitignore").read_text(encoding="utf-8").split()
    assert "runs/" in ignore and ".venv/" in ignore


@pytest.mark.parametrize("label, pattern", [
    ("Windows user profile path", r"[A-Za-z]:[\\/]+Users[\\/]"),
    ("Windows user profile path (escaped or URL form)", r"(?i)\bUsers(\\\\|/|%5C)[A-Za-z0-9._-]+(\\\\|/|%5C)(AppData|Desktop|Documents|Downloads|OneDrive)"),
    ("Linux home directory", r"/home/[A-Za-z0-9._-]+"),
    ("macOS home directory", r"/Users/[A-Za-z0-9._-]+"),
    ("WSL mount of a user profile", r"/mnt/[a-z]/Users/"),
    ("Windows machine name", r"\b(DESKTOP|LAPTOP)-[A-Z0-9]{6,}\b"),
    ("private network address", r"\b(192\.168\.\d{1,3}\.\d{1,3}|10\.\d{1,3}\.\d{1,3}\.\d{1,3}|172\.(1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b"),
    ("private host name", r"\b[a-z0-9-]+\.(lan|corp|internal|intranet|home\.arpa)\b"),
])
def test_no_personal_paths_or_private_hosts(label, pattern):
    assert _hits(re.compile(pattern)) == [], label


def test_no_email_addresses():
    pattern = re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}")
    assert _hits(pattern) == []


def test_no_account_names_in_lowercase():
    """The author's name appears as a name (LICENSE, pyproject). It must never appear as a login or path part."""
    author = next(line for line in (ROOT / "LICENSE").read_text(encoding="utf-8").splitlines()
                  if line.startswith("Copyright")).split()[-2]
    logins = {author.lower(), author.lower()[:5]}
    pattern = re.compile("|".join(rf"(?<![A-Za-z]){re.escape(login)}(?![A-Za-z])" for login in logins))
    assert _hits(pattern) == []


@pytest.mark.parametrize("label, pattern", [
    ("private key block", "-----BEGIN [A-Z ]*" + "PRIVATE KEY-----"),
    ("AWS access key", r"\bAKIA[0-9A-Z]{16}\b"),
    ("GitHub token", r"\bgh[pousr]_[A-Za-z0-9]{30,}\b"),
    ("GitHub fine-grained token", r"\bgithub_pat_[A-Za-z0-9_]{30,}\b"),
    ("API secret key", r"\bsk-[A-Za-z0-9_-]{20,}\b"),
    ("Slack token", r"\bxox[abprs]-[A-Za-z0-9-]{10,}\b"),
    ("Google API key", r"\bAIza[0-9A-Za-z_-]{35}\b"),
    ("bearer token", r"(?i)\bbearer\s+[A-Za-z0-9._-]{20,}"),
    ("hard-coded credential", r"(?i)\b(password|passwd|secret|api[_-]?key|access[_-]?token|auth[_-]?token)\b"
                              r"\s*[:=]\s*['\"][^'\"\s]{6,}['\"]"),
])
def test_no_secrets(label, pattern):
    assert _hits(re.compile(pattern), skip_binary=True) == [], label


def _is_package_source(path: Path, root: Path = ROOT) -> bool:
    """A Python file under this repository's own src/ folder (not any folder called src above the checkout)."""
    try:
        parts = path.relative_to(root).parts
    except ValueError:
        return False
    return path.suffix == ".py" and len(parts) > 1 and parts[0] == "src"


def test_package_source_is_judged_inside_the_checkout():
    """A checkout under ~/src/... must not make every test file count as package source."""
    root = Path("/work/src/flight-time-machine")
    assert _is_package_source(root / "src" / "flight_time_machine" / "cli.py", root)
    assert not _is_package_source(root / "tests" / "test_cli.py", root)
    assert not _is_package_source(root / "docs" / "assets" / "render_preview.py", root)


def test_simulator_path_is_never_hard_coded():
    """The SITL binary comes from --arducopter-bin or FTM_ARDUCOPTER_BIN, never from a path in the code."""
    cli = (ROOT / "src" / "flight_time_machine" / "cli.py").read_text(encoding="utf-8")
    sitl = (ROOT / "src" / "flight_time_machine" / "replay" / "sitl.py").read_text(encoding="utf-8")
    assert "--arducopter-bin" in cli
    assert 'ENV_BIN = "FTM_ARDUCOPTER_BIN"' in sitl
    pattern = re.compile(r"[\"'][^\"'\n]*build/sitl/bin/arducopter[\"']")
    for path in FILES:
        if _is_package_source(path):
            assert not pattern.search(path.read_text(encoding="utf-8")), f"{path.name} hard-codes a simulator path"


def test_reports_load_nothing_from_the_network(sitl_analysis):
    """A second guard next to the report tests: no URL scheme may appear in generated HTML."""
    from flight_time_machine.report import flight
    html = flight.build(sitl_analysis)
    assert not re.search(r"(?i)\b(https?:)?//[a-z0-9.-]+\.[a-z]{2,}", html)
    assert EM_DASH not in html
