"""Executable scripts must be recorded as executable (100755) in git.

This clone runs on Windows with core.filemode=false, where ``git add`` records new files as
100644; roslaunch / rosrun then fail on a fresh Linux checkout (the Orin, a teammate's PC).
Fix with ``git update-index --chmod=+x <file>``. Files that are not in the index yet, and
checkouts without git (e.g. the deployed copy on the robot), are skipped.
"""
import os
import subprocess

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def _index_modes():
    try:
        out = subprocess.check_output(["git", "ls-files", "-s", "--", "scripts"], cwd=REPO,
                                      stderr=subprocess.DEVNULL)
    except (OSError, subprocess.CalledProcessError):
        return None
    modes = {}
    for line in out.decode("utf-8", "replace").splitlines():
        meta, _, path = line.partition("\t")
        modes[path] = meta.split()[0]
    return modes


def _shebang_scripts():
    d = os.path.join(REPO, "scripts")
    out = []
    for name in sorted(os.listdir(d)):
        if not (name.endswith(".py") or name.endswith(".sh")):
            continue
        with open(os.path.join(d, name), "rb") as fh:
            if fh.read(2) == b"#!":
                out.append("scripts/" + name)
    return out


def test_scripts_with_shebang_are_executable_in_git():
    modes = _index_modes()
    if modes is None:
        pytest.skip("not a git checkout")
    bad = [p for p in _shebang_scripts() if p in modes and modes[p] != "100755"]
    assert not bad, "not executable in git (git update-index --chmod=+x): %s" % bad
