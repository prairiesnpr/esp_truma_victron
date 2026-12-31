#!/usr/bin/env python3
"""Generate the embedded build version before every build, including incremental builds."""
import pathlib
import subprocess
import sys

root = pathlib.Path(sys.argv[1])
out = pathlib.Path(sys.argv[2])

def git(*args):
    try:
        return subprocess.check_output(["git", "-C", str(root), *args],
                                       stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return ""

short = git("rev-parse", "--short=7", "HEAD") or "unknown"
if short != "unknown" and git("status", "--porcelain", "--untracked-files=no"):
    short += "-dirty"
describe = git("describe", "--tags", "--always", "--abbrev=7", "--dirty") or short

def cstr(v):
    return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'

text = ("#pragma once\n"
        "#define DIAG_GIT_COMMIT " + cstr(short) + "\n"
        "#define DIAG_GIT_DESCRIBE " + cstr(describe) + "\n")
if not out.exists() or out.read_text() != text:
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text)
