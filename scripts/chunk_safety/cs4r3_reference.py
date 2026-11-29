"""Load the committed, pre-optimization geometry for offline A/B checks."""

from __future__ import annotations

import subprocess
import sys
import types

import cs03_common as C


def load_baseline_geometry():
    source = subprocess.check_output(
        ["git", "show", "HEAD:scripts/chunk_safety/cs3_geometry.py"],
        cwd=C.REPO, text=True)
    name = "cs3_geometry_cs4r3_baseline"
    module = types.ModuleType(name)
    sys.modules[name] = module
    exec(compile(source, name, "exec"), module.__dict__)
    return module
