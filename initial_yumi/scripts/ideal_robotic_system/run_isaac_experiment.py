"""Isaac Sim entry point for the modularized pick/place experiment.

The Isaac-specific implementation remains in the proven controller during the
first migration step.  Its task sequencer is now supplied by this package.
"""

import importlib
from pathlib import Path
import sys


HERE = Path(__file__).resolve().parent
LEGACY_ADAPTER = HERE.parent / "final_autonomous_pick_place.py"
sys.dont_write_bytecode = True

cache_directory = HERE / "__pycache__"
if cache_directory.is_dir():
    for cache_file in cache_directory.glob("*.cpython-312.pyc"):
        if cache_file.parent == cache_directory:
            try:
                cache_file.unlink()
            except OSError:
                pass

# Isaac Sim keeps one Python interpreter for the UI session. Refresh project
# modules so bridge-driven development never runs stale model or adapter code.
for module_name in list(sys.modules):
    if module_name == "ideal_robotic_system" or module_name.startswith("ideal_robotic_system."):
        del sys.modules[module_name]
importlib.invalidate_caches()

namespace = {
    "__file__": str(LEGACY_ADAPTER),
    "__name__": "__ideal_robotic_system_isaac_experiment__",
}
code = compile(LEGACY_ADAPTER.read_text(encoding="utf-8"), str(LEGACY_ADAPTER), "exec")
exec(code, namespace, namespace)
