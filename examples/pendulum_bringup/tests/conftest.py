"""Make the example importable as ``pendulum_bringup`` and the test shims as ``shims``, from any working directory."""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for path in (HERE.parents[1], HERE):  # examples/ (the package's parent) and tests/ (the shims)
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
