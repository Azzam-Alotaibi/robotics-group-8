"""Run using the Python interpreter Webots should use for the new controllers."""

from pathlib import Path
import sys
import numpy

root = Path(__file__).resolve().parents[1]
for controller in ("grid_localisation", "localisation_evaluator"):
    path = root / "controllers" / controller / "runtime.ini"
    path.write_text("[python]\nCOMMAND = " + sys.executable.replace("\\", "/") + "\n", encoding="utf-8")
print(f"Configured localisation controllers for Python {sys.version.split()[0]}, NumPy {numpy.__version__}")
