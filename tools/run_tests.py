"""Headless test runner:  freecadcmd tools/run_tests.py   (run from the repo root)."""
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if "__file__" in globals() else os.getcwd()
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
import freecad  # FreeCAD's namespace package is already imported; extend it
if os.path.join(ROOT, "freecad") not in list(freecad.__path__):
    freecad.__path__.append(os.path.join(ROOT, "freecad"))
pattern = os.environ.get("G2F_TEST_PATTERN", "test_*.py")
suite = unittest.defaultTestLoader.discover(os.path.join(ROOT, "tests"), pattern=pattern, top_level_dir=ROOT)
result = unittest.TextTestRunner(verbosity=2).run(suite)
code = 0 if result.wasSuccessful() else 1
print("TESTS", "PASSED" if code == 0 else "FAILED")
sys.stdout.flush(); sys.stderr.flush(); os._exit(code)
