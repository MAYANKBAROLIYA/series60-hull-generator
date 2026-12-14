"""Executes tests/rhino_selftest.py against the stand-in. NOT a Rhino result."""
import os, runpy, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import fake_rhino
fake_rhino.install(verbose="-v" in sys.argv)
module = runpy.run_path(os.path.join(HERE, "rhino_selftest.py"))
# rhino_selftest purges s60hull on import; the stand-in modules above stay installed
os.environ["HOME"] = os.environ.get("S60_TMP", "/tmp")
failures = module["main"]()
print("\n".join(module["LINES"]))
sys.exit(1 if failures else 0)
