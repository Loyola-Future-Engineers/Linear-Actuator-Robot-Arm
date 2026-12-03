"""Regenerate every deliverable:  python tools/build.py"""
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from laalib.build import build_all   # noqa: E402

if __name__ == "__main__":
    t = time.time()
    act, alt, arm, summ, cost = build_all()
    rows = act + alt + arm
    print("invalid printable parts:", [r["file"] for r in rows if not (r["watertight"] and r["fits_250"])])
    print(cost)
    print(f"BUILD DONE {time.time() - t:.0f} s")
