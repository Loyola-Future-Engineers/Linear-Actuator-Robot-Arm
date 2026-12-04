"""Host-compile firmware/arm_controller/arm_math.h and check it against the Python model."""
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from laalib.actuator import VARIANTS
from laalib.analysis import MICROSTEP, RING_TEETH, PULLEY_TEETH
from laalib.kinematics import MOUNT, T1_RANGE, T2_RANGE, elbow_length, ik, pose_allowed, shoulder_length, t2_min_table

ROOT = Path(__file__).resolve().parents[1]
HDR = ROOT / "firmware" / "arm_controller" / "arm_math.h"
SRC = r'''
#include <cstdio>
#include "arm_math.h"
using namespace arm;
int main() {
  for (double t = 10; t <= 95.001; t += 8.5) printf("S %.4f %.6f %.6f %ld\n", t, shoulderLength(t), shoulderAngle(shoulderLength(t)), shoulderSteps(t));
  for (double t = -140; t <= -29.999; t += 11) printf("E %.4f %.6f %.6f %ld\n", t, elbowLength(t), elbowAngle(elbowLength(t)), elbowSteps(t));
  for (double a = 5; a <= 100; a += 2.5) for (double b = -145; b <= -25; b += 2.5) printf("P %.2f %.2f %d\n", a, b, poseAllowed(a, b) ? 1 : 0);
  double pts[][2] = {{250, 200}, {300, 118}, {150, 300}, {120, 60}, {400, 118}};
  for (auto &p : pts) { double t1, t2; int ok = ik(p[0], p[1], t1, t2); printf("I %.1f %.1f %d %.6f %.6f\n", p[0], p[1], ok, ok ? t1 : 0, ok ? t2 : 0); }
  long d[3] = {1000, -400, 50}; double vm[3] = {1333, 1333, 445}, v[3]; syncSpeeds(d, vm, v); printf("V %.4f %.4f %.4f\n", v[0], v[1], v[2]);
  double am[3] = {3000, 3000, 890}, a[3]; syncAccels(v, am, a); printf("A %.4f %.4f %.4f\n", a[0], a[1], a[2]);
}
'''


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    if not shutil.which("g++"):
        pytest.skip("no g++")
    d = tmp_path_factory.mktemp("fw")
    (d / "t.cpp").write_text(SRC)
    subprocess.run(["g++", "-std=c++17", "-I", str(HDR.parent), str(d / "t.cpp"), "-o", str(d / "t"), "-lm"], check=True)
    return [l.split() for l in subprocess.run([str(d / "t")], capture_output=True, text=True, check=True).stdout.splitlines()]


def test_constants_match_python():
    s = HDR.read_text()
    num = lambda k: float(re.search(rf"\b{k} = (-?[\d.]+)", s).group(1))
    for k, v in (("G1X", MOUNT.G1[0]), ("G1Z", MOUNT.G1[1]), ("P1X", MOUNT.P1[0]), ("P1Z", MOUNT.P1[1]), ("G2X", MOUNT.G2[0]), ("G2Z", MOUNT.G2[1]),
                 ("P2X", MOUNT.P2[0]), ("P2Z", MOUNT.P2[1]), ("L_RETRACTED", VARIANTS["LA-80"].L_retracted), ("STROKE", VARIANTS["LA-80"].stroke),
                 ("STEPS_PER_MM", 200 * MICROSTEP / 2.0)):
        assert num(k) == pytest.approx(v), k
    assert f"* {RING_TEETH}.0 / {PULLEY_TEETH}.0" in s
    table = [float(x) for x in re.search(r"T2LIM\[N_T2LIM\] = \{([^}]*)\}", s).group(1).split(",")]
    assert table == pytest.approx(t2_min_table()[1])


def test_lengths_and_inverse(out):
    for r in out:
        if r[0] == "S":
            t = float(r[1]); assert float(r[2]) == pytest.approx(shoulder_length(MOUNT, t), abs=1e-6); assert float(r[3]) == pytest.approx(t, abs=1e-6)
            assert int(r[4]) == round((shoulder_length(MOUNT, t) - 189.0) * 200)
        if r[0] == "E":
            t = float(r[1]); assert float(r[2]) == pytest.approx(elbow_length(MOUNT, t), abs=1e-6); assert float(r[3]) == pytest.approx(t, abs=1e-6)


def test_firmware_limit_never_more_permissive(out):
    n_fw = n_py = 0
    for r in out:
        if r[0] == "P":
            a, b, ok = float(r[1]), float(r[2]), r[3] == "1"
            if ok:
                assert pose_allowed(a, b), (a, b)          # no false accepts
                n_fw += 1
            n_py += pose_allowed(a, b)
    assert n_fw > 0.85 * n_py                              # and not much more restrictive


def test_ik(out):
    for r in out:
        if r[0] == "I":
            py = ik(float(r[1]), float(r[2]))
            fw_ok = r[3] == "1"
            if fw_ok:
                assert py is not None and float(r[4]) == pytest.approx(py[0], abs=1e-6) and float(r[5]) == pytest.approx(py[1], abs=1e-6)


def test_sync_accels(out):
    v = [float(x) for x in next(r for r in out if r[0] == "V")[1:]]
    a = [float(x) for x in next(r for r in out if r[0] == "A")[1:]]
    ramps = [vi / ai for vi, ai in zip(v, a)]
    assert ramps == pytest.approx([ramps[0]] * 3)              # identical ramp times -> axes start and stop together
    assert all(ai <= am + 1e-6 for ai, am in zip(a, (3000, 3000, 890)))


def test_sync_speeds(out):
    v = [float(x) for x in next(r for r in out if r[0] == "V")[1:]]
    T = max(1000 / 1333, 400 / 1333, 50 / 445)
    assert v == pytest.approx([1000 / T, 400 / T, 50 / T])
