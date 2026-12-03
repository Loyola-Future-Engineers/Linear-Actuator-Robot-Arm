"""2-D linear-elastic plane-stress FEA (scikit-fem) of one upper-arm side plate, the most heavily loaded printed part
of the arm.  This IS a finite-element analysis that was actually run; it is a simplified 2-D model (assumptions in
simulations/assumptions/fea_upper_arm_plate.md), not a 3-D analysis and not a physical test.

Load case "jam": the tool is blocked and BOTH actuators push (or pull) with their full motor-limited force at the
full-reach pose (theta1 = 10, theta2 = -30).  The shoulder and elbow bores are held (bearing seats), half of each
actuator force goes into each of the two plates.  All four push / pull combinations are run; the worst is reported.

Run:  python simulations/scripts/fea_upper_arm_plate.py   -> simulations/results/fea_upper_arm_plate.{png,json}
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import Delaunay
from shapely.geometry import Point, Polygon
from shapely.prepared import prep
from skfem import Basis, BilinearForm, ElementTriP1, ElementVector, MeshTri, condense, solve
from skfem.helpers import ddot, sym_grad, trace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from laalib.actuator import VARIANTS  # noqa: E402
from laalib.analysis import MICROSTEP, RPM_OP  # noqa: E402
from laalib.cadparts import ARM_Y, TOL  # noqa: E402
from laalib.kinematics import L1, MOUNT, actuator_pins, rot  # noqa: E402

E, NU = 2000.0, 0.38            # MPa, printed PETG (ASSUMED typical, 100 % perimeters in-plane)
SIGMA_ALLOW = 20.0              # MPa design allowable (PETG ~ 45 MPa UTS in-plane; derated for layer voids, creep)
T_PLATE = ARM_Y[1] - ARM_Y[0]
POSE = (10.0, -30.0)


def geometry():
    gx, gz = MOUNT.G2
    px, pz = MOUNT.P1
    pts = [(gx - 9, gz + 10), (gx - 10, -14), (L1 * 0.5, -30.0), (px + 10, pz - 10), (L1 + 12, -12), (L1 + 12, 12), (L1 * 0.5, 16.0), (0, 20)]
    shape = Polygon(pts).buffer(-5, join_style=1).buffer(5, join_style=1)
    holes = {"S": (0.0, 0.0, 11.0 + TOL["bearing"] / 2), "E": (L1, 0.0, 11.0 + TOL["bearing"] / 2),
             "P1": (px, pz, 3.0 + TOL["pin"]), "G2": (gx, gz, 3.0 + TOL["pin"])}
    for x, z, r in holes.values():
        shape = shape.difference(Point(x, z).buffer(r, quad_segs=24))
    for x in (60.0, 115.0):
        shape = shape.difference(Point(x, -4.0).buffer(8.0, quad_segs=24))
    return shape, holes


def mesh(shape, h=1.2):
    minx, miny, maxx, maxy = shape.bounds
    xs, ys = np.meshgrid(np.arange(minx, maxx + h, h), np.arange(miny, maxy + h, h))
    pts = np.c_[xs.ravel(), ys.ravel()]
    P = prep(shape.buffer(-h * 0.3))
    pts = pts[[P.contains(Point(p)) for p in pts]]
    bnd = []
    for ring in [shape.exterior] + list(shape.interiors):
        n = max(int(ring.length / (h * 0.6)), 12)
        bnd += [ring.interpolate(t, normalized=True).coords[0] for t in np.linspace(0, 1, n, endpoint=False)]
    pts = np.vstack([pts, np.array(bnd)])
    tri = Delaunay(pts)
    Ps = prep(shape)
    t = tri.simplices[[Ps.contains(Point(pts[s].mean(0))) for s in tri.simplices]]
    used = np.unique(t)
    remap = -np.ones(len(pts), int)
    remap[used] = np.arange(len(used))
    return MeshTri(pts[used].T, remap[t].T)


def loads():
    """Actuator force directions in the upper-arm frame at the pose; magnitude = motor-limited force at RPM_OP."""
    from laalib.actuator import Actuator
    F = Actuator(VARIANTS[MOUNT.shoulder].stroke, microstep=MICROSTEP).force(RPM_OP)
    t1, t2 = POSE
    G1, P1, G2, P2 = actuator_pins(t1, t2)
    a = -math.radians(t1)
    u_sh = rot((P1 - G1) / np.linalg.norm(P1 - G1), a)       # push on P1 (away from G1), arm frame
    u_el = rot((G2 - P2) / np.linalg.norm(G2 - P2), a)       # push on G2 (away from P2): the reaction of a pushing elbow actuator
    return F, u_sh, u_el


def solve_case(m, basis, K, holes, f_sh, f_el):
    p = m.p
    nd = basis.nodal_dofs
    f = np.zeros(basis.N)

    def ring(name, half=None):
        x, z, r = holes[name]
        idx = np.where(np.abs(np.hypot(p[0] - x, p[1] - z) - r) < 0.05)[0]
        if half is not None:            # a pin bears on the half of the bore facing the load
            idx = idx[((p[0, idx] - x) * half[0] + (p[1, idx] - z) * half[1]) > 0]
        return idx

    i1 = ring("P1", -f_sh)               # load pushes the pin against the far side: nodes on the side opposite the force
    i2 = ring("G2", -f_el)
    for idx, F in ((i1, f_sh), (i2, f_el)):
        f[nd[0, idx]] += F[0] / len(idx)
        f[nd[1, idx]] += F[1] / len(idx)
    fixed = np.concatenate([ring("S"), ring("E")])
    D = np.concatenate([nd[0, fixed], nd[1, fixed]])
    u = solve(*condense(K, f, D=D))
    return u, fixed, np.concatenate([i1, i2])


def stresses(m, u, nd, lam, mu):
    p, t = m.p, m.t
    ux, uz = u[nd[0]], u[nd[1]]
    vm = np.zeros(t.shape[1])
    for e in range(t.shape[1]):
        xy = p[:, t[:, e]]
        inv = np.linalg.inv(np.array([[1, *xy[:, 0]], [1, *xy[:, 1]], [1, *xy[:, 2]]]))
        dN = inv[1:, :]
        exx = dN[0] @ ux[t[:, e]]; ezz = dN[1] @ uz[t[:, e]]; gxz = dN[1] @ ux[t[:, e]] + dN[0] @ uz[t[:, e]]
        sxx = lam * (exx + ezz) + 2 * mu * exx; szz = lam * (exx + ezz) + 2 * mu * ezz; txz = mu * gxz
        vm[e] = math.sqrt(sxx ** 2 - sxx * szz + szz ** 2 + 3 * txz ** 2)
    return vm, ux, uz


def run(out_dir=ROOT / "simulations" / "results"):
    out_dir.mkdir(parents=True, exist_ok=True)
    shape, holes = geometry()
    m = mesh(shape)
    basis = Basis(m, ElementVector(ElementTriP1()))
    lam = E * NU / (1 - NU ** 2)
    mu = E / (2 * (1 + NU))

    @BilinearForm
    def stiff(u, v, wp):
        eu, ev = sym_grad(u), sym_grad(v)
        return T_PLATE * (lam * trace(eu) * trace(ev) + 2 * mu * ddot(eu, ev))

    K = stiff.assemble(basis)
    F, u_sh, u_el = loads()
    cases = []
    for s1 in (1, -1):
        for s2 in (1, -1):
            f_sh, f_el = s1 * F / 2 * u_sh, s2 * F / 2 * u_el
            u, fixed, loaded = solve_case(m, basis, K, holes, f_sh, f_el)
            vm, ux, uz = stresses(m, u, basis.nodal_dofs, lam, mu)
            near = np.isin(m.t, np.concatenate([fixed, loaded])).any(axis=0)
            cases.append(dict(sh="push" if s1 > 0 else "pull", el="push" if s2 > 0 else "pull", vm=vm, ux=ux, uz=uz, near=near,
                              vm_max=float(vm[~near].max()), vm_all=float(vm.max()), disp=float(np.hypot(ux, uz).max())))
    w = max(cases, key=lambda c: c["vm_max"])
    res = dict(model="2-D plane stress, linear elastic, CST elements (scikit-fem); one plate, thickness %.1f mm" % T_PLATE,
               nodes=int(m.p.shape[1]), elements=int(m.t.shape[1]), E_MPa=E, nu=NU, pose_deg=POSE, actuator_force_N=round(F, 1),
               force_per_plate_N=round(F / 2, 1), cases={f"shoulder {c['sh']}, elbow {c['el']}": dict(max_von_mises_MPa=round(c["vm_max"], 2),
               incl_supports_MPa=round(c["vm_all"], 2), max_disp_mm=round(c["disp"], 4)) for c in cases},
               worst_case=f"shoulder {w['sh']}, elbow {w['el']}", max_von_mises_MPa=round(w["vm_max"], 2), max_displacement_mm=round(w["disp"], 4),
               allowable_MPa=SIGMA_ALLOW, safety_factor=round(SIGMA_ALLOW / w["vm_max"], 1),
               note="stresses in elements touching the idealised supports / load nodes excluded (singular); bearing stress at the 6 mm pin bores checked by hand in the report")
    (out_dir / "fea_upper_arm_plate.json").write_text(json.dumps(res, indent=1))
    p, t = m.p, m.t
    fig, axs = plt.subplots(2, 1, figsize=(11, 7.5), dpi=130)
    sc = 50.0
    tp = axs[0].tripcolor(p[0] + sc * w["ux"], p[1] + sc * w["uz"], t.T, facecolors=w["vm"], cmap="viridis", vmax=np.percentile(w["vm"][~w["near"]], 99.5))
    fig.colorbar(tp, ax=axs[0], label="von Mises (MPa)", shrink=0.9)
    axs[0].set_aspect("equal"); axs[0].set_title(f"worst case ({res['worst_case']}): von Mises, deformation x{sc:.0f}", fontsize=9, loc="left")
    axs[1].triplot(p[0], p[1], t.T, lw=0.12, color="#666")
    for k, (x, z, r) in holes.items():
        axs[1].text(x, z + r + 3, k, ha="center", fontsize=8)
    axs[1].set_aspect("equal"); axs[1].set_title(f"mesh {res['nodes']} nodes / {res['elements']} elements; S and E bores fixed; "
                                                 f"{F / 2:.0f} N at P1 and G2 (per plate)", fontsize=9, loc="left")
    fig.suptitle(f"Upper-arm plate FEA (2-D plane stress, jam case): max {w['vm_max']:.2f} MPa, SF {res['safety_factor']} vs {SIGMA_ALLOW:.0f} MPa",
                 x=0.02, ha="left", fontsize=11, weight="bold")
    fig.tight_layout(); fig.savefig(out_dir / "fea_upper_arm_plate.png", facecolor="white"); plt.close(fig)
    return res


if __name__ == "__main__":
    r = run()
    print(json.dumps({k: v for k, v in r.items() if k != "cases"}, indent=1)); print(json.dumps(r["cases"], indent=1))
