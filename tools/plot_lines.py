"""Lines plan (body, sheer/profile, half-breadth) drawn from the NURBS surface itself."""
import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from s60hull import hull, bspline as bs

def lines_plan(m, path, title):
    ku, kv, net, c = m.ku, m.kv, m.net, m.cfg
    L, T, D = c["LPP"], c["T"], c["D"]
    fig = plt.figure(figsize=(16, 13))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.5, 0.75, 0.85])
    ax = fig.add_subplot(gs[0])
    V = [i / 80 for i in range(81)]
    for k in range(21):
        x = L * k / 20
        for xx in ([x] if k not in (0, 20) else [x]) + ([L * .025, L * .975] if k == 0 else []):
            pts = []
            for v in V:
                u = hull.u_at_x(ku, kv, net, xx, v)
                if u is not None:
                    pts.append(bs.surface_point(ku, kv, net, u, v))
            sgn = 1 if xx >= 0.5 * L else -1
            ax.plot([sgn * p[1] for p in pts], [p[2] for p in pts], "k", lw=0.7)
    ax.plot([-c["B"]/2, c["B"]/2], [T, T], "b--", lw=0.6); ax.set_aspect("equal")
    ax.set_title("Body plan (aft body left, fore body right)")
    ax = fig.add_subplot(gs[1])
    U = [ku[-1] * 0 + ku[0] + (ku[-1] - ku[0]) * i / 500 for i in range(501)]
    for z in [0, .075*T, .25*T, .5*T, .75*T, T, 1.2*T, D]:
        v = math.sqrt(z / D)
        pts = [bs.surface_point(ku, kv, net, u, v) for u in U]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], "k", lw=0.7)
    ax.set_aspect("equal"); ax.set_title("Half-breadth plan (waterlines)")
    ax = fig.add_subplot(gs[2])
    for u in (ku[0], ku[-1]):
        pts = [bs.surface_point(ku, kv, net, u, v) for v in V]
        ax.plot([p[0] for p in pts], [p[2] for p in pts], "k", lw=1)
    for z in (0, T, D):
        v = math.sqrt(z / D)
        ax.plot([bs.surface_point(ku, kv, net, ku[0], v)[0], bs.surface_point(ku, kv, net, ku[-1], v)[0]], [z, z], "b" if z == T else "k", lw=0.7)
    for y in (1.0, 3.0, 5.0, 7.0, 8.5):          # buttocks
        pts = []
        for u in U:
            if bs.surface_point(ku, kv, net, u, 1.0)[1] < y or bs.surface_point(ku, kv, net, u, 0.0)[1] > y:
                continue
            lo, hi = 0.0, 1.0
            for _ in range(40):
                mid = (lo + hi) / 2
                if bs.surface_point(ku, kv, net, u, mid)[1] < y: lo = mid
                else: hi = mid
            p = bs.surface_point(ku, kv, net, u, lo); pts.append((p[0], p[2]))
        ax.plot([p[0] for p in pts], [p[1] for p in pts], ".", color="gray", ms=1.2)
    ax.set_aspect("equal"); ax.set_title("Profile with buttocks")
    fig.suptitle(title); fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "lines.png"
    m = hull.build_model()
    lines_plan(m, out, "Reference design: LPP 107.5 B 19.2 D 9.5 T 7.0 Cb %.4f" % m.hydro["cb"])
