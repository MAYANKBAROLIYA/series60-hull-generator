"""Surface-versus-published-offsets and fairness measurements."""
import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from s60hull import hull, series60, offsets, bspline as bs
from s60hull.config import make_config

L, B, T = 121.92, 16.256, 6.5024          # 400 ft x B/T 2.5 reference proportions

def parent_deviation(cb, rake=None):
    """Fit the un-shifted parent at its own lengths; compare at all 25 x 8 published points."""
    e, p, r = series60.natural_lengths(cb, L)
    cfg = make_config(dict(LPP=L, B=B, T=T, D=1.5 * T, CB=cb, BOW_LENGTH=e, PARALLEL_BODY_LENGTH=p,
                           AFT_LENGTH=L - e - p, TOPSIDE_FLARE_DEG=0.0, STEM_RAKE=0.0075 * L,
                           KEEL_HALF_SIDING=0.01, FOREFOOT_RADIUS=0.0))
    s = hull.Surfacer(cfg)
    net = s.assemble(s.solve(series60.TargetHull(cfg)))
    data = offsets.PARENTS[cb]
    out = []
    for st, row in zip(offsets.STATIONS, data["offsets"]):
        x = L * (20 - st) / 20.0
        for j, zt in enumerate(offsets.LINES_Z_OVER_T):
            pub = row[j] * data["max_half_breadth"][j] * B / 2
            v = math.sqrt(zt * T / cfg["D"])
            u = hull.u_at_x(s.ku, s.kv, net, x, v)
            if u is None:
                continue
            got = bs.surface_point(s.ku, s.kv, net, u, v)[1]
            out.append((got - pub, st, zt))
    return out

def sign_changes(pts, tol):
    """Curvature reversals of a planar polyline; turns smaller than tol are ignored."""
    count, last = 0, 0
    for i in range(1, len(pts) - 1):
        ax, ay = pts[i][0] - pts[i-1][0], pts[i][1] - pts[i-1][1]
        bx, by = pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        if la < 1e-9 or lb < 1e-9:
            continue
        k = (ax * by - ay * bx) / (la * lb) / (0.5 * (la + lb))
        if abs(k) < tol:
            continue
        sgn = 1 if k > 0 else -1
        if last and sgn != last:
            count += 1
        last = sgn
    return count

def fairness(m):
    ku, kv, net = m.ku, m.kv, m.net
    wl, sec = {}, {}
    for z in (0.0, 0.075, 0.25, 0.5, 0.75, 1.0, 1.2):
        v = math.sqrt(z * m.cfg["T"] / m.cfg["D"])
        pts = [bs.surface_point(ku, kv, net, ku[-1] * i / 600.0, v)[:2] for i in range(601)]
        wl[z] = sign_changes(pts, 2e-3)
    for st in (0.5, 1, 2, 4, 6, 10, 14, 16, 18, 19, 19.5):
        x = m.cfg["LPP"] * (20 - st) / 20.0
        pts = []
        for i in range(121):
            u = hull.u_at_x(ku, kv, net, x, i / 120.0)
            if u is not None:
                p = bs.surface_point(ku, kv, net, u, i / 120.0)
                pts.append((p[1], p[2]))
        sec[st] = sign_changes(pts, 2e-2)
    min_y, min_xu = 1e9, 1e9
    for i in range(401):
        u = ku[0] + (ku[-1] - ku[0]) * (i + 0.5) / 401.0
        for k in range(61):
            S, Su, _ = bs.surface_derivs(ku, kv, net, u, k / 60.0)
            min_y, min_xu = min(min_y, S[1]), min(min_xu, Su[0])
    return {"waterline_reversals": wl, "section_reversals": sec, "min_interior_half_breadth": min_y,
            "min_dx_du": min_xu}

def summary(dev, below_t_only=False):
    d = [e for e in dev if not below_t_only or e[2] <= 1.0]
    rms = math.sqrt(sum(e[0] ** 2 for e in d) / len(d))
    worst = max(d, key=lambda e: abs(e[0]))
    return rms, worst, len(d)

if __name__ == "__main__":
    for cb in offsets.PARENT_CB:
        dev = parent_deviation(cb)
        for lbl, flag in (("to 1.0T", True), ("to 1.5T", False)):
            rms, w, n = summary(dev, flag)
            print("Cb %.2f %s: n=%d rms=%.4f m (%.2f%% of B/2)  max=%+.3f m at station %s, z/T=%s"
                  % (cb, lbl, n, rms, 200 * rms / B, w[0], w[1], w[2]))
    m = hull.build_model()
    f = fairness(m)
    for k, v in f.items():
        print(k, v)
