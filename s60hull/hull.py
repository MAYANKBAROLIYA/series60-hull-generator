# -*- coding: utf-8 -*-
"""Fairs the target hull into ONE cubic NURBS surface per side and derives everything else
(hydrostatics, closure boundaries) from that surface. Pure Python; no CAD dependency.

Surface S(u, v): u stern -> stem (u = x in metres over the parallel body),
                 v flat-of-bottom edge -> deck, with z = D v^2 exactly.
"""

import math

from . import bspline as bs
from . import series60
from .config import ConfigError, make_config


class HullError(RuntimeError):
    pass


def _cosine_breaks(a, b, n, fine_at):
    """n spans on [a, b], finer toward one end (partial cosine clustering)."""
    out = []
    for i in range(n + 1):
        t = i / float(n)
        if fine_at == "start":
            c = 1.0 - math.cos(0.5 * math.pi * t)
        else:
            c = math.sin(0.5 * math.pi * t)
        out.append(a + (b - a) * (0.45 * t + 0.55 * c))
    out[0], out[-1] = a, b
    return out


def _pava(values, lo, hi, increasing):
    """Isotonic regression (least change that makes a control row monotone)."""
    seq = list(values[lo:hi + 1])
    if not increasing:
        seq.reverse()
    blocks = []
    for v in seq:
        blocks.append([v, 1])
        while len(blocks) > 1 and blocks[-2][0] > blocks[-1][0]:
            v2, n2 = blocks.pop()
            v1, n1 = blocks.pop()
            blocks.append([(v1 * n1 + v2 * n2) / (n1 + n2), n1 + n2])
    out = []
    for v, n in blocks:
        out.extend([v] * n)
    if not increasing:
        out.reverse()
    values[lo:hi + 1] = out


class Surfacer(object):
    """Holds the parameterisation and x/z control nets, which do not depend on the Cb solve."""

    def __init__(self, cfg):
        self.cfg = cfg
        L, D = cfg["LPP"], cfg["D"]
        LA, LM = cfg["AFT_LENGTH"], cfg["PARALLEL_BODY_LENGTH"]
        self.has_mid = LM > 0.02 * L
        self.shoulder_aft = LA
        self.shoulder_fwd = LA + LM if self.has_mid else LA
        if not self.has_mid:
            self.shoulder_aft = self.shoulder_fwd = LA + 0.5 * LM
        breaks = _cosine_breaks(0.0, self.shoulder_aft, cfg["CONTROL_SPANS_RUN"], "start")
        if self.has_mid:
            n = cfg["CONTROL_SPANS_MID"]
            breaks += [self.shoulder_aft + (self.shoulder_fwd - self.shoulder_aft) * i / float(n)
                       for i in range(1, n + 1)]
        breaks += _cosine_breaks(self.shoulder_fwd, L, cfg["CONTROL_SPANS_ENTRANCE"], "end")[1:]
        self.ku = bs.clamped_knots(breaks)
        self.nu = len(self.ku) - 4
        nv = cfg["CONTROL_POINTS_V"]
        self.kv = bs.clamped_knots([i / float(nv - 3) for i in range(nv - 2)])
        self.nv = nv
        # exact B-spline coefficients of v^2, so z = D v^2 and dz/dv = 0 at the keel
        t = self.kv
        self.zc = [D * (t[j + 1] * t[j + 2] + t[j + 1] * t[j + 3] + t[j + 2] * t[j + 3]) / 3.0
                   for j in range(nv)]
        self.zc[-1] = D
        # PMB: every basis function that is non-zero inside the parallel body
        self.mid_rows = []
        if self.has_mid:
            a = next(i for i, k in enumerate(self.ku) if abs(k - self.shoulder_aft) < 1e-9)
            n = cfg["CONTROL_SPANS_MID"]
            self.mid_rows = list(range(a - 3, a + n))
        self.xnet = self._build_x()
        self._prepare_samples()

    # ---- x control net ------------------------------------------------------------
    def _fit_profile(self, func):
        """1-D faired fit of an end contour x(z(v)) with exact end values."""
        D, n = self.cfg["D"], self.nv
        samples = []
        for i in range(241):
            v = i / 240.0
            samples.append((v, func(D * v * v)))
        A = [dict() for _ in range(n)]
        b = [0.0] * n
        for v, val in samples:
            first, N = bs.basis(self.kv, n, v)
            for r in range(4):
                b[first + r] += N[r] * val
                for s in range(r + 1):
                    A[first + r][first + s] = A[first + r].get(first + s, 0.0) + N[r] * N[s]
        for i in range(1, n - 1):
            _add_penalty(A, [(i - 1, 1.0), (i, -2.0), (i + 1, 1.0)], 2.0e-3)
        for idx, val in ((0, func(0.0)), (n - 1, func(D))):
            A[idx][idx] += 1.0e7
            b[idx] += 1.0e7 * val
        # the contour must pass through the perpendicular point at the design waterline
        T = self.cfg["T"]
        first, N = bs.basis(self.kv, n, math.sqrt(T / D))
        val = func(T)
        for r in range(4):
            b[first + r] += 1.0e7 * N[r] * val
            for s in range(r + 1):
                A[first + r][first + s] = A[first + r].get(first + s, 0.0) + 1.0e7 * N[r] * N[s]
        return bs.solve_spd_banded(A, b)

    def _build_x(self):
        cfg = self.cfg
        L = cfg["LPP"]
        tgt = series60.TargetHull(cfg, parent=series60.ParentForm(cfg["CB"]))
        g = bs.greville(self.ku)
        stem = self._fit_profile(tgt.stem_x)
        stern = self._fit_profile(tgt.stern_x)
        self.stem_ctrl, self.stern_ctrl = stem, stern
        bow_blend = max(0.12 * L, 8.0 * max(abs(c - L) for c in stem))
        aft_blend = max(0.12 * L, 6.0 * max(abs(c) for c in stern))
        net = []
        for i, gi in enumerate(g):
            bb = max(0.0, (gi - (L - bow_blend)) / bow_blend) ** 2
            ba = max(0.0, (aft_blend - gi) / aft_blend) ** 2
            net.append([gi + bb * (stem[j] - L) + ba * stern[j] for j in range(self.nv)])
        # cruiser counter: collapsing dx/du at u = 0 makes the tangent normal to the centreplane
        for j in range(self.nv):
            v_z = self.zc[j]
            r = tgt.round_end_factor(v_z)
            net[1][j] = net[0][j] + (1.0 - r) * (net[1][j] - net[0][j])
        return net

    # ---- fitting samples and constant matrix -----------------------------------------
    def _prepare_samples(self):
        cfg = self.cfg
        D, L = cfg["D"], cfg["LPP"]
        nu_s, nv_s = cfg["LONGITUDINAL_SAMPLES"], cfg["VERTICAL_SAMPLES"]
        breaks = sorted(set(self.ku))
        per = max(3, int(round(nu_s / float(len(breaks) - 1))))
        us = [0.0]
        for a, b in zip(breaks[:-1], breaks[1:]):
            us.extend(a + (b - a) * (k + 1) / float(per) for k in range(per))
        us[-1] = L
        vs = [i / float(nv_s - 1) for i in range(nv_s)]
        self.us, self.vs = us, vs
        self.bu = [bs.basis(self.ku, self.nu, u) for u in us]
        self.bv = [bs.basis(self.kv, self.nv, v) for v in vs]
        self.sample_xz = []
        for iu, (i0, Nu) in enumerate(self.bu):
            for iv, (j0, Nv) in enumerate(self.bv):
                x = sum(Nu[a] * Nv[b] * self.xnet[i0 + a][j0 + b] for a in range(4) for b in range(4))
                self.sample_xz.append((x, D * vs[iv] ** 2))
        # tensor-product normal equations: (Bu'Bu) x (Bv'Bv)
        nu, nv = self.nu, self.nv
        Gu = [[0.0] * 4 for _ in range(nu)]
        for i0, Nu in self.bu:
            for a in range(4):
                for c in range(a + 1):
                    Gu[i0 + a][a - c] += Nu[a] * Nu[c]
        Gv = {}
        for j0, Nv in self.bv:
            for b in range(4):
                for d in range(4):
                    Gv[(j0 + b, j0 + d)] = Gv.get((j0 + b, j0 + d), 0.0) + Nv[b] * Nv[d]
        A = [dict() for _ in range(nu * nv)]
        for i in range(nu):
            for off in range(min(3, i) + 1):
                gu = Gu[i][off]
                for (j, l), gv in Gv.items():
                    r, c = i * nv + j, (i - off) * nv + l
                    if c <= r:
                        A[r][c] = A[r].get(c, 0.0) + gu * gv
        lam = cfg["FAIRING_WEIGHT"] * len(us) * len(vs) / float(nu)
        g = bs.greville(self.ku)
        mean_h = L / float(nu)
        for i in range(1, nu - 1):
            h0, h1 = g[i] - g[i - 1], g[i + 1] - g[i]
            s = 2.0 * mean_h * mean_h / (h0 + h1)
            stencil = (s / h0, -s / h0 - s / h1, s / h1)
            for j in range(nv):
                _add_penalty(A, [((i + k - 1) * nv + j, stencil[k]) for k in range(3)], lam)
        for i in range(nu):
            for j in range(1, nv - 1):
                _add_penalty(A, [(i * nv + j - 1, 1.0), (i * nv + j, -2.0), (i * nv + j + 1, 1.0)], 0.1 * lam)
        self.A = A

    # ---- y control net ------------------------------------------------------------
    def midship_controls(self, tgt):
        """Faired midship section; its control values bound every other section."""
        n, D, half_b = self.nv, self.cfg["D"], 0.5 * self.cfg["B"]
        xm = 0.5 * (self.shoulder_aft + self.shoulder_fwd)
        A = [dict() for _ in range(n)]
        b = [0.0] * n
        for k in range(401):
            v = k / 400.0
            val = tgt.half_breadth(xm, D * v * v) if self.has_mid else \
                tgt.parent.fraction("mid", 1.0, D * v * v / tgt.T) * half_b
            first, N = bs.basis(self.kv, n, v)
            for r in range(4):
                b[first + r] += N[r] * val
                for s in range(r + 1):
                    A[first + r][first + s] = A[first + r].get(first + s, 0.0) + N[r] * N[s]
        for i in range(1, n - 1):
            _add_penalty(A, [(i - 1, 1.0), (i, -2.0), (i + 1, 1.0)], 1.0e-4)
        A[0][0] += 1.0e7
        b[0] += 1.0e7 * tgt.parent.fraction("mid", 1.0, 0.0) * half_b
        c = bs.solve_spd_banded(A, b)
        c = [min(half_b, v) for v in c]
        _pava(c, 0, n - 1, True)
        # the upper part of the Series 60 midship is a vertical wall at exactly B/2
        for j in range(n):
            if c[j] > half_b * 0.999 or self.zc[j] >= self.cfg["T"] * 0.6:
                c[j] = half_b
        return c

    def solve(self, tgt):
        nu, nv = self.nu, self.nv
        half_b = 0.5 * self.cfg["B"]
        siding = self.cfg["KEEL_HALF_SIDING"]
        rhs = [0.0] * (nu * nv)
        k = 0
        n_vs = len(self.vs)
        values = [tgt.half_breadth(x, z) for x, z in self.sample_xz]
        for iu, (i0, Nu) in enumerate(self.bu):
            for iv, (j0, Nv) in enumerate(self.bv):
                val = values[iu * n_vs + iv]
                for a in range(4):
                    base = (i0 + a) * nv
                    for b in range(4):
                        rhs[base + j0 + b] += Nu[a] * Nv[b] * val
        mid = self.midship_controls(tgt)
        fixed = {}
        for i in self.mid_rows:
            for j in range(nv):
                fixed[i * nv + j] = mid[j]
        for j in range(nv):
            fixed[(nu - 1) * nv + j] = 0.0                    # stem on the centreplane
            if self.cfg["STERN_TYPE"] == "cruiser":
                fixed[j] = 0.0                                # counter closes on the centreplane

        def bounds(i, j):
            # strictly positive inside the hull, so port and starboard never touch there
            if i >= nu - 4:
                lo = 0.002
            elif i <= 3:
                lo = siding
            else:
                lo = 0.002
            return lo, mid[j]

        for _pass in range(12):
            free = [r for r in range(nu * nv) if r not in fixed]
            index = dict((r, n) for n, r in enumerate(free))
            M = [dict() for _ in free]
            f = [rhs[r] for r in free]
            for r in range(nu * nv):
                for c, a in self.A[r].items():
                    ir, ic = index.get(r), index.get(c)
                    if ir is not None and ic is not None:
                        M[ir][ic] = a
                    elif ir is not None:
                        f[ir] -= a * fixed[c]
                    elif ic is not None:
                        f[ic] -= a * fixed[r]
            sol = bs.solve_spd_banded(M, f)
            full = [0.0] * (nu * nv)
            for r, val in fixed.items():
                full[r] = val
            for r, val in zip(free, sol):
                full[r] = val
            added = 0
            for r in free:
                i, j = divmod(r, nv)
                lo, hi = bounds(i, j)
                if full[r] < lo - 1e-4:
                    fixed[r] = lo
                    added += 1
                elif full[r] > hi + 1e-4:
                    fixed[r] = hi
                    added += 1
            if not added:
                break
        net = [[full[i * nv + j] for j in range(nv)] for i in range(nu)]
        self._fair_constraints(net, mid, bounds)
        return net

    def _fair_constraints(self, net, mid, bounds):
        """Monotone control polygons: by the variation-diminishing property the surface then
        has no humps along waterlines and no tumblehome in sections."""
        nu, nv = self.nu, self.nv
        monotone = self.cfg["BOW_TYPE"] == "conventional"
        first_mid = self.mid_rows[0] if self.mid_rows else max(i for i, g in enumerate(bs.greville(self.ku)) if g <= self.shoulder_aft)
        last_mid = self.mid_rows[-1] if self.mid_rows else first_mid + 1
        start = 1 if self.cfg["STERN_TYPE"] == "cruiser" else 0
        for _ in range(3):
            if monotone:
                for j in range(nv):
                    row = [net[i][j] for i in range(nu)]
                    _pava(row, start, first_mid, True)
                    _pava(row, last_mid, nu - 1, False)
                    for i in range(nu):
                        net[i][j] = row[i]
            for i in range(nu):
                col = list(net[i])
                if monotone:
                    _pava(col, 0, nv - 1, True)
                net[i] = col
            for i in range(nu):
                if i == nu - 1 or (start and i == 0):
                    net[i] = [0.0] * nv
                    continue
                for j in range(nv):
                    lo, hi = bounds(i, j)
                    net[i][j] = min(hi, max(lo, net[i][j]))
                # keep d/dv non-zero on the keel so the bilge leaves the flat bottom tangentially
                if i < nu - 2 and net[i][1] < net[i][0] + 0.004:
                    net[i][1] = min(mid[1], net[i][0] + 0.004)
        for i in self.mid_rows:
            net[i] = list(mid)

    def assemble(self, ynet):
        return [[(self.xnet[i][j], ynet[i][j], self.zc[j]) for j in range(self.nv)]
                for i in range(self.nu)]


def _add_penalty(A, stencil, weight):
    for r, a in stencil:
        for c, b in stencil:
            if c <= r:
                A[r][c] = A[r].get(c, 0.0) + weight * a * b


# =============================================================================================
# Hydrostatics, evaluated on the NURBS surface itself
# =============================================================================================

def hydrostatics(ku, kv, net, draught, D, lpp, B, wetted=True):
    """Exact Gauss integration of the starboard surface (mirrored) below z = draught.
    Works because z depends on v only for the generated surface."""
    vt = math.sqrt(max(0.0, min(1.0, draught / D)))
    umin, umax = ku[0], ku[-1]
    upts = bs.gauss_points(ku, umin, umax, 5)
    vpts = bs.gauss_points(kv, 0.0, vt, 5)
    vol = mx = mz = area = 0.0
    for u, wu in upts:
        for v, wv in vpts:
            S, Su, Sv = bs.surface_derivs(ku, kv, net, u, v)
            dv = 2.0 * S[1] * Su[0] * Sv[2] * wu * wv
            vol += dv
            mx += dv * S[0]
            mz += dv * S[2]
            if wetted:
                nx = Su[1] * Sv[2] - Su[2] * Sv[1]
                ny = Su[2] * Sv[0] - Su[0] * Sv[2]
                nz = Su[0] * Sv[1] - Su[1] * Sv[0]
                area += 2.0 * math.sqrt(nx * nx + ny * ny + nz * nz) * wu * wv
    awp = m1 = it = il = bottom = 0.0
    for u, wu in upts:
        S, Su, _ = bs.surface_derivs(ku, kv, net, u, vt)
        da = 2.0 * S[1] * Su[0] * wu
        awp += da
        m1 += da * S[0]
        it += (2.0 / 3.0) * S[1] ** 3 * Su[0] * wu
        il += da * S[0] ** 2
        S0, S0u, _ = bs.surface_derivs(ku, kv, net, u, 0.0)
        bottom += 2.0 * S0[1] * S0u[0] * wu
    lcf = m1 / awp
    result = {
        "volume": vol,
        "cb": vol / (lpp * B * draught),
        "lcb_from_ap": mx / vol,
        "lcb_percent": 100.0 * (mx / vol - 0.5 * lpp) / lpp,
        "kb": mz / vol,
        "waterplane_area": awp,
        "cwp": awp / (lpp * B),
        "lcf_from_ap": lcf,
        "bmt": it / vol,
        "bml": (il - awp * lcf * lcf) / vol,
        "flat_of_bottom_area": bottom,
    }
    if wetted:
        transom = 0.0
        for v, wv in vpts:
            S, _, Sv = bs.surface_derivs(ku, kv, net, umin, v)
            transom += 2.0 * S[1] * Sv[2] * wv
        result["transom_immersed_area"] = transom
        result["wetted_surface"] = area + bottom
    return result


def section_area(ku, kv, net, x, draught, D):
    """Area of the transverse section of the NURBS hull at x (both sides), below draught."""
    vt = math.sqrt(draught / D)
    total = 0.0
    for v, wv in bs.gauss_points(kv, 0.0, vt, 5):
        u = u_at_x(ku, kv, net, x, v)
        if u is None:
            continue
        S, _, Sv = bs.surface_derivs(ku, kv, net, u, v)
        total += 2.0 * S[1] * Sv[2] * wv
    return total


def u_at_x(ku, kv, net, x, v):
    lo, hi = ku[0], ku[-1]
    if not bs.surface_point(ku, kv, net, lo, v)[0] - 1e-9 <= x <= bs.surface_point(ku, kv, net, hi, v)[0] + 1e-9:
        return None
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if bs.surface_point(ku, kv, net, mid, v)[0] < x:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


# =============================================================================================
# Model construction
# =============================================================================================

class HullModel(object):
    def __init__(self, cfg, surfacer, target, net, history):
        self.cfg = cfg
        self.surfacer = surfacer
        self.target = target
        self.ku, self.kv = surfacer.ku, surfacer.kv
        self.net = net                      # starboard shell, y stored POSITIVE, x from AP
        self.history = history
        self.hydro = hydrostatics(self.ku, self.kv, net, cfg["T"], cfg["D"], cfg["LPP"], cfg["B"])
        xm = 0.5 * (surfacer.shoulder_aft + surfacer.shoulder_fwd)
        am = section_area(self.ku, self.kv, net, xm, cfg["T"], cfg["D"])
        self.hydro["midship_area"] = am
        self.hydro["cm"] = am / (cfg["B"] * cfg["T"])
        self.hydro["cp"] = self.hydro["volume"] / (am * cfg["LPP"])
        self.target_volume = cfg["CB"] * cfg["LPP"] * cfg["B"] * cfg["T"]
        self.volume_error = self.hydro["volume"] - self.target_volume

    # ---- output geometry in the delivery frame ---------------------------------------
    def world_net(self, side=-1):
        """Origin midship on baseline, X forward, Y port (+), Z up. side=-1 is starboard."""
        half_l = 0.5 * self.cfg["LPP"]
        return [[(p[0] - half_l, side * p[1], p[2]) for p in row] for row in self.net]

    def shell_pieces(self):
        """[(name, knots_u, starboard world net)] - split only by exact knot insertion."""
        net = self.world_net(-1)
        ku = self.ku
        if not self.cfg["SPLIT_SHELL_AT_SHOULDERS"]:
            return [("Shell", ku, net)]
        s = self.surfacer
        if s.has_mid:
            (k1, n1), (kr, nr) = bs.split_surface_u(ku, net, s.shoulder_aft)
            (k2, n2), (k3, n3) = bs.split_surface_u(kr, nr, s.shoulder_fwd)
            return [("Aft", k1, n1), ("ParallelBody", k2, n2), ("Bow", k3, n3)]
        (k1, n1), (k2, n2) = bs.split_surface_u(ku, net, s.shoulder_aft)
        return [("Aft", k1, n1), ("Bow", k2, n2)]

    def principal_dimensions(self):
        xs = [p[0] for row in self.net for p in row]
        deck_x = [bs.surface_point(self.ku, self.kv, self.net, u, 1.0)[0] for u in (self.ku[0], self.ku[-1])]
        ys = max(p[1] for row in self.net for p in row)
        return {"loa": max(deck_x[1], max(xs)) - min(xs), "breadth": 2.0 * ys,
                "depth": self.net[0][-1][2], "lpp": self.cfg["LPP"], "draught": self.cfg["T"]}


def build_model(overrides=None, log=None):
    """Fit the surface and solve the station shift so that the SURFACE has the requested CB."""
    cfg = make_config(overrides)
    log = log or (lambda msg: None)
    surfacer = Surfacer(cfg)
    parent = series60.ParentForm(cfg["CB"])
    L, B, D, T = cfg["LPP"], cfg["B"], cfg["D"], cfg["T"]
    limit = cfg["MAX_STATION_SHIFT"]
    history = []

    def evaluate(cr, ce):
        tgt = series60.TargetHull(cfg, cr, ce, parent=parent)
        net = surfacer.assemble(surfacer.solve(tgt))
        h = hydrostatics(surfacer.ku, surfacer.kv, net, T, D, L, B, wetted=False)
        history.append((cr, ce, h["cb"], h["lcb_percent"]))
        log("  station shift run=%+.4f entrance=%+.4f -> surface Cb=%.5f LCB=%+.3f%%"
            % (cr, ce, h["cb"], h["lcb_percent"]))
        return tgt, net, h

    target_cb, target_lcb = cfg["CB"], cfg["TARGET_LCB_PERCENT"]
    tgt, net, h = evaluate(0.0, 0.0)
    raw_cb = h["cb"]
    if target_lcb is None:
        c_prev, cb_prev = 0.0, h["cb"]
        c = max(-limit, min(limit, (target_cb - h["cb"]) / 0.06))
        for _ in range(10):
            if abs(h["cb"] - target_cb) <= 0.2 * cfg["CB_TOLERANCE"]:
                break
            tgt, net, h = evaluate(c, c)
            slope = (h["cb"] - cb_prev) / (c - c_prev) if abs(c - c_prev) > 1e-9 else 0.06
            c_prev, cb_prev = c, h["cb"]
            nxt = c + (target_cb - h["cb"]) / slope if abs(slope) > 1e-6 else c
            nxt = max(-limit, min(limit, nxt))
            if abs(nxt - c) < 1e-7:
                break
            c = nxt
    else:
        c = [0.0, 0.0]
        for _ in range(8):
            f0 = (h["cb"] - target_cb, h["lcb_percent"] - target_lcb)
            if abs(f0[0]) <= 0.2 * cfg["CB_TOLERANCE"] and abs(f0[1]) < 0.02:
                break
            J = []
            for k in range(2):
                trial = list(c)
                trial[k] += 0.03
                _, _, ht = evaluate(*trial)
                J.append(((ht["cb"] - h["cb"]) / 0.03, (ht["lcb_percent"] - h["lcb_percent"]) / 0.03))
            det = J[0][0] * J[1][1] - J[1][0] * J[0][1]
            if abs(det) < 1e-12:
                break
            d0 = (-f0[0] * J[1][1] + f0[1] * J[1][0]) / det
            d1 = (-f0[1] * J[0][0] + f0[0] * J[0][1]) / det
            c = [max(-limit, min(limit, c[0] + d0)), max(-limit, min(limit, c[1] + d1))]
            tgt, net, h = evaluate(*c)

    problems = []
    if abs(h["cb"] - target_cb) > cfg["CB_TOLERANCE"]:
        problems.append("Cb %.5f requested, %.5f reachable" % (target_cb, h["cb"]))
    if target_lcb is not None and abs(h["lcb_percent"] - target_lcb) > 0.1:
        problems.append("LCB %+.2f%% requested, %+.2f%% reachable" % (target_lcb, h["lcb_percent"]))
    if problems:
        raise ConfigError(incompatibility_report(cfg, raw_cb, h["cb"], problems))
    model = HullModel(cfg, surfacer, tgt, net, history)
    model.raw_cb = raw_cb
    model.shift = (tgt.shift_run, tgt.shift_ent)
    return model


def incompatibility_report(cfg, raw_cb, best_cb, problems):
    """Explain what the user can change. Nothing is changed for them."""
    L, cb = cfg["LPP"], cfg["CB"]
    parent = series60.ParentForm(cb)

    def estimate(pmb):
        rest = L - pmb
        share = cfg["BOW_LENGTH"] / (cfg["BOW_LENGTH"] + cfg["AFT_LENGTH"])
        c = dict(cfg, PARALLEL_BODY_LENGTH=pmb, BOW_LENGTH=rest * share, AFT_LENGTH=rest * (1 - share))
        return series60.TargetHull(c, parent=parent).block_coefficient(60), c

    lo, hi = 0.0, 0.5 * L
    for _ in range(24):
        mid = 0.5 * (lo + hi)
        if estimate(mid)[0] < cb:
            lo = mid
        else:
            hi = mid
    _, c = estimate(0.5 * (lo + hi))
    nat = series60.natural_lengths(cb, L)
    return ("GEOMETRIC INCOMPATIBILITY: %s.\n"
            "Parent form with your lengths (no shift) gives Cb=%.4f; at the station-shift limit "
            "|c|=%.2f the surface reaches Cb=%.4f.\nOptions (nothing has been changed for you):\n"
            "  1. lengths with about the right fullness, same bow:aft ratio: BOW=%.3f PMB=%.3f AFT=%.3f\n"
            "  2. Series 60 natural lengths for Cb=%.3f: BOW=%.3f PMB=%.3f AFT=%.3f\n"
            "  3. change CB toward %.4f\n"
            "  4. raise MAX_STATION_SHIFT (distorts the parent area curve; inspect the result)"
            % ("; ".join(problems), raw_cb, cfg["MAX_STATION_SHIFT"], best_cb,
               c["BOW_LENGTH"], c["PARALLEL_BODY_LENGTH"], c["AFT_LENGTH"],
               cb, nat[0], nat[1], nat[2], raw_cb))
