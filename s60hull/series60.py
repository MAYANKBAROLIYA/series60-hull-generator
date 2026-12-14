# -*- coding: utf-8 -*-
"""Parent-form interpolation: the "target hull" y(x, z) that the NURBS surface is faired to.

Everything here is interpolation or reconstruction EXCEPT the numbers in offsets.py.
Coordinates: x from AP (0) to FP (LPP), z above baseline, y = half-breadth >= 0.
"""

import math

from . import offsets

# Entrance / parallel body / run as fractions of LPP for the five parents (Report 1712, Table 2).
NATURAL_ENTRANCE = [0.500, 0.472, 0.410, 0.350, 0.290]
NATURAL_PARALLEL = [0.000, 0.035, 0.119, 0.210, 0.300]
NATURAL_RUN = [0.500, 0.493, 0.471, 0.440, 0.410]
NOMINAL_LCB = [-1.5, -0.5, 0.5, 1.5, 2.5]   # % LPP, + forward of midship
NOMINAL_CX = [0.977, 0.982, 0.986, 0.990, 0.994]


def pchip_slopes(x, y):
    n = len(x)
    h = [x[i + 1] - x[i] for i in range(n - 1)]
    d = [(y[i + 1] - y[i]) / h[i] for i in range(n - 1)]
    if n == 2:
        return [d[0], d[0]]
    m = [0.0] * n
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])

    def end(h0, h1, d0, d1):
        v = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1)
        if v * d0 <= 0:
            return 0.0
        return 3 * d0 if abs(v) > 3 * abs(d0) else v

    m[0] = end(h[0], h[1], d[0], d[1])
    m[-1] = end(h[-1], h[-2], d[-1], d[-2])
    return m


class Pchip(object):
    def __init__(self, x, y):
        self.x, self.y = list(x), list(y)
        self.m = pchip_slopes(self.x, self.y)

    def __call__(self, q):
        x, y, m = self.x, self.y, self.m
        if q <= x[0]:
            return y[0]
        if q >= x[-1]:
            return y[-1]
        lo, hi = 0, len(x) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if q < x[mid]:
                hi = mid
            else:
                lo = mid
        h = x[hi] - x[lo]
        t = (q - x[lo]) / h
        t2, t3 = t * t, t * t * t
        return ((2 * t3 - 3 * t2 + 1) * y[lo] + (t3 - 2 * t2 + t) * h * m[lo]
                + (-2 * t3 + 3 * t2) * y[hi] + (t3 - t2) * h * m[hi])


def bracket(cb):
    cbs = offsets.PARENT_CB
    for i in range(len(cbs) - 1):
        if cbs[i] - 1e-12 <= cb <= cbs[i + 1] + 1e-12:
            return i, i + 1, (cb - cbs[i]) / (cbs[i + 1] - cbs[i])
    raise ValueError("CB outside parent range")


def interp_table(cb, values):
    i, j, f = bracket(cb)
    return values[i] + f * (values[j] - values[i])


def natural_lengths(cb, lpp):
    """(entrance, parallel, run) in metres for the Series 60 parent at this CB."""
    return tuple(interp_table(cb, t) * lpp for t in (NATURAL_ENTRANCE, NATURAL_PARALLEL, NATURAL_RUN))


W_LINES = [math.sqrt(h) for h in offsets.LINES_Z_OVER_T]


class ParentForm(object):
    """One interpolated parent in normalised coordinates.

    s = 0 at the perpendicular, 1 at the parallel-body shoulder (separately for run and
    entrance). Parents are blended at equal s, not equal station number, so the shoulders
    of neighbouring parents do not smear into double shoulders.
    """

    def __init__(self, cb):
        self.cb = cb
        i, j, f = bracket(cb)
        ids = [(i, 1.0 - f), (j, f)]
        self.parent_ids = [(offsets.PARENT_CB[k], w) for k, w in ids if w > 1e-12]
        self._curves = []
        for k, weight in ids:
            if weight <= 1e-12:
                continue
            p = offsets.PARENTS[offsets.PARENT_CB[k]]
            mb = p["max_half_breadth"]
            entry = {"w": weight, "run": [], "ent": [], "mid": list(mb)}
            for line in range(8):
                for key, length, from_ap in (("run", NATURAL_RUN[k], True),
                                             ("ent", NATURAL_ENTRANCE[k], False)):
                    pts = []
                    for st, row in zip(offsets.STATIONS, p["offsets"]):
                        dist = (20.0 - st) / 20.0 if from_ap else st / 20.0
                        s = dist / length
                        if s < 0.97:
                            pts.append((s, row[line] * mb[line]))
                    pts.sort()
                    pts.append((1.0, mb[line]))
                    entry[key].append(Pchip([a for a, _ in pts], [b for _, b in pts]))
            self._curves.append(entry)
        self._cache = {}

    def lines(self, key, s):
        """Half-breadth / (B/2) on the eight published lines at normalised position s."""
        cache_key = (key, round(s, 9))
        hit = self._cache.get(cache_key)
        if hit is None:
            if key == "mid":
                hit = [sum(c["w"] * c["mid"][n] for c in self._curves) for n in range(8)]
            else:
                hit = [sum(c["w"] * c[key][n](s) for c in self._curves) for n in range(8)]
            self._cache[cache_key] = Pchip(W_LINES, hit)
            hit = self._cache[cache_key]
        return hit

    def fraction(self, key, s, z_over_t):
        """y / (B/2). Vertical interpolation is PCHIP in w = sqrt(z/T), which gives the
        horizontal tangent where the bilge leaves the flat of bottom."""
        f = self.lines(key, s)
        w = math.sqrt(max(0.0, z_over_t))
        if w > W_LINES[-1]:
            slope = max(0.0, f.m[-1])
            return min(1.0, f.y[-1] + slope * (w - W_LINES[-1]))
        return f(w)


def _smooth01(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


class TargetHull(object):
    """The requested ship: parent form + absolute lengths + station shift + end geometry."""

    def __init__(self, cfg, shift_run=0.0, shift_entrance=0.0, parent=None):
        self.cfg = cfg
        self.parent = parent or ParentForm(cfg["CB"])
        self.shift_run = shift_run
        self.shift_ent = shift_entrance
        self.L, self.B, self.D, self.T = cfg["LPP"], cfg["B"], cfg["D"], cfg["T"]
        self.LA = cfg["AFT_LENGTH"]
        self.LM = cfg["PARALLEL_BODY_LENGTH"]
        self.LE = cfg["BOW_LENGTH"]

    # ---- end profiles (centreplane contours) -----------------------------------------
    def bulb_shape(self, z):
        c = self.cfg
        t = (z / self.T - c["BULB_CENTRE_Z"]) / c["BULB_HALF_HEIGHT"]
        return math.cos(0.5 * math.pi * t) ** 2 if abs(t) < 1.0 else 0.0

    def stem_x(self, z):
        """Forward end of the waterline at height z."""
        c = self.cfg
        x = self.L
        r = c["FOREFOOT_RADIUS"]
        if r > 0 and z < r:
            x += -r + math.sqrt(max(0.0, r * r - (r - z) ** 2))
        if z > self.T:
            x += c["STEM_RAKE"] * ((z - self.T) / (self.D - self.T)) ** 1.5
        if c["BOW_TYPE"] == "bulbous":
            x += c["BULB_PROJECTION"] * self.bulb_shape(z)
        return x

    def stern_x(self, z):
        """Aft end of the waterline at height z (0 = AP, negative = overhang)."""
        c = self.cfg
        if c["STERN_TYPE"] == "transom":
            return 0.0
        z0 = 0.75 * self.T
        if z <= z0:
            return 0.0
        curve = Pchip([z0, self.T, self.D],
                      [0.0, -c["CRUISER_OVERHANG_DWL"] * self.L, -c["CRUISER_OVERHANG_DECK"] * self.L])
        return curve(min(z, self.D))

    def round_end_factor(self, z):
        """0 = sharp sternpost, 1 = rounded (G1 across centreline) cruiser counter."""
        if self.cfg["STERN_TYPE"] != "cruiser":
            return 0.0
        return _smooth01((z - 0.75 * self.T) / (0.25 * self.T))

    # ---- longitudinal mapping ------------------------------------------------------
    @staticmethod
    def shifted(s, c):
        """Lackenby-type shift: s' = s + c s (1-s). Ends and shoulder stay fixed."""
        return s + c * s * (1.0 - s)

    def _body_fraction(self, x, zt):
        if x < self.LA:
            return self.parent.fraction("run", self.shifted(max(0.0, x) / self.LA, self.shift_run), zt)
        if x > self.L - self.LE:
            s = max(0.0, self.L - x) / self.LE
            return self.parent.fraction("ent", self.shifted(s, self.shift_ent), zt)
        return self.parent.fraction("mid", 1.0, zt)

    def flare(self, x, z):
        """Added half-breadth above T. Zero value and slope at T; zero in the parallel body."""
        c = self.cfg
        if z <= self.T or c["TOPSIDE_FLARE_DEG"] <= 0:
            return 0.0
        if x < self.LA:
            m = _smooth01((self.LA - x) / (0.6 * self.LA))
        elif x > self.L - self.LE:
            m = _smooth01((x - (self.L - self.LE)) / (0.6 * self.LE))
        else:
            return 0.0
        return m * math.tan(math.radians(c["TOPSIDE_FLARE_DEG"])) * (z - self.T) ** 2 / (2.0 * (self.D - self.T))

    def half_breadth(self, x, z):
        half_b = 0.5 * self.B
        zt = z / self.T
        xs, xa = self.stem_x(z), self.stern_x(z)
        if x >= xs or x < xa - 1e-12:
            return 0.0
        L = self.L
        if x > L:                                   # raked stem / bulb ahead of FP
            y0 = (self._body_fraction(L, zt)) * half_b + self.flare(L, z)
            span = xs - L
            t = (x - L) / span
            h = 0.02 * self.LE
            slope = (self._body_fraction(L - h, zt) * half_b - self._body_fraction(L, zt) * half_b) / -h
            k = max(0.0, min(1.0, 1.0 + slope * span / y0)) if y0 > 1e-9 else 0.0
            y = y0 * (1 - t) * (1 + k * t)
        elif x < 0.0:                               # cruiser counter
            y0 = self._body_fraction(0.0, zt) * half_b + self.flare(0.0, z)
            span = -xa
            t = -x / span
            h = 0.02 * self.LA
            slope = (self._body_fraction(h, zt) - self._body_fraction(0.0, zt)) * half_b / h
            k = max(-0.9, min(1.0, 1.0 - 2.0 * slope * span / y0)) if y0 > 1e-9 else 0.0
            y = y0 * math.sqrt(max(0.0, (1 - t) * (1 + k * t)))
        else:
            y = self._body_fraction(x, zt) * half_b + self.flare(x, z)
            if x > xs - 0.02 * L and xs < L:        # forefoot: close onto the stem contour
                y *= math.sqrt(max(0.0, (xs - x) / (xs - (xs - 0.02 * L))))
        c = self.cfg
        if c["BOW_TYPE"] == "bulbous":              # NOT Series 60: optional add-on
            d = xs - x
            if 0.0 < d < c["BULB_LENGTH"]:
                y += c["BULB_HALF_BREADTH"] * self.bulb_shape(z) * math.sin(math.pi * d / c["BULB_LENGTH"])
        return max(0.0, min(half_b, y))

    # ---- quick offset-only integration (used for diagnostics, not for the report) ----
    def sectional_area(self, x, nz=24):
        n = nz + (nz % 2)
        total = 0.0
        wt = 1.0                                    # integrate in w = sqrt(z/T): dz = 2 T w dw
        for i in range(n + 1):
            w = wt * i / float(n)
            f = self.half_breadth(x, self.T * w * w) * 2.0 * self.T * w
            total += f * (1 if i in (0, n) else 4 if i % 2 else 2)
        return 2.0 * total * wt / (3.0 * n)

    def block_coefficient(self, nx=120):
        a, b = self.stern_x(self.T), self.stem_x(self.T)
        h = (b - a) / float(nx)
        total = 0.0
        for i in range(nx + 1):
            f = self.sectional_area(a + i * h)
            total += f * (1 if i in (0, nx) else 4 if i % 2 else 2)
        return total * h / 3.0 / (self.L * self.B * self.T)
