# -*- coding: utf-8 -*-
"""Minimal, dependency-free clamped B-spline tools (pure Python, so it runs in Rhino).

Knot vectors here are the FULL textbook form (n + degree + 1 values). openNURBS/Rhino
drops the first and last value; the Rhino backend does that conversion."""

import math

DEGREE = 3


def clamped_knots(breaks, degree=DEGREE):
    return [breaks[0]] * degree + list(breaks) + [breaks[-1]] * degree


def find_span(knots, n_ctrl, t, p=DEGREE):
    if t >= knots[n_ctrl]:
        k = n_ctrl - 1
        while knots[k] >= knots[k + 1]:
            k -= 1
        return k
    if t <= knots[p]:
        return p
    lo, hi = p, n_ctrl
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if t < knots[mid]:
            hi = mid
        else:
            lo = mid
    return lo


def basis(knots, n_ctrl, t, p=DEGREE):
    """Return (first_index, values) of the p+1 non-zero basis functions at t."""
    k = find_span(knots, n_ctrl, t, p)
    N = [1.0] + [0.0] * p
    left = [0.0] * (p + 1)
    right = [0.0] * (p + 1)
    for j in range(1, p + 1):
        left[j] = t - knots[k + 1 - j]
        right[j] = knots[k + j] - t
        saved = 0.0
        for r in range(j):
            temp = N[r] / (right[r + 1] + left[j - r])
            N[r] = saved + right[r + 1] * temp
            saved = left[j - r] * temp
        N[j] = saved
    return k - p, N


def basis_deriv(knots, n_ctrl, t, p=DEGREE):
    """Return (first_index, values, first derivatives)."""
    first, N = basis(knots, n_ctrl, t, p)
    k = first + p
    # degree p-1 basis on the same span
    M = [1.0] + [0.0] * (p - 1)
    for j in range(1, p):
        saved = 0.0
        for r in range(j):
            rt = knots[k + r + 1] - t
            lt = t - knots[k + 1 - (j - r)]
            temp = M[r] / (rt + lt)
            M[r] = saved + rt * temp
            saved = lt * temp
        M[j] = saved
    D = [0.0] * (p + 1)
    for r in range(p + 1):
        i = first + r
        value = 0.0
        if r > 0:
            den = knots[i + p] - knots[i]
            if den > 0:
                value += p * M[r - 1] / den
        if r < p:
            den = knots[i + p + 1] - knots[i + 1]
            if den > 0:
                value -= p * M[r] / den
        D[r] = value
    return first, N, D


def greville(knots, p=DEGREE):
    n = len(knots) - p - 1
    return [sum(knots[i + 1:i + p + 1]) / float(p) for i in range(n)]


def curve_point(knots, ctrl, t, p=DEGREE):
    first, N = basis(knots, len(ctrl), t, p)
    return tuple(sum(N[r] * ctrl[first + r][d] for r in range(p + 1))
                 for d in range(len(ctrl[0])))


def scalar_eval(knots, coeffs, t, p=DEGREE):
    first, N = basis(knots, len(coeffs), t, p)
    return sum(N[r] * coeffs[first + r] for r in range(p + 1))


def surface_point(ku, kv, net, u, v, p=DEGREE):
    """net[i][j] = (x, y, z); i runs along u, j along v."""
    iu, Nu = basis(ku, len(net), u, p)
    iv, Nv = basis(kv, len(net[0]), v, p)
    out = [0.0, 0.0, 0.0]
    for a in range(p + 1):
        row = net[iu + a]
        for b in range(p + 1):
            w = Nu[a] * Nv[b]
            q = row[iv + b]
            out[0] += w * q[0]
            out[1] += w * q[1]
            out[2] += w * q[2]
    return tuple(out)


def surface_derivs(ku, kv, net, u, v, p=DEGREE):
    iu, Nu, Du = basis_deriv(ku, len(net), u, p)
    iv, Nv, Dv = basis_deriv(kv, len(net[0]), v, p)
    S, Su, Sv = [0.0] * 3, [0.0] * 3, [0.0] * 3
    for a in range(p + 1):
        row = net[iu + a]
        for b in range(p + 1):
            q = row[iv + b]
            for d in range(3):
                S[d] += Nu[a] * Nv[b] * q[d]
                Su[d] += Du[a] * Nv[b] * q[d]
                Sv[d] += Nu[a] * Dv[b] * q[d]
    return S, Su, Sv


def split_surface_u(ku, net, t, p=DEGREE):
    """Split a surface at u=t by knot insertion. Exact: geometry is unchanged."""
    knots = list(ku)
    rows = [list(r) for r in net]
    mult = sum(1 for k in knots if abs(k - t) < 1e-9)
    for _ in range(p - mult):
        n = len(rows)
        k = find_span(knots, n, t, p)
        new_rows = []
        for i in range(n + 1):
            if i <= k - p:
                new_rows.append(rows[i])
            elif i > k:
                new_rows.append(rows[i - 1])
            else:
                a = (t - knots[i]) / (knots[i + p] - knots[i])
                new_rows.append([tuple((1 - a) * q0[d] + a * q1[d] for d in range(3))
                                 for q0, q1 in zip(rows[i - 1], rows[i])])
        knots.insert(k + 1, t)
        rows = new_rows
    first = next(i for i, k in enumerate(knots) if abs(k - t) < 1e-9)
    left_knots = knots[:first + p] + [t]
    right_knots = [t] + knots[first:]
    n_left = len(left_knots) - p - 1
    return (left_knots, rows[:n_left]), (right_knots, rows[n_left - 1:])


GAUSS = {
    3: ((-math.sqrt(0.6), 5.0 / 9), (0.0, 8.0 / 9), (math.sqrt(0.6), 5.0 / 9)),
    5: ((-0.906179845938664, 0.236926885056189), (-0.538469310105683, 0.478628670499366),
        (0.0, 0.568888888888889), (0.538469310105683, 0.478628670499366),
        (0.906179845938664, 0.236926885056189)),
}


def gauss_points(knots, lo, hi, order=5, sub=1):
    """Quadrature points and weights over [lo, hi], split at every knot."""
    breaks = sorted(set([lo, hi] + [k for k in knots if lo < k < hi]))
    out = []
    for a, b in zip(breaks[:-1], breaks[1:]):
        h = (b - a) / float(sub)
        for s in range(sub):
            m = a + (s + 0.5) * h
            for x, w in GAUSS[order]:
                out.append((m + 0.5 * h * x, 0.5 * h * w))
    return out


def solve_spd_banded(A, b):
    """Cholesky solve of a symmetric positive definite system stored as list of dicts
    (lower triangle: A[i][j], j <= i). Fill stays inside the row profile."""
    n = len(b)
    L = []
    start = []
    for i in range(n):
        lo = min(A[i]) if A[i] else i
        start.append(lo)
        row = [0.0] * (i - lo + 1)
        for j in range(lo, i + 1):
            s = A[i].get(j, 0.0)
            k0 = max(lo, start[j])
            if j > k0:
                rj = L[j] if j < i else row
                s -= sum(x * y for x, y in zip(row[k0 - lo:j - lo], rj[k0 - start[j]:j - start[j]]))
            if j == i:
                if s <= 0.0:
                    raise ArithmeticError("Fairing matrix is not positive definite at row %d" % i)
                row[j - lo] = math.sqrt(s)
            else:
                row[j - lo] = s / L[j][j - start[j]]
        L.append(row)
    y = [0.0] * n
    for i in range(n):
        lo = start[i]
        y[i] = (b[i] - sum(L[i][k - lo] * y[k] for k in range(lo, i))) / L[i][i - lo]
    x = list(y)
    for i in range(n - 1, -1, -1):
        lo = start[i]
        x[i] /= L[i][i - lo]
        for k in range(lo, i):
            x[k] -= L[i][k - lo] * x[i]
    return x
