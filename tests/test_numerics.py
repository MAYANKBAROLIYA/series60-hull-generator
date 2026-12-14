"""Static, numerical and regression tests. Pure Python 3: no Rhino, no CAD kernel, no pytest.

usage: python3 tests/test_numerics.py
"""
import ast, glob, math, os, sys, traceback

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from s60hull import bspline as bs, config, hull, offsets, series60, topology
import fidelity

TESTS = []
def test(fn):
    TESTS.append(fn)
    return fn

def close(a, b, tol, what):
    assert abs(a - b) <= tol, "%s: %.9g, expected %.9g (tol %.3g)" % (what, a, b, tol)

def rejects(overrides, fragment):
    try:
        config.make_config(overrides)
    except config.ConfigError as exc:
        assert fragment in str(exc), "wrong message: %s" % exc
        return
    raise AssertionError("accepted %r" % (overrides,))

_cache = {}
def model(**kw):
    key = tuple(sorted(kw.items()))
    if key not in _cache:
        _cache[key] = hull.build_model(kw)
    return _cache[key]


# ---- static -------------------------------------------------------------------------------
@test
def sources_compile():
    files = glob.glob(os.path.join(ROOT, "**", "*.py"), recursive=True)
    for path in files:
        with open(path, encoding="utf-8") as handle:
            compile(handle.read(), path, "exec")
    assert len(files) >= 12

@test
def macro_matches_package():
    """The standalone macro must embed exactly the current package sources."""
    with open(os.path.join(ROOT, "Series60_Hull_Generator_v3.0.py"), encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    embedded = {}
    for node in tree.body:
        if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call):
            name, source = [ast.literal_eval(a) for a in node.value.args[0].elts]
            embedded[name] = source
    assert len(embedded) == 7
    for name, source in embedded.items():
        with open(os.path.join(ROOT, "s60hull", name + ".py"), encoding="utf-8") as handle:
            assert source == "\n" + handle.read(), "stale embedded module: " + name
    user = next(n for n in tree.body if isinstance(n, ast.Assign) and n.targets[0].id == "USER_CONFIG")
    assert ast.literal_eval(user.value) == config.DEFAULTS

@test
def config_validation():
    config.make_config()
    rejects({"BOW_LENGTH": 33.0}, "never rescaled")
    rejects({"CB": 0.81}, "parent range")
    rejects({"CB": 0.59}, "parent range")
    rejects({"D": 6.0}, "must exceed draught")
    rejects({"D": 15.0}, "1.5T")
    rejects({"BOW_TYPE": "axe"}, "BOW_TYPE")
    rejects({"STERN_TYPE": "flat"}, "STERN_TYPE")
    rejects({"LPP": float("nan")}, "finite")
    rejects({"B": "wide"}, "number")
    rejects({"TYPO": 1}, "Unknown configuration key")
    rejects({"TOPSIDE_FLARE_DEG": 40}, "TOPSIDE_FLARE_DEG")
    for stern in ("transom", "cruiser"):
        assert config.make_config({"STERN_TYPE": stern})["STERN_TYPE"] == stern


# ---- interpolation and distribution --------------------------------------------------------
@test
def pchip_interpolates_without_overshoot():
    x, y = [0, 0.1, 0.5, 0.6, 1.0], [0, 0.4, 0.9, 1.0, 1.0]
    f = series60.Pchip(x, y)
    for a, b in zip(x, y):
        close(f(a), b, 1e-12, "node")
    values = [f(i / 500.0) for i in range(501)]
    assert all(q >= p - 1e-12 for p, q in zip(values, values[1:])) and max(values) <= 1.0 + 1e-12

@test
def parent_reproduces_published_points():
    """At a parent Cb, the interpolator returns the transcribed offsets (stations inside s<0.97)."""
    worst = 0.0
    for k, cb in enumerate(offsets.PARENT_CB):
        parent, data = series60.ParentForm(cb), offsets.PARENTS[cb]
        for st, row in zip(offsets.STATIONS, data["offsets"]):
            for key, dist, length in (("run", (20 - st) / 20.0, series60.NATURAL_RUN[k]),
                                      ("ent", st / 20.0, series60.NATURAL_ENTRANCE[k])):
                s = dist / length
                if s >= 0.97:
                    continue
                for j, zt in enumerate(offsets.LINES_Z_OVER_T):
                    got = parent.fraction(key, s, zt)
                    worst = max(worst, abs(got - row[j] * data["max_half_breadth"][j]))
    assert worst < 1e-9, worst

@test
def natural_lengths_sum():
    for cb in (0.60, 0.625, 0.70, 0.784, 0.80):
        close(sum(series60.natural_lengths(cb, 100.0)), 100.0, 0.11, "natural lengths at %.3f" % cb)

@test
def station_shift_keeps_ends():
    for c in (-0.3, 0.0, 0.3):
        f = series60.TargetHull.shifted
        close(f(0.0, c), 0.0, 0, "s=0")
        close(f(1.0, c), 1.0, 0, "s=1")
        values = [f(i / 200.0, c) for i in range(201)]
        assert all(b > a for a, b in zip(values, values[1:]))

@test
def target_never_exceeds_half_breadth():
    for kw in ({}, {"TOPSIDE_FLARE_DEG": 25.0}, {"BOW_TYPE": "bulbous"}):
        tgt = series60.TargetHull(config.make_config(kw))
        top = max(tgt.half_breadth(-0.0 + i * 0.5, j * 0.25) for i in range(219) for j in range(39))
        assert top <= 9.6 + 1e-12, (kw, top)


# ---- spline kernel -------------------------------------------------------------------------
@test
def knot_split_is_exact():
    m = model()
    pieces = m.shell_pieces()
    world = m.world_net(-1)
    assert [p[0] for p in pieces] == ["Aft", "ParallelBody", "Bow"]
    for _, ku, net in pieces:
        for i in range(11):
            u = ku[0] + (ku[-1] - ku[0]) * i / 10.0
            for v in (0.0, 0.2, 0.55, 0.857, 1.0):
                a = bs.surface_point(ku, m.kv, net, u, v)
                b = bs.surface_point(m.ku, m.kv, world, u, v)
                assert math.dist(a, b) < 1e-10

@test
def split_seams_are_g1():
    m = model()
    pieces = m.shell_pieces()
    for (_, k1, n1), (_, k2, n2) in zip(pieces, pieces[1:]):
        for v in (0.05, 0.3, 0.6, 0.9, 1.0):
            a, au, _ = bs.surface_derivs(k1, m.kv, n1, k1[-1], v)
            b, bu, _ = bs.surface_derivs(k2, m.kv, n2, k2[0], v)
            assert math.dist(a, b) < 1e-9 and math.dist(au, bu) < 1e-7, (v, au, bu)


# ---- hull shape ------------------------------------------------------------------------------
@test
def parallel_body_is_prismatic():
    m = model()
    _, ku, net = m.shell_pieces()[1]
    for v in (0.0, 0.1, 0.4, 0.8, 1.0):
        ref = bs.surface_point(ku, m.kv, net, ku[0], v)
        for i in range(1, 11):
            p = bs.surface_point(ku, m.kv, net, ku[0] + (ku[-1] - ku[0]) * i / 10.0, v)
            close(p[1], ref[1], 1e-9, "PMB y")
            close(p[2], ref[2], 1e-9, "PMB z")

@test
def bow_boundary():
    """Stem is on the centreplane, ends at a single point at deck, passes through FP at T."""
    m = model()
    u1 = m.ku[-1]
    for i in range(101):
        p = bs.surface_point(m.ku, m.kv, m.net, u1, i / 100.0)
        close(p[1], 0.0, 1e-12, "stem y")
    deck = bs.surface_point(m.ku, m.kv, m.net, u1, 1.0)
    close(deck[0], 107.5 + 1.0, 1e-3, "stem head x")
    close(deck[2], 9.5, 1e-12, "stem head z")
    close(bs.surface_point(m.ku, m.kv, m.net, u1, math.sqrt(7.0 / 9.5))[0], 107.5, 1e-3, "FP at T")
    tgt = m.target
    worst = max(abs(bs.surface_point(m.ku, m.kv, m.net, u1, i / 200.0)[0] - tgt.stem_x(9.5 * (i / 200.0) ** 2))
                for i in range(201))
    assert worst < 0.03, worst

@test
def transom_boundary():
    m = model()
    for i in range(51):
        p = bs.surface_point(m.ku, m.kv, m.net, m.ku[0], i / 50.0)
        close(p[0], 0.0, 1e-9, "transom x")
        assert p[1] >= 0.1 - 1e-9

@test
def cruiser_boundary():
    m = model(STERN_TYPE="cruiser")
    for i in range(51):
        p = bs.surface_point(m.ku, m.kv, m.net, m.ku[0], i / 50.0)
        close(p[1], 0.0, 1e-12, "cruiser end y")
    deck = bs.surface_point(m.ku, m.kv, m.net, m.ku[0], 1.0)
    close(deck[0], -0.030 * 107.5, 1e-3, "counter at deck")
    assert not any(c["name"] == "S60_Transom" for c in topology.describe(m)["caps"])

@test
def port_mirrors_starboard():
    desc = topology.describe(model())
    shells = {s["name"]: s for s in desc["shells"]}
    for name, s in shells.items():
        if name.endswith("Starboard"):
            p = shells[name.replace("Starboard", "Port")]
            for ra, rb in zip(s["net"], p["net"]):
                for a, b in zip(ra, rb):
                    assert a[0] == b[0] and a[1] == -b[1] and a[2] == b[2] and a[1] <= 0.0

@test
def no_folds_and_no_crossing():
    for kw in ({}, {"STERN_TYPE": "cruiser"}, {"BOW_TYPE": "bulbous"}):
        f = fidelity.fairness(model(**kw))
        assert f["min_interior_half_breadth"] > 0.0 and f["min_dx_du"] >= 0.0, (kw, f)

@test
def reference_fairness():
    f = fidelity.fairness(model())
    assert max(f["waterline_reversals"].values()) <= 2, f["waterline_reversals"]
    assert max(f["section_reversals"].values()) <= 2, f["section_reversals"]


# ---- hydrostatics ----------------------------------------------------------------------------
@test
def integration_cross_check():
    """Gauss surface integral against an independent Simpson integration of section areas."""
    m = model()
    n = 400
    a, b = 0.0, max(bs.surface_point(m.ku, m.kv, m.net, m.ku[-1], i / 100.0)[0] for i in range(87))
    h = (b - a) / n
    total = 0.0
    for i in range(n + 1):
        x = min(a + i * h, b - 1e-9)
        area = hull.section_area(m.ku, m.kv, m.net, x, 7.0, 9.5)
        total += area * (1 if i in (0, n) else 4 if i % 2 else 2)
    close(total * h / 3.0, m.hydro["volume"], 1.0, "volume by sections")

@test
def reference_regression():
    """Section 3 reference case. Values recorded from this version."""
    m = model()
    h = m.hydro
    close(m.target_volume, 11327.232, 1e-3, "target volume")
    close(h["volume"], 11327.365, 0.01, "volume")
    close(h["cb"], 0.784, 5e-4, "Cb")
    close(h["lcb_percent"], 2.264, 0.002, "LCB %")
    close(h["kb"], 3.629, 0.002, "KB")
    close(m.raw_cb, 0.7859, 2e-4, "raw Cb")
    close(m.shift[0], -0.0162, 5e-4, "shift")
    d = m.principal_dimensions()
    close(d["breadth"], 19.2, 1e-9, "B")
    close(d["depth"], 9.5, 1e-9, "D")
    close(d["loa"], 108.5, 1e-3, "LOA")
    cfg = m.cfg
    assert (cfg["BOW_LENGTH"], cfg["PARALLEL_BODY_LENGTH"], cfg["AFT_LENGTH"]) == (33.239, 29.154, 45.107)

@test
def resolution_does_not_change_dimensions():
    base = model()
    for kw in (dict(LONGITUDINAL_SAMPLES=121, VERTICAL_SAMPLES=31),
               dict(LONGITUDINAL_SAMPLES=321, VERTICAL_SAMPLES=81),
               dict(CONTROL_SPANS_RUN=16, CONTROL_SPANS_ENTRANCE=16, CONTROL_POINTS_V=18)):
        m = model(**kw)
        a, b = base.principal_dimensions(), m.principal_dimensions()
        for key in ("lpp", "breadth", "depth", "draught"):
            close(b[key], a[key], 1e-9, key)
        close(b["loa"], a["loa"], 5e-3, "loa")
        close(m.hydro["cb"], 0.784, 5e-4, "Cb %r" % kw)
        close(m.hydro["lcb_percent"], base.hydro["lcb_percent"], 0.15, "LCB %r" % kw)

@test
def determinism():
    assert model().net == hull.build_model({}).net

@test
def incompatibility_is_reported_not_forced():
    bad = {"BOW_LENGTH": 20.0, "PARALLEL_BODY_LENGTH": 60.0, "AFT_LENGTH": 27.5}
    try:
        hull.build_model(bad)
    except config.ConfigError as exc:
        text = str(exc)
        assert "GEOMETRIC INCOMPATIBILITY" in text and "nothing has been changed" in text, text
    else:
        raise AssertionError("incompatible case was accepted")


if __name__ == "__main__":
    failed = 0
    for fn in TESTS:
        try:
            fn()
            print("PASS", fn.__name__)
        except Exception:
            failed += 1
            print("FAIL", fn.__name__)
            traceback.print_exc()
    print("%d tests, %d failed" % (len(TESTS), failed))
    sys.exit(1 if failed else 0)
