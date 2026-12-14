# -*- coding: utf-8 -*-
"""Face/boundary description shared by the Rhino and OpenCascade backends.

World frame: origin midship at baseline, X forward, Y port, Z up (starboard is -Y).
Closure boundaries are the shell's own edge control points, so they coincide exactly."""


def mirror_net(net):
    return [[(p[0], -p[1], p[2]) for p in row] for row in net]


def _line(a, b):
    return {"knots": [0.0, 0.0, 1.0, 1.0], "degree": 1, "points": [a, b]}


def _curve(knots, points):
    return {"knots": list(knots), "degree": 3, "points": list(points)}


def _gap(a, b):
    return max(abs(a[k] - b[k]) for k in range(3))


def describe(model):
    """Return {'shells': [...], 'caps': [...]} for the model."""
    pieces = model.shell_pieces()
    kv = model.kv
    shells = []
    for name, ku, net in pieces:
        shells.append({"name": "S60_%s_Starboard" % name, "ku": ku, "kv": kv, "net": net})
        shells.append({"name": "S60_%s_Port" % name, "ku": ku, "kv": kv, "net": mirror_net(net)})

    def longitudinal_loop(j):
        stbd = [_curve(ku, [row[j] for row in net]) for _, ku, net in pieces]
        port = [_curve(ku, [(row[j][0], -row[j][1], row[j][2]) for row in net]) for _, ku, net in pieces]
        loop = stbd + port
        for end in (0, -1):
            a = stbd[end]["points"][end]
            b = port[end]["points"][end]
            if _gap(a, b) > 1e-9:
                loop.append(_line(a, b))
        return loop

    caps = [{"name": "S60_Bottom", "curves": longitudinal_loop(0)},
            {"name": "S60_Deck", "curves": longitudinal_loop(-1)}]
    if model.cfg["STERN_TYPE"] == "transom":
        section = pieces[0][2][0]
        mirrored = [(p[0], -p[1], p[2]) for p in section]
        curves = [_curve(kv, section), _curve(kv, mirrored)]
        for j in (0, -1):
            curves.append(_line(section[j], mirrored[j]))
        caps.append({"name": "S60_Transom", "curves": curves})
    return {"shells": shells, "caps": caps}
