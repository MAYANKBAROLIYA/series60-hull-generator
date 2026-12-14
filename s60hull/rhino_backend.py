# -*- coding: utf-8 -*-
"""Rhino 9 (CPython 3) backend: editable surfaces, closure, validation, editing, export.

The shell surfaces in the document are the master geometry. Bottom, deck, transom and solid
are ALWAYS derived from their current edges, so Generate and Rebuild share one code path
and rebuilding never discards control-point edits."""

import hashlib
import json
import math
import os

import Rhino
import Rhino.Geometry as rg
import scriptcontext as sc
import System

from . import hull, offsets, series60, topology
from .config import ConfigError, make_config

TAG = "S60_GEN3"
ROOT = "S60"
DOC_KEY = "S60_GEN3_config"


class BuildError(RuntimeError):
    pass


def log(msg):
    Rhino.RhinoApp.WriteLine("[S60] " + str(msg))


class Context(object):
    def __init__(self, doc=None):
        self.doc = doc or sc.doc
        self.scale = Rhino.RhinoMath.UnitScale(Rhino.UnitSystem.Meters, self.doc.ModelUnitSystem)
        self.tol = self.doc.ModelAbsoluteTolerance
        if self.tol > 0.005 * self.scale:
            log("WARNING: document tolerance %.4g exceeds 5 mm; using 1 mm for joining" % self.tol)
            self.tol = 0.001 * self.scale

    def pt(self, p):
        return rg.Point3d(p[0] * self.scale, p[1] * self.scale, p[2] * self.scale)

    # ---- layers and objects -------------------------------------------------------
    def layer(self, name):
        layers = self.doc.Layers
        index = layers.FindByFullPath(ROOT, -1)
        if index < 0:
            root = Rhino.DocObjects.Layer()
            root.Name = ROOT
            index = layers.Add(root)
        full = ROOT + "::" + name
        child_index = layers.FindByFullPath(full, -1)
        if child_index < 0:
            child = Rhino.DocObjects.Layer()
            child.Name = name
            child.ParentLayerId = layers[index].Id
            child_index = layers.Add(child)
        return child_index

    def attributes(self, name, layer, role):
        attr = Rhino.DocObjects.ObjectAttributes()
        attr.Name = name
        attr.LayerIndex = self.layer(layer)
        attr.SetUserString("s60_tag", TAG)
        attr.SetUserString("s60_role", role)
        return attr

    def objects(self, *roles):
        settings = Rhino.DocObjects.ObjectEnumeratorSettings()
        settings.NormalObjects = True
        settings.LockedObjects = True
        settings.HiddenObjects = True
        out = []
        for obj in self.doc.Objects.GetObjectList(settings):
            if obj.Attributes.GetUserString("s60_tag") == TAG:
                role = obj.Attributes.GetUserString("s60_role")
                if not roles or role in roles:
                    out.append(obj)
        return out

    def delete(self, objs):
        for obj in objs:
            self.doc.Objects.Delete(obj, True, True)     # ignore locked / hidden modes


# =============================================================================================
# Surfaces
# =============================================================================================

def nurbs_surface(ctx, ku, kv, net):
    nu, nv = len(net), len(net[0])
    srf = rg.NurbsSurface.Create(3, False, 4, 4, nu, nv)
    if srf is None:
        raise BuildError("NurbsSurface.Create returned null (%d x %d)" % (nu, nv))
    # openNURBS knot vectors omit the first and last textbook knot
    for i, k in enumerate(ku[1:-1]):
        srf.KnotsU[i] = k
    for i, k in enumerate(kv[1:-1]):
        srf.KnotsV[i] = k
    for i in range(nu):
        for j in range(nv):
            if not srf.Points.SetPoint(i, j, ctx.pt(net[i][j])):
                raise BuildError("SetPoint failed at (%d, %d)" % (i, j))
    if not srf.IsValid:
        raise BuildError("Invalid NURBS surface (%d x %d control points)" % (nu, nv))
    return srf


def surface_of(obj):
    """Current NURBS surface of a document object; refuses trimmed or multi-face geometry."""
    brep = obj.Geometry
    if isinstance(brep, rg.Surface):
        return brep.ToNurbsSurface()
    if not isinstance(brep, rg.Brep) or brep.Faces.Count != 1 or not brep.IsSurface:
        raise BuildError("%s is no longer a single untrimmed surface" % obj.Attributes.Name)
    return brep.Faces[0].UnderlyingSurface().ToNurbsSurface()


def surface_hash(srf):
    parts = []
    for i in range(srf.Points.CountU):
        for j in range(srf.Points.CountV):
            p = srf.Points.GetControlPoint(i, j).Location
            parts.append("%.6f,%.6f,%.6f" % (p.X, p.Y, p.Z))
    return hashlib.sha1(";".join(parts).encode("ascii")).hexdigest()


def edited_surfaces(ctx):
    out = []
    for obj in ctx.objects("shell"):
        try:
            same = surface_hash(surface_of(obj)) == obj.Attributes.GetUserString("s60_hash")
        except BuildError:
            same = False
        if not same:
            out.append(obj)
    return out


def side_of(obj):
    return "Port" if obj.Attributes.Name.endswith("Port") else "Starboard"


def shell_sets(ctx):
    """{'Starboard': [(name, surface)...], 'Port': [...]} ordered stern -> bow."""
    sets = {"Starboard": [], "Port": []}
    for obj in ctx.objects("shell"):
        sets[side_of(obj)].append((obj.Attributes.Name, surface_of(obj)))
    for side in sets:
        sets[side].sort(key=lambda item: item[1].PointAt(item[1].Domain(0).Mid, item[1].Domain(1).Mid).X)
        if not sets[side]:
            raise BuildError("No %s shell surfaces found (generate first)" % side)
    if len(sets["Port"]) != len(sets["Starboard"]):
        raise BuildError("Port has %d surfaces, starboard %d" % (len(sets["Port"]), len(sets["Starboard"])))
    return sets


# =============================================================================================
# Closure faces
# =============================================================================================

def edge_curve(srf, which):
    """which: 'keel' | 'deck' (u varies) or 'aft' | 'fwd' (v varies)."""
    du, dv = srf.Domain(0), srf.Domain(1)
    direction, parameter = {"keel": (0, dv.T0), "deck": (0, dv.T1),
                            "aft": (1, du.T0), "fwd": (1, du.T1)}[which]
    curve = srf.IsoCurve(direction, parameter)
    if curve is None:
        raise BuildError("Could not extract the %s edge curve" % which)
    return curve


def describe_curves(curves):
    lines = []
    for n, c in enumerate(curves):
        a, b = c.PointAtStart, c.PointAtEnd
        lines.append("    curve %d: closed=%s length=%.4f start=(%.4f, %.4f, %.4f) end=(%.4f, %.4f, %.4f)"
                     % (n, c.IsClosed, c.GetLength(), a.X, a.Y, a.Z, b.X, b.Y, b.Z))
    return "\n".join(lines)


def cap(ctx, name, starboard, port, bridge_ends):
    """Close between a starboard and port boundary chain. bridge_ends: add straight lines
    across the centreplane where the two chains do not already meet."""
    curves = list(starboard) + list(port)
    if bridge_ends:
        def ends(chain):
            pts = []
            for c in chain:
                pts += [c.PointAtStart, c.PointAtEnd]
            pts.sort(key=lambda p: (p.X, p.Z))
            return pts[0], pts[-1]
        for a, b in zip(ends(starboard), ends(port)):
            if a.DistanceTo(b) > ctx.tol:
                curves.append(rg.LineCurve(a, b))
    joined = rg.Curve.JoinCurves(curves, ctx.tol)
    if joined is None or len(joined) != 1 or not joined[0].IsClosed:
        raise BuildError("%s: boundary does not close. input curves=%d, joined pieces=%d, tolerance=%.4g\n%s"
                         % (name, len(curves), 0 if joined is None else len(joined), ctx.tol,
                            describe_curves(joined if joined is not None else curves)))
    breps = rg.Brep.CreatePlanarBreps(curves, ctx.tol)
    if breps is not None and len(breps) == 1:
        return breps[0]
    count = 0 if breps is None else len(breps)
    # a boundary edited out of plane (sheer, camber): ruled surface between the two sides
    a = rg.Curve.JoinCurves(starboard, ctx.tol)
    b = rg.Curve.JoinCurves(port, ctx.tol)
    if a is not None and b is not None and len(a) == 1 and len(b) == 1:
        ca, cb = a[0].DuplicateCurve(), b[0].DuplicateCurve()
        if ca.PointAtStart.DistanceTo(cb.PointAtStart) > ca.PointAtStart.DistanceTo(cb.PointAtEnd):
            cb.Reverse()
        ruled = rg.NurbsSurface.CreateRuledSurface(ca, cb)
        if ruled is not None:
            log("NOTE %s: boundary is not planar (CreatePlanarBreps returned %d); using a ruled surface"
                % (name, count))
            return ruled.ToBrep()
    raise BuildError("%s: CreatePlanarBreps returned %d breps from %d curves (closed boundary=True, "
                     "tolerance=%.4g)\n%s" % (name, count, len(curves), ctx.tol, describe_curves(curves)))


def check_seams(ctx, sets):
    """Gaps between neighbouring shell pieces and at the centreline stem."""
    problems = []
    for side, items in sets.items():
        for (n1, a), (n2, b) in zip(items[:-1], items[1:]):
            ca, cb = edge_curve(a, "fwd"), edge_curve(b, "aft")
            worst = 0.0
            for k in range(41):
                p = ca.PointAt(ca.Domain.ParameterAt(k / 40.0))
                ok, t = cb.ClosestPoint(p)
                worst = max(worst, p.DistanceTo(cb.PointAt(t)))
            if worst > ctx.tol:
                problems.append("seam %s | %s: gap %.4g (tolerance %.4g)" % (n1, n2, worst, ctx.tol))
        stem = edge_curve(items[-1][1], "fwd")
        worst = max(abs(stem.PointAt(stem.Domain.ParameterAt(k / 40.0)).Y) for k in range(41))
        if worst > ctx.tol:
            problems.append("stem of %s is %.4g off the centreplane" % (items[-1][0], worst))
    return problems


def closure_faces(ctx, cfg):
    sets = shell_sets(ctx)
    for p in check_seams(ctx, sets):
        log("SEAM PROBLEM: " + p)
    faces = []
    for name, which in (("S60_Bottom", "keel"), ("S60_Deck", "deck")):
        faces.append((name, cap(ctx, name,
                                [edge_curve(s, which) for _, s in sets["Starboard"]],
                                [edge_curve(s, which) for _, s in sets["Port"]], True)))
    if cfg["STERN_TYPE"] == "transom":
        faces.append(("S60_Transom", cap(ctx, "S60_Transom",
                                         [edge_curve(sets["Starboard"][0][1], "aft")],
                                         [edge_curve(sets["Port"][0][1], "aft")], True)))
    return sets, faces


# =============================================================================================
# Solid and validation
# =============================================================================================

def naked_edges(brep):
    return [e for e in brep.Edges if e.Valence == rg.EdgeAdjacency.Naked]


def join_solid(ctx, sets, faces):
    pieces = []
    for side in ("Starboard", "Port"):
        pieces.extend(s.ToBrep() for _, s in sets[side])
    pieces.extend(b.DuplicateBrep() for _, b in faces)
    joined = rg.Brep.JoinBreps(pieces, ctx.tol)
    if joined is None or len(joined) == 0:
        raise BuildError("JoinBreps returned nothing from %d breps (tolerance %.4g)" % (len(pieces), ctx.tol))
    diagnostics = []
    if len(joined) != 1:
        diagnostics.append("JoinBreps returned %d separate breps from %d inputs" % (len(joined), len(pieces)))
    bad = []
    for brep in joined:
        bad.extend(naked_edges(brep))
    if diagnostics or bad or not joined[0].IsSolid:
        for edge in bad:
            ctx.doc.Objects.AddCurve(edge.DuplicateCurve(),
                                     ctx.attributes("S60_NakedEdge", "Diagnostics", "diagnostic"))
        diagnostics.append("naked edges=%d (drawn on layer S60::Diagnostics), tolerance=%.4g"
                           % (len(bad), ctx.tol))
        for edge in bad[:20]:
            a, b = edge.PointAtStart, edge.PointAtEnd
            diagnostics.append("    naked: (%.4f, %.4f, %.4f) -> (%.4f, %.4f, %.4f)" % (a.X, a.Y, a.Z, b.X, b.Y, b.Z))
        raise BuildError("No closed solid:\n" + "\n".join(diagnostics))
    solid = joined[0]
    if solid.SolidOrientation == rg.BrepSolidOrientation.Inward:
        solid.Flip()
    return solid


def solid_report(ctx, solid, cfg):
    """All checks on one brep. report['ok'] is True only if every check passes."""
    valid = bool(solid.IsValid)
    why = ""
    if not valid:
        try:
            why = str(solid.IsValidWithLog()[1])
        except Exception:
            why = "(validity log unavailable; run the Rhino _Check command on the solid)"
    nonmanifold = sum(1 for e in solid.Edges if e.Valence == rg.EdgeAdjacency.NonManifold)
    vmp = rg.VolumeMassProperties.Compute(solid)
    s3 = ctx.scale ** 3
    report = {
        "valid": bool(valid), "log": why,
        "is_solid": bool(solid.IsSolid), "is_manifold": bool(solid.IsManifold),
        "naked_edges": len(naked_edges(solid)), "nonmanifold_edges": nonmanifold,
        "faces": solid.Faces.Count,
        "outward": solid.SolidOrientation == rg.BrepSolidOrientation.Outward,
        "volume_m3": (vmp.Volume / s3) if vmp is not None else 0.0,
    }
    report["ok"] = (report["valid"] and report["is_solid"] and report["is_manifold"]
                    and report["naked_edges"] == 0 and nonmanifold == 0
                    and report["outward"] and report["volume_m3"] > 0)
    return report


def hydrostatics_from_solid(ctx, solid, cfg):
    """Independent of the Python model: boolean the document solid with a box below T."""
    bb = solid.GetBoundingBox(True)
    pad = 10.0 * ctx.scale
    T = cfg["T"] * ctx.scale
    box = rg.Brep.CreateFromBox(rg.BoundingBox(rg.Point3d(bb.Min.X - pad, bb.Min.Y - pad, bb.Min.Z - pad),
                                               rg.Point3d(bb.Max.X + pad, bb.Max.Y + pad, T)))
    parts = rg.Brep.CreateBooleanIntersection(solid, box, ctx.tol)
    if parts is None or len(parts) != 1:
        raise BuildError("Underwater boolean returned %s breps" % (0 if parts is None else len(parts)))
    under = parts[0]
    vmp = rg.VolumeMassProperties.Compute(under)
    volume = abs(vmp.Volume) / ctx.scale ** 3
    plane = rg.Plane(rg.Point3d(0, 0, T), rg.Vector3d.ZAxis)
    ok, curves, _ = rg.Intersect.Intersection.BrepPlane(solid, plane, ctx.tol)
    awp = 0.0
    if ok and curves is not None:
        loops = rg.Curve.JoinCurves(curves, ctx.tol)
        if loops is not None and len(loops) == 1 and loops[0].IsClosed:
            awp = rg.AreaMassProperties.Compute(loops[0]).Area / ctx.scale ** 2
    ubb = under.GetBoundingBox(True)
    L, B, Tm = cfg["LPP"], cfg["B"], cfg["T"]
    full = solid.GetBoundingBox(True)
    return {
        "volume_m3": volume,
        "cb": volume / (L * B * Tm),
        "lcb_from_midship_m": vmp.Centroid.X / ctx.scale,
        "tcb_m": vmp.Centroid.Y / ctx.scale,
        "kb_m": vmp.Centroid.Z / ctx.scale,
        "waterplane_area_m2": awp,
        "underwater_length_m": (ubb.Max.X - ubb.Min.X) / ctx.scale,
        "loa_m": (full.Max.X - full.Min.X) / ctx.scale,
        "breadth_m": (full.Max.Y - full.Min.Y) / ctx.scale,
        "depth_m": (full.Max.Z - full.Min.Z) / ctx.scale,
    }


def symmetry_error(sets):
    """Largest distance between mirrored starboard points and the port surface. Points at equal
    parameters are compared first (exact for generated and mirrored surfaces); the closest-point
    search is only needed if a surface has been re-parameterised or edited."""
    worst = 0.0
    for (_, s), (_, p) in zip(sets["Starboard"], sets["Port"]):
        du, dv = s.Domain(0), s.Domain(1)
        pu, pv = p.Domain(0), p.Domain(1)
        for i in range(21):
            for j in range(11):
                q = s.PointAt(du.ParameterAt(i / 20.0), dv.ParameterAt(j / 10.0))
                m = rg.Point3d(q.X, -q.Y, q.Z)
                gap = m.DistanceTo(p.PointAt(pu.ParameterAt(i / 20.0), pv.ParameterAt(j / 10.0)))
                if gap > 1e-9:
                    ok, u, v = p.ClosestPoint(m)
                    if ok:
                        gap = min(gap, m.DistanceTo(p.PointAt(u, v)))
                worst = max(worst, gap)
    return worst


def side_crossings(sets):
    """Count samples of a shell lying on the wrong side of the centreplane (port/starboard
    interpenetration). RhinoCommon has no general brep self-intersection test."""
    count = 0
    for side, sign in (("Starboard", -1.0), ("Port", 1.0)):
        for _, s in sets[side]:
            du, dv = s.Domain(0), s.Domain(1)
            for i in range(81):
                for j in range(41):
                    y = s.PointAt(du.ParameterAt(i / 80.0), dv.ParameterAt(j / 40.0)).Y
                    if y * sign < -1e-9:
                        count += 1
    return count


def stored_config(ctx):
    text = ctx.doc.Strings.GetValue(DOC_KEY)
    if not text:
        raise BuildError("This document holds no S60 configuration; run Generate first")
    return make_config(json.loads(text))


def print_report(ctx, solid, cfg, sets):
    report = solid_report(ctx, solid, cfg)
    log("SOLID: valid=%(valid)s solid=%(is_solid)s manifold=%(is_manifold)s naked=%(naked_edges)d "
        "nonmanifold=%(nonmanifold_edges)d faces=%(faces)d outward=%(outward)s volume=%(volume_m3).3f m3" % report)
    if report["log"]:
        log("Brep validity log: " + report["log"])
    sym = symmetry_error(sets) / ctx.scale
    crossings = side_crossings(sets)
    log("Transverse symmetry error: %.3e m | samples crossing the centreplane: %d" % (sym, crossings))
    h = hydrostatics_from_solid(ctx, solid, cfg)
    target = cfg["CB"] * cfg["LPP"] * cfg["B"] * cfg["T"]
    log("LOA %.3f  B %.3f  D %.3f  T %.3f (input) m" % (h["loa_m"], h["breadth_m"], h["depth_m"], cfg["T"]))
    log("Volume below T: %.3f m3 | target CB*LPP*B*T: %.3f | error %+.3f m3 (%+.4f%%)"
        % (h["volume_m3"], target, h["volume_m3"] - target, 100 * (h["volume_m3"] / target - 1)))
    log("Measured Cb %.5f (requested %.5f) | LCB %+.3f m from midship | KB %.3f m | Awp %.2f m2"
        % (h["cb"], cfg["CB"], h["lcb_from_midship_m"], h["kb_m"], h["waterplane_area_m2"]))
    if abs(h["cb"] - cfg["CB"]) > cfg["SOLID_CB_TOLERANCE"]:
        log("NOTICE: measured Cb differs from the requested value by more than %.4g" % cfg["SOLID_CB_TOLERANCE"])
    report.update(h)
    report["symmetry_error_m"] = sym
    report["centreplane_crossings"] = crossings
    if crossings or sym > 0.001:
        log("WARNING: hull is asymmetric or crosses the centreplane")
    return report


# =============================================================================================
# Actions
# =============================================================================================

def add_caps_and_solid(ctx, cfg):
    """Derive caps and solid from the CURRENT shell surfaces. Old caps/solid are replaced
    only after the new ones have been built and validated."""
    ctx.delete(ctx.objects("diagnostic"))
    sets, faces = closure_faces(ctx, cfg)
    solid = None
    if cfg["CREATE_SOLID"]:
        solid = join_solid(ctx, sets, faces)
        report = solid_report(ctx, solid, cfg)
        if not report["ok"]:
            raise BuildError("Joined brep failed validation: %s" % report)
    ctx.delete(ctx.objects("cap"))
    for name, brep in faces:
        ctx.doc.Objects.AddBrep(brep, ctx.attributes(name, "Closures", "cap"))
    if solid is not None:
        ctx.delete(ctx.objects("solid"))
        ctx.doc.Objects.AddBrep(solid, ctx.attributes("S60_Hull_Solid", "Solid", "solid"))
        print_report(ctx, solid, cfg, sets)
        layer = ctx.doc.Layers[ctx.layer("Solid")]
        layer.IsVisible = False     # keeps picking of editable surfaces unambiguous
        log("Closed solid is on layer S60::Solid (hidden; switch the layer on to see it)")
    return solid


def generate(overrides, ctx=None):
    ctx = ctx or Context()
    cfg = make_config(overrides)
    edited = edited_surfaces(ctx)
    if edited and not cfg["OVERWRITE_EDITED_SURFACES"]:
        raise BuildError("Generate stopped: %d surface(s) carry manual edits (%s). Nothing was changed. "
                         "Use the Rebuild action to keep them, or set OVERWRITE_EDITED_SURFACES=True "
                         "(edited surfaces are then moved to layer S60::Backup, not deleted)."
                         % (len(edited), ", ".join(o.Attributes.Name for o in edited)))
    log("Stage 1/4: parent-form interpolation, fairing and Cb solve")
    model = hull.build_model(overrides, log=log)
    log("Surface model: Cb %.5f, station shift run %+.4f entrance %+.4f" % ((model.hydro["cb"],) + model.shift))

    log("Stage 2/4: NURBS surfaces")
    desc = topology.describe(model)
    surfaces = [(s["name"], nurbs_surface(ctx, s["ku"], s["kv"], s["net"])) for s in desc["shells"]]
    for obj in edited:
        attr = obj.Attributes.Duplicate()
        attr.LayerIndex = ctx.layer("Backup")
        attr.SetUserString("s60_role", "backup")
        ctx.doc.Objects.ModifyAttributes(obj, attr, True)
        log("Edited surface %s kept on S60::Backup" % obj.Attributes.Name)
    ctx.delete(ctx.objects("shell", "cap", "solid", "curve", "diagnostic"))
    for name, srf in surfaces:
        attr = ctx.attributes(name, "Starboard" if name.endswith("Starboard") else "Port", "shell")
        attr.SetUserString("s60_hash", surface_hash(srf))
        gid = ctx.doc.Objects.AddSurface(srf, attr)
        if gid == System.Guid.Empty:
            raise BuildError("AddSurface failed for " + name)
        log("  %s: %d x %d control points, degree 3 x 3" % (name, srf.Points.CountU, srf.Points.CountV))
    ctx.doc.Strings.SetString(DOC_KEY, json.dumps(cfg))

    log("Stage 3/4: bottom, deck%s and solid" % (", transom" if cfg["STERN_TYPE"] == "transom" else ""))
    add_caps_and_solid(ctx, cfg)

    log("Stage 4/4: display options")
    if cfg["SHOW_SECTION_CURVES"]:
        add_lines(ctx, cfg)
    if cfg["SHOW_CONTROL_POINTS"]:
        control_points(True, ctx)
    ctx.doc.Views.Redraw()
    log("Generate complete")
    return model


def rebuild(ctx=None):
    ctx = ctx or Context()
    cfg = stored_config(ctx)
    log("Rebuild from current surfaces (%d edited since generation)" % len(edited_surfaces(ctx)))
    control_points(False, ctx)
    add_caps_and_solid(ctx, cfg)
    ctx.doc.Views.Redraw()


def validate(ctx=None):
    """Read-only check of the stored solid."""
    ctx = ctx or Context()
    cfg = stored_config(ctx)
    solids = ctx.objects("solid")
    if len(solids) != 1:
        raise BuildError("Expected exactly one S60 solid, found %d" % len(solids))
    edited = edited_surfaces(ctx)
    if edited:
        log("NOTE: %d surface(s) edited since generation; if you edited after the last Rebuild the "
            "solid is out of date" % len(edited))
    report = print_report(ctx, solids[0].Geometry, cfg, shell_sets(ctx))
    log("VALIDATION %s" % ("PASSED" if report["ok"] else "FAILED"))
    return report


def mirror_to_port(ctx=None):
    """Replace port surfaces by exact mirrors of the (edited) starboard ones."""
    ctx = ctx or Context()
    objs = ctx.objects("shell")
    port = dict((o.Attributes.Name, o) for o in objs if side_of(o) == "Port")
    for obj in objs:
        if side_of(obj) != "Starboard":
            continue
        name = obj.Attributes.Name[:-len("Starboard")] + "Port"
        srf = surface_of(obj).Duplicate()
        srf.Transform(rg.Transform.Mirror(rg.Plane.WorldZX))
        old = port.get(name)
        if old is not None:
            attr = old.Attributes.Duplicate()
            attr.LayerIndex = ctx.layer("Backup")
            attr.SetUserString("s60_role", "backup")
            ctx.doc.Objects.ModifyAttributes(old, attr, True)
        attr = ctx.attributes(name, "Port", "shell")
        original = obj.Attributes.GetUserString("s60_hash")
        edited = surface_hash(surface_of(obj)) != original
        attr.SetUserString("s60_hash", "edited" if edited else surface_hash(srf))
        ctx.doc.Objects.AddSurface(srf, attr)
    ctx.doc.Layers[ctx.layer("Backup")].IsVisible = False
    log("Port surfaces replaced by mirrored starboard (previous ones on S60::Backup). Now run Rebuild.")


def control_points(show, ctx=None):
    ctx = ctx or Context()
    count = 0
    for obj in ctx.objects("shell"):
        obj.GripsOn = show
        count += 1
    ctx.doc.Views.Redraw()
    log("Control points %s on %d shell surfaces" % ("shown" if show else "hidden", count))


def add_lines(ctx, cfg):
    """Stations, waterlines and buttocks cut from the shells, plus published parent offsets."""
    shells = [surface_of(o).ToBrep() for o in ctx.objects("shell")]
    L, B, T, D, s = cfg["LPP"], cfg["B"], cfg["T"], cfg["D"], ctx.scale
    planes = []
    for k in range(1, 20):
        planes.append(("Station_%02d" % k, rg.Plane(rg.Point3d((L * k / 20.0 - L / 2) * s, 0, 0), rg.Vector3d.XAxis)))
    for z in [T * f for f in (0.075, 0.25, 0.5, 0.75, 1.0)]:
        planes.append(("Waterline_%.2f" % z, rg.Plane(rg.Point3d(0, 0, z * s), rg.Vector3d.ZAxis)))
    for f in (0.25, 0.5, 0.75):
        planes.append(("Buttock_%.2f" % (f * B / 2), rg.Plane(rg.Point3d(0, f * B / 2 * s, 0), rg.Vector3d.YAxis)))
        planes.append(("Buttock_-%.2f" % (f * B / 2), rg.Plane(rg.Point3d(0, -f * B / 2 * s, 0), rg.Vector3d.YAxis)))
    for name, plane in planes:
        for brep in shells:
            ok, curves, _ = rg.Intersect.Intersection.BrepPlane(brep, plane, ctx.tol)
            if ok and curves is not None:
                for c in curves:
                    ctx.doc.Objects.AddCurve(c, ctx.attributes(name, "Lines", "curve"))
    # published offsets of the nearest parent, at its own natural lengths, scaled to B and T
    cb = min(offsets.PARENT_CB, key=lambda v: abs(v - cfg["CB"]))
    parent = offsets.PARENTS[cb]
    for st, row in zip(offsets.STATIONS, parent["offsets"]):
        x = (L * (20 - st) / 20.0 - L / 2) * s
        pts = []
        for j, zt in enumerate(offsets.LINES_Z_OVER_T):
            if zt * T <= D + 1e-9:
                pts.append(rg.Point3d(x, -row[j] * parent["max_half_breadth"][j] * B / 2 * s, zt * T * s))
        ctx.doc.Objects.AddPolyline(System.Array[rg.Point3d](pts),
                                    ctx.attributes("Parent_%.2f_st%s" % (cb, st), "ParentOffsets", "curve"))


def export(overrides=None, ctx=None):
    ctx = ctx or Context()
    cfg = stored_config(ctx)
    cfg.update(dict((k, v) for k, v in (overrides or {}).items() if k.startswith("EXPORT")))
    solids = ctx.objects("solid")
    if len(solids) != 1:
        raise BuildError("Export needs exactly one S60 solid, found %d" % len(solids))
    report = solid_report(ctx, solids[0].Geometry, cfg)
    if not report["ok"]:
        raise BuildError("Export refused, solid is not valid and closed: %s" % report)
    if edited_surfaces(ctx):
        log("NOTE: surfaces were edited; make sure Rebuild was run after the last edit")
    folder = cfg["EXPORT_DIRECTORY"] or (os.path.dirname(ctx.doc.Path) if ctx.doc.Path else os.path.expanduser("~"))
    if not os.path.isdir(folder):
        os.makedirs(folder)
    layer = ctx.doc.Layers[ctx.layer("Solid")]
    layer.IsVisible = True
    written = []
    for flag, ext in (("EXPORT_STEP", ".stp"), ("EXPORT_IGES", ".igs")):
        if not cfg[flag]:
            continue
        path = os.path.join(folder, cfg["EXPORT_NAME"] + ext)
        if os.path.exists(path):
            os.remove(path)
        ctx.doc.Objects.UnselectAll()
        ctx.doc.Objects.Select(solids[0].Id)
        Rhino.RhinoApp.RunScript('_-Export "%s" _Enter _Enter' % path, False)
        if not os.path.isfile(path) or os.path.getsize(path) == 0:
            raise BuildError("Export did not create %s. Select S60_Hull_Solid and use File > Export Selected." % path)
        log("Exported %s (%d bytes)" % (path, os.path.getsize(path)))
        written.append(path)
    ctx.doc.Objects.UnselectAll()
    return written


ACTIONS = ("Generate", "Rebuild", "Validate", "PointsOn", "PointsOff", "MirrorToPort", "Export")


def run(action, overrides):
    try:
        if action == "Ask":
            import rhinoscriptsyntax as rs
            action = rs.GetString("Series 60 action", "Generate", list(ACTIONS))
            if action is None:
                return
        lookup = dict((a.lower(), a) for a in ACTIONS)
        action = lookup.get(str(action).lower())
        if action == "Generate":
            generate(overrides)
        elif action == "Rebuild":
            rebuild()
        elif action == "Validate":
            validate()
        elif action == "PointsOn":
            control_points(True)
        elif action == "PointsOff":
            control_points(False)
        elif action == "MirrorToPort":
            mirror_to_port()
        elif action == "Export":
            export(overrides)
        else:
            log("Unknown action. Choose one of: " + ", ".join(ACTIONS))
    except (ConfigError, BuildError) as exc:
        log("FAILED: %s" % exc)
