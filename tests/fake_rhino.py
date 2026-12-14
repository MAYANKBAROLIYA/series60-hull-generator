# -*- coding: utf-8 -*-
"""STAND-IN for the small part of RhinoCommon the backend uses, built on OpenCASCADE.

It exists so the backend's own logic (naming, caps, hashing, rebuild, mirroring) can be
executed outside Rhino. Passing against this says NOTHING about Rhino's geometry kernel;
only tests/rhino_selftest.py run inside Rhino does."""
import math
import sys
import types
import uuid

from OCP.gp import gp_Pnt, gp_Pln, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepLib import BRepLib
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopoDS import TopoDS

from s60hull import bspline as bs
from s60hull import occ_backend as occ

K = occ.SCALE


class Point3d:
    def __init__(self, x, y, z):
        self.X, self.Y, self.Z = float(x), float(y), float(z)

    def t(self):
        return (self.X, self.Y, self.Z)

    def DistanceTo(self, o):
        return math.dist(self.t(), o.t())


class Vector3d(Point3d):
    pass


Vector3d.XAxis, Vector3d.YAxis, Vector3d.ZAxis = Vector3d(1, 0, 0), Vector3d(0, 1, 0), Vector3d(0, 0, 1)


class Plane:
    def __init__(self, origin, normal):
        self.origin, self.normal = origin, normal


Plane.WorldZX = Plane(Point3d(0, 0, 0), Vector3d(0, 1, 0))


class Transform:
    @staticmethod
    def Mirror(plane):
        assert plane is Plane.WorldZX
        return "mirror-y"


class Interval:
    def __init__(self, a, b):
        self.T0, self.T1 = a, b
        self.Mid = 0.5 * (a + b)

    def ParameterAt(self, t):
        return self.T0 + t * (self.T1 - self.T0)


class Curve:
    """One or more B-spline segments (knots, points, degree)."""

    def __init__(self, segments):
        self.segments = [dict(s, points=list(s["points"])) for s in segments]

    @property
    def Domain(self):
        return Interval(0.0, float(len(self.segments)))

    def PointAt(self, t):
        n = min(int(t), len(self.segments) - 1)
        s = self.segments[n]
        a, b = s["knots"][0], s["knots"][-1]
        return Point3d(*bs.curve_point(s["knots"], s["points"], a + (t - n) * (b - a), s["degree"]))

    PointAtStart = property(lambda self: Point3d(*self.segments[0]["points"][0]))
    PointAtEnd = property(lambda self: Point3d(*self.segments[-1]["points"][-1]))
    IsClosed = property(lambda self: self.PointAtStart.DistanceTo(self.PointAtEnd) < 1e-6)

    def ClosestPoint(self, p):
        n = 400 * len(self.segments)
        best = min((self.PointAt(len(self.segments) * i / n).DistanceTo(p), len(self.segments) * i / n) for i in range(n + 1))
        lo, hi = best[1] - len(self.segments) / n, best[1] + len(self.segments) / n
        lo, hi = max(0.0, lo), min(float(len(self.segments)), hi)
        for _ in range(50):
            a, b = lo + (hi - lo) / 3, hi - (hi - lo) / 3
            if self.PointAt(a).DistanceTo(p) < self.PointAt(b).DistanceTo(p):
                hi = b
            else:
                lo = a
        return True, 0.5 * (lo + hi)

    def GetLength(self):
        n = 100 * len(self.segments)
        pts = [self.PointAt(len(self.segments) * i / n) for i in range(n + 1)]
        return sum(a.DistanceTo(b) for a, b in zip(pts[:-1], pts[1:]))

    def DuplicateCurve(self):
        return Curve(self.segments)

    def Reverse(self):
        out = []
        for s in reversed(self.segments):
            a, b = s["knots"][0], s["knots"][-1]
            out.append({"knots": [a + b - k for k in reversed(s["knots"])], "points": s["points"][::-1], "degree": s["degree"]})
        self.segments = out
        return True

    @staticmethod
    def JoinCurves(curves, tol):
        todo = [Curve(c.segments) for c in curves if c.GetLength() > tol]
        out = []
        while todo:
            chain = todo.pop(0)
            grown = True
            while grown and not chain.IsClosed:
                grown = False
                for i, c in enumerate(todo):
                    if c.PointAtStart.DistanceTo(chain.PointAtEnd) <= tol:
                        chain.segments += c.segments
                    elif c.PointAtEnd.DistanceTo(chain.PointAtEnd) <= tol:
                        c.Reverse()
                        chain.segments += c.segments
                    elif c.PointAtEnd.DistanceTo(chain.PointAtStart) <= tol:
                        chain.segments = c.segments + chain.segments
                    elif c.PointAtStart.DistanceTo(chain.PointAtStart) <= tol:
                        c.Reverse()
                        chain.segments = c.segments + chain.segments
                    else:
                        continue
                    todo.pop(i)
                    grown = True
                    break
            out.append(chain)
        return out


class LineCurve(Curve):
    def __init__(self, a, b):
        Curve.__init__(self, [{"knots": [0.0, 0.0, 1.0, 1.0], "points": [a.t(), b.t()], "degree": 1}])


class _Points:
    def __init__(self, owner, nu, nv):
        self.owner, self.CountU, self.CountV = owner, nu, nv

    def SetPoint(self, i, j, p):
        self.owner.net[i][j] = p.t()
        return True

    def GetControlPoint(self, i, j):
        return types.SimpleNamespace(Location=Point3d(*self.owner.net[i][j]))


class Surface:
    pass


class NurbsSurface(Surface):
    def __init__(self, nu, nv, du=3, dv=3):
        self.net = [[(0.0, 0.0, 0.0)] * nv for _ in range(nu)]
        self.du = du
        self.KnotsU = [0.0] * (nu + 2)
        self.KnotsV = [0.0] * (nv + du - 1) if du != 3 else [0.0] * (nv + 2)
        self.Points = _Points(self, nu, nv)
        self.IsValid = True

    @staticmethod
    def Create(dim, rational, ou, ov, nu, nv):
        assert (dim, rational, ou, ov) == (3, False, 4, 4)
        return NurbsSurface(nu, nv)

    @staticmethod
    def CreateRuledSurface(a, b):
        raise NotImplementedError("ruled fallback is not modelled by the stand-in")

    def full(self):
        ku = [self.KnotsU[0]] + list(self.KnotsU) + [self.KnotsU[-1]]
        kv = [self.KnotsV[0]] + list(self.KnotsV) + [self.KnotsV[-1]]
        return ku, kv

    def Domain(self, d):
        k = self.full()[d]
        return Interval(k[0], k[-1])

    def PointAt(self, u, v):
        ku, kv = self.full()
        return Point3d(*bs.surface_point(ku, kv, self.net, u, v))

    def IsoCurve(self, direction, parameter):
        ku, kv = self.full()
        if direction == 0:
            pts = [bs.curve_point(kv, row, parameter) for row in self.net]
            return Curve([{"knots": ku, "points": pts, "degree": 3}])
        cols = [[self.net[i][j] for i in range(len(self.net))] for j in range(len(self.net[0]))]
        pts = [bs.curve_point(ku, col, parameter) for col in cols]
        return Curve([{"knots": kv, "points": pts, "degree": 3}])

    def ClosestPoint(self, p):
        du, dv = self.Domain(0), self.Domain(1)
        best = None
        uc, vc, su, sv = du.Mid, dv.Mid, (du.T1 - du.T0) / 2, (dv.T1 - dv.T0) / 2
        for _ in range(9):
            for i in range(-6, 7):
                for j in range(-6, 7):
                    u = min(du.T1, max(du.T0, uc + su * i / 6))
                    v = min(dv.T1, max(dv.T0, vc + sv * j / 6))
                    d = self.PointAt(u, v).DistanceTo(p)
                    if best is None or d < best[0]:
                        best = (d, u, v)
            _, uc, vc = best
            su, sv = su / 4, sv / 4
        return True, best[1], best[2]

    def ToNurbsSurface(self):
        return self.Duplicate()

    def Duplicate(self):
        c = NurbsSurface(len(self.net), len(self.net[0]))
        c.net = [list(r) for r in self.net]
        c.KnotsU, c.KnotsV = list(self.KnotsU), list(self.KnotsV)
        return c

    def Transform(self, xf):
        assert xf == "mirror-y"
        self.net = [[(p[0], -p[1], p[2]) for p in r] for r in self.net]

    def ToBrep(self):
        return Brep(surface=self.Duplicate())


class _List(list):
    Count = property(len)


class EdgeAdjacency:
    Naked, Interior, NonManifold = "naked", "interior", "nonmanifold"


class BrepSolidOrientation:
    Inward, Outward = "in", "out"


class BoundingBox:
    def __init__(self, a, b):
        self.Min, self.Max = a, b


class Brep:
    def __init__(self, surface=None, shape=None):
        self.surface, self.shape = surface, shape
        if shape is None:
            ku, kv = surface.full()
            data = {"net": surface.net, "ku": ku, "kv": kv}
            self.shape = BRepBuilderAPI_MakeFace(occ.surface(data), 1e-6).Face()

    IsSurface = property(lambda self: self.surface is not None)

    @property
    def Faces(self):
        if self.surface is not None:
            srf = self.surface
            return _List([types.SimpleNamespace(UnderlyingSurface=lambda: srf)])
        from OCP.TopAbs import TopAbs_FACE
        return _List(occ.explore(self.shape, TopAbs_FACE))

    def _check(self):
        return occ.check_solid(self.shape, self_intersection=False)

    @property
    def Edges(self):
        r = self._check()
        return [types.SimpleNamespace(Valence=EdgeAdjacency.Naked) for _ in range(r["naked_edges"])] + \
               [types.SimpleNamespace(Valence=EdgeAdjacency.NonManifold) for _ in range(r["nonmanifold_edges"])]

    IsSolid = property(lambda self: self._check()["solids"] == 1 and self._check()["naked_edges"] == 0)
    IsValid = property(lambda self: self._check()["brep_valid"])
    IsManifold = property(lambda self: self._check()["nonmanifold_edges"] == 0)

    @property
    def SolidOrientation(self):
        return BrepSolidOrientation.Outward if occ.volume_properties(self.shape)[0] > 0 else BrepSolidOrientation.Inward

    def DuplicateBrep(self):
        return Brep(surface=self.surface, shape=self.shape)

    def GetBoundingBox(self, accurate):
        lo, hi = occ.bounding_box(self.shape)
        return BoundingBox(Point3d(*[v / K for v in lo]), Point3d(*[v / K for v in hi]))

    @staticmethod
    def CreatePlanarBreps(curves, tol):
        segments = [s for c in curves for s in c.segments]
        try:
            return [Brep(shape=occ.planar_face(segments, "planar"))]
        except RuntimeError:
            return None

    @staticmethod
    def JoinBreps(breps, tol):
        sew = BRepBuilderAPI_Sewing(tol * K)
        for b in breps:
            sew.Add(b.shape)
        sew.Perform()
        out = []
        for shell in occ.explore(sew.SewedShape(), TopAbs_SHELL):
            solid = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(shell)).Solid()
            BRepLib.OrientClosedSolid_s(solid)
            out.append(Brep(shape=solid))
        return out

    @staticmethod
    def CreateFromBox(bb):
        return Brep(shape=BRepPrimAPI_MakeBox(gp_Pnt(*[v * K for v in bb.Min.t()]), gp_Pnt(*[v * K for v in bb.Max.t()])).Shape())

    @staticmethod
    def CreateBooleanIntersection(a, b, tol):
        return [Brep(shape=BRepAlgoAPI_Common(a.shape, b.shape).Shape())]


class VolumeMassProperties:
    @staticmethod
    def Compute(brep):
        v, c = occ.volume_properties(brep.shape)
        return types.SimpleNamespace(Volume=v / K ** 3, Centroid=Point3d(*[x / K for x in c]))


class AreaMassProperties:
    @staticmethod
    def Compute(curve):
        pts = [curve.PointAt(curve.Domain.T1 * i / 20000.0) for i in range(20001)]
        a = 0.5 * sum(p.X * q.Y - q.X * p.Y for p, q in zip(pts[:-1], pts[1:]))
        return types.SimpleNamespace(Area=abs(a))


class Intersection:
    @staticmethod
    def BrepPlane(brep, plane, tol):
        from OCP.TopAbs import TopAbs_EDGE
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        n = plane.normal.t()
        pln = gp_Pln(gp_Pnt(*[v * K for v in plane.origin.t()]), gp_Dir(*n))
        sec = BRepAlgoAPI_Section(brep.shape, pln)
        sec.Build()
        curves = []
        for e in occ.explore(sec.Shape(), TopAbs_EDGE):
            c = BRepAdaptor_Curve(TopoDS.Edge_s(e))
            a, b = c.FirstParameter(), c.LastParameter()
            pts = []
            for i in range(201):
                p = c.Value(a + (b - a) * i / 200.0)
                pts.append((p.X() / K, p.Y() / K, p.Z() / K))
            curves.append(Curve([{"knots": [0.0] + [float(i) for i in range(201)] + [200.0], "points": pts, "degree": 1}]))
        return True, curves, []


class _Attributes:
    def __init__(self):
        self.Name, self.LayerIndex, self.strings = "", 0, {}

    def SetUserString(self, k, v):
        self.strings[k] = v
        return True

    def GetUserString(self, k):
        return self.strings.get(k)

    def Duplicate(self):
        a = _Attributes()
        a.Name, a.LayerIndex, a.strings = self.Name, self.LayerIndex, dict(self.strings)
        return a


class _Object:
    def __init__(self, geometry, attr):
        self.Id, self.Geometry, self.Attributes, self.GripsOn = uuid.uuid4(), geometry, attr, False


class _ObjectTable:
    def __init__(self):
        self.items = {}

    def _add(self, g, attr):
        o = _Object(g, attr)
        self.items[o.Id] = o
        return o.Id

    def AddSurface(self, s, attr):
        return self._add(s.ToBrep(), attr)

    def AddBrep(self, b, attr):
        return self._add(b, attr)

    def AddCurve(self, c, attr):
        return self._add(c, attr)

    AddPolyline = AddCurve

    def UnselectAll(self):
        return 0

    def Select(self, oid):
        return True

    def Delete(self, obj, quiet, ignore):
        return self.items.pop(obj.Id, None) is not None

    def GetObjectList(self, settings):
        return list(self.items.values())

    def ModifyAttributes(self, obj, attr, quiet):
        obj.Attributes = attr
        return True

    def Replace(self, oid, geometry):
        self.items[oid].Geometry = geometry.ToBrep() if isinstance(geometry, NurbsSurface) else geometry
        return True


class _Layers(list):
    def FindByFullPath(self, path, missing):
        for i, layer in enumerate(self):
            full = layer.Name
            for parent in self:
                if parent.Id == layer.ParentLayerId:
                    full = parent.Name + "::" + layer.Name
            if full == path:
                return i
        return missing

    def Add(self, layer):
        self.append(layer)
        return len(self) - 1


class _Layer:
    def __init__(self):
        self.Id, self.Name, self.ParentLayerId, self.IsVisible = uuid.uuid4(), "", None, True


class _Doc:
    def __init__(self):
        self.Objects, self.Layers = _ObjectTable(), _Layers()
        strings = {}
        self.Strings = types.SimpleNamespace(SetString=strings.__setitem__, GetValue=strings.get)
        self.Views = types.SimpleNamespace(Redraw=lambda: None)
        self.ModelUnitSystem, self.ModelAbsoluteTolerance, self.Path = "m", 0.001, None


class _Array:
    def __getitem__(self, kind):
        return list


def install(verbose=False):
    rhino = types.ModuleType("Rhino")
    geometry = types.ModuleType("Rhino.Geometry")
    for obj in (Point3d, Vector3d, Plane, Transform, Interval, Curve, LineCurve, Surface, NurbsSurface, Brep,
                EdgeAdjacency, BrepSolidOrientation, BoundingBox, VolumeMassProperties, AreaMassProperties):
        setattr(geometry, obj.__name__, obj)
    geometry.Intersect = types.SimpleNamespace(Intersection=Intersection)
    rhino.Geometry = geometry
    rhino.RhinoApp = types.SimpleNamespace(WriteLine=(print if verbose else (lambda s: None)),
                                           RunScript=lambda *a: False, Version="STAND-IN (not Rhino)")
    rhino.RhinoMath = types.SimpleNamespace(UnitScale=lambda a, b: 1.0)
    rhino.UnitSystem = types.SimpleNamespace(Meters="m")
    rhino.RhinoDoc = types.SimpleNamespace(CreateHeadless=lambda path: _Doc())
    rhino.DocObjects = types.SimpleNamespace(Layer=_Layer, ObjectAttributes=_Attributes,
                                             ObjectEnumeratorSettings=types.SimpleNamespace)
    system = types.ModuleType("System")
    system.Guid = types.SimpleNamespace(Empty=None)
    system.Array = _Array()
    sc = types.ModuleType("scriptcontext")
    sc.doc = _Doc()
    sys.modules.update({"Rhino": rhino, "Rhino.Geometry": geometry, "System": system, "scriptcontext": sc})
