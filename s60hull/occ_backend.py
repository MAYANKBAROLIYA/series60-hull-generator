# -*- coding: utf-8 -*-
"""OpenCASCADE backend (pip install cadquery-ocp). OpenCASCADE is FreeCAD's kernel.

Used to verify the geometry independently of Rhino and to write STEP / IGES without it.
Model units here are millimetres, FreeCAD's internal unit."""

from OCP.gp import gp_Pnt, gp_Dir, gp_Pln, gp_Vec
from OCP.TColgp import TColgp_Array2OfPnt, TColgp_Array1OfPnt
from OCP.TColStd import TColStd_Array1OfReal, TColStd_Array1OfInteger
from OCP.Geom import Geom_BSplineSurface, Geom_BSplineCurve
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge,
                                BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing,
                                BRepBuilderAPI_MakeSolid)
from OCP.BRepLib import BRepLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section, BRepAlgoAPI_Check
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_SOLID, TopAbs_SHELL
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPControl import STEPControl_Writer, STEPControl_Reader, STEPControl_AsIs
from OCP.IGESControl import IGESControl_Writer, IGESControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static

from . import topology

SCALE = 1000.0
SEW_TOLERANCE = 0.01  # mm


def _pnt(p):
    return gp_Pnt(p[0] * SCALE, p[1] * SCALE, p[2] * SCALE)


def _knots(full):
    uniq, mult = [], []
    for k in full:
        if uniq and abs(k - uniq[-1]) < 1e-10:
            mult[-1] += 1
        else:
            uniq.append(k)
            mult.append(1)
    K = TColStd_Array1OfReal(1, len(uniq))
    M = TColStd_Array1OfInteger(1, len(uniq))
    for i, (k, m) in enumerate(zip(uniq, mult), 1):
        K.SetValue(i, k)
        M.SetValue(i, m)
    return K, M


def surface(shell):
    net = shell["net"]
    P = TColgp_Array2OfPnt(1, len(net), 1, len(net[0]))
    for i, row in enumerate(net, 1):
        for j, p in enumerate(row, 1):
            P.SetValue(i, j, _pnt(p))
    ku, mu = _knots(shell["ku"])
    kv, mv = _knots(shell["kv"])
    return Geom_BSplineSurface(P, ku, kv, mu, mv, 3, 3)


def curve(c):
    pts = c["points"]
    P = TColgp_Array1OfPnt(1, len(pts))
    for i, p in enumerate(pts, 1):
        P.SetValue(i, _pnt(p))
    k, m = _knots(c["knots"])
    return Geom_BSplineCurve(P, k, m, c["degree"])


def _degenerate(c):
    pts = c["points"]
    return max(max(abs(p[k] - pts[0][k]) for k in range(3)) for p in pts) < 1e-9


def planar_face(curves, name):
    """Order the boundary curves end-to-start and make one planar face."""
    todo = [c for c in curves if not _degenerate(c)]
    ordered = [todo.pop(0)]
    reverse = [False]
    end = ordered[0]["points"][-1]
    while todo:
        for n, c in enumerate(todo):
            a, b = c["points"][0], c["points"][-1]
            if max(abs(a[k] - end[k]) for k in range(3)) < 1e-6:
                end = b
            elif max(abs(b[k] - end[k]) for k in range(3)) < 1e-6:
                end = a
            else:
                continue
            ordered.append(todo.pop(n))
            break
        else:
            raise RuntimeError("%s: boundary is open at %s; %d curves unused" % (name, end, len(todo)))
    wire = BRepBuilderAPI_MakeWire()
    for c in ordered:
        wire.Add(BRepBuilderAPI_MakeEdge(curve(c)).Edge())
    if not wire.IsDone():
        raise RuntimeError("%s: wire construction failed (%d curves)" % (name, len(ordered)))
    face = BRepBuilderAPI_MakeFace(wire.Wire(), True)
    if not face.IsDone():
        raise RuntimeError("%s: planar face construction failed" % name)
    return face.Face()


def explore(shape, kind):
    ex = TopExp_Explorer(shape, kind)
    out = []
    while ex.More():
        out.append(ex.Current())
        ex.Next()
    return out


def build_solid(model):
    desc = topology.describe(model)
    sew = BRepBuilderAPI_Sewing(SEW_TOLERANCE)
    faces = {}
    for shell in desc["shells"]:
        faces[shell["name"]] = BRepBuilderAPI_MakeFace(surface(shell), 1e-6).Face()
    for cap in desc["caps"]:
        faces[cap["name"]] = planar_face(cap["curves"], cap["name"])
    for f in faces.values():
        sew.Add(f)
    sew.Perform()
    sewn = sew.SewedShape()
    shells = explore(sewn, TopAbs_SHELL)
    if len(shells) != 1:
        raise RuntimeError("Sewing produced %d shells (free edges %d, multiple edges %d)"
                           % (len(shells), sew.NbFreeEdges(), sew.NbMultipleEdges()))
    solid = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(shells[0])).Solid()
    BRepLib.OrientClosedSolid_s(solid)
    return solid, faces


def volume_properties(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props, 1.0e-7, True)
    c = props.CentreOfMass()
    return props.Mass(), (c.X(), c.Y(), c.Z())


def area_of(shape):
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, props)
    return props.Mass()


def bounding_box(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    lo, hi = box.CornerMin(), box.CornerMax()
    return (lo.X(), lo.Y(), lo.Z()), (hi.X(), hi.Y(), hi.Z())


def check_solid(shape, self_intersection=True):
    """Topology report. 'ok' is True only if every test passes."""
    solids = explore(shape, TopAbs_SOLID)
    emap = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_EDGE, TopAbs_FACE, emap)
    naked = nonmanifold = degenerate = 0
    for i in range(1, emap.Size() + 1):
        edge = TopoDS.Edge_s(emap.FindKey(i))
        if BRep_Tool.Degenerated_s(edge):
            degenerate += 1
            continue
        n = emap.FindFromIndex(i).Size()
        if n < 2:
            naked += 1
        elif n > 2:
            nonmanifold += 1
    faces = explore(shape, TopAbs_FACE)
    tiny = sum(1 for f in faces if area_of(f) < 1.0)  # < 1 mm^2
    valid = BRepCheck_Analyzer(shape).IsValid()
    report = {"solids": len(solids), "faces": len(faces), "brep_valid": valid,
              "naked_edges": naked, "nonmanifold_edges": nonmanifold, "zero_area_faces": tiny,
              "volume_m3": volume_properties(shape)[0] / SCALE ** 3 if solids else 0.0}
    if self_intersection:
        checker = BRepAlgoAPI_Check(shape, True, True)  # small edges, self-interference
        report["no_self_interference"] = checker.IsValid()
    report["ok"] = (report["solids"] == 1 and valid and naked == 0 and nonmanifold == 0
                    and tiny == 0 and report["volume_m3"] > 0
                    and report.get("no_self_interference", True))
    return report


def underwater(shape, draught_m):
    lo, hi = bounding_box(shape)
    box = BRepPrimAPI_MakeBox(gp_Pnt(lo[0] - 1e4, lo[1] - 1e4, lo[2] - 1e4),
                              gp_Pnt(hi[0] + 1e4, hi[1] + 1e4, draught_m * SCALE)).Shape()
    op = BRepAlgoAPI_Common(shape, box)
    if not op.IsDone():
        raise RuntimeError("Boolean common at draught %.3f m failed" % draught_m)
    return op.Shape()


def write_step(shape, path):
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    if writer.Write(path) != IFSelect_RetDone:
        raise RuntimeError("STEP write failed: " + path)


def read_step(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError("STEP read failed: " + path)
    reader.TransferRoots()
    return reader.OneShape()


def write_iges(shape, path):
    writer = IGESControl_Writer("MM", 1)  # 1 = B-rep mode
    writer.AddShape(shape)
    writer.ComputeModel()
    if not writer.Write(path):
        raise RuntimeError("IGES write failed: " + path)


def read_iges(path):
    reader = IGESControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError("IGES read failed: " + path)
    reader.TransferRoots()
    return reader.OneShape()
