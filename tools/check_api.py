"""List the stub signatures of every RhinoCommon member the backend relies on.
usage: python -I check_api.py <unpacked Rhino-stubs directory>  (the .pyi files are only read as text)"""
import os, re, sys

MEMBERS = """NurbsSurface.Create NurbsSurface.CreateRuledSurface NurbsSurfaceKnotList.__setitem__
NurbsSurfacePointList.SetPoint NurbsSurfacePointList.GetPoint NurbsSurfacePointList.CountU
Surface.IsoCurve Surface.ClosestPoint Surface.PointAt Surface.ToNurbsSurface Surface.ToBrep Surface.Domain
Brep.IsSurface Brep.CreatePlanarBreps Brep.JoinBreps Brep.CreateFromBox Brep.CreateBooleanIntersection
Brep.IsValidWithLog Brep.IsSolid Brep.IsManifold Brep.SolidOrientation Brep.Flip Brep.DuplicateBrep
BrepEdge.Valence BrepFace.UnderlyingSurface Curve.JoinCurves Curve.ClosestPoint Curve.DuplicateCurve
Curve.GetLength Curve.Reverse VolumeMassProperties.Compute AreaMassProperties.Compute Intersection.BrepPlane
GeometryBase.GetBoundingBox GeometryBase.Transform Transform.Mirror RhinoMath.UnitScale RhinoApp.RunScript
RhinoApp.WriteLine RhinoDoc.CreateHeadless ObjectTable.AddSurface ObjectTable.AddBrep ObjectTable.AddCurve
ObjectTable.AddPolyline ObjectTable.Delete ObjectTable.Unlock ObjectTable.Show ObjectTable.ModifyAttributes
ObjectTable.GetObjectList ObjectTable.Select ObjectTable.UnselectAll ObjectTable.FindId ObjectTable.Replace
LayerTable.FindByFullPath LayerTable.Add StringTable.SetString StringTable.GetValue RhinoObject.GripsOn
RhinoObject.GetGrips GripObject.Move ObjectTable.GripUpdate
ObjectAttributes.SetUserString ObjectAttributes.GetUserString""".split()

def collect(root):
    """The stubs are not strictly valid Python, so read them line by line."""
    found = {}
    for dirpath, _, files in os.walk(root):
        for f in files:
            if not f.endswith(".pyi"):
                continue
            cls = None
            for line in open(os.path.join(dirpath, f), encoding="utf-8"):
                m = re.match(r"\s*class\s+(\w+)", line)
                if m:
                    cls = m.group(1)
                    continue
                m = re.match(r"\s+def\s+(\w+)\((.*)\)\s*->\s*(.*?):", line)
                if m and cls:
                    found.setdefault((cls, m.group(1)), []).append("(%s) -> %s" % (m.group(2), m.group(3)))
    return found

def main(root):
    found = collect(root)
    missing = []
    for member in MEMBERS:
        sigs = found.get(tuple(member.split(".")), [])
        if not sigs:
            missing.append(member)
        else:
            print("%s  [%d overload(s)]" % (member, len(sigs)))
            for s in sigs:
                print("      " + s)
    print("NOT FOUND:", missing)

if __name__ == "__main__":
    main(sys.argv[1])
