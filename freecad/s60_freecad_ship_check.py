# -*- coding: utf-8 -*-
"""Import the exported STEP into FreeCAD, create a Ship object and run Ship hydrostatics.

Run from the FreeCAD Python console, or headless:
    S60_STEP=/path/S60_hull.step freecadcmd s60_freecad_ship_check.py
Needs the Ship workbench (Addon Manager -> "Ship"). Edit the numbers below for other designs."""
import os
import sys

import FreeCAD as App
import Part
from FreeCAD import Units

STEP_FILE = os.environ.get("S60_STEP", "S60_hull.step")
LPP, B, T = (float(os.environ.get(k, d)) for k, d in (("S60_LPP", 107.5), ("S60_B", 19.2), ("S60_T", 7.0)))
SHIP_MOD = os.environ.get("S60_SHIP_MOD", "")      # only if the workbench is not installed as an addon
if SHIP_MOD:
    import freecad
    freecad.__path__.append(os.path.join(SHIP_MOD, "freecad"))

from freecad.ship import Instance
from freecad.ship.shipHydrostatics import Tools as Hydro

shape = Part.read(STEP_FILE)
print("shape type      :", shape.ShapeType, "| solids:", len(shape.Solids), "| faces:", len(shape.Faces))
assert len(shape.Solids) == 1, "Expected exactly one solid"
solid = shape.Solids[0]
bb = solid.BoundBox
print("valid / closed  :", solid.isValid(), "/", solid.isClosed())
solid.check(True)                                  # raises if the BOP checker finds a fault
print("check(True)     : passed")
print("volume m3       : %.3f" % (solid.Volume / 1e9))
print("bbox m          : X %.3f..%.3f  Y %.3f..%.3f  Z %.3f..%.3f"
      % (bb.XMin / 1e3, bb.XMax / 1e3, bb.YMin / 1e3, bb.YMax / 1e3, bb.ZMin / 1e3, bb.ZMax / 1e3))
com = solid.CenterOfMass
print("centroid y (mm) : %.6f" % com.y)

doc = App.newDocument("S60Check")
obj = doc.addObject("Part::FeaturePython", "Ship")
Instance.Ship(obj, [solid])
if getattr(obj, "ViewObject", None) is not None:
    Instance.ViewProviderShip(obj.ViewObject)
obj.Length = Units.parseQuantity("%f m" % LPP)
obj.Breadth = Units.parseQuantity("%f m" % B)
obj.Draft = Units.parseQuantity("%f m" % T)
doc.recompute()

draft = obj.Draft
disp, cob, cb = Hydro.displacement(obj, draft=draft)
volume = disp.getValueAs("kg").Value / 1025.0
farea, cf, face = Hydro.floatingArea(obj, draft=draft)
wet = Hydro.wettedArea(Part.makeShell(solid.Faces), draft=draft)
bmt = Hydro.BMT(obj, face, draft=draft)
cm = Hydro.mainFrameCoeff(obj, draft=draft)
target = float(os.environ.get("S60_CB", 0.784)) * LPP * B * T
print("--- FreeCAD Ship workbench hydrostatics at T = %.3f m ---" % T)
print("displaced volume m3 : %.3f   (CB*LPP*B*T = %.3f, error %+.4f%%)" % (volume, target, 100 * (volume / target - 1)))
print("displacement t      : %.1f" % (disp.getValueAs("kg").Value / 1000.0))
print("Cb (Ship, bbox len) : %.5f" % cb)
print("LCB x from midship m: %+.4f" % (cob.x / 1000.0))
print("KB m                : %.4f" % (cob.z / 1000.0))
print("waterplane area m2  : %.3f   Cf %.4f" % (farea.getValueAs("m^2").Value, cf))
print("wetted area m2      : %.2f" % wet.getValueAs("m^2").Value)
print("BMt m               : %.4f" % bmt.getValueAs("m").Value)
print("Cm                  : %.4f" % cm)
areas = Hydro.areas(obj, 21, draft=draft)
print("sectional areas (x m, A m2):", [(round(x.getValueAs("m").Value, 2), round(a.getValueAs("m^2").Value, 2)) for x, a in areas])
print("S60 FREECAD CHECK COMPLETE")
