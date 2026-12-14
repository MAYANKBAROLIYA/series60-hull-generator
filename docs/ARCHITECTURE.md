# Geometry architecture

**Source data.** DTMB Report 1712 (Todd), Series 60 parents Cb 0.60/0.65/0.70/0.75/0.80; 21 stations, 8 lines (flat of bottom to 1.5T). `offsets.py` is a transcription from a secondary online reproduction of the report; it was cross-checked (integrated area fractions, Cb, LCB match the report's values) but is **not certified**. Everything else is interpolation/reconstruction:

- **Parent blending** at equal normalised entrance/run fraction s (distance from perpendicular / natural length from report Table 2), PCHIP in s, and PCHIP in w = sqrt(z/T) vertically (gives horizontal tangent where the bilge leaves the flat bottom).
- **Cb hit**: Lackenby-type shift s' = s + c s(1-s) in run and entrance; keeps ends and shoulders, keeps the three lengths and the sections. CB is never altered; if |c| would exceed MAX_STATION_SHIFT the incompatibility report is issued.
- **Parallel body**: exact prismatic midship section (constrained control rows).
- **Topsides** above T: flare term (zero value/slope at T) only in the ends, capped at B/2, so max breadth = B exactly.
- **Ends**: stem contour = forefoot radius + rake*((z-T)/(D-T))^1.5 (+ bulb); stern = planar transom at AP, or cruiser counter (PCHIP overhang from 0.75T, rounded G1 across centreline).

**Surface.** One cubic B-spline surface per side from stern to stem: u = x along the ship, v with z = D v^2 exactly (waterlines are iso-v; bilge leaves the flat bottom tangentially). Net fitted by penalised least squares (tensor-product normal equations, banded Cholesky) with constraints: prismatic PMB, stem on centreplane (single pointed stem line from keel to deck head), bounds, monotone control polygons for conventional bows (variation-diminishing => no humps/tumblehome). No separate bow patch or Sweep2: the sharp stem is intentionally G0 across the centreplane, everything else is C2. The shell is split at the PMB shoulders by exact knot insertion into Aft / ParallelBody / Bow objects (geometry identical, C2 across seams).

**Closures** are built from the actual shell edge curves: planar bottom (keel edges), deck (deck edges), transom (aft edges). Cruiser: no cap. If edited out of plane a ruled surface is used. Solid = joined shells + caps; checked for IsValid, IsSolid, manifold, naked/non-manifold edges, outward orientation, positive volume.

**Hydrostatics** are Gauss-integrated on the NURBS surface (Cb, LCB, KB, Awp, BMt...) and independently re-measured from the Rhino solid by Boolean with a box (Rhino) / OpenCASCADE (tests). Target volume CB*LPP*B*T = 11327.232 m3 is reported against, never forced.

Tolerances: document absolute tolerance (1 mm used if it is coarser than 5 mm); sewing 0.01 mm in OCC tests.
