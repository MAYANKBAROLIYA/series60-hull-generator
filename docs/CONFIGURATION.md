# Configuration (USER_CONFIG, metres and degrees)

| Section | Key | Default | Meaning |
|---|---|---|---|
| Dimensions | LPP, B, D, T, CB | 107.5, 19.2, 9.5, 7.0, 0.784 | Preserved exactly (B, D, LPP, T) / reached to CB_TOLERANCE on the **surface** (CB). 0.60 <= CB <= 0.80, T < D <= 2T |
| Longitudinal | BOW_LENGTH, PARALLEL_BODY_LENGTH, AFT_LENGTH | 33.239, 29.154, 45.107 | Must sum to LPP (1e-6 rel.) else error; never rescaled |
| | TARGET_LCB_PERCENT | None | optional LCB target (% LPP, + forward); solved with separate run/entrance shifts |
| | MAX_STATION_SHIFT | 0.30 | limit of the Lackenby-type station shift used to reach CB |
| Bow | BOW_TYPE | conventional | `conventional` or `bulbous` (bulb is a non-Series-60 add-on) |
| | STEM_RAKE, FOREFOOT_RADIUS | 1.0, 0.5 | stem head forward of FP at deck; forefoot rounding |
| | BULB_PROJECTION/LENGTH/HALF_BREADTH/CENTRE_Z/HALF_HEIGHT | 1.5, 9.0, 1.2, 0.35, 0.45 | bulb (last two as fractions of T) |
| Stern | STERN_TYPE | transom | `transom` (planar cap at AP) or `cruiser` (closed counter, no cap) |
| | KEEL_HALF_SIDING | 0.10 | minimum half-thickness at keel/sternpost |
| | CRUISER_OVERHANG_DWL / _DECK | 0.0167 / 0.030 | cruiser overhang aft of AP, fraction of LPP |
| Topsides | TOPSIDE_FLARE_DEG | 3.0 | extra flare angle at deck, ends only, zero value+slope at T, never exceeds B/2 |
| Resolution | LONGITUDINAL_SAMPLES, VERTICAL_SAMPLES | 161, 41 | fitting samples (do not change principal dimensions) |
| | CONTROL_SPANS_RUN/MID/ENTRANCE, CONTROL_POINTS_V | 12, 3, 12, 14 | NURBS control net size |
| | FAIRING_WEIGHT | 2e-3 | larger = fairer, further from raw offsets |
| Output | SPLIT_SHELL_AT_SHOULDERS | True | Aft / ParallelBody / Bow objects (exact knot insertion); False = one shell, safer to edit |
| | CREATE_SOLID, SHOW_SECTION_CURVES, OVERWRITE_EDITED_SURFACES | True, False, False | |
| Control points | SHOW_CONTROL_POINTS | False | or use PointsOn / PointsOff |
| Validation | CB_TOLERANCE, SOLID_CB_TOLERANCE | 5e-4, 1e-3 | surface-model / solid Cb tolerance |
| Export | EXPORT_DIRECTORY, EXPORT_NAME, EXPORT_STEP, EXPORT_IGES | "", S60_hull, True, False | |

Invalid input raises a message naming the key. If CB cannot be reached with the given lengths, Generate stops with a GEOMETRIC INCOMPATIBILITY report listing alternative lengths / CB / limit; nothing is changed for you.

## Editing workflow
Generate -> PointsOn -> move control points (any surface) -> Rebuild (re-derives bottom, deck, transom, solid from the current edges; edits kept) -> Validate -> Export. Generate refuses to run over edited surfaces unless OVERWRITE_EDITED_SURFACES=True (edited ones then go to layer S60::Backup). MirrorToPort copies edited starboard to port. Editing near split seams can open gaps (reported as SEAM PROBLEM).
