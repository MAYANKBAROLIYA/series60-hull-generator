# -*- coding: utf-8 -*-
"""Configuration defaults and validation. All lengths in metres, angles in degrees."""

DEFAULTS = {
    # --- Principal dimensions ---
    "LPP": 107.5,
    "B": 19.2,
    "D": 9.5,
    "T": 7.0,
    "CB": 0.784,
    # --- Longitudinal distribution (must sum to LPP) ---
    "BOW_LENGTH": 33.239,
    "PARALLEL_BODY_LENGTH": 29.154,
    "AFT_LENGTH": 45.107,
    "TARGET_LCB_PERCENT": None,      # + forward of midship, % LPP. None = do not constrain
    "MAX_STATION_SHIFT": 0.30,       # |c| limit of the Cb station-shift transformation
    # --- Bow ---
    "BOW_TYPE": "conventional",      # "conventional" | "bulbous"
    "STEM_RAKE": 1.0,                # stem point forward of FP at deck level
    "FOREFOOT_RADIUS": 0.5,
    "BULB_PROJECTION": 1.5,
    "BULB_LENGTH": 9.0,
    "BULB_HALF_BREADTH": 1.2,
    "BULB_CENTRE_Z": 0.35,           # fraction of T
    "BULB_HALF_HEIGHT": 0.45,        # fraction of T
    # --- Stern ---
    "STERN_TYPE": "transom",         # "transom" (flat at AP) | "cruiser"
    "KEEL_HALF_SIDING": 0.10,        # minimum half-thickness of keel / sternpost
    "CRUISER_OVERHANG_DWL": 0.0167,  # fraction of LPP aft of AP at z = T
    "CRUISER_OVERHANG_DECK": 0.0300, # fraction of LPP aft of AP at z = D
    # --- Topsides ---
    "TOPSIDE_FLARE_DEG": 3.0,        # extra flare angle reached at deck, ends only
    # --- Surface resolution ---
    "LONGITUDINAL_SAMPLES": 161,     # fitting stations
    "VERTICAL_SAMPLES": 41,          # fitting heights
    "CONTROL_SPANS_RUN": 12,
    "CONTROL_SPANS_MID": 3,
    "CONTROL_SPANS_ENTRANCE": 12,
    "CONTROL_POINTS_V": 14,
    "FAIRING_WEIGHT": 2.0e-3,        # larger = fairer, further from raw offsets
    # --- Geometry output ---
    "SPLIT_SHELL_AT_SHOULDERS": True,
    "CREATE_SOLID": True,
    "SHOW_SECTION_CURVES": False,
    "OVERWRITE_EDITED_SURFACES": False,
    # --- Control-point display ---
    "SHOW_CONTROL_POINTS": False,
    # --- Validation ---
    "CB_TOLERANCE": 5.0e-4,
    "SOLID_CB_TOLERANCE": 1.0e-3,
    # --- Export ---
    "EXPORT_DIRECTORY": "",          # "" = folder of the saved model, else user home
    "EXPORT_NAME": "S60_hull",
    "EXPORT_STEP": True,
    "EXPORT_IGES": False,
}


class ConfigError(ValueError):
    pass


def make_config(overrides=None):
    cfg = dict(DEFAULTS)
    for key, value in (overrides or {}).items():
        if key not in DEFAULTS:
            raise ConfigError("Unknown configuration key: %s" % key)
        cfg[key] = value
    validate(cfg)
    return cfg


def _number(cfg, key):
    try:
        v = float(cfg[key])
    except (TypeError, ValueError):
        raise ConfigError("%s must be a number, got %r" % (key, cfg[key]))
    if v != v or v in (float("inf"), float("-inf")):
        raise ConfigError("%s must be finite" % key)
    cfg[key] = v
    return v


def validate(cfg):
    for key in ("LPP", "B", "D", "T", "CB", "BOW_LENGTH", "PARALLEL_BODY_LENGTH", "AFT_LENGTH",
                "STEM_RAKE", "FOREFOOT_RADIUS", "KEEL_HALF_SIDING", "TOPSIDE_FLARE_DEG",
                "MAX_STATION_SHIFT", "FAIRING_WEIGHT", "CRUISER_OVERHANG_DWL",
                "CRUISER_OVERHANG_DECK", "BULB_PROJECTION", "BULB_LENGTH", "BULB_HALF_BREADTH",
                "BULB_CENTRE_Z", "BULB_HALF_HEIGHT"):
        _number(cfg, key)
    L, B, D, T = cfg["LPP"], cfg["B"], cfg["D"], cfg["T"]
    if min(L, B, D, T) <= 0:
        raise ConfigError("LPP, B, D and T must be positive")
    if D <= T:
        raise ConfigError("Moulded depth D (%.3f) must exceed draught T (%.3f)" % (D, T))
    if D > 2.0 * T:
        raise ConfigError("D/T=%.2f: published lines stop at 1.5T; D/T above 2.0 is not supported" % (D / T))
    if not 0.60 <= cfg["CB"] <= 0.80:
        raise ConfigError("CB=%.4f is outside the Series 60 parent range 0.60-0.80" % cfg["CB"])
    total = cfg["BOW_LENGTH"] + cfg["PARALLEL_BODY_LENGTH"] + cfg["AFT_LENGTH"]
    if abs(total - L) > 1e-6 * L:
        raise ConfigError("BOW_LENGTH + PARALLEL_BODY_LENGTH + AFT_LENGTH = %.4f, but LPP = %.4f "
                          "(difference %+.4f m). Inputs are never rescaled automatically."
                          % (total, L, total - L))
    if cfg["BOW_LENGTH"] < 0.15 * L or cfg["AFT_LENGTH"] < 0.20 * L:
        raise ConfigError("Entrance must be >= 0.15 LPP and run >= 0.20 LPP for the Series 60 form")
    if cfg["PARALLEL_BODY_LENGTH"] < 0:
        raise ConfigError("PARALLEL_BODY_LENGTH cannot be negative")
    if cfg["BOW_TYPE"] not in ("conventional", "bulbous"):
        raise ConfigError("BOW_TYPE must be 'conventional' or 'bulbous'")
    if cfg["STERN_TYPE"] not in ("transom", "cruiser"):
        raise ConfigError("STERN_TYPE must be 'transom' or 'cruiser'")
    if not 0.0 <= cfg["STEM_RAKE"] <= 0.08 * L:
        raise ConfigError("STEM_RAKE must be between 0 and 0.08 LPP")
    if not 0.0 <= cfg["FOREFOOT_RADIUS"] <= 0.25 * T:
        raise ConfigError("FOREFOOT_RADIUS must be between 0 and 0.25 T")
    if not 0.01 <= cfg["KEEL_HALF_SIDING"] <= 0.03 * B:
        raise ConfigError("KEEL_HALF_SIDING must be between 0.01 m and 0.03 B")
    if not 0.0 <= cfg["TOPSIDE_FLARE_DEG"] <= 25.0:
        raise ConfigError("TOPSIDE_FLARE_DEG must be between 0 and 25")
    if not 0.0 < cfg["MAX_STATION_SHIFT"] <= 0.6:
        raise ConfigError("MAX_STATION_SHIFT must be in (0, 0.6]")
    if not 0.0 < cfg["CRUISER_OVERHANG_DWL"] <= cfg["CRUISER_OVERHANG_DECK"] <= 0.06:
        raise ConfigError("Cruiser overhangs must satisfy 0 < DWL <= DECK <= 0.06")
    if cfg["BOW_TYPE"] == "bulbous":
        if not (0 < cfg["BULB_LENGTH"] < cfg["BOW_LENGTH"] and cfg["BULB_HALF_BREADTH"] > 0
                and cfg["BULB_HALF_HEIGHT"] > 0 and 0 <= cfg["BULB_PROJECTION"] <= 0.05 * L):
            raise ConfigError("Bulb dimensions are inconsistent")
    for key, lo, hi in (("CONTROL_SPANS_RUN", 8, 40), ("CONTROL_SPANS_MID", 1, 12),
                        ("CONTROL_SPANS_ENTRANCE", 8, 40), ("CONTROL_POINTS_V", 10, 30),
                        ("LONGITUDINAL_SAMPLES", 81, 801), ("VERTICAL_SAMPLES", 25, 201)):
        cfg[key] = int(cfg[key])
        if not lo <= cfg[key] <= hi:
            raise ConfigError("%s must be between %d and %d" % (key, lo, hi))
    if cfg["TARGET_LCB_PERCENT"] is not None:
        _number(cfg, "TARGET_LCB_PERCENT")
    return cfg
