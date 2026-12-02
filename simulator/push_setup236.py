"""Build reproducible V2.3.6 scenes outside the controller's observation boundary."""
import math
from pathlib import Path

from dynamics import vehicle_config
from rules import layout
from vehicle import bumper_points

DEFAULTS = dict(variant="E", scenario="full", fixture="auto", strategy="gain",
                free_speed=350., approach_speed=320., contact_speed=100.,
                push_speed=300., goal_speed=100., deadband_mm=6.,
                hysteresis_mm=4., depth_mm=60.)
CHOICES = dict(variant=tuple("ABCDE"), scenario=("single","few","full","custom"),
               fixture=("auto","reference","flat","u","custom"),
               strategy=("nearest","easiest","value","gain"))


def configure(options, settings, team=0, seed=42):
    cfg = DEFAULTS | settings
    for key, choices in CHOICES.items():
        if cfg[key] not in choices:
            raise ValueError(f"{key} must be one of {choices}")
    for key, default in DEFAULTS.items():
        if isinstance(default, float):
            value = cfg[key]
            if not math.isfinite(value) or value < 0 or value == 0 and key not in ("deadband_mm","hysteresis_mm"):
                raise ValueError(f"Invalid {key}")
    if not options["teams"][team].get("camera",{}).get("enabled"):
        raise ValueError("请启用推棋车辆的相机")
    team_cfg = options["teams"][team]
    vehicle = team_cfg.setdefault("vehicle", {})
    fixture = cfg["fixture"]
    if fixture == "auto":
        fixture = "reference" if cfg["variant"] in ("B","E") else "flat"
    if fixture == "reference":
        c, _ = vehicle_config(options["config"],team_cfg,options["dynamics"],team)
        half, depth = c["breadth"]/2, cfg["depth_mm"]
        vehicle.update(bumper="custom",custom_outline=[[depth,half],[0,half],[0,-half],[depth,-half]])
    else:
        vehicle["bumper"] = fixture
    c, _ = vehicle_config(options["config"],team_cfg,options["dynamics"],team)
    bumper_points(c)
    scene = options["scene"]
    if cfg["scenario"] != "custom":
        scene.pop("pieces",None)
        if cfg["scenario"] != "full":
            pieces = list(layout(options["config"],seed))
            if cfg["scenario"] == "single":
                pieces = [next(row for row in pieces if row[0] == team)]
            else:
                pieces = pieces[:3] + pieces[16:19]
            scene["pieces"] = [[side,kind,*xy] for side,kind,xy in pieces]
    opponent = options["teams"][1-team]
    opponent["controller"] = str(Path(__file__).resolve().parent/"controllers"/"idle.py")
    options.pop("motion_test",None)
    options.pop("search_test",None)
    options.update(push_test=team,continuous_push=cfg)
