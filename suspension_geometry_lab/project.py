"""Project schema and defaults for optional model settings."""
import copy
import json
import math
import os
from pathlib import Path

import numpy as np

from .static.car import Car, SuspensionF, SuspensionR
from .input_limits import FIELD_LIMITS, NAME_MAX_LENGTH

DEFAULT_PATH = Path(__file__).with_name("default_project.json")

# key: (label, units). SI throughout; user-facing angles are degrees.
VEHICLE_FIELDS = {
    "wheelbase": ("軸距", "m"), "cg_to_front": ("重心至前軸", "m"),
    "track_front": ("前輪距", "m"), "track_rear": ("後輪距", "m"),
    "cg_height": ("重心高度", "m"), "mass": ("總質量", "kg"),
    "gravity": ("重力加速度", "m/s²"), "ground_clearance": ("車底離地高", "m"),
    "free_radius": ("輪胎自由半徑", "m"), "tire_stiffness": ("輪胎垂直剛性", "N/m"),
    "tire_width": ("胎寬", "m"), "rim_inner_diameter": ("輪圈內徑", "m"),
    "rim_gap": ("輪圈避讓間隙", "m"), "clearance_steer_deg": ("靜態避讓轉角", "deg"),
    "brake_bias_front": ("前煞車比例", "0..1"),
    "drive_force_front": ("前軸加速驅動力比例（0 後驅／1 前驅）", "0..1"),
    "roll_stiffness_ratio": ("前後總側傾剛性比 KφF／KφR", "前/後"),
}
AXLE_FIELDS = {
    "fvsa": ("FVSA", "m"), "rc_height": ("Roll center 高度", "m"),
    "kpi_deg": ("KPI", "deg"), "scrub_radius": ("Scrub radius", "m"),
    "upper_offset": ("Au 輪心上偏距", "m"), "lower_offset": ("Al 輪心下偏距", "m"),
    "lower_mount_x": ("下 A 臂車身 |Y|", "m"), "upper_mount_x": ("上 A 臂車身 |Y|", "m"),
    "caster_deg": ("Caster", "deg"), "mechanical_trail": ("Mechanical trail", "m"),
    "anti": ("軸端 Anti 比例（朝另一軸為正）", "1=100%"),
    "svsa": ("SVSA 水平長（有號）", "m"),
    "static_camber_deg": ("靜態 Camber（負值向內傾）", "deg"),
}
DERIVED_AXLE_FIELDS = {**AXLE_FIELDS,
    "anti_brake": ("Anti（煞車加權）", "1=100%"),
    "anti_drive": ("Anti（加速加權）", "1=100%")}
ANALYSIS_FIELDS = {
    "bump_mm": ("懸吊上壓行程", "mm"), "droop_mm": ("懸吊下垂行程", "mm"),
    "steer_deg": ("轉向範圍 ±", "deg"),
    "caster_min_deg": ("Caster 掃描下限", "deg"), "caster_max_deg": ("Caster 掃描上限", "deg"),
    "samples": ("每軸網格點數", "5..51"),
}
FIELDS = {"vehicle": VEHICLE_FIELDS,
          "front": {**AXLE_FIELDS, "anti": ("前軸 Anti 比例", "1=100%")},
          "rear": {**AXLE_FIELDS, "anti": ("後軸 Anti 比例", "1=100%")}, "analysis": ANALYSIS_FIELDS}
LEGACY_ANTI_KEYS = {"front": ("anti_dive", "anti_lift"), "rear": ("anti_lift", "anti_squat")}
MOUNT_X_FIELDS = {
    "upper_front_x": "上 A 臂前面接點 X", "upper_rear_x": "上 A 臂後面接點 X",
    "lower_front_x": "下 A 臂前面接點 X", "lower_rear_x": "下 A 臂後面接點 X",
}
RACK_LIMIT_LEFT = "rack_limit_left_mm"
RACK_LIMIT_RIGHT = "rack_limit_right_mm"
RACK_LIMIT_FIELDS = (RACK_LIMIT_LEFT, RACK_LIMIT_RIGHT)
DEFAULT_RACK_LIMIT_MM = 30.
LEGACY_TIE_ROD_Z = "tie_rod_z"
STEERING_FIELDS = {
    "tie_rod_x": ("左側 Tie rod 接點 X", "m"), "tie_rod_y": ("左側 Tie rod 接點 Y", "m"),
    "rack_x": ("Rack X", "m"),
    "rack_z": ("Rack 高度 Z", "m"), "rack_length": ("Rack 長度", "m"),
    RACK_LIMIT_LEFT: ("左行程上限 (+Y)", "mm"), RACK_LIMIT_RIGHT: ("右行程上限 (−Y)", "mm"),
    "rack_travel_mm": ("Rack 左右位移", "mm"),
}


def parameter_fields(version):
    """Return the parameter keys and labels stored by a project version."""
    if version >= 6:
        return FIELDS
    fields = {group: values.copy() for group, values in FIELDS.items()}
    for axle, legacy_keys in LEGACY_ANTI_KEYS.items():
        del fields[axle]["anti"]
        if version < 3:
            keys = LEGACY_ANTI_KEYS["front"]
        else:
            keys = legacy_keys[:1] if version == 3 else legacy_keys
        fields[axle].update(dict.fromkeys(keys, ("Anti", "1=100%")))
        if version == 2:
            del fields[axle]["svsa"]
    if version < 3:
        del fields["vehicle"]["drive_force_front"]
    if version == 1:
        analysis = fields["analysis"]
        del analysis["bump_mm"], analysis["droop_mm"]
        analysis.update(travel_mm=("對稱懸吊行程", "mm"), roll_deg=("舊版側傾範圍", "deg"),
                        pitch_deg=("舊版俯仰範圍", "deg"))
    return fields


def mount_x_settings(project):
    return project.get("arm_mount_x", {axle: {key: None for key in MOUNT_X_FIELDS}
                                        for axle in ("front", "rear")})


def steering_settings(project):
    """Copy saved settings or size a centered rack and pickups from the vehicle."""
    if "steering" in project:
        return validate_steering_settings(project["steering"])
    vehicle = project["vehicle"]
    height = vehicle["free_radius"]
    settings = {}
    for axle, axle_x, inboard_x in (("front", 0., -1.), ("rear", -vehicle["wheelbase"], 1.)):
        track = vehicle[f"track_{axle}"]
        settings[axle] = {
            "tie_rod_x": axle_x + inboard_x * .10, "tie_rod_y": .41 * track,
            "rack_x": axle_x + inboard_x * .13, "rack_z": height, "rack_length": .44 * track,
            RACK_LIMIT_LEFT: DEFAULT_RACK_LIMIT_MM, RACK_LIMIT_RIGHT: DEFAULT_RACK_LIMIT_MM,
            "rack_travel_mm": 0.,
        }
    settings["rear"]["enabled"] = False
    return settings


def _finite_number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def rack_travel_bounds(settings):
    """Return the signed rack travel interval in millimetres."""
    right = settings.get(RACK_LIMIT_RIGHT, DEFAULT_RACK_LIMIT_MM)
    left = settings.get(RACK_LIMIT_LEFT, DEFAULT_RACK_LIMIT_MM)
    if not all(_finite_number(value) and value >= 0 for value in (right, left)):
        raise ValueError("Rack 左右行程上限須為大於或等於 0 的有限數值（mm）。")
    return (0. if right == 0. else -right), left


def check_rack_travel(settings, travel_mm):
    low, high = rack_travel_bounds(settings)
    if not low <= travel_mm <= high:
        raise ValueError(f"Rack 位移 {travel_mm:g} mm 超出允許範圍 {low:+g} ～ {high:+g} mm。")


def validate_steering_settings(settings):
    """Validate both axles and return a copy with the optional fields normalized."""
    if not isinstance(settings, dict) or set(settings) != {"front", "rear"}:
        raise ValueError("steering 需要前後軸各一組轉向設定。")
    normalized = {}
    required = STEERING_FIELDS.keys() - RACK_LIMIT_FIELDS
    for axle, values in settings.items():
        allowed = STEERING_FIELDS.keys() | {LEGACY_TIE_ROD_Z}
        if axle == "rear":
            allowed.add("enabled")
        if not isinstance(values, dict) or not required <= values.keys() <= allowed:
            raise ValueError(f"steering.{axle} 欄位不完整或含未知欄位。")
        axle_values = normalized[axle] = values.copy()
        axle_values.pop(LEGACY_TIE_ROD_Z, None)  # The outboard height now follows the FV instant center.
        for key in required:
            if not _finite_number(values[key]):
                raise ValueError(f"steering.{axle}.{key} 必須是有限數值。")
        for key in ("tie_rod_y", "rack_length"):
            if values[key] <= 0:
                raise ValueError(f"steering.{axle}.{key} 必須大於 0。")
        travel = values["rack_travel_mm"]
        if axle == "rear":
            enabled = axle_values.setdefault("enabled", False)
            if type(enabled) is not bool:
                raise ValueError("steering.rear.enabled 必須是布林值。")
            if not enabled:
                travel = axle_values["rack_travel_mm"] = 0.
        # An existing command in a file predating these limits determines the
        # minimum needed stroke on its side. Explicit limits remain binding.
        axle_values.setdefault(RACK_LIMIT_LEFT, max(DEFAULT_RACK_LIMIT_MM, travel))
        axle_values.setdefault(RACK_LIMIT_RIGHT, max(DEFAULT_RACK_LIMIT_MM, -travel))
        try:
            check_rack_travel(axle_values, travel)
        except ValueError as exc:
            raise ValueError(f"steering.{axle} · {exc}") from exc
    return normalized


def default_project():
    return json.loads(DEFAULT_PATH.read_text(encoding="utf-8"))


def travel_limits(project):
    return -float(project["analysis"]["droop_mm"]), float(project["analysis"]["bump_mm"])


def _legacy_uses_svsa(project, axle):
    version = project["schema_version"]
    if version == 3:
        return True
    if version == 4:
        return project["vehicle"]["drive_force_front"] == (0 if axle == "front" else 1)
    return project.get("svsa_design", {}).get(axle, False)


def _upgrade_legacy(project):
    """Preserve v1/v2 geometry while separating braking and drive definitions."""
    result = copy.deepcopy(project)
    version = result["schema_version"]
    for group, fields in parameter_fields(version).items():
        values = result.get(group)
        if not isinstance(values, dict) or set(values) != set(fields):
            raise ValueError(f"舊專案 {group} 欄位不完整或含未知欄位。")
        if any(type(value) not in (float, int) or not math.isfinite(value) for value in values.values()):
            raise ValueError(f"舊專案 {group} 必須是有限數值。")
    lengths = {axle: result[axle].pop("svsa") if version == 1 else 0. for axle in ("front", "rear")}
    if min(lengths.values()) < 0:
        raise ValueError("舊專案 SVSA 不得為負。")
    if version == 1:
        a = result["analysis"]
        a["bump_mm"] = a["droop_mm"] = a.pop("travel_mm")
        a.pop("roll_deg")
        a.pop("pitch_deg")
    old_anti = {axle: (result[axle].pop("anti_dive"), result[axle].pop("anti_lift")) for axle in ("front", "rear")}
    result["vehicle"]["drive_force_front"] = 0.
    result["schema_version"] = 3
    for axle, (key, _) in LEGACY_ANTI_KEYS.items():
        result[axle].update(svsa=1., **{key: old_anti[axle][0]})
    # Validate physical inputs before using them in the migration arithmetic.
    _validate_parameters(result)
    car = _static_car(result["vehicle"])
    b = result["vehicle"]["brake_bias_front"]
    for index, axle in enumerate(("front", "rear")):
        dive, lift = old_anti[axle]
        dive_slope = dive*car.h_cog/(b*car.l)
        denominator = dive_slope-lift*car.h_cog/((1-b)*car.l)
        if not lengths[axle] and abs(denominator) < 1e-12:
            raise ValueError(f"{axle}：舊 anti 設定沒有有限瞬心，無法轉成 SVSA。")
        result[axle]["svsa"] = float(lengths[axle] or car.load_Radius[index]/denominator)
        if axle == "rear":
            result[axle]["anti_lift"] = dive*(1-b)/b
    return result


def _upgrade_contact_anti(project):
    """Preserve the old CP line and horizontal IC distance in the new design."""
    version = project["schema_version"]
    result = copy.deepcopy(project)
    vehicle = result["vehicle"]
    car = _static_car(vehicle)
    for index, (axle, (brake_key, drive_key)) in enumerate(LEGACY_ANTI_KEYS.items()):
        design = result[axle]
        brake_anti = design.pop(brake_key)
        drive_anti = design.pop(drive_key, None)
        if version < 5:
            front_brake = vehicle["brake_bias_front"]
            brake_anti /= front_brake if axle == "front" else 1-front_brake
        if not _legacy_uses_svsa(project, axle):
            if version == 4:
                front_drive = vehicle["drive_force_front"]
                drive_anti /= front_drive if axle == "front" else 1-front_drive
            slope_scale = car.h_cog / car.l
            brake_slope = brake_anti * slope_scale
            drive_slope = drive_anti * slope_scale
            delta = brake_slope - drive_slope
            if abs(delta) < 1e-12*max(1., abs(brake_slope), abs(drive_slope)):
                if not project.get("hardpoints", {}).get("enabled"):
                    raise ValueError(f"{axle}：舊專案的 Anti 力線平行，無法換算有限 SVSA。")
                # The unused parameter draft may be degenerate in a valid hardpoint project.
                if not FIELD_LIMITS[axle]["svsa"].accepts(design["svsa"]):
                    design["svsa"] = default_project()[axle]["svsa"]
            else:
                design["svsa"] = float(car.load_Radius[index] / delta)
        design["anti"] = brake_anti
    result.pop("svsa_design", None)
    result["schema_version"] = 7
    return result


def project_version(project):
    version = project.get("schema_version") if isinstance(project, dict) else None
    if type(version) is not int or not 1 <= version <= 7:
        raise ValueError("不支援的專案版本；目前為 schema_version=7，可讀取舊版 1～6。")
    return version


def validate(project):
    """Strict schema validation; no silent fallback to car.py or ignored keys."""
    required = {"schema_version", "name", *FIELDS}
    optional = {"hardpoints", "arm_mount_x", "svsa_design", "steering"}
    if not isinstance(project, dict) or not required <= set(project) or set(project) - required - optional:
        raise ValueError("需要 SuspensionGeometryLab 專案（schema_version、name、vehicle、front、rear、analysis）。")
    version = project_version(project)
    # Optional extensions: old files keep zero installation camber and equal
    # axle roll stiffness. Normalize a copy before validating legacy fields.
    missing_ratio = isinstance(project.get("vehicle"), dict) and "roll_stiffness_ratio" not in project["vehicle"]
    if missing_ratio or any(isinstance(project.get(axle), dict) and "static_camber_deg" not in project[axle]
                            for axle in ("front", "rear")):
        project = copy.deepcopy(project)
        if missing_ratio:
            project["vehicle"]["roll_stiffness_ratio"] = 1.
        for axle in ("front", "rear"):
            if isinstance(project.get(axle), dict):
                project[axle].setdefault("static_camber_deg", 0.)
    if version < 3:
        project = _upgrade_legacy(project)
    if project["schema_version"] < 6:
        _validate_parameters(project)
        project = _upgrade_contact_anti(project)
    elif project["schema_version"] == 6:
        # Only v6 stored a forward-positive design ratio for both axles.
        project = copy.deepcopy(_validate_parameters(project))
        project["front"]["anti"] *= -1
        project["schema_version"] = 7
    return _validate_parameters(project)


def _validate_parameters(project):
    version = project["schema_version"]
    if "svsa_design" in project:
        modes = project["svsa_design"]
        if version != 5 or not isinstance(modes, dict) or set(modes) != {"front", "rear"} or any(type(x) is not bool for x in modes.values()):
            raise ValueError("svsa_design 只適用於版本 5，且需要前後軸各一個布林值。")
    if (not isinstance(project["name"], str) or not project["name"].strip()
            or len(project["name"]) > NAME_MAX_LENGTH):
        raise ValueError(f"專案名稱須為 1..{NAME_MAX_LENGTH} 個字元，且不可全為空白。")
    for group, fields in parameter_fields(version).items():
        legacy_keys = LEGACY_ANTI_KEYS.get(group, ()) if version < 6 else ()
        values = project[group]
        if not isinstance(values, dict) or set(values) != set(fields):
            raise ValueError(f"{group} 欄位不完整或含未知欄位。")
        for key, value in values.items():
            if type(value) not in (float, int) or not math.isfinite(value):
                raise ValueError(f"{group}.{key} 必須是有限數值。")
            if legacy_keys:
                uses_length = _legacy_uses_svsa(project, group)
                if (key == "svsa" and not uses_length) or (key == legacy_keys[1] and uses_length):
                    continue
                if version < 5 and key in legacy_keys and not -2 <= value <= 3:
                    raise ValueError(f"舊專案 {group}.{key} 必須介於 -2 與 3。")
            limit = FIELD_LIMITS[group]["anti" if key in legacy_keys else key]
            if not limit.accepts(value):
                label, unit = fields[key]
                raise ValueError(f"{group} · {label} 允許範圍：{limit.describe(unit)}。")
    v, a = project["vehicle"], project["analysis"]
    for key in ("wheelbase", "track_front", "track_rear", "mass", "gravity", "cg_height",
                "free_radius", "tire_stiffness", "tire_width", "rim_inner_diameter"):
        if v[key] <= 0:
            raise ValueError(f"{key} 必須大於 0。")
    if not 0 < v["cg_to_front"] < v["wheelbase"]:
        raise ValueError("重心必須在軸距內。")
    if version < 5 and not 0 < v["brake_bias_front"] < 1:
        raise ValueError("舊專案前煞車比例必須大於 0 且小於 1。")
    if not 0 <= v["drive_force_front"] <= 1:
        raise ValueError("前軸加速驅動力比例須為 0..1；0 為後驅、1 為前驅。")
    if min(v["ground_clearance"], v["rim_gap"]) < 0:
        raise ValueError("離地高與間隙不得為負。")
    if v["ground_clearance"] > v["cg_height"]:
        raise ValueError("車底離地高不得高於重心高度。")
    if v["rim_inner_diameter"] >= 2*v["free_radius"]:
        raise ValueError("輪圈內徑必須小於輪胎自由直徑（2 × 輪胎自由半徑）。")
    if 2*v["rim_gap"] >= v["rim_inner_diameter"]:
        raise ValueError("輪圈避讓間隙的兩倍必須小於輪圈內徑。")
    fractions = (1-v["cg_to_front"]/v["wheelbase"], v["cg_to_front"]/v["wheelbase"])
    if any(v["free_radius"]-v["mass"]*v["gravity"]*fraction/(2*v["tire_stiffness"]) <= 0
           for fraction in fractions):
        raise ValueError("輪胎負載半徑須大於 0；請檢查質量、重心位置與輪胎垂直剛性。")
    if not 0 <= v["clearance_steer_deg"] <= 80:
        raise ValueError("靜態避讓轉角須為 0..80 deg。")
    for axle in ("front", "rear"):
        s = project[axle]
        if min(s[k] for k in ("fvsa", "upper_offset", "lower_offset")) <= 0:
            raise ValueError(f"{axle}: FVSA、Au、Al 必須大於 0。")
        if min(s[k] for k in ("lower_mount_x", "upper_mount_x")) < 0:
            raise ValueError(f"{axle}: 車身接點 |Y| 不得為負。")
        if abs(s["kpi_deg"]) >= 85 or abs(s["caster_deg"]) >= 85:
            raise ValueError("KPI 與 caster 須介於 -85 與 85 deg。")
        if max(s["lower_mount_x"], s["upper_mount_x"]) >= v["track_" + axle] / 2:
            raise ValueError(f"{axle}: 車身接點必須在半輪距內。")
    if not all(0 <= a[key] <= 200 for key in ("bump_mm", "droop_mm")) or a["bump_mm"]+a["droop_mm"] <= 0:
        raise ValueError("上壓、下垂行程各須為 0..200 mm，且不可同時為 0。")
    if not 0 < a["steer_deg"] <= 80:
        raise ValueError("轉向範圍須大於 0 且不超過 80 deg。")
    if not -85 < a["caster_min_deg"] < a["caster_max_deg"] < 85:
        raise ValueError("Caster 掃描範圍無效。")
    if int(a["samples"]) != a["samples"] or not 5 <= a["samples"] <= 51:
        raise ValueError("網格點數必須為 5..51 的整數。")
    if "hardpoints" in project:
        from .hardpoints import validate_points
        h = project["hardpoints"]
        if (not isinstance(h, dict) or set(h) != {"enabled", "corners"}
                or type(h["enabled"]) is not bool):
            raise ValueError("hardpoints 必須包含 enabled 布林值與 corners 硬點。")
        validate_points(h["corners"])
    if "arm_mount_x" in project:
        mounts = project["arm_mount_x"]
        if not isinstance(mounts, dict) or set(mounts) != {"front", "rear"}:
            raise ValueError("arm_mount_x 需要前後軸各四個 X 設定。")
        for axle, values in mounts.items():
            if not isinstance(values, dict) or set(values) != set(MOUNT_X_FIELDS):
                raise ValueError(f"{axle}：A 臂 X 設定必須包含上下臂各前後兩點。")
            if any(value is not None and (type(value) not in (float, int) or not math.isfinite(value))
                   for value in values.values()):
                raise ValueError(f"{axle}：A 臂 X 必須是有限數值，或 null 表示使用極限。")
    if "steering" in project:
        normalized = validate_steering_settings(project["steering"])
        if normalized != project["steering"]:
            project = {**project, "steering": normalized}
    return project


def read_project(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def load_project(path):
    project = read_project(path)
    if isinstance(project, dict):
        project.pop("hardpoint_exchange", None)
    return validate(project)


def save_project(path, project, *, hardpoint_exchange=None):
    project = validate(project)
    if hardpoint_exchange is not None:
        project = {**project, "hardpoint_exchange": hardpoint_exchange}
    path = Path(path)
    temporary = path.with_name(path.name + ".tmp")
    try:
        temporary.write_text(json.dumps(project, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


def _static_car(v):
    car = Car.__new__(Car)
    aliases = {"l": "wheelbase", "lf": "cg_to_front", "tf": "track_front", "tr": "track_rear",
               "h_cog": "cg_height", "m": "mass", "bottom": "ground_clearance", "gravity": "gravity",
               "free_radius": "free_radius", "K_tire": "tire_stiffness", "tire_width": "tire_width",
               "rim_inner_diameter": "rim_inner_diameter", "gap": "rim_gap"}
    for target, source in aliases.items():
        setattr(car, target, v[source])
    car.lr = car.l - car.lf
    car.w = car.m * car.gravity
    car.cg_rate = np.array([car.lr, car.lf]) / car.l
    car.load_Radius = car.free_radius - car.w * car.cg_rate / car.K_tire / 2
    car.steer = v["clearance_steer_deg"]
    if min(car.load_Radius) <= 0:
        raise ValueError("輪胎負載半徑小於等於 0；檢查質量與輪胎剛性。")
    return car


def static_objects(project):
    """Use legacy types for isinstance dispatch, without running legacy defaults."""
    project = validate(project)
    car = _static_car(project["vehicle"])
    result = []
    for cls, axle in ((SuspensionF, "front"), (SuspensionR, "rear")):
        s = project[axle]
        obj = cls.__new__(cls)
        mapping = {"h_RC": "rc_height", "fvsa": "fvsa", "scrub_radius": "scrub_radius", "Au": "upper_offset",
                   "Al": "lower_offset", "lower_mount_x": "lower_mount_x", "upper_mount_x": "upper_mount_x",
                   "mechanical_trail_sv": "mechanical_trail", "caster_sv_deg": "caster_deg",
                   "svsa": "svsa", "target_anti_sv": "anti"}
        for target, source in mapping.items():
            setattr(obj, target, s[source])
        obj.kpi = math.radians(s["kpi_deg"])
        obj.static_camber_deg = s["static_camber_deg"]
        result.append(obj)
    return car, *result
