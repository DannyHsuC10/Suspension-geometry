"""Find empty cells in a project before the desktop app validates the repair."""
import copy
from dataclasses import dataclass
import math

from . import hardpoints
from .engine import Engine
from .input_limits import VEHICLE_LIMITS
from .project import (LEGACY_ANTI_KEYS, LEGACY_TIE_ROD_Z, MOUNT_X_FIELDS, RACK_LIMIT_FIELDS, STEERING_FIELDS,
                      default_project, parameter_fields, project_version, read_project, static_objects,
                      steering_settings)


GROUP_LABELS = {"vehicle": "車輛／輪胎", "front": "前軸", "rear": "後軸", "analysis": "掃描範圍"}


@dataclass(frozen=True)
class MissingField:
    path: tuple[str | int, ...]
    label: str
    unit: str
    default: str | bool | float | int | None
    scale: int = 1

    @property
    def location(self):
        return ".".join(map(str, self.path))

    def default_text(self):
        if self.default is None:
            return "自動（幾何極限）"
        if isinstance(self.default, bool):
            return "是" if self.default else "否"
        if isinstance(self.default, str):
            return self.default
        return f"{self.default * self.scale:.12g}"

    def parse(self, raw):
        raw = raw.strip()
        if not raw:
            return self.default
        if isinstance(self.default, str):
            return raw
        if isinstance(self.default, bool):
            return raw == "是"
        try:
            value = float(raw) / self.scale
            if math.isfinite(value):
                return value
        except ValueError:
            pass
        raise ValueError(f"{self.label}（{self.location}）需要有限數值。")


def _blank(value):
    return value is None or (isinstance(value, str) and not value.strip())


def _section(parent, key, fields, location):
    value = parent.get(key)
    if _blank(value):
        value = parent[key] = {}
    if not isinstance(value, dict) or value.keys() - fields:
        raise ValueError(f"{location} 必須是 JSON 物件，且只能包含專案定義的欄位。")
    return value


def _sizing_section(parent, key):
    values = parent.get(key)
    if _blank(values):
        return {}
    if not isinstance(values, dict):
        raise ValueError(f"Initial Sizing 的 {key} 必須是 JSON 物件。")
    return values


def _sizing_tire_stiffness(dynamics):
    stiffnesses = []
    for end, corners in (("f", ("FL", "FR")), ("r", ("RL", "RR"))):
        stiffness = dynamics.get(f"tire_{end}_k")
        if not _blank(stiffness):
            stiffnesses.append(stiffness)
        else:
            stiffnesses.extend(dynamics.get(f"tire_{corner}_k") for corner in corners)
    stiffnesses = [value for value in stiffnesses if not _blank(value)]
    if any(type(value) not in (int, float) or not math.isfinite(value) or value <= 0 for value in stiffnesses):
        raise ValueError("Initial Sizing 的輪胎剛性須為大於 0 的有限數值（N/m）。")
    if stiffnesses and all(value == stiffnesses[0] for value in stiffnesses):
        return stiffnesses[0]
    # Geometry uses a single stiffness. Ask for it when the supplied values differ.
    return None


def _sizing_project(source, target_version):
    version = source.get("schema_version")
    if type(version) is not int or version not in (1, 2, 3):
        raise ValueError("Initial Sizing 匯出檔須為 schema_version 1、2 或 3。")
    geometry = _sizing_section(source, "geometry")
    if version == 1:
        dynamics = vehicle_data = _sizing_section(_sizing_section(source, "parameters"), "full")
        environment = clearance_data = _sizing_section(geometry, "vehicle")
        scan = _sizing_section(geometry, "analysis")
    else:
        dynamics = _sizing_section(source, "dynamics")
        environment = vehicle_data = _sizing_section(source, "vehicle")
        scan = clearance_data = geometry

    vehicle = {key: vehicle_data.get(original) for key, original in (
        ("mass", "m"), ("cg_to_front", "lf"), ("cg_height", "h_cg"),
        ("track_front", "tf"), ("track_rear", "tr"), ("brake_bias_front", "brake_front"),
        ("drive_force_front", "drive_front"),
    )}
    lf, lr = vehicle_data.get("lf"), vehicle_data.get("lr")
    for key, value in (("lf", lf), ("lr", lr)):
        if not _blank(value) and (type(value) not in (int, float) or not math.isfinite(value) or value <= 0):
            raise ValueError(f"Initial Sizing 的 {key} 須為大於 0 的有限數值（m）。")
    if not (_blank(lf) or _blank(lr)):
        vehicle["wheelbase"] = lf + lr
    vehicle.update(gravity=environment.get("gravity"), free_radius=environment.get("free_radius"),
                   clearance_steer_deg=clearance_data.get("clearance_steer_deg"),
                   tire_stiffness=_sizing_tire_stiffness(dynamics))

    project = {"schema_version": target_version, "name": source.get("name"), "vehicle": vehicle,
               "analysis": {key: scan.get(key) for key in ("bump_mm", "droop_mm", "steer_deg")}}
    for axle, end, legacy_anti in (("front", "f", "dive_front"), ("rear", "r", "lift_rear")):
        if version == 1:
            axle_data = _sizing_section(geometry, axle)
            design = {key: axle_data.get(key) for key in ("fvsa", "kpi_deg", "caster_deg")}
            design["rc_height"] = dynamics.get(f"h_rc_{end}")
        else:
            design = {"fvsa": geometry.get(f"fvsa_{end}"), "kpi_deg": geometry.get(f"kpi_{end}_deg"),
                      "caster_deg": geometry.get(f"caster_{end}_deg"), "rc_height": geometry.get(f"h_rc_{end}")}
        design["anti"] = dynamics.get(f"anti_{axle}", dynamics.get(legacy_anti))
        project[axle] = design
    return project


def _parameter_defaults(defaults, version):
    """Express the current baseline in the units and conventions of older files."""
    if version >= 6:
        if version == 6:
            defaults["front"]["anti"] *= -1
        return defaults
    car, _, _ = static_objects(defaults)
    brake = defaults["vehicle"]["brake_bias_front"]
    drive = defaults["vehicle"]["drive_force_front"]
    for index, (axle, (brake_key, drive_key)) in enumerate(LEGACY_ANTI_KEYS.items()):
        design = defaults[axle]
        anti = design["anti"]
        wheel_center_anti = anti - car.load_Radius[index] * car.l / (car.h_cog * design["svsa"])
        if version < 3:
            design.update(anti_dive=anti * brake, anti_lift=float(wheel_center_anti * (1 - brake)))
        elif version < 5:
            brake_share, drive_share = (brake, drive) if axle == "front" else (1 - brake, 1 - drive)
            design.update({brake_key: anti * brake_share, drive_key: float(wheel_center_anti * drive_share)})
        else:
            design.update({brake_key: anti, drive_key: float(wheel_center_anti)})
    analysis = defaults["analysis"]
    analysis.update(travel_mm=analysis["bump_mm"], roll_deg=0., pitch_deg=0.)
    return defaults


def _hardpoint_fields(project):
    data = _section(project, "hardpoints", {"enabled", "corners"}, "hardpoints")
    if _blank(data.get("enabled")):
        yield MissingField(("hardpoints", "enabled"), "使用硬點模式", "", False)
    corners = _section(data, "corners", set(hardpoints.CORNERS), "hardpoints.corners")
    for corner in hardpoints.CORNERS:
        _section(corners, corner, hardpoints.EDITOR_POINTS.keys(), f"硬點 {corner}")

    labels = {}
    for corner in hardpoints.CORNERS:
        points = corners[corner]
        opposite = corners[hardpoints.MIRROR[corner]]
        has_tie_rod = any(name in points or name in opposite for name in hardpoints.TIE_ROD_POINTS)
        labels[corner] = hardpoints.EDITOR_POINTS if has_tie_rod else hardpoints.POINTS
        for name in labels[corner]:
            values = points.get(name)
            if _blank(values):
                values = []
            if not isinstance(values, list) or len(values) > 3:
                raise ValueError(f"{corner}/{name}：XYZ 座標須為最多三格的 JSON 陣列。")
            points[name] = values + [None] * (3 - len(values))

    baseline = None
    for corner in hardpoints.CORNERS:
        opposite = hardpoints.MIRROR[corner]
        for name, label in labels[corner].items():
            for index, axis in enumerate("XYZ"):
                if not _blank(corners[corner][name][index]):
                    continue
                mirrored = corners[opposite][name][index]
                if type(mirrored) in (int, float) and math.isfinite(mirrored):
                    default = -mirrored if axis == "Y" else mirrored
                else:
                    if baseline is None:
                        baseline = hardpoints.editor_points(Engine(default_project()), regenerate=True)
                    default = baseline[corner][name][index]
                yield MissingField(("hardpoints", "corners", corner, name, index),
                                   f"{corner}/{name} {label} · {axis}", "mm", default, 1000)


def _steering_fields(project, defaults):
    settings = _section(project, "steering", {"front", "rear"}, "steering")
    # Use the imported dimensions where available, and the baseline for blanks.
    vehicle = defaults["vehicle"].copy()
    for key in ("wheelbase", "track_front", "track_rear", "free_radius"):
        value = project["vehicle"].get(key)
        limit = VEHICLE_LIMITS[key]
        if type(value) in (int, float) and limit.low <= value <= limit.high:
            vehicle[key] = value
    baseline = steering_settings({"vehicle": vehicle})
    optional = {*RACK_LIMIT_FIELDS, "enabled"}
    for axle in ("front", "rear"):
        fields = STEERING_FIELDS | {"enabled": ("後輪轉向", "")} if axle == "rear" else STEERING_FIELDS
        values = _section(settings, axle, fields.keys() | {LEGACY_TIE_ROD_Z}, f"steering.{axle}")
        values.pop(LEGACY_TIE_ROD_Z, None)
        for key, (label, unit) in fields.items():
            if key in optional and key not in values:
                continue  # Older projects get these defaults when validated.
            if _blank(values.get(key)):
                yield MissingField(("steering", axle, key), f"{GROUP_LABELS[axle]} · {label}",
                                   unit, baseline[axle][key])


def _import_hardpoints(exchange, project):
    if (not isinstance(exchange, dict) or exchange.get("format") != "SuspensionHardpoints"
            or type(exchange.get("version")) is not int or exchange["version"] != 1
            or not isinstance(exchange.get("points"), dict)):
        raise ValueError("Use a SuspensionHardpoints v1 JSON file.")
    aliases = {"UFI": "UCA_F", "URI": "UCA_R", "LFI": "LCA_F", "LRI": "LCA_R",
               "WHEEL_CENTER": "WC", "TIE_ROD_IN": "RACK", "TIE_ROD_OUT": "TOE"}
    corners = {corner: {} for corner in hardpoints.CORNERS}
    centers = {}
    for name, xyz in exchange["points"].items():
        corner, _, point = name.upper().partition("_")
        point = aliases.get(point, point)
        if corner not in corners:
            continue
        if point in hardpoints.EDITOR_POINTS:
            if point in corners[corner]:
                raise ValueError(f"Duplicate hardpoint {corner}_{point}.")
            corners[corner][point] = hardpoints._coordinate(xyz, name).tolist()
        elif point == "WC":
            if corner in centers:
                raise ValueError(f"Duplicate wheel center {corner}.")
            centers[corner] = hardpoints._coordinate(xyz, name).tolist()
    hardpoints.validate_points(corners)
    project["hardpoints"] = {"enabled": True, "corners": corners}
    vehicle = project["vehicle"]
    if centers.keys() == corners.keys():
        for axle, prefix in (("front", "F"), ("rear", "R")):
            vehicle[f"track_{axle}"] = centers[prefix + "L"][1] - centers[prefix + "R"][1]
        wheelbase = (centers["FL"][0] + centers["FR"][0] - centers["RL"][0] - centers["RR"][0]) / 2
        vehicle["cg_to_front"] *= wheelbase / vehicle["wheelbase"]
        vehicle["wheelbase"] = wheelbase
    tires = exchange.get("tires", {})
    if isinstance(tires, dict):
        for axle, corner in (("front", "FL"), ("rear", "RL")):
            tire = tires.get(corner)
            if isinstance(tire, dict) and "camber_deg" in tire:
                project[axle]["static_camber_deg"] = tire["camber_deg"]
        front = tires.get("FL")
        if isinstance(front, dict):
            for key, setting in (("radius_mm", "free_radius"), ("width_mm", "tire_width")):
                if type(front.get(key)) in (int, float):
                    vehicle[setting] = front[key] / 1000
    return project


def is_geometry_project(project):
    return isinstance(project, dict) and {"vehicle", "front", "rear", "analysis"} <= project.keys()


def read_import_project(path):
    return prepare_import_project(read_project(path))


def prepare_import_project(project):
    defaults = default_project()
    if isinstance(project, dict):
        if is_geometry_project(project):
            project.pop("hardpoint_exchange", None)
        elif project.get("format") == "SuspensionHardpoints":
            project = _import_hardpoints(project, copy.deepcopy(defaults))
        elif "hardpoint_exchange" in project:
            project = _import_hardpoints(project["hardpoint_exchange"], copy.deepcopy(defaults))
        elif "points" in project and "format" not in project and project.get("mechanism") is None:
            project = _import_hardpoints(
                {"format": "SuspensionHardpoints", "version": 1, **project}, copy.deepcopy(defaults)
            )
    if isinstance(project, dict) and project.get("application") == "VehicleInitialSizingLab-DynamicsExport":
        project = _sizing_project(project, defaults["schema_version"])
    version = project_version(project)
    if isinstance(project.get("vehicle"), dict):
        project["vehicle"].setdefault("roll_stiffness_ratio", 1.)
    for axle in ("front", "rear"):
        if isinstance(project.get(axle), dict):
            project[axle].setdefault("static_camber_deg", 0.)
    allowed = {"schema_version", "name", "vehicle", "front", "rear", "analysis", "arm_mount_x", "hardpoints",
               "steering"}
    if version == 5:
        allowed.add("svsa_design")
    if project.keys() - allowed:
        raise ValueError("需要 SuspensionGeometryLab 專案，檔案含未知欄位。")

    missing = []
    defaults = _parameter_defaults(defaults, version)
    if _blank(project.get("name")):
        missing.append(MissingField(("name",), "專案名稱", "", defaults["name"]))
    for group, fields in parameter_fields(version).items():
        values = _section(project, group, fields.keys(), group)
        for key, (label, unit) in fields.items():
            if _blank(values.get(key)):
                missing.append(MissingField((group, key), f"{GROUP_LABELS[group]} · {label}",
                                            unit, defaults[group][key]))
    if "arm_mount_x" in project:
        mounts = _section(project, "arm_mount_x", {"front", "rear"}, "arm_mount_x")
        for axle in ("front", "rear"):
            values = _section(mounts, axle, MOUNT_X_FIELDS.keys(), f"arm_mount_x.{axle}")
            for key, label in MOUNT_X_FIELDS.items():
                # Explicit null already requests the automatic extremum.
                if key not in values or (values[key] is not None and _blank(values[key])):
                    missing.append(MissingField(("arm_mount_x", axle, key), f"{GROUP_LABELS[axle]} · {label}",
                                                "mm", defaults["arm_mount_x"][axle][key], 1000))
    if "svsa_design" in project:
        modes = _section(project, "svsa_design", {"front", "rear"}, "svsa_design")
        for axle in ("front", "rear"):
            if _blank(modes.get(axle)):
                missing.append(MissingField(("svsa_design", axle), f"{GROUP_LABELS[axle]} · 直接指定 SVSA",
                                            "", False))
    if "hardpoints" in project:
        missing.extend(_hardpoint_fields(project))
    if "steering" in project:
        missing.extend(_steering_fields(project, defaults))
    return project, missing


def fill_import_project(project, fields, inputs):
    candidate = copy.deepcopy(project)
    for field, raw in zip(fields, inputs, strict=True):
        parent = candidate
        for key in field.path[:-1]:
            parent = parent[key]
        parent[field.path[-1]] = field.parse(raw)
    return candidate
