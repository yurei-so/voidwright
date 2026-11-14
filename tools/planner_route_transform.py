"""Validate logged planner-local poses against their input world transform."""
import math


WORLD_TRANSFORM_TOLERANCE_METERS = 0.0001


def _vector(value):
    if not isinstance(value, dict):
        return None
    try:
        result = tuple(float(value[axis]) for axis in ("x", "y", "z"))
    except (KeyError, TypeError, ValueError):
        return None
    return result if all(math.isfinite(component) for component in result) else None


def _world_point(value):
    try:
        result = tuple(float(component) for component in value.split(","))
    except (AttributeError, TypeError, ValueError):
        return None
    if len(result) != 3 or not all(math.isfinite(component) for component in result):
        return None
    return result


def verify_planner_pose_transform(header, poses):
    """Report whether recorded world poses match origin + axisX*x + axisZ*z."""
    poses = list(poses or [])
    origin = _vector(header.get("mapOrigin"))
    axis_x = _vector(header.get("mapAxisX"))
    axis_z = _vector(header.get("mapAxisZ"))
    if axis_x is None or axis_z is None:
        basis_status = "UNKNOWN"
    else:
        length_x = math.sqrt(sum(component * component for component in axis_x))
        length_z = math.sqrt(sum(component * component for component in axis_z))
        dot = sum(axis_x[i] * axis_z[i] for i in range(3))
        basis_status = ("MATCH" if abs(length_x - 1.0) <= 0.0001 and
                        abs(length_z - 1.0) <= 0.0001 and abs(dot) <= 0.02
                        else "MISMATCH")
    if not poses or origin is None or axis_x is None or axis_z is None:
        return {"status": "UNKNOWN", "matched": 0, "mismatched": 0,
                "unknown": len(poses), "basisStatus": basis_status,
                "toleranceMeters": WORLD_TRANSFORM_TOLERANCE_METERS}

    matched = mismatched = unknown = 0
    for pose in poses:
        world = _world_point(pose.get("world"))
        try:
            x, z = float(pose["x"]), float(pose["z"])
        except (KeyError, TypeError, ValueError):
            world = None
            x = z = math.nan
        if world is None or not math.isfinite(x) or not math.isfinite(z):
            unknown += 1
            continue
        expected = tuple(origin[i] + axis_x[i] * x + axis_z[i] * z for i in range(3))
        error = math.sqrt(sum((world[i] - expected[i]) ** 2 for i in range(3)))
        if error <= WORLD_TRANSFORM_TOLERANCE_METERS:
            matched += 1
        else:
            mismatched += 1
    if mismatched or basis_status == "MISMATCH":
        status = "MISMATCH"
    elif unknown and matched:
        status = "PARTIAL"
    elif unknown:
        status = "UNKNOWN"
    else:
        status = "MATCH"
    return {"status": status, "matched": matched, "mismatched": mismatched,
            "unknown": unknown, "basisStatus": basis_status,
            "toleranceMeters": WORLD_TRANSFORM_TOLERANCE_METERS}
