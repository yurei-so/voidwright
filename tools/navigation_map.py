#!/usr/bin/env python3
"""Read-only, evidence-bound overhead navigation history for Space Engineers.

The builder reads saved sector geometry, a stopped receipt, mission records and
hashed game logs. It never opens a control channel to the game. Missing planner
waypoints and telemetry gaps remain explicit in both JSON and the map.
"""
from __future__ import annotations

import argparse
import hashlib
import html
import json
import math
import re
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SCHEMA = "voidwright.navigation-snapshot.v1"
ROOT_GRID = "73396920176713659"
PLATFORM_GRID = "99675655745061276"
MAX_BLOCKS = 8192
MAX_ATTEMPTS = 64
MAX_SAMPLES_PER_ATTEMPT = 2048
MAX_EVENTS_PER_ATTEMPT = 512
FIELD = re.compile(r"(?:^|\s)([A-Za-z][A-Za-z0-9]*)=([^\s]+)")
BLOCK = re.compile(r"entity:(\d+):block:\[X:(-?\d+),_Y:(-?\d+),_Z:(-?\d+)\]")
LOG_TIME = re.compile(r"^(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)")
XSI_TYPE = "{http://www.w3.org/2001/XMLSchema-instance}type"


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def read_json(path: Path) -> dict[str, Any]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"expected JSON object: {path}")
    return value


def vec(value: Any, label: str) -> tuple[float, float, float]:
    if isinstance(value, str):
        value = value.split(",")
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{label} must be a three-vector")
    result = tuple(float(x) for x in value)
    if not all(math.isfinite(x) for x in result):
        raise ValueError(f"{label} has non-finite coordinates")
    return result  # type: ignore[return-value]


def add(a, b): return tuple(x + y for x, y in zip(a, b))
def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def mul(a, n): return tuple(x * n for x in a)
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def norm(a): return math.sqrt(dot(a, a))


def unit(a):
    length = norm(a)
    if length < 0.99 or length > 1.01:
        raise ValueError("sector basis is not a unit vector")
    return mul(a, 1.0 / length)


def point(element: ET.Element, label: str):
    if element is None:
        raise ValueError(f"missing {label}")
    return vec([element.get(axis) for axis in "xyz"], label)


def parse_grid(element: ET.Element) -> dict[str, Any]:
    pose = element.find("PositionAndOrientation")
    if pose is None:
        raise ValueError("grid pose missing")
    origin = point(pose.find("Position"), "grid position")
    forward = unit(point(pose.find("Forward"), "grid forward"))
    up = unit(point(pose.find("Up"), "grid up"))
    right = unit(cross(forward, up))
    if abs(dot(forward, up)) > 0.01:
        raise ValueError("grid basis is not orthogonal")
    size = {"Large": 2.5, "Small": 0.5}.get(element.findtext("GridSizeEnum"))
    if size is None:
        raise ValueError("unsupported grid size")
    return {"entityId": element.findtext("EntityId"), "name": element.findtext("DisplayName"),
            "originWorld": origin, "rightWorld": right, "upWorld": up,
            "backwardWorld": mul(forward, -1), "gridSizeM": size,
            "element": element}


def grid_to_world(grid: dict[str, Any], x: float, y: float, z: float):
    p = grid["originWorld"]
    for axis, value in (("rightWorld", x), ("upWorld", y), ("backwardWorld", z)):
        p = add(p, mul(grid[axis], value * grid["gridSizeM"]))
    return p


def load_sector(path: Path, vehicle_id: str, platform_id: str):
    root = ET.parse(path).getroot()
    grids = {}
    for element in root.findall("./SectorObjects/MyObjectBuilder_EntityBase"):
        if element.attrib.get(XSI_TYPE) != "MyObjectBuilder_CubeGrid":
            continue
        grid = parse_grid(element)
        if grid["entityId"] in grids:
            raise ValueError("duplicate grid identity in saved sector")
        grids[grid["entityId"]] = grid
    if vehicle_id not in grids or platform_id not in grids:
        raise ValueError("vehicle or platform absent from saved sector")
    platform = grids[platform_id]
    vehicle = grids[vehicle_id]
    # W's platform Up points with gravity. The display axes are right, backward,
    # and gravity-up; their cross product is right handed.
    basis = {"originWorld": platform["originWorld"],
             "axisXWorld": platform["rightWorld"],
             "axisYWorld": platform["backwardWorld"],
             "axisUpWorld": mul(platform["upWorld"], -1),
             "axisLabels": ["platform right (+X)", "platform backward (+Y)"],
             "method": "saved static grid orientation; height positive opposite platform Up"}
    if norm(sub(cross(basis["axisXWorld"], basis["axisYWorld"]),
                basis["axisUpWorld"])) > 0.02:
        raise ValueError("overhead projection axes are inconsistent")
    def project(world):
        d = sub(world, basis["originWorld"])
        return (dot(d, basis["axisXWorld"]), dot(d, basis["axisYWorld"]),
                dot(d, basis["axisUpWorld"]))
    def cells(grid):
        blocks = grid["element"].find("CubeBlocks")
        if blocks is None or len(blocks) > MAX_BLOCKS:
            raise ValueError("grid block inventory missing or exceeds cap")
        output = []
        for block in blocks:
            raw = block.find("Min")
            # The sector's single origin block omits Min. Object builders define
            # that cell as (0,0,0), but the omission remains noted in provenance.
            x, y, z = (0, 0, 0) if raw is None else tuple(int(raw.get(k)) for k in "xyz")
            far = block.find("Max")
            if far is not None and tuple(int(far.get(k)) for k in "xyz") != (x, y, z):
                raise ValueError("multi-cell block extent needs explicit geometry handling")
            world = grid_to_world(grid, x, y, z)
            footprint = [project(grid_to_world(grid, x+dx, y, z+dz))
                         for dx,dz in ((-.5,-.5),(.5,-.5),(.5,.5),(-.5,.5))]
            output.append({"cell": [x, y, z], "world": world, "map": project(world),
                           "footprintMap": footprint,
                           "subtype": block.findtext("SubtypeName") or
                               block.attrib.get(XSI_TYPE, "unknown"),
                           "minOmitted": raw is None})
        return output
    platform_blocks = cells(platform)
    y_counts = {}
    for item in platform_blocks:
        y = item["cell"][1]
        y_counts[y] = y_counts.get(y, 0) + 1
    support_y = max(y_counts, key=y_counts.get)
    if y_counts[support_y] < len(platform_blocks) / 2:
        raise ValueError("dominant support layer is not established")
    for item in platform_blocks:
        y = item["cell"][1]
        item["layer"] = "support-cell" if y == support_y else (
            "raised-cell" if y < support_y else "below-support-cell")
    body = cells(vehicle)
    wheel_ids = set()
    for block in vehicle["element"].find("CubeBlocks"):
        if "Suspension" in (block.attrib.get(XSI_TYPE, "") + (block.findtext("SubtypeName") or "")):
            for child in block:
                if child.tag in ("RotorEntityId", "RotorGridEntityId") and child.text:
                    wheel_ids.add(child.text)
    wheels = []
    for grid_id, grid in grids.items():
        if grid_id in (vehicle_id, platform_id):
            continue
        grid_blocks = grid["element"].find("CubeBlocks")
        is_wheel_grid = grid_blocks is not None and len(grid_blocks) == 1 and (
            grid_blocks[0].attrib.get(XSI_TYPE) == "MyObjectBuilder_Wheel")
        if is_wheel_grid or grid_id in wheel_ids:
            wheels.append({"gridEntityId": grid_id, "world": grid["originWorld"],
                           "map": project(grid["originWorld"]),
                           "orientation": {k: grid[k] for k in ("rightWorld", "upWorld", "backwardWorld")}})
    return basis, platform_blocks, body, wheels, vehicle, project, support_y


def fields(line: str) -> dict[str, str]:
    return dict(FIELD.findall(line.split("Voidwright evidence: ", 1)[-1]))


def route_physical_evidence(data: dict[str, str]) -> dict[str, str]:
    """Keep planner model and physical-route claims visible; legacy logs fail closed."""
    return {key: data.get(key) or "UNKNOWN" for key in (
        "plannerModel", "physicalTraversability", "fullRouteSweptClearance",
        "fullRouteWheelSupport")}


def source_time(line: str) -> str | None:
    match = LOG_TIME.match(line)
    return match.group(1) if match else None


def block_world(identity: str | None, platform: dict[str, Any]) -> list[float] | None:
    match = BLOCK.match(identity or "")
    if not match or match.group(1) != platform["entityId"]:
        return None
    return list(grid_to_world(platform, *(int(match.group(i)) for i in (2, 3, 4))))


def attempt_from_segment(segment: dict[str, Any], root: Path, logs_dir: Path,
                         platform: dict[str, Any], project) -> dict[str, Any]:
    run_id = segment["run_id"]
    evidence = segment.get("evidence")
    receipt = read_json(root / evidence).get("receipt", {}) if evidence else {}
    if receipt and receipt.get("lab_run_id") != run_id:
        raise ValueError("segment receipt run identity differs")
    if receipt and segment.get("operation_id") and receipt.get("lab_operation_id") != segment["operation_id"]:
        raise ValueError("segment receipt operation identity differs")
    log_path = logs_dir / f"{run_id}.log"
    full_log = log_path.is_file()
    if full_log and digest(log_path) != receipt.get("game_log_sha256"):
        raise ValueError("game log hash differs from the stopped receipt")
    raw_lines = log_path.open(encoding="utf-8", errors="replace") if full_log else receipt.get("lab_operation_events", [])
    output = {"attemptId": run_id, "operationId": segment.get("operation_id"),
              "destination": segment.get("destination"), "outcome": segment.get("outcome"),
              "evidence": evidence, "gameLogSha256": receipt.get("game_log_sha256"),
              "fullLogVerified": full_log, "receiptObservationsOmitted": receipt.get("observations_omitted", 0),
              "timeBasis": "game log local time; UTC offset unavailable", "startTimestamp": None,
              "endTimestamp": None, "actualSamples": [], "events": [], "routeSummaries": [],
              "plannerTrajectories": [], "awarenessRegions": [],
              "localClearanceDiagnostic": None, "localSupportObservation": None,
              "historicalPlannedPath": None,
              "historicalPlannedPathReason": "waypoint coordinates were not exported in this run",
              "pathMetersMeasured": segment.get("path_m"),
              "pathMetersReserved": segment.get("reserved_path_m"),
              "replansTerminal": segment.get("replans"),
              "recoveriesTerminal": segment.get("recoveries"),
              "startPoseLedger": segment.get("departure_pose"),
              "endPoseLedger": segment.get("arrival_pose")}
    try:
        for line_number, line in enumerate(raw_lines, 1):
            if "Voidwright world-data Tripwire:" in line:
                support_fields = dict(FIELD.findall(line))
                output["localSupportObservation"] = {
                    "timestamp": source_time(line), "sourceLine": line_number,
                    "wheelSupportStatus": support_fields.get("wheelSupportStatus"),
                    "chassisClearanceStatus": support_fields.get("chassisClearanceStatus"),
                    "minimumTreadSupportFraction": _float(support_fields.get("minimumTreadSupportFraction")),
                    "chassisClearanceLowerBoundM": _float(support_fields.get("chassisClearanceLowerBoundM")),
                    "status": support_fields.get("status"), "reason": support_fields.get("reason"),
                    "scope": "one local read-only Tripwire probe; not whole-route support"}
            if "Voidwright evidence: " not in line:
                continue
            data = fields(line)
            timestamp = source_time(line)
            if timestamp:
                output["startTimestamp"] = output["startTimestamp"] or timestamp
                output["endTimestamp"] = timestamp
            kind = data.get("type")
            if kind == "land-awareness-region" and data.get("run") == run_id and full_log:
                if len(output["awarenessRegions"]) >= 1536:
                    raise ValueError("awareness telemetry exceeds cap")
                origin_x, origin_z = _float(data.get("originX")), _float(data.get("originZ"))
                direction_x, direction_z = _float(data.get("directionX")), _float(data.get("directionZ"))
                range_m = _float(data.get("rangeM"))
                if (None in (origin_x, origin_z, direction_x, direction_z, range_m) or
                    not all(math.isfinite(v) for v in (origin_x, origin_z, direction_x, direction_z, range_m)) or
                    range_m <= 0 or range_m > 100):
                    raise ValueError("invalid awareness region telemetry")
                output["awarenessRegions"].append({"name": data.get("region"),
                    "planId": data.get("planId"), "waypoint": _int(data.get("waypoint")),
                    "originPlane": [origin_x, origin_z], "directionPlane": [direction_x, direction_z],
                    "rangeM": range_m, "gear": _int(data.get("gear")),
                    "geometry": data.get("geometry"), "raisedObstacleCells": _int(data.get("raisedCells")),
                    "observedEntityBounds": _int(data.get("entityBounds")),
                    "observedDynamicGrids": _int(data.get("dynamicGrids")),
                    "entityInventoryState": data.get("entityInventory"),
                    "entityObservationTick": _int(data.get("entityObservationTick")),
                    "observationTick": _int(data.get("observationTick")),
                    "observationAgeTicks": _int(data.get("observationAgeTicks")),
                    "observationSource": data.get("observationSource"),
                    "coordinateFrame": data.get("coordinateFrame"),
                    "clearance": data.get("clearance"),
                    "support": data.get("support"), "source": data.get("source"),
                    "sourceLine": line_number, "sourceLogSha256": receipt.get("game_log_sha256")})
            if kind == "preflight-only-diagnostic" and data.get("operation") == segment.get("operation_id"):
                output["localClearanceDiagnostic"] = {
                    "timestamp": timestamp, "sourceLine": line_number,
                    "status": data.get("vehicleClearanceStatus"),
                    "reason": data.get("vehicleClearanceCode"),
                    "minimumReportedM": _float(data.get("vehicleClearanceMinimumM")),
                    "chassisClearanceMeasuredM": _float(data.get("chassisClearanceMeasuredM")),
                    "chassisClearanceLowerBoundM": _float(data.get("chassisClearanceLowerBoundM")),
                    "evidenceTick": _int(data.get("vehicleClearanceEvidenceTick")),
                    "evidenceAgeTicks": _int(data.get("vehicleClearanceEvidenceAgeTicks")),
                    "scope": "one local read-only preflight probe; not whole-route clearance"}
            if kind == "land-global-route" and data.get("run") == run_id:
                output["routeSummaries"].append({
                    "timestamp": timestamp, "status": data.get("status"),
                    "reason": data.get("reason"), "pathMeters": _float(data.get("pathMeters")),
                    "waypoints": _int(data.get("waypoints")),
                    "expanded": _int(data.get("expanded")), "planId": data.get("planId"),
                    "forwardMeters": _float(data.get("forwardMeters")),
                    "reverseMeters": _float(data.get("reverseMeters")),
                    "directionChanges": _int(data.get("directionChanges")),
                    "maximumDepth": _int(data.get("maximumDepth")),
                    "prunedReverseUnsupported": _int(data.get("prunedReverseUnsupported")),
                    "prunedRecoveryLimit": _int(data.get("prunedRecoveryLimit")),
                    "motionContract": data.get("motionContract"),
                    "coordinates": data.get("coordinates"), "targetWorld": _maybe_vec(data.get("targetWorld")),
                    "vehicleId": data.get("vehicle"), "createdUtc": data.get("createdUtc"),
                    "startWorld": _maybe_vec(data.get("startWorld")),
                    "arrivalRadiusM": _float(data.get("arrivalRadiusM")),
                    "mapOrigin": _maybe_vec(data.get("mapOrigin")),
                    "mapAxisX": _maybe_vec(data.get("mapAxisX")),
                    "mapAxisZ": _maybe_vec(data.get("mapAxisZ")),
                    "cellM": _float(data.get("cellM")),
                    "halfWidthM": _float(data.get("halfWidthM")),
                    "halfLengthM": _float(data.get("halfLengthM")),
                    "turningRadiusM": _float(data.get("turningRadiusM")),
                    **route_physical_evidence(data),
                    "sourceLine": line_number})
            if kind == "land-global-route-pose" and data.get("run") == run_id and full_log:
                plan_id = data.get("planId")
                if not plan_id or not re.fullmatch(re.escape(run_id) + r":\d+", plan_id):
                    raise ValueError("invalid planner pose identity")
                plan = next((p for p in output["plannerTrajectories"] if p["planId"] == plan_id), None)
                if plan is None:
                    plan = {"planId": plan_id, "runId": run_id, "vehicleId": ROOT_GRID,
                            "sourceLogSha256": receipt.get("game_log_sha256"), "poses": [],
                            "status": "INCOMPLETE", "createdAtLogTime": timestamp}
                    output["plannerTrajectories"].append(plan)
                if len(plan["poses"]) >= 512:
                    raise ValueError("planner pose count exceeds cap")
                world = _maybe_vec(data.get("world"))
                index = _int(data.get("index"))
                if world is None or index != len(plan["poses"]):
                    raise ValueError("planner pose is missing or out of order")
                plan["poses"].append({"index": index, "world": world, "map": project(world),
                    "plannerPlane": [_float(data.get("x")), _float(data.get("z"))],
                    "headingRad": _float(data.get("headingRad")), "gear": _int(data.get("gear")),
                    "segmentM": _float(data.get("segmentM")),
                    "cumulativeM": _float(data.get("cumulativeM")), "sourceLine": line_number})
            if kind != "depth-controller" or data.get("operation") != segment.get("operation_id"):
                continue
            position = _maybe_vec(data.get("position"))
            status = data.get("status")
            if status == "progress" and position is not None and len(output["actualSamples"]) < MAX_SAMPLES_PER_ATTEMPT:
                heading = _maybe_vec(data.get("controllerForwardWorld"))
                sample = {"timestamp": timestamp, "tick": _int(data.get("elapsedTicks")),
                          "world": position, "map": project(position),
                          "speedMps": _float(data.get("speedMps")),
                          "signedTravelSpeedMps": _float(data.get("travelSpeedMps")),
                          "forwardWorld": heading,
                          "headingMapRad": None if heading is None else math.atan2(
                              dot(heading, project.axis_x), dot(heading, project.axis_y)),
                          "cumulativePathM": _float(data.get("cumulativePathMeters")),
                          "replans": _int(data.get("landMissionReplans")),
                          "recoveries": _int(data.get("landMissionRecoveryAttempts")),
                          "sourceLine": line_number}
                output["actualSamples"].append(sample)
            failure = data.get("vehicleClearanceStatus") in ("Blocked", "Unknown") or status in (
                "preflight-blocked", "arrival-unverified", "stop-failed", "timeout", "error")
            if failure and position is not None and len(output["events"]) < MAX_EVENTS_PER_ATTEMPT:
                obstacle = data.get("vehicleClearanceObstacle")
                obstacle_position = block_world(obstacle, platform)
                source_ref = {"evidence": evidence, "gameLogSha256": receipt.get("game_log_sha256"),
                              "line": line_number if full_log else None,
                              "receiptEventIndex": None if full_log else line_number}
                output["events"].append({"eventId": f"{run_id}:{line_number}",
                    "timestamp": timestamp, "vehicleWorld": position, "vehicleMap": project(position),
                    "obstacleIdentity": obstacle, "obstacleWorldFromSavedSector": obstacle_position,
                    "obstacleMapFromSavedSector": None if obstacle_position is None else project(obstacle_position),
                    "locationBasis": "saved-sector cell center" if obstacle_position else "recorded vehicle pose",
                    "reason": data.get("vehicleClearanceCode") or status,
                    "status": status, "source": source_ref})
    finally:
        if full_log:
            raw_lines.close()
    if len(output["actualSamples"]) == MAX_SAMPLES_PER_ATTEMPT:
        output["samplesCapped"] = True
    else:
        output["samplesCapped"] = False
    summaries = {row["planId"]: row for row in output["routeSummaries"] if row.get("planId")}
    for region in output["awarenessRegions"]:
        summary = summaries.get(region["planId"])
        if not summary or any(summary.get(k) is None for k in ("mapOrigin", "mapAxisX", "mapAxisZ")):
            raise ValueError("awareness region lacks source-bound planner basis")
        origin = add(summary["mapOrigin"], add(mul(summary["mapAxisX"], region["originPlane"][0]),
                                                 mul(summary["mapAxisZ"], region["originPlane"][1])))
        direction = add(mul(summary["mapAxisX"], region["directionPlane"][0]),
                        mul(summary["mapAxisZ"], region["directionPlane"][1]))
        region["originMap"] = project(origin)
        region["directionMap"] = [dot(direction, project.axis_x), dot(direction, project.axis_y)]
    for plan in output["plannerTrajectories"]:
        summary = summaries.get(plan["planId"])
        if (summary and summary["status"] == "found" and summary["coordinates"] == "complete" and
            summary["waypoints"] == len(plan["poses"]) and len(plan["poses"]) >= 2 and
            summary["vehicleId"] == ROOT_GRID and summary["mapOrigin"] is not None and
            summary["mapAxisX"] is not None and summary["mapAxisZ"] is not None and
            all(p["gear"] in (-1, 1) and p["headingRad"] is not None and
                p["segmentM"] is not None and p["cumulativeM"] is not None
                for p in plan["poses"]) and
            summary["pathMeters"] is not None and
            abs(plan["poses"][-1]["cumulativeM"] - summary["pathMeters"]) <= 0.05):
            for pose in plan["poses"]:
                x,z = pose["plannerPlane"]
                if x is None or z is None:
                    raise ValueError("planner pose missing plane coordinates")
                expected = add(add(summary["mapOrigin"], mul(summary["mapAxisX"], x)),
                               mul(summary["mapAxisZ"], z))
                if math.dist(expected, pose["world"]) > 0.001:
                    raise ValueError("planner world/map transform differs")
            plan["status"] = "RECORDED_PLANNER_ROUTE"
            plan["targetWorld"] = summary["targetWorld"]
            plan["startWorld"] = summary["startWorld"]
            plan["arrivalRadiusM"] = summary["arrivalRadiusM"]
            plan["createdUtc"] = summary["createdUtc"]
            plan["motionContract"] = summary.get("motionContract") or "historical_unconstrained_hypothesis"
            plan["sourceGeometry"] = {k: summary[k] for k in
                ("mapOrigin", "mapAxisX", "mapAxisZ", "cellM", "halfWidthM",
                 "halfLengthM", "turningRadiusM")}
            plan["waypointWorldBasis"] = ("ground-plane points reconstructed from the planner's "
                "static-grid origin and axes; vehicle-center height along the route is not observed")
            plan["wholeRouteClearance"] = "UNKNOWN"
            plan["wholeRouteSupport"] = "UNKNOWN"
            plan["plannerModel"] = summary.get("plannerModel", "UNKNOWN")
            plan["physicalTraversability"] = summary.get("physicalTraversability", "UNKNOWN")
            plan["fullRouteSweptClearance"] = summary.get("fullRouteSweptClearance", "UNKNOWN")
            plan["fullRouteWheelSupport"] = summary.get("fullRouteWheelSupport", "UNKNOWN")
            if summary["startWorld"] is not None:
                delta = sub(summary["startWorld"], summary["mapOrigin"])
                start_x = dot(delta, summary["mapAxisX"])
                start_z = dot(delta, summary["mapAxisZ"])
                plan["startPlanarProjectionErrorM"] = math.dist(
                    (start_x, start_z), plan["poses"][0]["plannerPlane"])
                plan["startVerticalOffsetFromPlannerPlaneM"] = math.dist(
                    summary["startWorld"], add(add(summary["mapOrigin"],
                    mul(summary["mapAxisX"], start_x)), mul(summary["mapAxisZ"], start_z)))
            plan["sourceSummaryLine"] = summary["sourceLine"]
        else:
            plan["status"] = "INCOMPLETE"
    return output


def _int(value):
    try: return int(value)
    except (TypeError, ValueError): return None


def _float(value):
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (TypeError, ValueError): return None


def _maybe_vec(value):
    try: return vec(value, "telemetry vector")
    except (TypeError, ValueError): return None


def clusters(attempts: list[dict[str, Any]], radius_m: float = 3.0) -> list[dict[str, Any]]:
    points = []
    for attempt in attempts:
        for event in attempt["events"]:
            location = event["obstacleMapFromSavedSector"] or event["vehicleMap"]
            points.append((location, event, attempt["attemptId"]))
        samples = attempt["actualSamples"]
        if samples and attempt["outcome"] != "complete":
            end = samples[-1]
            points.append((end["map"], {"eventId": attempt["attemptId"] + ":terminal",
                "timestamp": end["timestamp"], "reason": attempt["outcome"],
                "source": {"evidence": attempt["evidence"], "gameLogSha256": attempt["gameLogSha256"]}},
                attempt["attemptId"]))
    groups: list[dict[str, Any]] = []
    for location, event, attempt_id in points:
        found = next((row for row in groups if math.dist(row["map"][:2], location[:2]) <= radius_m), None)
        if found is None:
            found = {"map": list(location), "events": [], "attemptIds": [], "reasons": {},
                     "firstTimestamp": event.get("timestamp"), "lastTimestamp": event.get("timestamp")}
            groups.append(found)
        found["events"].append(event)
        if attempt_id not in found["attemptIds"]: found["attemptIds"].append(attempt_id)
        reason = event.get("reason") or "unknown"
        found["reasons"][reason] = found["reasons"].get(reason, 0) + 1
        found["lastTimestamp"] = event.get("timestamp") or found["lastTimestamp"]
    for row in groups:
        row["hotspotId"] = hashlib.sha256(json.dumps(sorted(row["attemptIds"]) +
            sorted(row["reasons"]), sort_keys=True).encode()).hexdigest()[:12]
        row["eventCount"] = len(row["events"])
    return sorted(groups, key=lambda row: (-len(row["attemptIds"]), -row["eventCount"]))


class NavigationMapTool:
    def __init__(self, mission_path: Path, sector_path: Path, status_path: Path,
                 stopped_proof_path: Path, logs_dir: Path, snapshot_dir: Path,
                 tape_path: Path | None = None,
                 planner_receipts: list[Path] | None = None):
        self.mission_path = Path(mission_path)
        self.sector_path = Path(sector_path)
        self.status_path = Path(status_path)
        self.stopped_proof_path = Path(stopped_proof_path)
        self.logs_dir = Path(logs_dir)
        self.snapshot_dir = Path(snapshot_dir)
        self.tape_path = Path(tape_path) if tape_path else None
        self.planner_receipts = [Path(p) for p in (planner_receipts or [])]
        if len(self.planner_receipts) > 8:
            raise ValueError("supplemental planner receipts exceed cap")

    def GetNavigationHistory(self, vehicleId: str, timeRange: dict | None = None):
        if str(vehicleId) != ROOT_GRID:
            raise ValueError("history is bound to the disposable W truck")
        mission = read_json(self.mission_path)
        if mission.get("schema") != "voidwright.zone-route-mission.v1":
            raise ValueError("mission schema differs")
        basis, platform_blocks, body, wheels, vehicle, project, support_y = load_sector(
            self.sector_path, str(vehicleId), PLATFORM_GRID)
        project.axis_x, project.axis_y = basis["axisXWorld"], basis["axisYWorld"]
        project.axis_x, project.axis_y = basis["axisXWorld"], basis["axisYWorld"]
        platform = {"entityId": PLATFORM_GRID, "originWorld": basis["originWorld"],
                    "rightWorld": basis["axisXWorld"], "upWorld": mul(basis["axisUpWorld"], -1),
                    "backwardWorld": basis["axisYWorld"], "gridSizeM": 2.5}
        rows = []
        for segment in mission.get("segments", [])[-MAX_ATTEMPTS:]:
            if segment.get("destination") not in mission.get("zones", {}):
                raise ValueError("segment destination absent from mission")
            row = attempt_from_segment(segment, self.mission_path.parent, self.logs_dir, platform, project)
            if timeRange and timeRange.get("start") and (row["endTimestamp"] or "") < timeRange["start"]:
                continue
            if timeRange and timeRange.get("end") and (row["startTimestamp"] or "") > timeRange["end"]:
                continue
            rows.append(row)
        return rows

    def GetNavigationSnapshot(self, vehicleId: str, options: dict | None = None):
        options = options or {}
        if str(vehicleId) != ROOT_GRID:
            raise ValueError("snapshot is bound to the disposable W truck")
        mission, status, proof = (read_json(p) for p in
            (self.mission_path, self.status_path, self.stopped_proof_path))
        receipt = status.get("receipt", {})
        if (status.get("service", {}).get("ActiveState") != "inactive" or
            receipt.get("clean_shutdown") is not True or
            receipt.get("lab_run_id") != proof.get("run_id") or
            receipt.get("game_log_sha256") != proof.get("game_log_sha256") or
            receipt.get("fixture_sector_sha256_current") != digest(self.sector_path) or
            proof.get("grid_id") != str(vehicleId) or
            proof.get("physical_stop_observed") is not True or
            proof.get("actuator_writes") != "none"):
            raise ValueError("sector, stopped receipt and stationary proof do not match exact W")
        basis, platform_blocks, body, wheels, vehicle, project, support_y = load_sector(
            self.sector_path, str(vehicleId), PLATFORM_GRID)
        project.axis_x, project.axis_y = basis["axisXWorld"], basis["axisYWorld"]
        current_world = vec(proof["sample_positions"][-1], "stopped controller pose")
        if math.dist(current_world, vehicle["originWorld"]) > 0.05:
            raise ValueError("saved truck pose differs from stopped controller pose")
        attempts = self.GetNavigationHistory(str(vehicleId), options.get("timeRange"))
        planner_preview_attempts = []
        for receipt_path in self.planner_receipts:
            preview_receipt = read_json(receipt_path).get("receipt", {})
            if (preview_receipt.get("lab_command_action") != "preflight-only" or
                preview_receipt.get("staged_mod_unchanged") is not True or
                not re.fullmatch(r"[0-9a-f]{32}", preview_receipt.get("lab_run_id", "")) or
                not re.fullmatch(r"[0-9a-f]{32}", preview_receipt.get("lab_operation_id", ""))):
                raise ValueError("supplemental planner receipt is not exact preflight-only W evidence")
            run_id = preview_receipt["lab_run_id"]
            segment = {"run_id": run_id,
                       "operation_id": preview_receipt["lab_operation_id"],
                       "evidence": receipt_path.name, "destination": "Yellow Zone",
                       "outcome": preview_receipt.get("lab_operation_status")}
            preview = attempt_from_segment(segment, receipt_path.parent, self.logs_dir,
                {"entityId": PLATFORM_GRID, "originWorld": basis["originWorld"]}, project)
            if not preview["fullLogVerified"] or not any(
                p["status"] == "RECORDED_PLANNER_ROUTE" for p in preview["plannerTrajectories"]):
                raise ValueError("supplemental planner receipt lacks a complete SHA-bound route")
            for plan in preview["plannerTrajectories"]:
                if plan["status"] != "RECORDED_PLANNER_ROUTE":
                    continue
                heading = plan["poses"][0]["headingRad"]
                geometry = plan["sourceGeometry"]
                planned_forward = add(mul(geometry["mapAxisX"], math.sin(heading)),
                                      mul(geometry["mapAxisZ"], math.cos(heading)))
                # W's controller nose points opposite the saved grid's Forward
                # axis; the discovery log independently reports that direction.
                if dot(planned_forward, vehicle["backwardWorld"]) < 0.99:
                    raise ValueError("planner heading differs from W controller nose orientation")
            planner_preview_attempts.append(preview)
        target = mission["order"][mission["leg_index"]] if mission["leg_index"] < len(mission["order"]) else None
        remaining_leg = mission["leg_ceiling_m"] - sum(
            row.get("path_m", row.get("reserved_path_m", 0.0)) for row in mission["segments"]
            if row["leg_index"] == mission["leg_index"])
        tape = read_json(self.tape_path) if self.tape_path else None
        if tape and (str(tape.get("rootGridEntityId")) != str(vehicleId) or
                     tape.get("schemaVersion") != 2):
            raise ValueError("wheel tape is not bound to the truck")
        wheel_geometry = {str(row["mechanicalWheelGridEntityId"]): {
            "tireCollisionWidthM": row.get("tireCollisionWidthMeters"),
            "tireCollisionRadiusM": row.get("tireCollisionRadiusMeters"),
            "steeringEnabled": row.get("steeringEnabled"),
            "maximumSteeringRadians": row.get("maximumSteeringRadians")}
            for row in tape.get("wheels", [])} if tape else {}
        for wheel in wheels:
            wheel["historicalMeasuredGeometry"] = wheel_geometry.get(wheel["gridEntityId"])
        snapshot = {"schema": SCHEMA, "snapshotId": None,
            "capturedAtUtc": datetime.now(timezone.utc).isoformat(),
            "vehicleId": str(vehicleId), "fixtureId": mission["fixture_id"],
            "state": "stopped", "sourceHashes": {
                "sectorSha256": digest(self.sector_path), "statusSha256": digest(self.status_path),
                "proofSha256": digest(self.stopped_proof_path),
                "missionSha256": digest(self.mission_path),
                "tapeSha256": digest(self.tape_path) if self.tape_path else None},
            "sourceWorldSaveUtc": status.get("save", {}).get("configured_world", {}).get("latest_write_utc"),
            "sourceFreshness": "copied stopped-sector evidence; no live observation in this renderer",
            "supplementalPlannerReceiptHashes": [digest(p) for p in self.planner_receipts],
            "sourcePaths": {"sector": str(self.sector_path), "status": str(self.status_path),
                "proof": str(self.stopped_proof_path), "mission": str(self.mission_path),
                "tape": str(self.tape_path) if self.tape_path else None},
            "supplementalPlannerReceiptPaths": [str(p) for p in self.planner_receipts],
            "projection": basis, "supportLayerGridY": support_y,
            "geometry": {"platformGridId": PLATFORM_GRID,
                "platformCells": platform_blocks, "vehicleBodyCells": body,
                "wheels": wheels,
                "limitations": ["saved cell envelopes are not exact engine collision meshes",
                    "support layer is inferred from dominant saved platform block elevation",
                    "wheel dimensions come from historical tape measurement"]},
            "current": {"controllerWorld": current_world, "controllerMap": project(current_world),
                "truckGridWorld": vehicle["originWorld"], "truckGridMap": project(vehicle["originWorld"]),
                "poseBasis": "stopped discovery grid-origin sample, not controller block center",
                "vehicleForwardWorld": vehicle["backwardWorld"],
                "vehicleForwardBasis": "W controller nose opposite saved grid Forward; checked against recorded planner heading",
                "stoppedRunId": proof["run_id"], "proofSampleTicks": proof["sample_ticks"],
                "physicalStopObserved": True},
            "zones": {name: {"world": vec(value, name), "map": project(vec(value, name)),
                              "arrivalRadiusM": 3.1}
                      for name, value in mission["zones"].items()},
            "mission": {"status": mission["status"], "order": mission["order"],
                "legIndex": mission["leg_index"], "target": target,
                "cumulativePathM": mission["cumulative_path_m"],
                "totalBudgetM": mission["ceiling_m"],
                "totalRemainingM": mission["ceiling_m"] - mission["cumulative_path_m"],
                "legBudgetM": mission.get("leg_ceiling_m"), "legRemainingM": remaining_leg},
            "attempts": attempts, "hotspots": clusters(attempts),
            "plannerPreviewAttempts": planner_preview_attempts,
            "awarenessRegions": [r for attempt in attempts + planner_preview_attempts
                                 for r in attempt.get("awarenessRegions", [])],
            "plannerTrajectories": [p for attempt in attempts + planner_preview_attempts
                                    for p in attempt["plannerTrajectories"]],
            "plannedPathStatus": ("recorded: complete source-bound planner waypoint receipt"
                if planner_preview_attempts else
                "unavailable: historical logs contain length and waypoint count, not coordinates"),
            "intentLineStatus": "target bearing only; not a planner route",
            "coordinateLimitations": "game log timestamps have no UTC offset; no timezone is inferred"}
        content = json.dumps(snapshot, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
        snapshot_id = hashlib.sha256(content).hexdigest()
        snapshot["snapshotId"] = snapshot_id
        self.snapshot_dir.mkdir(parents=True, exist_ok=True)
        path = self.snapshot_dir / f"{snapshot_id}.json"
        payload = json.dumps(snapshot, sort_keys=True, indent=2, allow_nan=False) + "\n"
        if path.exists() and path.read_text() != payload:
            raise ValueError("immutable snapshot ID collides with different content")
        if not path.exists(): path.write_text(payload)
        return {"snapshotId": snapshot_id, "path": str(path), "snapshot": snapshot}

    def RenderNavigationMap(self, snapshotId: str, options: dict | None = None):
        options = options or {}
        if not re.fullmatch(r"[0-9a-f]{64}", snapshotId):
            raise ValueError("invalid immutable snapshot ID")
        path = self.snapshot_dir / f"{snapshotId}.json"
        snapshot = read_json(path)
        if snapshot.get("snapshotId") != snapshotId:
            raise ValueError("snapshot identity differs")
        identity_check = dict(snapshot)
        identity_check["snapshotId"] = None
        actual_id = hashlib.sha256(json.dumps(identity_check, sort_keys=True,
            separators=(",", ":"), allow_nan=False).encode()).hexdigest()
        if actual_id != snapshotId:
            raise ValueError("immutable snapshot content was modified")
        return render_svg(snapshot, options, self.snapshot_dir)

    def PreviewRecoveryManeuvers(self, snapshotId: str, planId: str, options: dict | None = None):
        """Pure read-only preview. No candidate can become executable here."""
        options = options or {}
        if not re.fullmatch(r"[0-9a-f]{64}", snapshotId):
            raise ValueError("invalid snapshot identity")
        snapshot = read_json(self.snapshot_dir / f"{snapshotId}.json")
        identity_check = dict(snapshot)
        identity_check["snapshotId"] = None
        if hashlib.sha256(json.dumps(identity_check, sort_keys=True, separators=(",", ":"),
                allow_nan=False).encode()).hexdigest() != snapshotId:
            raise ValueError("snapshot content was modified")
        plans = [p for p in snapshot["plannerTrajectories"] if p["planId"] == planId]
        if len(plans) != 1 or plans[0]["status"] != "RECORDED_PLANNER_ROUTE":
            raise ValueError("complete recorded planner route required")
        start = snapshot["current"]["controllerWorld"]
        forward = snapshot["current"]["vehicleForwardWorld"]
        candidates = []
        for distance in (0.5, 1.0, 1.5):
            end = sub(start, mul(forward, distance))
            location = [dot(sub(end, snapshot["projection"]["originWorld"]),
                            snapshot["projection"][axis]) for axis in
                        ("axisXWorld", "axisYWorld", "axisUpWorld")]
            nearby = [h for h in snapshot["hotspots"] if math.dist(h["map"][:2], location[:2]) <= 3.0]
            candidates.append({"candidateId": hashlib.sha256(
                f"{snapshotId}:{planId}:{distance}".encode()).hexdigest()[:16],
                "type": "straight_reverse_then_forward_replan", "startWorld": start,
                "predictedEndWorld": end, "predictedEndMap": location,
                "reverseDistanceM": distance, "rearClearance": "UNKNOWN",
                "groundSupport": "UNKNOWN", "steeringFeasibility": "UNKNOWN",
                "forwardReplan": "NOT_COMPUTED", "firstConflict": None,
                "evidenceFreshness": "SAVED_STOPPED_SECTOR_ONLY",
                "similarPreviousFailureHotspots": [h["hotspotId"] for h in nearby],
                "remainingLegAfterHypotheticalM": snapshot["mission"]["legRemainingM"] - distance,
                "status": "REJECTED", "reason": "fresh rear swept-clearance and wheel support evidence unavailable",
                "requiresAuthorization": True})
        return {"snapshotId": snapshotId, "planId": planId, "status": "UNKNOWN",
                "firstConflict": {"segment": 0, "reason": "full swept clearance and support not validated"},
                "recoveryCandidates": candidates,
                "autopilotEligible": False,
                "requiredBeforeResume": ["separate authorization", "fresh exact-bound stopped pose",
                    "rear body-and-wheel swept clearance", "continuous terrain support",
                    "remaining budget validation", "forward replan and original-conflict check"]}

    def GetPlannerDiagnostics(self, snapshotId: str, planId: str) -> dict[str, Any]:
        """Compact agent-facing readout; proximity is a clue, not route equivalence."""
        if not re.fullmatch(r"[0-9a-f]{64}", snapshotId):
            raise ValueError("invalid snapshot identity")
        snapshot = read_json(self.snapshot_dir / f"{snapshotId}.json")
        check = dict(snapshot)
        check["snapshotId"] = None
        if hashlib.sha256(json.dumps(check, sort_keys=True, separators=(",", ":"),
                allow_nan=False).encode()).hexdigest() != snapshotId:
            raise ValueError("snapshot content was modified")
        plan = next((p for p in snapshot["plannerTrajectories"] if p["planId"] == planId), None)
        if plan is None or plan["status"] != "RECORDED_PLANNER_ROUTE":
            return {"planId": planId, "status": "WAYPOINTS_UNAVAILABLE",
                    "firstConflict": None, "autopilotEligible": False,
                    "reason": "complete source-bound planner coordinates unavailable"}
        poses = plan["poses"]
        near_hotspots = []
        for hotspot in snapshot["hotspots"]:
            nearby = [p["index"] for p in poses if math.dist(p["map"][:2],
                hotspot["map"][:2]) <= 3.0]
            if nearby:
                near_hotspots.append({"hotspotId": hotspot["hotspotId"],
                    "firstNearbySegment": min(nearby), "failedAttemptCount": len(hotspot["attemptIds"]),
                    "reasons": hotspot["reasons"]})
        near_hotspots.sort(key=lambda row: row["firstNearbySegment"])
        preview_attempt = next((a for a in snapshot.get("plannerPreviewAttempts", [])
            if a["attemptId"] == plan["runId"]), None)
        reverse_m = sum(p["segmentM"] for p in poses if p["gear"] < 0)
        path_m = poses[-1]["cumulativeM"]
        leg_remaining = snapshot["mission"]["legRemainingM"]
        circuit_remaining = snapshot["mission"]["totalRemainingM"]
        return {"planId": planId, "status": "UNKNOWN", "waypointCount": len(poses),
            "reversePathMeters": reverse_m,
            "existingRecoveryReverseLimitM": 2.0,
            "reverseRouteWithinRecoveryLimit": reverse_m <= 2.0,
            "geometryPlausibility": "PLANAR_ROUTE_FOUND_3D_UNKNOWN",
            "motionPrimitiveFeasibility": ("RECOVERY_LIMIT_EXCEEDED" if reverse_m > 2.0 else
                "BOUNDED_REVERSE_STILL_REQUIRES_EXACT_RUN_AUTHORITY" if reverse_m > 0 else
                "FORWARD_PRIMITIVES_AVAILABLE"),
            "legBudgetFeasibility": "LEG_BUDGET_EXCEEDED" if path_m > leg_remaining else "WITHIN_REMAINING_LEG_BUDGET",
            "circuitBudgetFeasibility": "CIRCUIT_BUDGET_EXCEEDED" if path_m > circuit_remaining else "WITHIN_REMAINING_CIRCUIT_BUDGET",
            "authorizationStatus": "AUTHORIZATION_REQUIRED",
            "fullRoute3DValidation": "UNKNOWN_NO_SEGMENT_SWEEPS",
            "firstConflict": {"segment": 0, "reason": "fresh full swept clearance and support unavailable for first planner segment"},
            "nearHistoricalFailures": near_hotspots[:16],
            "planGeometryComparedToHistory": True,
            "meaningfullyDifferentFromFailedAttempts": "UNDETERMINED",
            "localClearanceDiagnostic": preview_attempt.get("localClearanceDiagnostic") if preview_attempt else None,
            "localSupportObservation": preview_attempt.get("localSupportObservation") if preview_attempt else None,
            "autopilotEligible": False, "sourceLogSha256": plan["sourceLogSha256"]}


def _svg_escape(value): return html.escape(str(value), quote=True)

def planner_attention_preview(snapshot: dict[str, Any]) -> list[dict[str, Any]]:
    """Project real planner waypoints into attention priorities, never sensed space."""
    plans = [p for p in snapshot.get("plannerTrajectories", [])
             if p["status"] == "RECORDED_PLANNER_ROUTE" and len(p["poses"]) >= 2]
    if not plans:
        return []
    poses = plans[-1]["poses"]
    start = poses[0]["map"]
    result = [{"name": "immediate", "originMap": start, "directionMap": [0, 0],
               "rangeM": 10.0, "gear": 0, "geometry": "unknown",
               "clearance": "unknown", "support": "unknown",
               "source": "offline_projection_of_recorded_planner_waypoints",
               "planId": plans[-1]["planId"]}]
    for name, limit in (("travel", 25.0), ("strategic", 50.0)):
        target = poses[1]
        gear = target["gear"]
        for pose in poses[1:]:
            if pose["gear"] != gear or pose["cumulativeM"] > limit:
                break
            target = pose
        delta = [target["map"][i] - start[i] for i in (0, 1)]
        length = math.hypot(*delta)
        if length < .001:
            continue
        result.append({"name": name, "originMap": start,
                       "directionMap": [d / length for d in delta],
                       "rangeM": limit, "gear": gear, "geometry": "unknown",
                       "clearance": "unknown", "support": "unknown",
                       "source": "offline_projection_of_recorded_planner_waypoints",
                       "planId": plans[-1]["planId"]})
    return result


def render_svg(snapshot: dict[str, Any], options: dict, output_dir: Path):
    mode = options.get("mode", "history")
    if mode not in ("current", "history", "attempt", "compare", "heatmap"):
        raise ValueError("invalid map mode")
    selected = set(options.get("attemptIds") or [])
    recovery = options.get("recoveryPreview")
    if recovery is not None and (recovery.get("snapshotId") != snapshot.get("snapshotId") or
                                 len(recovery.get("recoveryCandidates", [])) > 16):
        raise ValueError("recovery preview differs from snapshot or exceeds cap")
    attempts = snapshot["attempts"]
    if mode == "attempt" and len(selected) != 1:
        raise ValueError("attempt mode needs exactly one attempt ID")
    if mode == "compare" and not 2 <= len(selected) <= 8:
        raise ValueError("comparison mode needs 2 to 8 attempt IDs")
    if selected and not selected <= {row["attemptId"] for row in attempts}:
        raise ValueError("requested attempt absent from snapshot")
    if mode == "current": attempts = attempts[-3:]
    elif mode in ("attempt", "compare"): attempts = [row for row in attempts if row["attemptId"] in selected]
    width, height = 1600, 1000
    plot = (70, 75, 1110, 890)
    all_points = [row["map"] for row in snapshot["geometry"]["platformCells"]
                  if row["layer"] in ("support-cell", "raised-cell")]
    all_points += [row["map"] for row in snapshot["zones"].values()]
    all_points.append(snapshot["current"]["controllerMap"])
    bounds = options.get("bounds")
    if bounds is None and mode == "current":
        center = snapshot["current"]["controllerMap"]
        xmin, xmax = center[0]-37, center[0]+37
        ymin, ymax = center[1]-30, center[1]+30
    elif bounds is None:
        xmin = min(p[0] for p in all_points) - 8
        xmax = max(p[0] for p in all_points) + 8
        ymin = min(p[1] for p in all_points) - 8
        ymax = max(p[1] for p in all_points) + 8
    else:
        if not isinstance(bounds, (list, tuple)) or len(bounds) != 4:
            raise ValueError("bounds must be [xmin,ymin,xmax,ymax] in map meters")
        xmin, ymin, xmax, ymax = (float(x) for x in bounds)
        if not all(math.isfinite(v) for v in (xmin,ymin,xmax,ymax)) or xmax <= xmin or ymax <= ymin:
            raise ValueError("invalid map bounds")
    scale = min((plot[2]-plot[0])/(xmax-xmin), (plot[3]-plot[1])/(ymax-ymin))
    def screen(p): return (plot[0] + (p[0]-xmin)*scale, plot[3] - (p[1]-ymin)*scale)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<style>text{font-family:DejaVu Sans,Arial,sans-serif;fill:#dce8f4} .muted{fill:#9eafbf} .hotspot{cursor:pointer} .hotspot:hover{stroke:#fff;stroke-width:3}</style>',
           f'<defs><clipPath id="map-clip"><rect x="{plot[0]}" y="{plot[1]}" width="{plot[2]-plot[0]}" height="{plot[3]-plot[1]}"/></clipPath></defs>',
           '<rect width="1600" height="1000" fill="#0d1520"/>',
           f'<rect x="{plot[0]}" y="{plot[1]}" width="{plot[2]-plot[0]}" height="{plot[3]-plot[1]}" fill="#17232f" stroke="#496074"/>']
    def text(x,y,value,size=14,cls=""):
        fill="#9eafbf" if cls == "muted" else "#dce8f4"
        svg.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" class="{cls}">{_svg_escape(value)}</text>')
    def rect_cell(p,size,color,opacity=.8):
        x,y=screen(p); w=size*scale
        svg.append(f'<rect x="{x-w/2:.2f}" y="{y-w/2:.2f}" width="{w:.2f}" height="{w:.2f}" fill="{color}" opacity="{opacity}"/>')
    svg.append('<g clip-path="url(#map-clip)">')
    # Saved support is drawn as a surveyed cell layer; empty background is unknown.
    for cell in snapshot["geometry"]["platformCells"]:
        if cell["layer"] == "support-cell": rect_cell(cell["map"],2.48,"#334e58",.68)
    for cell in snapshot["geometry"]["platformCells"]:
        if cell["layer"] == "raised-cell": rect_cell(cell["map"],2.50,"#bb7056",.85)
    # Zone rings are world-space spheres projected onto the map plane.
    for index,name in enumerate(snapshot["mission"]["order"]):
        zone=snapshot["zones"][name];x,y=screen(zone["map"])
        color={"Yellow Zone":"#f8d266","Red Zone":"#fa7070","Blue Zone":"#75afff","Green Zone":"#68d7a3"}[name]
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{3.1*scale:.2f}" fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="5 3"/>')
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="5" fill="{color}"/>')
        text(x+9,y-8,f'{index+1}. {name}',15)
    target=snapshot["mission"]["target"]
    if target:
        a=screen(snapshot["current"]["controllerMap"]);b=screen(snapshot["zones"][target]["map"])
        svg.append(f'<path d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" stroke="#dbd871" stroke-width="1.8" stroke-dasharray="2 8" fill="none" aria-label="Target bearing only, not a planner route"/>')
    # Use run-bound attention telemetry when present; otherwise derive an
    # explicitly offline preview from the recorded planner path. Neither is
    # a clearance or observed-free-space certificate.
    awareness = snapshot.get("awarenessRegions", []) or planner_attention_preview(snapshot)
    latest = {}
    for region in awareness:
        latest[region["name"]] = region
    for name in ("strategic", "travel", "immediate"):
        region = latest.get(name)
        if not region: continue
        a = screen(region["originMap"])
        color = {"immediate":"#86e9e2", "travel":"#d6a5f7", "strategic":"#f2c47f"}[name]
        if name == "immediate":
            svg.append(f'<circle class="awareness" data-region="{name}" cx="{a[0]:.2f}" cy="{a[1]:.2f}" r="{region["rangeM"]*scale:.2f}" fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="7 6" aria-label="10 m omnidirectional attention; geometry UNKNOWN"/>')
        else:
            end = (region["originMap"][0] + region["directionMap"][0]*region["rangeM"],
                   region["originMap"][1] + region["directionMap"][1]*region["rangeM"])
            b = screen(end)
            svg.append(f'<path class="awareness" data-region="{name}" d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" fill="none" stroke="{color}" stroke-width="3" stroke-dasharray="8 7" aria-label="{name} attention direction {region["rangeM"]} m; geometry UNKNOWN"/>')
            svg.append(f'<circle class="awareness" data-region="{name}" cx="{b[0]:.2f}" cy="{b[1]:.2f}" r="5" fill="{color}"/>')
    recovery_candidates = (recovery or {}).get("recoveryCandidates", [])
    if recovery_candidates:
        start_world = recovery_candidates[0]["startWorld"]
        start_map = [dot(sub(start_world, snapshot["projection"]["originWorld"]),
                         snapshot["projection"][axis]) for axis in ("axisXWorld", "axisYWorld")]
        cx, cy = screen(start_map)
        svg.append(f'<circle class="recovery-budget-reference" cx="{cx:.2f}" cy="{cy:.2f}" r="{2*scale:.2f}" fill="none" stroke="#ff9fba" stroke-width="1" stroke-dasharray="2 8" aria-label="2 m radial reference around recovery start; actual authorization is cumulative path distance"/>')
        svg.append(f'<circle class="recovery-start" cx="{cx:.2f}" cy="{cy:.2f}" r="6" fill="#ff9fba" stroke="#152435" stroke-width="2" aria-label="Saved recovery preview start; no movement authorized"/>')
    for candidate in recovery_candidates:
        start_map = [dot(sub(candidate["startWorld"], snapshot["projection"]["originWorld"]),
                         snapshot["projection"][axis]) for axis in ("axisXWorld", "axisYWorld")]
        a, b = screen(start_map), screen(candidate["predictedEndMap"])
        svg.append(f'<path class="recovery-preview" data-candidate="{_svg_escape(candidate["candidateId"])}" d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" fill="none" stroke="#ff9fba" stroke-width="3" stroke-dasharray="3 5" aria-label="Rejected hypothetical reverse recovery; rear clearance and support UNKNOWN"/>')
        svg.append(f'<circle class="recovery-preview" data-candidate="{_svg_escape(candidate["candidateId"])}" cx="{b[0]:.2f}" cy="{b[1]:.2f}" r="4" fill="none" stroke="#ff9fba" stroke-width="2" aria-label="Hypothetical recovery checkpoint; forward escape not validated"/>')
    plans = [p for p in snapshot.get("plannerTrajectories", [])
             if p["status"] == "RECORDED_PLANNER_ROUTE"]
    for plan in plans[-8:]:
        reverse_so_far = 0.0
        previous_gear = None
        for prior, pose in zip(plan["poses"], plan["poses"][1:]):
            a, b = screen(prior["map"]), screen(pose["map"])
            if pose["gear"] < 0:
                reverse_so_far += pose["segmentM"]
            over_recovery = pose["gear"] < 0 and reverse_so_far > 2.0
            over_budget = pose["cumulativeM"] > snapshot["mission"]["legRemainingM"]
            color = "#ee516b" if over_recovery else "#ffb56c" if pose["gear"] < 0 else "#8df3a2"
            classes = "planned-segment " + ("reverse-violation " if over_recovery else "") + ("budget-violation" if over_budget else "")
            svg.append(f'<path class="{classes.strip()}" data-plan="{_svg_escape(plan["planId"])}" data-index="{pose["index"]}" d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" stroke="{color}" stroke-width="5" fill="none" opacity=".8" aria-label="Recorded planner segment {pose["index"]}; model {_svg_escape(plan.get("plannerModel", "UNKNOWN"))}; physical traversability {_svg_escape(plan.get("physicalTraversability", "UNKNOWN"))}; swept clearance {_svg_escape(plan.get("fullRouteSweptClearance", "UNKNOWN"))}; wheel support {_svg_escape(plan.get("fullRouteWheelSupport", "UNKNOWN"))}; W recovery-only limit exceeded: {over_recovery}; leg budget exceeded: {over_budget}"/>')
            svg.append(f'<path class="clearance-unknown" d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" stroke="#f7dc75" stroke-width="1.5" stroke-dasharray="3 7" fill="none" aria-label="No full 3D swept-clearance certificate for segment {pose["index"]}"/>')
            svg.append(f'<path class="support-unknown" d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" stroke="#c697f4" stroke-width="1" stroke-dasharray="1 8" fill="none" aria-label="No continuous ground-support certificate for segment {pose["index"]}"/>')
            if previous_gear is not None and pose["gear"] != previous_gear:
                svg.append(f'<circle class="direction-change" cx="{a[0]:.2f}" cy="{a[1]:.2f}" r="7" fill="#faf7b2" stroke="#152435" stroke-width="2" aria-label="Planner direction change at segment {pose["index"]}"/>')
            previous_gear = pose["gear"]
        if any(a["attemptId"] == plan["runId"] and a.get("localClearanceDiagnostic")
               for a in snapshot.get("plannerPreviewAttempts", [])):
            px,py = screen(plan["poses"][0]["map"])
            svg.append(f'<circle class="local-probe" data-run="{_svg_escape(plan["runId"])}" cx="{px:.2f}" cy="{py:.2f}" r="8" fill="none" stroke="#ffd47a" stroke-width="3" aria-label="Local clearance probe at planner start; whole-route clearance UNKNOWN"/>')
    colors=["#4fd7ef","#aa8cff","#ff86c8","#b6db76","#f4aa68","#70c2a4"]
    if mode != "heatmap":
        for index,attempt in enumerate(attempts):
            color=colors[index%len(colors)]
            samples=attempt["actualSamples"]
            for prior,current in zip(samples,samples[1:]):
                a=screen(prior["map"]); b=screen(current["map"])
                ticks=None if prior["tick"] is None or current["tick"] is None else current["tick"]-prior["tick"]
                if ticks is None or ticks<=0 or ticks>120:
                    # A marked gap is not presented as executed trajectory.
                    svg.append(f'<path d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" stroke="#d6a04f" stroke-width="1" stroke-dasharray="1 7" fill="none" aria-label="Telemetry gap; path unknown"/>')
                else:
                    signed=current.get("signedTravelSpeedMps")
                    stroke="#fb9c62" if signed is not None and signed < -0.005 else color
                    svg.append(f'<path d="M {a[0]:.2f} {a[1]:.2f} L {b[0]:.2f} {b[1]:.2f}" stroke="{stroke}" stroke-width="2" fill="none" aria-label="{_svg_escape(attempt["attemptId"])} sampled movement, {ticks} ticks"/>')
            if samples:
                x,y=screen(samples[-1]["map"])
                svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="3" fill="{color}" aria-label="Attempt {_svg_escape(attempt["attemptId"])} ended: {_svg_escape(attempt["outcome"])}"/>')
    # Individual cell footprints preserve the visible shape of the truck.
    for cell in snapshot["geometry"]["vehicleBodyCells"]:
        points=' '.join(f'{x:.2f},{y:.2f}' for x,y in (screen(p) for p in cell["footprintMap"]))
        svg.append(f'<polygon points="{points}" fill="#eaf4f4" opacity=".72" stroke="#0e2431" stroke-width=".3"/>')
    for wheel in snapshot["geometry"]["wheels"]:
        x,y=screen(wheel["map"])
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{max(3,.45*scale):.2f}" fill="#151a21" stroke="#f5f8ef" stroke-width="2" aria-label="Wheel grid {_svg_escape(wheel["gridEntityId"])} current saved grid center"/>')
    x,y=screen(snapshot["current"]["controllerMap"])
    svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="5" fill="#ffffff" stroke="#0a1119" stroke-width="2" aria-label="Stopped truck grid origin from three-sample host proof"/>')
    for row in snapshot["hotspots"]:
        if mode in ("attempt","compare") and not selected.intersection(row["attemptIds"]): continue
        x,y=screen(row["map"])
        count=len(row["attemptIds"])
        radius=min(22,5+count*1.5)
        detail=f'{count} attempts, {row["eventCount"]} events; '+', '.join(f'{k}: {v}' for k,v in row["reasons"].items())
        svg.append(f'<circle class="hotspot" data-hotspot="{row["hotspotId"]}" cx="{x:.2f}" cy="{y:.2f}" r="{radius:.1f}" fill="#ee4c5c" fill-opacity=".62" stroke="#ffb4a8" stroke-width="1.5" aria-label="{_svg_escape(detail)}"/>')
    svg.append('</g>')
    # Map coordinate grid and fixed-scale bar.
    bar=20*scale
    bx,by=plot[0]+28,plot[3]-25
    svg.append(f'<path d="M {bx} {by} h {bar:.1f} m {-bar:.1f} -5 v 10 m {bar:.1f} -10 v 10" stroke="#fff" stroke-width="2" fill="none"/>')
    text(bx,by-10,"20 m",13)
    text(plot[0]+8,plot[1]+22,f'X: {xmin:.1f}..{xmax:.1f} m | Y: {ymin:.1f}..{ymax:.1f} m',13,"muted")
    text(70,40,"VOIDWRIGHT | W navigation map",27)
    text(1140,72,f'{mode.upper()}  •  stopped run {snapshot["current"]["stoppedRunId"][:8]}',14)
    text(1140,102,f'Target: {target or "none"}',20)
    text(1140,132,f'Truck grid: {tuple(round(v,2) for v in snapshot["current"]["truckGridWorld"])}',13)
    text(1140,163,f'Leg remaining: {snapshot["mission"]["legRemainingM"]:.2f} m',16)
    text(1140,188,f'Total remaining: {snapshot["mission"]["totalRemainingM"]:.2f} m',16)
    if plans:
        planned_m = plans[-1]["poses"][-1]["cumulativeM"]
        leg_left = snapshot["mission"]["legRemainingM"]
        label = f'Plan {planned_m:.2f} m / leg left {leg_left:.2f} m'
        svg.append(f'<text x="1140" y="214" font-size="14" fill="{("#ff9a91" if planned_m > leg_left else "#dce8f4")}">{_svg_escape(label)}</text>')
    text(1140,244,f'{len(snapshot["attempts"])} attempts • {len(snapshot["hotspots"])} failure hotspots',16)
    legend=[('Saved support cells','#334e58'),('Raised saved cells','#bb7056'),
            ('Planner ground-plane path','#8df3a2'),('Actual sampled path','#4fd7ef'),('Reverse movement','#fb9c62'),
            ('Telemetry gap','#d6a04f'),('Target bearing only','#dbd871'),
            ('Failure hotspot','#ee4c5c'),('Truck body cells','#eaf4f4')]
    for i,(label,color) in enumerate(legend):
        yy=279+i*27
        svg.append(f'<rect x="1140" y="{yy-12}" width="16" height="16" fill="{color}"/>')
        text(1166,yy+1,label,14)
    text(1140,538,"Largest repeated failure locations",17)
    for i,row in enumerate(snapshot["hotspots"][:8]):
        reason=max(row["reasons"],key=row["reasons"].get)
        text(1140,568+i*33,f'{i+1}. {len(row["attemptIds"])} attempts • {reason[:33]}',13)
        svg.append(f'<g id="hotspot-{row["hotspotId"]}"/>')
    text(1140,847,f'Recorded planner paths: {len(plans)}; route clearance UNKNOWN',13,"muted")
    text(1140,869,"Planner heights are support-plane projections.",13,"muted")
    text(1140,891,"Target line is intent, not a route.",13,"muted")
    text(70,945,f'Snapshot {_svg_escape(snapshot["snapshotId"][:16])} • {_svg_escape(snapshot["capturedAtUtc"])} • map axes: platform right / backward; meters',12,"muted")
    text(70,969,"Cell occupancy is saved-world geometry; empty background is unknown. Truck body cells are nominal cell envelopes. Game-log time has no UTC offset.",12,"muted")
    svg.append('</svg>')
    rendered='\n'.join(svg)+'\n'
    name=f'navigation-{snapshot["snapshotId"][:12]}-{mode}.svg'
    output=output_dir/name
    output.write_text(rendered,encoding='utf-8')
    hotspot_data={row["hotspotId"]:{"map":row["map"],"attemptIds":row["attemptIds"],
        "reasons":row["reasons"],"events":row["events"]} for row in snapshot["hotspots"]}
    embedded=json.dumps(hotspot_data,ensure_ascii=False).replace('<','\\u003c')
    segment_data={p["planId"]:{"sourceLogSha256":p["sourceLogSha256"],
        "poses":p["poses"], "waypointWorldBasis":p.get("waypointWorldBasis"),
        "legRemainingM":snapshot["mission"]["legRemainingM"], "recoveryLimitM":2.0,
        "motionContract":p.get("motionContract") or "historical_unconstrained_hypothesis",
        "plannerModel":p.get("plannerModel", "UNKNOWN"),
        "physicalTraversability":p.get("physicalTraversability", "UNKNOWN"),
        "fullRouteSweptClearance":p.get("fullRouteSweptClearance", "UNKNOWN"),
        "fullRouteWheelSupport":p.get("fullRouteWheelSupport", "UNKNOWN"),
        "wholeRouteClearance":p.get("wholeRouteClearance"),
        "wholeRouteSupport":p.get("wholeRouteSupport")} for p in plans[-8:]}
    embedded_segments=json.dumps(segment_data,ensure_ascii=False).replace('<','\\u003c')
    probe_data={a["attemptId"]:{"clearance":a.get("localClearanceDiagnostic"),
        "support":a.get("localSupportObservation")} for a in snapshot.get("plannerPreviewAttempts", [])}
    embedded_probes=json.dumps(probe_data,ensure_ascii=False).replace('<','\\u003c')
    embedded_awareness=json.dumps(latest,ensure_ascii=False).replace('<','\\u003c')
    embedded_recovery=json.dumps({c["candidateId"]: c for c in (recovery or {}).get("recoveryCandidates", [])},ensure_ascii=False).replace('<','\\u003c')
    page=f'''<!doctype html><html lang="en"><meta charset="utf-8"><title>Voidwright navigation map</title>
<style>body{{margin:0;background:#0d1520;color:#dce8f4;font:14px system-ui}} header{{padding:12px 18px}} main{{display:flex;gap:12px;padding:0 12px 12px}} #map{{width:min(80vw,1600px);height:auto}} aside{{max-width:420px;min-width:280px;white-space:pre-wrap;overflow-wrap:anywhere}} button{{background:#233a52;color:white;border:1px solid #7290a7;padding:8px;cursor:pointer}}</style>
<header>Stopped W navigation snapshot · {html.escape(mode)} · <button id="reset">Reset zoom</button> · <label><input id="planned" type="checkbox" checked> Recorded plans</label> · <label><input id="hotspots" type="checkbox" checked> Failure hotspots</label> · <label><input id="awareness" type="checkbox" checked> Attention regions</label> · <label><input id="recovery" type="checkbox" checked> Recovery previews</label> · <label><input id="changes" type="checkbox" checked> Direction changes</label> · <label><input id="violations" type="checkbox" checked> Limit violations</label> · <label><input id="clearance" type="checkbox" checked> Unknown clearance</label> · <label><input id="support" type="checkbox" checked> Unknown support</label> · Click an item to inspect evidence.</header>
<main><div id="map">{rendered}</div><aside id="details">Select an overlay. Attention outlines are priorities derived from planner waypoints or runtime attention telemetry, not observed clearance. Historical attempts lack waypoint coordinates.</aside></main>
<script>const hotspots={embedded},plans={embedded_segments},probes={embedded_probes},awareness={embedded_awareness},recovery={embedded_recovery};const svg=document.querySelector('#map svg');const base=svg.getAttribute('viewBox');
document.querySelectorAll('.hotspot').forEach(n=>n.addEventListener('click',()=>{{const h=hotspots[n.dataset.hotspot];document.querySelector('#details').textContent=JSON.stringify(h,null,2)}}));
document.querySelectorAll('.planned-segment').forEach(n=>n.addEventListener('click',()=>{{const p=plans[n.dataset.plan],i=Number(n.dataset.index),pose=p.poses[i],prior=p.poses[i-1],reverseMeters=p.poses.slice(1,i+1).filter(x=>x.gear<0).reduce((a,x)=>a+x.segmentM,0);document.querySelector('#details').textContent=JSON.stringify({{planId:n.dataset.plan,segmentId:i,start:prior,end:pose,travelDirection:pose.gear<0?'reverse':'forward',motionPrimitive:pose.gear<0?'planner_reverse_hypothesis':'forward_arc',segmentLengthM:pose.segmentM,reverseTravelThroughSegmentM:reverseMeters,recoveryLimitM:p.recoveryLimitM,reverseLimitScope:'W bounded recovery only; ordinary reverse would require a separate controller and authority contract',recoveryLimitExceeded:reverseMeters>p.recoveryLimitM,legRemainingM:p.legRemainingM,legBudgetExceeded:pose.cumulativeM>p.legRemainingM,motionContract:p.motionContract,controllerCompatibility:pose.gear<0?'ordinary_reverse_unavailable; bounded_recovery_requires_independent_gate':'forward_primitive_supported',plannerModel:p.plannerModel,physicalTraversability:p.physicalTraversability,fullRouteSweptClearance:p.fullRouteSweptClearance,fullRouteWheelSupport:p.fullRouteWheelSupport,clearance:p.fullRouteSweptClearance,groundSupport:p.fullRouteWheelSupport,rejectionReason:reverseMeters>p.recoveryLimitM?'RECOVERY_LIMIT_EXCEEDED':pose.cumulativeM>p.legRemainingM?'LEG_BUDGET_EXCEEDED':'3D_CLEARANCE_AND_SUPPORT_UNKNOWN',waypointWorldBasis:p.waypointWorldBasis,sourceLogSha256:p.sourceLogSha256}},null,2)}}));
document.querySelectorAll('.local-probe').forEach(n=>n.addEventListener('click',()=>document.querySelector('#details').textContent=JSON.stringify(probes[n.dataset.run],null,2)));
document.querySelectorAll('.awareness').forEach(n=>n.addEventListener('click',()=>document.querySelector('#details').textContent=JSON.stringify(awareness[n.dataset.region],null,2)));
document.querySelectorAll('.recovery-preview').forEach(n=>n.addEventListener('click',()=>document.querySelector('#details').textContent=JSON.stringify(recovery[n.dataset.candidate],null,2)));
for(const id of ['planned','hotspots','awareness','recovery'])document.querySelector('#'+id).onchange=e=>document.querySelectorAll(id==='planned'?'.planned-segment':id==='hotspots'?'.hotspot':id==='awareness'?'.awareness':'.recovery-preview').forEach(n=>n.style.display=e.target.checked?'':'none');
document.querySelector('#changes').onchange=e=>document.querySelectorAll('.direction-change').forEach(n=>n.style.display=e.target.checked?'':'none');
document.querySelector('#violations').onchange=e=>document.querySelectorAll('.reverse-violation,.budget-violation').forEach(n=>n.style.opacity=e.target.checked?'.8':'.18');
document.querySelector('#clearance').onchange=e=>document.querySelectorAll('.clearance-unknown').forEach(n=>n.style.display=e.target.checked?'':'none');
document.querySelector('#support').onchange=e=>document.querySelectorAll('.support-unknown').forEach(n=>n.style.display=e.target.checked?'':'none');
svg.addEventListener('wheel',e=>{{e.preventDefault();const b=svg.viewBox.baseVal,k=e.deltaY<0?.8:1.25,cx=b.x+b.width/2,cy=b.y+b.height/2;b.width*=k;b.height*=k;b.x=cx-b.width/2;b.y=cy-b.height/2}},{{passive:false}});
document.querySelector('#reset').onclick=()=>svg.setAttribute('viewBox',base);</script></html>'''
    html_output=output.with_suffix('.html')
    html_output.write_text(page,encoding='utf-8')
    return {"svg":str(output),"html":str(html_output),"snapshotId":snapshot["snapshotId"],"mode":mode,
            "attemptsRendered":len(attempts),"hotspotsRendered":len(snapshot["hotspots"])}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mission',type=Path,required=True)
    parser.add_argument('--sector',type=Path,required=True)
    parser.add_argument('--status',type=Path,required=True)
    parser.add_argument('--stopped-proof',type=Path,required=True)
    parser.add_argument('--logs-dir',type=Path,required=True)
    parser.add_argument('--snapshot-dir',type=Path,required=True)
    parser.add_argument('--tape',type=Path)
    parser.add_argument('--planner-receipt',type=Path,action='append',default=[])
    parser.add_argument('--vehicle-id',default=ROOT_GRID)
    parser.add_argument('--mode',choices=('current','history','attempt','compare','heatmap'),default='history')
    parser.add_argument('--attempt-id',action='append',default=[])
    parser.add_argument('--bounds',nargs=4,type=float)
    args=parser.parse_args()
    tool=NavigationMapTool(args.mission,args.sector,args.status,args.stopped_proof,
        args.logs_dir,args.snapshot_dir,args.tape,args.planner_receipt)
    result=tool.GetNavigationSnapshot(args.vehicle_id)
    rendered=tool.RenderNavigationMap(result['snapshotId'],{
        'mode':args.mode,'attemptIds':args.attempt_id,'bounds':args.bounds})
    print(json.dumps({'snapshot':result['path'],**rendered},indent=2))


if __name__=='__main__':main()
