#!/usr/bin/env python3
"""Render LAND planner-input telemetry as a planner-belief map; performs no clearance math."""
import argparse
import hashlib
import html
import json
import math
import re
from pathlib import Path

try:
    from .planner_route_transform import verify_planner_pose_transform
except ImportError:
    from planner_route_transform import verify_planner_pose_transform

INPUT_MARKER = "type=land-route-search-input data="
EVENT = re.compile(r"type=(land-global-route|land-forward-opportunity-result|land-global-route-pose)\s+(.*)$")


def _fields(text):
    fields = {}
    for token in text.split():
        if "=" in token:
            key, value = token.split("=", 1)
            fields[key] = value
    return fields


def parse_log(path):
    headers, chunks, events = {}, {}, []
    for line in Path(path).read_text(errors="replace").splitlines():
        if INPUT_MARKER in line:
            try:
                record = json.loads(line.split(INPUT_MARKER, 1)[1])
            except json.JSONDecodeError:
                continue
            if record.get("recordType") == "header":
                headers[record.get("inputId")] = record
            elif record.get("recordType") == "obstacleCells":
                chunks.setdefault(record.get("inputId"), {})[record.get("chunkIndex")] = record
            continue
        match = EVENT.search(line)
        if match:
            events.append((match.group(1), _fields(match.group(2))))
    return headers, chunks, events


def _snapshot(header, headers, chunks):
    snapshot = next((item for item in headers.values()
                     if item.get("mapSnapshotId") == header.get("mapSnapshotId")
                     and item.get("runId") == header.get("runId")
                     and str(item.get("gridId")) == str(header.get("gridId"))
                     and item.get("obstacleCellsIncluded")), None)
    if snapshot is None:
        return [], False, "No obstacle-cell snapshot was captured for this map."
    expected = int(snapshot.get("chunkCount", 0))
    found = chunks.get(snapshot.get("inputId"), {})
    complete = (snapshot.get("cellSnapshotComplete") is True and len(found) == expected and
                all(index in found for index in range(expected)))
    cells = []
    for index in range(expected):
        record = found.get(index)
        if record:
            cells.extend(tuple(map(int, cell)) for cell in record.get("cells", []))
    captured_count = int(snapshot.get("capturedObstacleCellCount", 0))
    complete = complete and len(cells) == captured_count == int(snapshot.get("obstacleCellCount", -1))
    canonical = "".join(f"{x},{z}\n" for x, z in sorted(cells)).encode()
    digest_ok = hashlib.sha256(canonical).hexdigest() == snapshot.get("obstacleCellsSha256")
    complete = complete and digest_ok
    reason = "Complete cell snapshot; its hash matches" if complete else \
        "Partial or hash-mismatched planner occupancy snapshot; absent cells are UNKNOWN"
    return cells, complete, reason


def _evidence_gap_items(result, result_binding_note, snapshot_complete,
                        snapshot_reason, pose_complete, terrain_evidence,
                        terrain_reason):
    items = []
    if not result:
        items.append((
            "Planned route",
            "UNKNOWN",
            result_binding_note,
            "LAND planner route-result telemetry",
            "Capture a same-run result and its plan-bound waypoint records.",
        ))
    if not snapshot_complete:
        items.append((
            "Planner occupancy snapshot",
            "UNKNOWN",
            snapshot_reason,
            "LAND route-input trace producer",
            "Capture every obstacle-cell chunk and verify its declared count and SHA-256.",
        ))
    elif not pose_complete and result.get("status") == "found":
        items.append((
            "Complete route geometry",
            "UNKNOWN",
            "The route result reports a path, but the complete plan-bound waypoint sequence is absent or ambiguous.",
            "LAND global-route pose telemetry",
            "Capture one unique pose for every waypoint index, bound to the same run, grid, and plan ID.",
        ))
    if terrain_evidence.upper() not in ("SUPPORTED", "UNSUPPORTED", "VERIFIED"):
        items.append((
            "Terrain along route",
            "UNKNOWN",
            terrain_reason,
            "WorldDataTripwireProducer and LandTerrainVerificationPolicy",
            "Acquire fresh, route-bound terrain-height and support samples; do not infer terrain from occupancy cells.",
        ))
    if result.get("physicalTraversability", "UNKNOWN").upper() == "UNKNOWN":
        items.append((
            "Physical traversability",
            "UNKNOWN",
            "A 2D occupancy route does not establish the vehicle's swept 3D clearance.",
            "WorldDataTripwireProducer and VehicleAwareClearancePolicy",
            "Run the evaluator against the exact plan with complete, fresh obstacle geometry and emit a plan-bound decision trace.",
        ))
    if result.get("fullRouteSweptClearance", "UNKNOWN").upper() == "UNKNOWN":
        items.append((
            "Full-route swept clearance and lateral margins",
            "UNKNOWN",
            "No complete evaluator profile is linked to every segment of this plan.",
            "VehicleAwareClearancePolicy decision trace",
            "Capture evaluator decisions for the entire same-run plan, including available width and left/right margins.",
        ))
    if result.get("fullRouteWheelSupport", "UNKNOWN").upper() == "UNKNOWN":
        items.append((
            "Wheel support",
            "UNKNOWN",
            "Planner occupancy cells and isolated ground rays do not establish per-wheel support across the route.",
            "WorldDataTripwireProducer.VerifyGroundAndBody",
            "Capture fresh per-wheel contact/support evidence at every evaluated route station.",
        ))
    return items


def render(path, input_id):
    headers, chunks, events = parse_log(path)
    header = headers.get(input_id)
    if header is None:
        raise ValueError(f"inputId not found: {input_id}")
    cells, snapshot_complete, snapshot_reason = _snapshot(header, headers, chunks)
    result_candidates = [(kind, fields) for kind, fields in events
                         if fields.get("inputId") == input_id and
                         kind in ("land-global-route", "land-forward-opportunity-result")]
    latest_result_candidate = result_candidates[-1] if result_candidates else None
    result_events = ([latest_result_candidate]
                     if latest_result_candidate and
                     latest_result_candidate[1].get("run") == header.get("runId") and
                     str(latest_result_candidate[1].get("grid")) == str(header.get("gridId"))
                     else [])
    result_kind, result = result_events[-1] if result_events else (None, {})
    if result_events:
        result_binding_note = "Route result is bound to the selected input, run, and grid."
    elif result_candidates:
        result_binding_note = "Route result ignored: its run or grid identity does not match the selected input."
    else:
        result_binding_note = "No route result was recorded for the selected input."
    poses = []
    pose_sequence_issue = False
    if result_kind == "land-global-route" and result.get("planId"):
        pose_candidates = [fields for kind, fields in events
                           if kind == "land-global-route-pose" and
                           fields.get("planId") == result["planId"]]
        by_index = {}
        duplicate_indices = set()
        for item in pose_candidates:
            if (item.get("run") != result.get("run") or
                    str(item.get("grid")) != str(result.get("grid"))):
                continue
            try:
                index = int(item.get("index", ""))
                coordinates = [float(item[name]) for name in ("x", "z", "headingRad")]
            except (KeyError, TypeError, ValueError):
                pose_sequence_issue = True
                continue
            if index < 0 or not all(math.isfinite(value) for value in coordinates):
                pose_sequence_issue = True
                continue
            if index in duplicate_indices:
                pose_sequence_issue = True
                continue
            if index in by_index:
                pose_sequence_issue = True
                duplicate_indices.add(index)
                del by_index[index]
                continue
            by_index[index] = item
        poses = [by_index[index] for index in sorted(by_index)]
    try:
        expected_waypoints = int(result.get("waypoints", ""))
    except (TypeError, ValueError):
        expected_waypoints = -1
    pose_indices = []
    try:
        pose_indices = [int(item["index"]) for item in poses]
    except (KeyError, TypeError, ValueError):
        pose_sequence_issue = True
    pose_complete = bool(result and result.get("status") == "found" and
                         expected_waypoints > 0 and not pose_sequence_issue and
                         pose_indices == list(range(expected_waypoints)))
    transform = verify_planner_pose_transform(header, poses)
    reject_pose = None
    try:
        values = [float(value) for value in result.get("firstRejectPose", "").split(",")]
        if len(values) == 3 and all(math.isfinite(value) for value in values):
            reject_pose = values
    except (AttributeError, TypeError, ValueError):
        pass

    size = float(header["cellSizeMeters"])
    half_width = float(header["vehicleHalfWidthMeters"])
    half_length = float(header["vehicleHalfLengthMeters"])
    bounds = [float(header[k]) for k in ("minimumX", "maximumX", "minimumZ", "maximumZ")]
    points = [(x * size, z * size) for x, z in cells]
    points += [(float(header[k]), float(header[k2])) for k, k2 in (("startX", "startZ"), ("goalX", "goalZ"))]
    points += [(float(item["x"]), float(item["z"])) for item in poses]
    if reject_pose is not None:
        points.append((reject_pose[0], reject_pose[1]))
    if not points:
        raise ValueError("input trace contains no plottable map coordinates")
    lo_x = min(bounds[0], *(x for x, _ in points))
    hi_x = max(bounds[1], *(x for x, _ in points))
    lo_z = min(bounds[2], *(z for _, z in points))
    hi_z = max(bounds[3], *(z for _, z in points))
    span_x, span_z = max(hi_x - lo_x, size), max(hi_z - lo_z, size)
    scale = min(820 / span_x, 500 / span_z)
    left, top = 40.0, 36.0
    def xy(x, z):
        return left + (x - lo_x) * scale, top + (hi_z - z) * scale
    def polygon(x, z, heading):
        right = (math.cos(heading), -math.sin(heading))
        forward = (math.sin(heading), math.cos(heading))
        vertices = []
        for side, nose in ((-1, -1), (-1, 1), (1, 1), (1, -1)):
            px = x + side * half_width * right[0] + nose * half_length * forward[0]
            pz = z + side * half_width * right[1] + nose * half_length * forward[1]
            sx, sy = xy(px, pz)
            vertices.append(f"{sx:.1f},{sy:.1f}")
        return " ".join(vertices)

    cell_shapes = []
    half_cell = size * scale / 2
    for x, z in cells:
        sx, sy = xy(x * size, z * size)
        cell_shapes.append(f'<rect class="occupied" x="{sx-half_cell:.1f}" y="{sy-half_cell:.1f}" width="{size*scale:.1f}" height="{size*scale:.1f}"><title>Planner-occupied cell ({x}, {z})</title></rect>')
    rejected_cell = None
    if result.get("firstRejectCell") not in (None, "none"):
        try:
            rejected_cell = tuple(int(value) for value in result["firstRejectCell"].split(","))
        except (TypeError, ValueError):
            rejected_cell = None
    rejected_shape = ""
    if rejected_cell and len(rejected_cell) == 2:
        sx, sy = xy(rejected_cell[0] * size, rejected_cell[1] * size)
        rejected_shape = f'<rect class="rejected" x="{sx-half_cell:.1f}" y="{sy-half_cell:.1f}" width="{size*scale:.1f}" height="{size*scale:.1f}"><title>First planner-rejected occupied cell ({rejected_cell[0]}, {rejected_cell[1]})</title></rect>'
    rejected_pose_shape = ""
    if reject_pose is not None:
        sx, sy = xy(reject_pose[0], reject_pose[1])
        heading = html.escape(result.get("firstRejectPose", ""))
        rejected_pose_shape = (
            f'<g class="rejected-pose"><title>First rejected sampled pose x,z,headingRad={heading}; '
            'location is a planner sample, not observed obstacle geometry</title>'
            f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="8"/>'
            f'<path d="M{sx-11:.1f},{sy:.1f} L{sx+11:.1f},{sy:.1f} '
            f'M{sx:.1f},{sy-11:.1f} L{sx:.1f},{sy+11:.1f}"/></g>')
    route_path = ""
    footprint_shapes = []
    distance = 0.0
    profile_rows = []
    last = None
    previous_index = None
    for item in poses:
        x, z, heading = float(item["x"]), float(item["z"]), float(item["headingRad"])
        sx, sy = xy(x, z)
        index = int(item["index"])
        command = "L" if previous_index is not None and index == previous_index + 1 else "M"
        route_path += (" " if route_path else "") + f"{command}{sx:.1f},{sy:.1f}"
        footprint_shapes.append(f'<polygon class="footprint" points="{polygon(x,z,heading)}"><title>Planner vehicle envelope at pose {item.get("index")}</title></polygon>')
        if last is not None and index == previous_index + 1 and pose_complete:
            distance += math.hypot(x-last[0], z-last[1])
        if pose_complete:
            profile_rows.append((distance, 2 * half_width))
        last = (x,z)
        previous_index = index
    start = xy(float(header["startX"]), float(header["startZ"]))
    goal = xy(float(header["goalX"]), float(header["goalZ"]))
    width = max(880, left + span_x * scale + 40)
    height = max(560, top + span_z * scale + 40)

    if result:
        status = html.escape(result.get("status", "UNKNOWN"))
        reason = html.escape(result.get("reason", "UNKNOWN"))
        outcome = f"{result_kind}: {status} · {reason}"
    if result:
        physical_status = html.escape(result.get("physicalTraversability", "UNKNOWN"))
        swept_status = html.escape(result.get("fullRouteSweptClearance", "UNKNOWN"))
        support_status = html.escape(result.get("fullRouteWheelSupport", "UNKNOWN"))
        planner_model = html.escape(result.get("plannerModel", "UNKNOWN"))
        outcome += (f" · model {planner_model} · physical traversability {physical_status} · "
                    f"full-route swept clearance {swept_status} · wheel support {support_status}")
    else:
        outcome = html.escape(result_binding_note)
    transform_note = (f"Pose world transform: {transform['status']} · "
                      f"{transform['matched']}/{len(poses)} captured poses matched "
                      f"origin + mapAxisX*x + mapAxisZ*z within {transform['toleranceMeters']:.4f} m · "
                      f"map-axis basis {transform['basisStatus']}.")
    if result.get("status") == "found" and not pose_complete:
        pose_note = ("Route pose telemetry is incomplete or ambiguous; only consecutive, exact-run "
                     "pose indices are connected and the full-route distance profile is UNKNOWN.")
    elif pose_complete:
        pose_note = "All reported route poses are present."
    else:
        pose_note = "No route path was found or no route poses were recorded."
    first_reject = (f"First planner rejection: {html.escape(result.get('firstReject','UNKNOWN'))} · "
                    f"cell {html.escape(result.get('firstRejectCell','UNKNOWN'))} · "
                    f"sample pose {html.escape(result.get('firstRejectPose','UNKNOWN'))}.") if result else \
                   "First planner rejection: UNKNOWN (no linked result record)."
    terrain_evidence = html.escape(str(header.get("routeTerrainEvidenceStatus", "UNKNOWN")))
    terrain_reason = html.escape(str(header.get(
        "routeTerrainEvidenceReason",
        "older route-input record does not include terrain-evidence provenance")))
    gap_items = _evidence_gap_items(result, result_binding_note, snapshot_complete,
                                    snapshot_reason, pose_complete,
                                    str(header.get("routeTerrainEvidenceStatus", "UNKNOWN")),
                                    str(header.get("routeTerrainEvidenceReason",
                                        "older route-input record does not include terrain-evidence provenance")))
    gap_html = "<p>No UNKNOWN evidence gaps remain in the fields represented by this trace.</p>"
    if gap_items:
        rows = []
        for label, status, why, producer, action in gap_items:
            rows.append("<li><strong>" + html.escape(label) + " — " +
                        html.escape(status) + ":</strong> " + html.escape(why) +
                        " <strong>Producer:</strong> " + html.escape(producer) +
                        ". <strong>Acquisition:</strong> " + html.escape(action) + "</li>")
        gap_html = "<ul>" + "".join(rows) + "</ul>"
    rejection_summary = ("Rejected motion primitives: "
        f"occupied cells {html.escape(result.get('rejectedOccupiedCellPrimitives', 'UNKNOWN'))} · "
        f"map bounds {html.escape(result.get('rejectedMapBoundaryPrimitives', 'UNKNOWN'))} · "
        f"total {html.escape(result.get('rejectedCollisionPrimitives', 'UNKNOWN'))}. "
        "UNKNOWN means this older or partial record did not include the breakdown.") if result else \
        "Rejected motion primitives: UNKNOWN (no linked route result record)."
    grid_id = html.escape(str(header.get("gridId", "UNKNOWN")))
    run_id = html.escape(str(header.get("runId", "UNKNOWN")))
    purpose = html.escape(str(header.get("purpose", "UNKNOWN")))
    marker_width = float(header.get("vehicleHalfWidthMeters", 0)) * 2
    req = f"Required vehicle width: {marker_width:.3f} m"
    profile_text = (f"{len(profile_rows)} route stations · available corridor width UNKNOWN · 3D clearance UNKNOWN · "
                    f"ground support UNKNOWN. The line is vehicle width, not measured available width.") if profile_rows else \
                   "No route stations to profile · available corridor width UNKNOWN · 3D clearance UNKNOWN · ground support UNKNOWN."
    profile_svg = ""
    if profile_rows:
        max_d = max(profile_rows[-1][0], 1.0)
        y = 54
        profile_svg = f'<svg class="profile" viewBox="0 0 880 110" role="img" aria-label="Required vehicle width by route distance"><line x1="60" y1="{y}" x2="820" y2="{y}" stroke="#f5f5f5" stroke-width="4"/><text x="60" y="87">0 m</text><text x="760" y="87">{max_d:.1f} m</text><text x="60" y="25">{req}; available width UNKNOWN</text></svg>'
    return f'''<!doctype html><meta charset="utf-8"><title>LAND planner search {html.escape(input_id)}</title>
<style>body{{background:#111820;color:#eee;font:15px sans-serif;margin:22px}}svg{{background:#18222c;border:1px solid #53606d;max-width:100%}}.occupied{{fill:#e5484d;fill-opacity:.62;stroke:#e5484d}}.rejected{{fill:none;stroke:#ff52d9;stroke-width:3}}.rejected-pose{{fill:none;stroke:#ff52d9;stroke-width:2.5}}.route{{fill:none;stroke:#48a9ff;stroke-width:4}}.footprint{{fill:#48a9ff;fill-opacity:.12;stroke:#48a9ff;stroke-width:1;stroke-dasharray:4 3}}.start{{fill:#48a9ff}}.goal{{fill:#e5b84b}}.profile{{width:880px;height:110px}}.profile text{{fill:#eee;font:14px sans-serif}}pre{{white-space:pre-wrap}}</style>
<h1>LAND planner-belief replay</h1><p>Run {run_id} · input {html.escape(input_id)} · {purpose} · grid {grid_id}</p>
<p><strong>{outcome}</strong> · {html.escape(pose_note)}</p><p>{html.escape(transform_note)}</p><p>Obstacle snapshot {html.escape(str(header.get('mapSnapshotId')))} · {html.escape(snapshot_reason)}. These are planner occupancy cells and are not 3D swept-clearance or wheel-support evidence.</p>
<svg width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}" role="img" aria-label="Planner occupancy map and route">
{''.join(cell_shapes)}{rejected_shape}<path class="route" d="{route_path}"/>{''.join(footprint_shapes)}{rejected_pose_shape}<circle class="start" cx="{start[0]:.1f}" cy="{start[1]:.1f}" r="7"><title>Search start</title></circle><circle class="goal" cx="{goal[0]:.1f}" cy="{goal[1]:.1f}" r="7"><title>Search goal</title></circle></svg>
<p>Blue: planner route and modeled vehicle envelope · red: cells treated as occupied by this planner · magenta outline: first planner-rejected occupied cell · magenta crosshair: first rejected sampled pose (planner sample only, not observed geometry) · yellow: goal. Map frame: local meters; cell size {size:g} m.</p><p>{first_reject}</p><p>{rejection_summary}</p>
<h2>Width by route distance</h2><p>{html.escape(profile_text)}</p>{profile_svg}
<h2>Search parameters</h2><pre>{html.escape(json.dumps({k: header.get(k) for k in ('vehicleHalfWidthMeters','vehicleHalfLengthMeters','minimumTurningRadiusMeters','clearanceMarginMeters','startHeadingRadians','arrivalRadiusMeters','maximumExpandedStates','primitiveLengthMeters','motionContractProvided','forwardSupported','ordinaryReverseSupported','boundedRecoverySupported','maximumRecoveryMeters','maximumRouteMeters','obstacleCellCount','capturedObstacleCellCount','cellSnapshotComplete','obstacleCellsSha256')}, indent=2))}</pre>
<h2>Terrain evidence supplied to planner</h2><p>{terrain_evidence}: {terrain_reason}. This describes planner input only; it does not replace the separate swept-clearance or wheel-support evaluation.</p>
<h2>UNKNOWN evidence and how to acquire it</h2>{gap_html}<p>This viewer is offline and issues no vehicle command. Any new runtime deployment or restart requires separate authorization; the planned-route evaluation itself does not authorize movement.</p>
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("input_id")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(render(args.log, args.input_id))
    print(args.output)


if __name__ == "__main__":
    main()
