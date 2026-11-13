#!/usr/bin/env python3
"""Render truthful, read-only LAND geometry evidence from Voidwright JSON exports.

This tool keeps ground-ray and tape-measure captures separate unless their
root-grid identity and simulation tick match. Missing and conflicting results
remain visible as UNKNOWN/conflict; no ray miss is promoted to free space.
"""
from __future__ import annotations

import argparse
import json
import math
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

from PIL import Image, ImageDraw, ImageFont


SCHEMA = "voidwright.land-geometry-observatory.v1"
COLORS = {
    "background": "#111821", "panel": "#17232e", "text": "#e5edf5",
    "muted": "#9aa9b8", "clear": "#48d597", "collision": "#ff5964",
    "proxy": "#ffc857", "unknown": "#778391", "conflict": "#c17aff",
    "axis": "#64c9df", "grid": "#2c3945", "white": "#ffffff",
}
SIZE = (1500, 1050)
PLOT = (90, 150, 1410, 850)
VIEWS = ("top", "front", "rear", "left", "right", "underside", "three_quarter", "probe_focus")
EXPECTED_W_GRID_ID = 73396920176713659


def _vec(v: Any, label: str) -> tuple[float, float, float]:
    if not isinstance(v, (list, tuple)) or len(v) != 3:
        raise ValueError(f"{label} must be a three-element vector")
    out = tuple(float(x) for x in v)
    if not all(math.isfinite(x) for x in out):
        raise ValueError(f"{label} contains a non-finite coordinate")
    return out  # type: ignore[return-value]


def _dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def _cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(v: tuple[float, float, float]) -> tuple[float, float, float]:
    n = math.sqrt(_dot(v, v))
    if n <= 1e-12:
        raise ValueError("camera or reference axis is degenerate")
    return tuple(x / n for x in v)  # type: ignore[return-value]


def collision_query_summary(sample: dict[str, Any]) -> dict[str, Any]:
    """Summarize returned identities without inferring a contact surface."""
    queries = sample.get("sphereOverlapQueryTrace", [])
    ordered = sorted((q for q in queries if isinstance(q, dict)),
                     key=lambda q: float(q.get("centerDistanceMeters", 0.0)))
    appearances: dict[str, dict[str, Any]] = {}
    previous: set[str] | None = None
    transitions = []
    for query in ordered:
        current = set()
        distance = float(query.get("centerDistanceMeters", 0.0))
        for entity in query.get("entities", []):
            key = str(entity.get("entityId", 0))
            current.add(key)
            row = appearances.setdefault(key, {
                "entityId": int(entity.get("entityId", 0)),
                "gridEntityId": int(entity.get("gridEntityId", 0)),
                "classification": entity.get("classification", "unknown"),
                "entityKind": entity.get("entityKind", "unknown"),
                "componentRole": entity.get("componentRole", "unmapped"),
                "blockSubtype": entity.get("blockSubtype", ""),
                "firstCenterDistanceMeters": distance,
                "lastCenterDistanceMeters": distance,
                "observations": 0,
            })
            row["firstCenterDistanceMeters"] = min(row["firstCenterDistanceMeters"], distance)
            row["lastCenterDistanceMeters"] = max(row["lastCenterDistanceMeters"], distance)
            row["observations"] += 1
        if previous is not None and current != previous:
            transitions.append({
                "centerDistanceMeters": distance,
                "enteredEntityIds": sorted(int(x) for x in current - previous),
                "leftEntityIds": sorted(int(x) for x in previous - current),
            })
        previous = current
    ray = sample.get("pointRayQuery", {})
    ray_grids = {int(hit.get("gridEntityId", 0)) for hit in ray.get("hits", [])
                 if int(hit.get("gridEntityId", 0)) > 0}
    overlap_grids = {int(entity.get("gridEntityId", 0)) for query in queries
                     for entity in query.get("entities", []) if int(entity.get("gridEntityId", 0)) > 0}
    return {
        "queryCount": len(queries),
        "allQueriesComplete": bool(queries) and all(q.get("complete") is True for q in queries),
        "pointRayRecordingComplete": ray.get("recordingComplete"),
        "pointRayReturnedHitCount": ray.get("returnedHitCount"),
        "pointRayAndSphereShareGrid": bool(ray_grids & overlap_grids),
        "pointRayGridIds": sorted(ray_grids),
        "sphereGridIds": sorted(overlap_grids),
        "entityAppearances": sorted(appearances.values(), key=lambda row: (row["classification"], row["entityId"])),
        "entitySetTransitions": transitions,
        "contactPointAvailable": False,
        "physicalBodyIdAvailable": False,
    }


def _load_json(path: Path, name: str) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{name} must contain a JSON object")
    if data.get("schemaVersion") != 2:
        raise ValueError(f"{name} must use schemaVersion 2")
    return data


def load_observations(tape_path: Path, ground_path: Path | None, run_id: str,
                      host_preflight_path: Path | None = None,
                      mod_preflight_path: Path | None = None,
                      expected_grid_id: int = EXPECTED_W_GRID_ID,
                      agent_snapshot_path: Path | None = None) -> dict[str, Any]:
    tape = _load_json(tape_path, "tape measure")
    if tape.get("source") != "LandGeometryTapeMeasure":
        raise ValueError("tape source is not LandGeometryTapeMeasure")
    if int(tape.get("rootGridEntityId", 0)) != int(expected_grid_id):
        raise ValueError("tape root grid does not match the pinned disposable W identity")
    if not isinstance(tape.get("wheels"), list) or not isinstance(tape.get("samples"), list):
        raise ValueError("tape measure is missing wheel or probe samples")
    for wheel in tape["wheels"]:
        _vec(wheel.get("centerInCoreRightUpForwardMeters"), "wheel center")
        _vec(wheel.get("wheelAxisInCoreFrame"), "wheel axis")
    ground = _load_json(ground_path, "ground observation") if ground_path else None
    if ground is not None and ground.get("source") != "SpaceEngineers.Physics.CastRay":
        raise ValueError("ground source is not SpaceEngineers.Physics.CastRay")
    if ground is not None and (ground.get("rootGridEntityId") != tape.get("rootGridEntityId") or
                               ground.get("coreEntityId") != tape.get("coreEntityId")):
        raise ValueError("ground and tape sources do not share the exact W grid and Agent Core")
    agent_snapshot = json.loads(agent_snapshot_path.read_text(encoding="utf-8")) if agent_snapshot_path else None
    agent = None
    if agent_snapshot is not None:
        if agent_snapshot.get("schemaVersion") != 1 or not isinstance(agent_snapshot.get("agents"), list):
            raise ValueError("Agent Core file must use the current version 1 snapshot schema")
        matches = [row for row in agent_snapshot["agents"]
                   if row.get("coreEntityId") == tape.get("coreEntityId")]
        if len(matches) != 1:
            raise ValueError("Agent Core snapshot does not contain exactly the tape-bound core")
        agent = matches[0]
        if agent.get("rootGridEntityId") != tape.get("rootGridEntityId"):
            raise ValueError("Agent Core snapshot does not match the exact W root grid")
    same_grid = ground is None or ground.get("rootGridEntityId") == tape.get("rootGridEntityId")
    same_tick = ground is None or ground.get("capturedSimulationTick") == tape.get("capturedSimulationTick")
    same_agent_tick = agent_snapshot is None or agent_snapshot.get("capturedSimulationTick") == tape.get("capturedSimulationTick")
    coherent = same_grid and same_tick and same_agent_tick
    host = json.loads(host_preflight_path.read_text(encoding="utf-8")) if host_preflight_path else None
    mod = json.loads(mod_preflight_path.read_text(encoding="utf-8")) if mod_preflight_path else None
    for label, preflight in (("host", host), ("mod", mod)):
        if preflight is not None and preflight.get("run_id") != run_id:
            raise ValueError(f"{label} preflight run_id does not match requested run")
    return {
        "schema": SCHEMA,
        "runId": run_id,
        "instance": "land-nav-smooth-20261024-w",
        "capturedAtUtc": datetime.now(timezone.utc).isoformat(),
        "coherence": {
            "coherentSnapshot": bool(coherent),
            "sameRootGrid": bool(same_grid), "sameSimulationTick": bool(same_tick),
            "agentSnapshotSameSimulationTick": None if agent_snapshot is None else bool(same_agent_tick),
            "reason": "all supplied sources share the exact grid and simulation tick" if coherent else
                      "source layers retain separate capture ticks; no cross-layer pose alignment is asserted",
        },
        "scope": {"target": None, "intendedCorridor": "not captured by preflight-only observation",
                  "sweptVolume": "UNKNOWN", "wheelSupportAlongPath": "UNKNOWN"},
        "sources": {
            "tape": {"path": str(tape_path), "capturedAtUtc": tape.get("capturedAtUtc"),
                     "simulationTick": tape.get("capturedSimulationTick"), "rootGridEntityId": tape.get("rootGridEntityId")},
            "ground": None if ground is None else {"path": str(ground_path), "capturedAtUtc": ground.get("capturedAtUtc"),
                     "simulationTick": ground.get("capturedSimulationTick"), "rootGridEntityId": ground.get("rootGridEntityId")},
            "agentSnapshot": None if agent_snapshot is None else {"path": str(agent_snapshot_path),
                     "capturedAtUtc": agent_snapshot.get("capturedAtUtc"),
                     "simulationTick": agent_snapshot.get("capturedSimulationTick"),
                     "exporterRunId": agent_snapshot.get("runId"), "rootGridEntityId": agent.get("rootGridEntityId")},
        },
        "collisionAnalysis": {str(row.get("sampleId", index)): collision_query_summary(row)
                              for index, row in enumerate(tape.get("samples", []))},
        "agentSnapshot": agent_snapshot,
        "agent": agent,
        "preflight": {"host": host, "mod": mod},
        "tape": tape,
        "ground": ground,
    }


def _basis_from_tape(tape: dict[str, Any]) -> tuple[tuple[float, float, float], ...]:
    axes = tape.get("coordinateFrame", {}).get("axesWorldRightUpForward")
    if not isinstance(axes, list) or len(axes) != 3:
        raise ValueError("tape is missing the measured world coordinate basis")
    return tuple(_unit(_vec(axis, "world basis axis")) for axis in axes)


def _world_to_local(point: Any, origin: tuple[float, float, float], basis: tuple[tuple[float, float, float], ...]) -> tuple[float, float, float]:
    p = _vec(point, "world point")
    delta = tuple(p[i] - origin[i] for i in range(3))
    return tuple(_dot(delta, axis) for axis in basis)  # type: ignore[return-value]


def _view_basis(view: str, custom: tuple[tuple[float, float, float], ...] | None) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    if custom is not None:
        return custom[0], custom[1]
    presets = {
        "top": ((1, 0, 0), (0, 0, 1)),
        "underside": ((1, 0, 0), (0, 0, -1)),
        "front": ((1, 0, 0), (0, 1, 0)),
        "rear": ((-1, 0, 0), (0, 1, 0)),
        "left": ((0, 0, 1), (0, 1, 0)),
        "right": ((0, 0, -1), (0, 1, 0)),
        "three_quarter": ((1 / math.sqrt(2), 0, -1 / math.sqrt(2)),
                          (-1 / math.sqrt(6), 2 / math.sqrt(6), -1 / math.sqrt(6))),
        # Keep body-up in the image plane so the terrain-normal probe and
        # chassis contact location are visible as a measured cross-section.
        "probe_focus": ((1, 0, 0), (0, 1, 0)),
    }
    if view not in presets:
        raise ValueError(f"unsupported view: {view}")
    return presets[view]


def _project(p: tuple[float, float, float], basis: tuple[tuple[float, float, float], tuple[float, float, float]]) -> tuple[float, float]:
    return _dot(p, basis[0]), _dot(p, basis[1])


def _font(size: int = 16) -> ImageFont.ImageFont:
    try:
        return ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()


def _dashed(draw: ImageDraw.ImageDraw, a: tuple[int, int], b: tuple[int, int], fill: str, width: int = 2, dash: int = 8) -> None:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1:
        return
    ux, uy = dx / length, dy / length
    t = 0.0
    while t < length:
        end = min(length, t + dash)
        if int(t / dash) % 2 == 0:
            draw.line((a[0] + ux * t, a[1] + uy * t, a[0] + ux * end, a[1] + uy * end), fill=fill, width=width)
        t += dash


def render_view(bundle: dict[str, Any], view: str, output: Path,
                camera_position: tuple[float, float, float] | None = None,
                camera_target: tuple[float, float, float] | None = None,
                camera_up: tuple[float, float, float] = (0, 1, 0),
                probe_id: str | None = None) -> dict[str, Any]:
    tape = bundle["tape"]
    origin = _vec(tape["referencePositionWorld"], "reference position")
    tape_rows = tape["samples"]
    focus_row = None
    if view == "probe_focus":
        focus_row = next((row for row in tape_rows if row.get("sampleId") == probe_id), None)
        if focus_row is None:
            focus_row = next((row for row in tape_rows if "disagree" in str(row.get("reason", ""))), tape_rows[0] if tape_rows else None)
    body_basis = _basis_from_tape(tape)
    custom = None
    if camera_position is not None:
        target = camera_target or origin
        camera_local = _world_to_local(camera_position, origin, body_basis)
        target_local = _world_to_local(target, origin, body_basis)
        up_local = _unit(tuple(_dot(camera_up, axis) for axis in body_basis))
        direction = _unit(tuple(target_local[i] - camera_local[i] for i in range(3)))
        right = _unit(_cross(direction, up_local))
        up = _unit(_cross(right, direction))
        custom = (right, up)
    projection = _view_basis(view, custom)

    points: list[tuple[float, float]] = []
    wheel_rows = tape["wheels"]
    for wheel in wheel_rows:
        if view != "probe_focus":
            points.append(_project(tuple(wheel["centerInCoreRightUpForwardMeters"]), projection))
    for sample in tape_rows:
        if focus_row is not None and sample is not focus_row:
            continue
        try:
            points.append(_project(_world_to_local(sample["probeOriginWorld"], origin, body_basis), projection))
            cp = _vec(sample.get("chassisCollisionPointWorld"), "chassis point")
            if sample.get("chassisEntityId", 0) > 0:
                points.append(_project(_world_to_local(cp, origin, body_basis), projection))
            direction = sample.get("probeDirectionWorld")
            for candidate in sample.get("sphereOverlapCandidates", []):
                if direction is not None:
                    sphere_center = tuple(float(sample["probeOriginWorld"][i]) + float(direction[i]) * float(candidate["sphereCenterDistanceMeters"]) for i in range(3))
                    points.append(_project(_world_to_local(sphere_center, origin, body_basis), projection))
        except (TypeError, ValueError):
            continue
    agent_cells: list[tuple[list[tuple[float, float, float]], str]] = []
    agent = bundle.get("agent")
    agent_snapshot = bundle.get("agentSnapshot")
    if view != "probe_focus" and agent is not None and agent_snapshot is not None and agent_snapshot.get("capturedSimulationTick") == tape.get("capturedSimulationTick"):
        for grid in agent.get("physicalGrids", []):
            role = grid.get("assemblyRole", "unknown")
            try:
                grid_size = float(grid["gridSizeMeters"])
                gx = _unit(tuple(_dot(_vec(grid["right"], "grid right"), axis) for axis in body_basis))
                gy = _unit(tuple(_dot(_vec(grid["up"], "grid up"), axis) for axis in body_basis))
                gz = _unit(tuple(-_dot(_vec(grid["forward"], "grid forward"), axis) for axis in body_basis))
                world_axes = (gx, gy, gz)
                for block in grid.get("blocks", []):
                    if len(agent_cells) >= 1800:
                        break
                    center_world = _vec(block["worldCenter"], "block world center")
                    mins, maxs = block["min"], block["max"]
                    half = tuple(max(1, int(maxs[i]) - int(mins[i]) + 1) * grid_size * 0.5 for i in range(3))
                    cell_corners = []
                    for mask in range(8):
                        point_world = tuple(center_world[k] + sum(world_axes[axis][k] * half[axis] * (1 if (mask >> axis) & 1 else -1) for axis in range(3)) for k in range(3))
                        cell_corners.append(_world_to_local(point_world, origin, body_basis))
                    agent_cells.append((cell_corners, role))
                    points.extend(_project(point, projection) for point in cell_corners)
            except (KeyError, TypeError, ValueError, IndexError):
                continue
    if not points:
        points = [(0.0, 0.0)]
    center = (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))
    if view == "probe_focus":
        if focus_row is not None:
            center = _project(_world_to_local(focus_row["probeOriginWorld"], origin, body_basis), projection)
            points = [center]
            hit = focus_row.get("chassisCollisionPointWorld")
            if hit and focus_row.get("chassisEntityId", 0) > 0:
                points.append(_project(_world_to_local(hit, origin, body_basis), projection))
            direction = focus_row.get("probeDirectionWorld", (0, 0, 0))
            for candidate in focus_row.get("sphereOverlapCandidates", []):
                try:
                    entity_id = int(candidate.get("entityId", 0))
                    mins = _vec(candidate["aabbMinWorld"], "candidate AABB minimum")
                    maxs = _vec(candidate["aabbMaxWorld"], "candidate AABB maximum")
                    if entity_id == int(tape.get("rootGridEntityId", 0)) or max(maxs[i] - mins[i] for i in range(3)) > 1.5:
                        continue
                    distance = float(candidate["sphereCenterDistanceMeters"])
                    candidate_center = tuple(float(focus_row["probeOriginWorld"][i]) + float(direction[i]) * distance for i in range(3))
                    points.append(_project(_world_to_local(candidate_center, origin, body_basis), projection))
                    for mask in range(8):
                        world = tuple(maxs[i] if (mask >> i) & 1 else mins[i] for i in range(3))
                        points.append(_project(_world_to_local(world, origin, body_basis), projection))
                except (KeyError, TypeError, ValueError):
                    continue
            direction = focus_row.get("probeDirectionWorld")
            for query in focus_row.get("sphereOverlapQueryTrace", []):
                try:
                    center_world = _vec(query["centerWorld"], "sphere query center")
                    center_local = _world_to_local(center_world, origin, body_basis)
                    radius = float(query.get("radiusMeters", 0.0))
                    for axis in body_basis:
                        for sign in (-1.0, 1.0):
                            edge = tuple(center_world[i] + axis[i] * radius * sign for i in range(3))
                            points.append(_project(_world_to_local(edge, origin, body_basis), projection))
                    points.append(_project(center_local, projection))
                    for candidate in query.get("entities", []):
                        entity_id = int(candidate.get("entityId", 0))
                        mins = _vec(candidate["aabbMinWorld"], "query candidate AABB minimum")
                        maxs = _vec(candidate["aabbMaxWorld"], "query candidate AABB maximum")
                        if entity_id == int(tape.get("rootGridEntityId", 0)) or max(maxs[i] - mins[i] for i in range(3)) > 1.5:
                            continue
                        for mask in range(8):
                            world = tuple(maxs[i] if (mask >> i) & 1 else mins[i] for i in range(3))
                            points.append(_project(_world_to_local(world, origin, body_basis), projection))
                except (KeyError, TypeError, ValueError):
                    continue
            padding = 0.2
            min_focus = (min(p[0] for p in points), min(p[1] for p in points))
            max_focus = (max(p[0] for p in points), max(p[1] for p in points))
            points = [(min_focus[0] - padding, min_focus[1] - padding),
                      (max_focus[0] + padding, max_focus[1] + padding)]
    min_x, max_x = min(p[0] for p in points), max(p[0] for p in points)
    min_y, max_y = min(p[1] for p in points), max(p[1] for p in points)
    span = max(max_x - min_x, max_y - min_y, 1.0)
    world_per_px = span / (min(PLOT[2] - PLOT[0], PLOT[3] - PLOT[1]) * 0.80)
    scale = 1.0 / world_per_px
    cx, cy = (min_x + max_x) / 2, (min_y + max_y) / 2

    def xy(p: tuple[float, float]) -> tuple[int, int]:
        return (round((PLOT[0] + PLOT[2]) / 2 + (p[0] - cx) * scale),
                round((PLOT[1] + PLOT[3]) / 2 - (p[1] - cy) * scale))

    image = Image.new("RGB", SIZE, COLORS["background"])
    draw = ImageDraw.Draw(image)
    font, small, title_font = _font(16), _font(13), _font(24)
    draw.rounded_rectangle((20, 18, SIZE[0] - 20, SIZE[1] - 18), radius=14, fill=COLORS["panel"], outline=COLORS["grid"], width=2)
    run = bundle.get("runId", "unknown-run")
    tick = tape.get("capturedSimulationTick", "unknown")
    draw.text((42, 32), f"LAND Geometry Observatory | {view.replace('_', ' ').upper()}", fill=COLORS["text"], font=title_font)
    draw.text((42, 69), f"W | run {run} | grid {tape.get('rootGridEntityId')} | tape tick {tick} | {tape.get('capturedAtUtc')}", fill=COLORS["muted"], font=small)
    draw.text((42, 94), "Unobserved space = UNKNOWN. Lines are sampled queries, not swept-volume clearance.", fill=COLORS["unknown"], font=small)
    # Orthographic scale grid and rulers.
    left, top, right_edge, bottom = PLOT
    draw.rectangle(PLOT, outline=COLORS["grid"], width=1)
    grid_step = 1.0 if span < 12 else 2.0
    for i in range(-20, 21):
        wx = cx + i * grid_step
        py = xy((wx, cy))[0]
        if left <= py <= right_edge:
            color = COLORS["axis"] if abs(wx) < 1e-6 else COLORS["grid"]
            draw.line((py, top, py, bottom), fill=color, width=1)
            if i % 2 == 0:
                draw.text((py + 2, bottom + 4), f"{wx:.0f} m", fill=COLORS["muted"], font=small)
        wy = cy + i * grid_step
        py = xy((cx, wy))[1]
        if top <= py <= bottom:
            color = COLORS["axis"] if abs(wy) < 1e-6 else COLORS["grid"]
            draw.line((left, py, right_edge, py), fill=color, width=1)
            if i % 2 == 0:
                draw.text((left + 3, py + 2), f"{wy:.0f}", fill=COLORS["muted"], font=small)

    # Physics wheel cylinders are projected from the reported dimensions. The drawing is
    # an envelope visualization, never a tire contact patch or a verified support surface.
    for wheel in (() if view == "probe_focus" else wheel_rows):
        wc = tuple(wheel["centerInCoreRightUpForwardMeters"])
        axis = _unit(tuple(wheel["wheelAxisInCoreFrame"]))
        radius = float(wheel["tireCollisionRadiusMeters"])
        half_width = float(wheel["tireCollisionWidthMeters"]) / 2
        ref = (0.0, 1.0, 0.0) if abs(axis[1]) < 0.9 else (0.0, 0.0, 1.0)
        u, v = _unit(_cross(axis, ref)), _unit(_cross(axis, _cross(axis, ref)))
        for end_sign in (-1, 1):
            center3 = tuple(wc[i] + axis[i] * half_width * end_sign for i in range(3))
            ring = []
            for k in range(25):
                angle = 2 * math.pi * k / 24
                p = tuple(center3[i] + radius * (u[i] * math.cos(angle) + v[i] * math.sin(angle)) for i in range(3))
                ring.append(xy(_project(p, projection)))
            for a, b in zip(ring, ring[1:]):
                _dashed(draw, a, b, COLORS["proxy"], 2, 6)
        for k in range(0, 24, 3):
            angle = 2 * math.pi * k / 24
            p0 = tuple(wc[i] - half_width * axis[i] + radius * (u[i] * math.cos(angle) + v[i] * math.sin(angle)) for i in range(3))
            p1 = tuple(wc[i] + half_width * axis[i] + radius * (u[i] * math.cos(angle) + v[i] * math.sin(angle)) for i in range(3))
            _dashed(draw, xy(_project(p0, projection)), xy(_project(p1, projection)), COLORS["proxy"], 1, 5)
        q = xy(_project(wc, projection))
        draw.ellipse((q[0] - 5, q[1] - 5, q[0] + 5, q[1] + 5), fill=COLORS["white"], outline=COLORS["axis"])
        axle = "F" if wc[2] >= 0 else "R"
        side = "L" if wc[0] < 1.5 else "R"
        draw.text((q[0] + 5, q[1] - 15), axle + side, fill=COLORS["text"], font=small)

    for corners, role in agent_cells:
        color = COLORS["unknown"] if role not in ("main_body", "mechanical_subgrid", "wheel_assembly") else COLORS["proxy"]
        screen = [xy(_project(point, projection)) for point in corners]
        for i in range(8):
            for bit in (1, 2, 4):
                j = i ^ bit
                if i < j:
                    _dashed(draw, screen[i], screen[j], color, 1, 4)
    if agent_cells:
        draw.text((left + 15, top + 45), f"Aligned Agent Core grid cells: {len(agent_cells)} nominal proxies | tick {tick}", fill=COLORS["proxy"], font=small)
    elif agent is not None:
        reason = "probe close-up omits full-grid cell layer" if view == "probe_focus" else "capture tick differs"
        draw.text((left + 15, top + 45), f"Agent Core cell layer omitted: {reason}", fill=COLORS["unknown"], font=small)

    # Measured tape probes; unknown samples have no fabricated ray or contact point.
    for row in tape_rows:
        if focus_row is not None and row is not focus_row:
            continue
        try:
            start = _world_to_local(row["probeOriginWorld"], origin, body_basis)
            start2 = xy(_project(start, projection))
            status = str(row.get("status", "Unknown")).lower()
            reason = str(row.get("reason", ""))
            color = COLORS["conflict"] if "disagree" in reason else (COLORS["collision"] if status == "measured" else COLORS["unknown"])
            draw.ellipse((start2[0] - 6, start2[1] - 6, start2[0] + 6, start2[1] + 6), fill=color, outline=COLORS["white"])
            if int(row.get("physicsRayQueries", 0)) > 0 and int(row.get("chassisEntityId", 0)) > 0:
                body = _world_to_local(row["chassisCollisionPointWorld"], origin, body_basis)
                body2 = xy(_project(body, projection))
                _dashed(draw, start2, body2, color, 3, 8)
                draw.ellipse((body2[0] - 5, body2[1] - 5, body2[0] + 5, body2[1] + 5), fill=COLORS["collision"])
            low, high = row.get("probeBoundaryCenterLowerMeters"), row.get("probeBoundaryCenterUpperMeters")
            direction = row.get("probeDirectionWorld")
            if low is not None and high is not None and direction is not None:
                lowp = tuple(start[i] + float(direction[j]) * float(low) for i, j in enumerate((0, 1, 2)))
                highp = tuple(start[i] + float(direction[j]) * float(high) for i, j in enumerate((0, 1, 2)))
                _dashed(draw, xy(_project(lowp, projection)), xy(_project(highp, projection)), COLORS["conflict"], 4, 5)
            drawn_candidates: set[int] = set()
            for candidate in row.get("sphereOverlapCandidates", []):
                try:
                    entity_id = int(candidate.get("entityId", 0))
                    if view == "probe_focus" and entity_id in drawn_candidates:
                        continue
                    drawn_candidates.add(entity_id)
                    center_distance = float(candidate["sphereCenterDistanceMeters"])
                    sphere_center_world = tuple(float(row["probeOriginWorld"][i]) + float(direction[i]) * center_distance for i in range(3))
                    sphere_center_local = _world_to_local(sphere_center_world, origin, body_basis)
                    cpixel = xy(_project(sphere_center_local, projection))
                    draw.ellipse((cpixel[0] - 4, cpixel[1] - 4, cpixel[0] + 4, cpixel[1] + 4), outline=COLORS["conflict"], width=2)
                    if view == "probe_focus":
                        mins = _vec(candidate["aabbMinWorld"], "candidate AABB minimum")
                        maxs = _vec(candidate["aabbMaxWorld"], "candidate AABB maximum")
                        extents = tuple(maxs[i] - mins[i] for i in range(3))
                        if entity_id == int(tape.get("rootGridEntityId", 0)) or max(extents) > 1.5:
                            continue
                        box_points = []
                        for mask in range(8):
                            wp = tuple(maxs[i] if (mask >> i) & 1 else mins[i] for i in range(3))
                            box_points.append(xy(_project(_world_to_local(wp, origin, body_basis), projection)))
                        box_span_px = max(max(p[0] for p in box_points) - min(p[0] for p in box_points),
                                          max(p[1] for p in box_points) - min(p[1] for p in box_points))
                        # Parent-grid AABBs can be much larger than a probe close-up.
                        # Keep the nearby block proxies visible and report omitted broad bounds.
                        if box_span_px > 1100: continue
                        for i in range(8):
                            for bit in (1, 2, 4):
                                j = i ^ bit
                                if i < j:
                                    _dashed(draw, box_points[i], box_points[j], COLORS["proxy"], 1, 6)
                except (KeyError, TypeError, ValueError):
                    continue
            # Query positions and returned body identities are separate layers.
            # The engine exposes an entity set here, not a contact point or body ID.
            drawn_query_proxies: set[int] = set()
            class_colors = {
                "vehicle_chassis": COLORS["proxy"],
                "vehicle_wheel_subgrid": COLORS["axis"],
                "external_static_grid": COLORS["clear"],
                "external_dynamic_grid": COLORS["conflict"],
                "non_grid": COLORS["unknown"],
                "unknown_grid": COLORS["unknown"],
            }
            query_trace = row.get("sphereOverlapQueryTrace", [])
            for query_index, query in enumerate(query_trace):
                try:
                    center_world = _vec(query["centerWorld"], "sphere query center")
                    center_local = _world_to_local(center_world, origin, body_basis)
                    center_px = xy(_project(center_local, projection))
                    radius_px = max(1, round(float(query.get("radiusMeters", 0.0)) * scale))
                    color = COLORS["conflict"] if query.get("entities") else COLORS["muted"]
                    draw.ellipse((center_px[0] - radius_px, center_px[1] - radius_px,
                                  center_px[0] + radius_px, center_px[1] + radius_px),
                                 outline=color, width=2)
                    draw.text((center_px[0] + 4, center_px[1] + 4), str(query_index), fill=color, font=small)
                    for candidate in query.get("entities", []):
                        entity_id = int(candidate.get("entityId", 0))
                        if entity_id in drawn_query_proxies:
                            continue
                        drawn_query_proxies.add(entity_id)
                        mins = _vec(candidate["aabbMinWorld"], "query candidate AABB minimum")
                        maxs = _vec(candidate["aabbMaxWorld"], "query candidate AABB maximum")
                        extents = tuple(maxs[i] - mins[i] for i in range(3))
                        if entity_id == int(tape.get("rootGridEntityId", 0)) or max(extents) > 1.5:
                            continue
                        box_points = [xy(_project(_world_to_local(
                            tuple(maxs[k] if (mask >> k) & 1 else mins[k] for k in range(3)), origin, body_basis), projection))
                            for mask in range(8)]
                        proxy_color = class_colors.get(candidate.get("classification", "unknown"), COLORS["unknown"])
                        for i in range(8):
                            for bit in (1, 2, 4):
                                j = i ^ bit
                                if i < j:
                                    _dashed(draw, box_points[i], box_points[j], proxy_color, 2, 5)
                except (KeyError, TypeError, ValueError):
                    continue
            if status == "measured" or "disagree" in reason or view == "probe_focus":
                draw.text((start2[0] + 8, start2[1] - 18), str(row.get("sampleId", "probe")), fill=color, font=small)
        except (KeyError, TypeError, ValueError):
            continue

    # Distinct W ground observation capture is rendered in its own camera frame.
    ground = bundle.get("ground")
    if ground is not None and view != "probe_focus":
        ground_basis_axes = (body_basis[0], body_basis[1], body_basis[2])
        if ground.get("referencePosition"):
            gorigin = _vec(ground["referencePosition"], "ground reference position")
        else:
            gorigin = origin
        if ground.get("capturedSimulationTick") == tick:
            for row in ground.get("samples", []):
                if not row.get("hit"):
                    continue
                try:
                    a3 = _world_to_local(row["groundRayStartWorld"], gorigin, ground_basis_axes)
                    b3 = _world_to_local(row["hitPointWorld"], gorigin, ground_basis_axes)
                    draw.line((xy(_project(a3, projection)), xy(_project(b3, projection))), fill=COLORS["collision"], width=1)
                    hit = xy(_project(b3, projection))
                    draw.ellipse((hit[0] - 3, hit[1] - 3, hit[0] + 3, hit[1] + 3), fill=COLORS["collision"])
                except (KeyError, TypeError, ValueError):
                    continue

    # Scale bar and truthful provenance legend.
    bar_m = max(1, round(span / 5))
    bar_px = round(bar_m * scale)
    draw.line((left + 18, top + 25, left + 18 + bar_px, top + 25), fill=COLORS["text"], width=3)
    draw.line((left + 18, top + 19, left + 18, top + 31), fill=COLORS["text"], width=2)
    draw.line((left + 18 + bar_px, top + 19, left + 18 + bar_px, top + 31), fill=COLORS["text"], width=2)
    draw.text((left + 25 + bar_px, top + 14), f"{bar_m} m", fill=COLORS["text"], font=small)
    legend = [("#48d597", "confirmed clear: none"), ("#ff5964", "physics hit"),
              ("#ffc857", "wheel collision envelope"), ("#ffc857", "nominal cell proxy"),
              ("#778391", "UNKNOWN / unobserved"), ("#c17aff", "query disagreement")]
    for i, (color, label) in enumerate(legend):
        x = 92 + (i % 3) * 410
        legend_y = 875 + (i // 3) * 24
        draw.rectangle((x, legend_y, x + 16, legend_y + 14), fill=color)
        draw.text((x + 22, legend_y - 2), label, fill=COLORS["text"], font=small)
    coherence = bundle["coherence"]["reason"]
    draw.text((92, 924), f"Capture coherence: {coherence}", fill=COLORS["muted"], font=small)
    body_status = tape.get('chassisEnvelope', {}).get('status', 'unavailable')
    contact_status = tape.get('wheelContactPatchStatus', 'unknown')
    path_status = tape.get('forwardPathStatus', 'unknown')
    draw.text((92, 944), f"Body: {body_status} | Wheel contact patch: {contact_status} | Path: {path_status}", fill=COLORS["muted"], font=small)
    draw.text((92, 962), "Cell boxes are nominal proxies, not collision mesh. Sampled lines do not prove swept-volume clearance.", fill=COLORS["muted"], font=small)
    host = bundle.get("preflight", {}).get("host")
    mod = bundle.get("preflight", {}).get("mod")
    if host or mod:
        hsummary = (host or {}).get("summary", {})
        msummary = (mod or {}).get("summary", {})
        ptime = (host or mod or {}).get("created_at_utc", "timestamp unavailable")
        brake = "grid/wheel handbrakes active" if host and any("gridHandBrake=True" in str(c.get("evidence", "")) for c in host.get("checks", [])) else "brake state not verified here"
        draw.text((92, 982), f"Separate preflight {ptime}: host {hsummary.get('passing','?')}/{hsummary.get('total','?')}, mod {msummary.get('passing','?')}/{msummary.get('total','?')} | {brake} | dispatch none", fill=COLORS["muted"], font=small)
    if custom is not None:
        draw.text((92, 1000), f"Custom orthographic camera position={camera_position} target={camera_target or origin} up={camera_up}", fill=COLORS["axis"], font=small)
    if view == "probe_focus":
        if focus_row is not None:
            if focus_row.get("chassisCollisionPointWorld") and focus_row.get("chassisEntityId", 0) > 0:
                ray_start = _world_to_local(focus_row["probeOriginWorld"], origin, body_basis)
                ray_hit = _world_to_local(focus_row["chassisCollisionPointWorld"], origin, body_basis)
                draw.line((xy(_project(ray_start, projection)), xy(_project(ray_hit, projection))), fill=COLORS["collision"], width=4)
                hit_px = xy(_project(ray_hit, projection))
                draw.ellipse((hit_px[0] - 7, hit_px[1] - 7, hit_px[0] + 7, hit_px[1] + 7), fill=COLORS["collision"], outline=COLORS["white"], width=2)
            analysis = collision_query_summary(focus_row)
            draw.text((42, 118), f"Focus {focus_row.get('sampleId')}: {focus_row.get('status')} | {focus_row.get('reason')} | ray={focus_row.get('pointRayClearanceMeters')} m | sphere interval=[{focus_row.get('probeBoundaryCenterLowerMeters')},{focus_row.get('probeBoundaryCenterUpperMeters')}] m", fill=COLORS["conflict"], font=small)
            draw.text((42, 136), f"Returned ray hits={analysis['pointRayReturnedHitCount']} | sphere queries={analysis['queryCount']} | shared grid={analysis['pointRayAndSphereShareGrid']} | body ID/contact point=unavailable | AABBs are proxies", fill=COLORS["muted"], font=small)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output, format="PNG", optimize=True)
    return {"view": view, "path": str(output), "width": image.width, "height": image.height,
            "projection": "custom orthographic" if custom else "named orthographic", "scaleMetersPerPixel": world_per_px}


def render_ground_view(bundle: dict[str, Any], view: str, output: Path) -> dict[str, Any]:
    """Render ground rays independently when their tick differs from the vehicle tape."""
    ground = bundle.get("ground")
    if ground is None:
        raise ValueError("ground observation was not supplied")
    origin = _vec(ground.get("referencePosition"), "ground reference position")
    forward = _unit(_vec(ground.get("referenceForward"), "ground reference forward"))
    up = _unit(_vec(ground.get("referenceUp"), "ground reference up"))
    right = _unit(_cross(forward, up))
    basis = (right, up, forward)
    projection = _view_basis(view, None)
    rays = [row for row in ground.get("samples", []) if row.get("hit") or row.get("groundRayEndWorld")]
    projected: list[tuple[float, float]] = []
    parsed = []
    for row in rays:
        try:
            start3 = _world_to_local(row["groundRayStartWorld"], origin, basis)
            end3 = _world_to_local(row.get("hitPointWorld") if row.get("hit") else row["groundRayEndWorld"], origin, basis)
            a, b = _project(start3, projection), _project(end3, projection)
            projected.extend((a, b)); parsed.append((row, a, b))
        except (KeyError, TypeError, ValueError):
            continue
    if not projected:
        projected = [(0, 0), (1, 1)]
    min_x, max_x = min(p[0] for p in projected), max(p[0] for p in projected)
    min_y, max_y = min(p[1] for p in projected), max(p[1] for p in projected)
    span = max(max_x - min_x, max_y - min_y, 1.0)
    world_per_px = span / (min(PLOT[2] - PLOT[0], PLOT[3] - PLOT[1]) * 0.8)
    scale = 1 / world_per_px
    cx, cy = (min_x + max_x) / 2, (min_y + max_y) / 2

    def xy(p: tuple[float, float]) -> tuple[int, int]:
        return (round((PLOT[0] + PLOT[2]) / 2 + (p[0] - cx) * scale),
                round((PLOT[1] + PLOT[3]) / 2 - (p[1] - cy) * scale))

    image = Image.new("RGB", SIZE, COLORS["background"])
    draw = ImageDraw.Draw(image)
    font, small, title_font = _font(15), _font(13), _font(24)
    draw.rounded_rectangle((20, 18, SIZE[0] - 20, SIZE[1] - 18), radius=14, fill=COLORS["panel"], outline=COLORS["grid"], width=2)
    draw.text((42, 32), f"LAND Ground Observation | {view.replace('_', ' ').upper()}", fill=COLORS["text"], font=title_font)
    draw.text((42, 69), f"W | run {bundle.get('runId')} | grid {ground.get('rootGridEntityId')} | tick {ground.get('capturedSimulationTick')} | {ground.get('capturedAtUtc')}", fill=COLORS["muted"], font=small)
    draw.text((42, 94), f"{ground.get('sampleCount')} sampled block-cell rays | terrain hits {ground.get('terrainHits')} | other hits {ground.get('otherHits')} | misses {ground.get('misses')}", fill=COLORS["unknown"], font=small)
    draw.text((42, 118), "A ray miss is UNKNOWN, and a static-grid hit is not terrain or continuous support.", fill=COLORS["unknown"], font=small)
    left, top, right_edge, bottom = PLOT
    draw.rectangle(PLOT, outline=COLORS["grid"], width=1)
    draw.line((left, (top + bottom) // 2, right_edge, (top + bottom) // 2), fill=COLORS["grid"], width=1)
    draw.line(((left + right_edge) // 2, top, (left + right_edge) // 2, bottom), fill=COLORS["grid"], width=1)
    for row, a, b in parsed:
        pa, pb = xy(a), xy(b)
        if row.get("hit"):
            color = COLORS["collision"]
            draw.line((pa, pb), fill=color, width=2)
            draw.ellipse((pb[0] - 4, pb[1] - 4, pb[0] + 4, pb[1] + 4), fill=color)
            normal = row.get("surfaceNormal")
            if normal:
                n3 = _unit(_vec(normal, "surface normal"))
                nlocal = tuple(_dot(n3, axis) for axis in basis)
                nx, ny = _project(nlocal, projection)
                end = (round(pb[0] + nx * scale * 0.2), round(pb[1] - ny * scale * 0.2))
                draw.line((pb, end), fill=COLORS["axis"], width=1)
        else:
            _dashed(draw, pa, pb, COLORS["unknown"], 1, 7)
            draw.ellipse((pb[0] - 3, pb[1] - 3, pb[0] + 3, pb[1] + 3), outline=COLORS["unknown"])
    draw.text((92, 875), "RED: observed physics hit", fill=COLORS["collision"], font=small)
    draw.text((352, 875), "GRAY: ray miss / unknown space", fill=COLORS["unknown"], font=small)
    draw.text((660, 875), f"sample set complete: {ground.get('sampleSetComplete')} | collision envelope verified: {ground.get('physicalCollisionEnvelopeVerified')}", fill=COLORS["muted"], font=small)
    draw.text((92, 905), f"same tick as tire geometry: {ground.get('capturedSimulationTick') == bundle['tape'].get('capturedSimulationTick')} (layers are never silently pose-aligned)", fill=COLORS["muted"], font=small)
    draw.text((92, 935), f"wheel support: {bundle['tape'].get('wheelSupportStatus')} | contact patch: {bundle['tape'].get('wheelContactPatchStatus')} | forward path: {bundle['tape'].get('forwardPathStatus')}", fill=COLORS["muted"], font=small)
    host = bundle.get("preflight", {}).get("host")
    if host:
        summary = host.get("summary", {})
        draw.text((92, 960), f"Separate host preflight: {summary.get('passing')}/{summary.get('total')} | handbrakes active | observation only; no actuator dispatch", fill=COLORS["muted"], font=small)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output, format="PNG", optimize=True)
    return {"view": "ground_" + view, "path": str(output), "width": image.width, "height": image.height,
            "projection": "named orthographic", "simulationTick": ground.get("capturedSimulationTick"),
            "scaleMetersPerPixel": world_per_px}


def _tuple_arg(value: str | None, default: tuple[float, float, float] | None = None) -> tuple[float, float, float] | None:
    if value is None:
        return default
    return _vec([float(x) for x in value.split(",")], "camera vector")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tape-json", required=True, type=Path)
    parser.add_argument("--ground-json", type=Path)
    parser.add_argument("--agent-snapshot-json", type=Path)
    parser.add_argument("--host-preflight-json", type=Path)
    parser.add_argument("--mod-preflight-json", type=Path)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--expected-grid-id", type=int, default=EXPECTED_W_GRID_ID)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--view", choices=VIEWS + ("custom",), help="default: render all eight named views")
    parser.add_argument("--probe-id", help="sample ID to center in probe_focus")
    parser.add_argument("--camera-position", help="custom orthographic camera X,Y,Z in world meters")
    parser.add_argument("--camera-target", help="custom orthographic look-at X,Y,Z in world meters")
    parser.add_argument("--camera-up", default="0,1,0", help="custom camera up vector X,Y,Z")
    args = parser.parse_args()
    if args.view == "custom" and not args.camera_position:
        parser.error("--view custom requires --camera-position")
    bundle = load_observations(args.tape_json, args.ground_json, args.run_id,
                               args.host_preflight_json, args.mod_preflight_json,
                               args.expected_grid_id, args.agent_snapshot_json)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    views = (args.view,) if args.view else VIEWS
    camera_position = _tuple_arg(args.camera_position)
    camera_target = _tuple_arg(args.camera_target)
    camera_up = _tuple_arg(args.camera_up, (0, 1, 0))
    images = []
    for view in views:
        out = args.output_dir / f"land-geometry-{view}.png"
        images.append(render_view(bundle, view, out, camera_position, camera_target, camera_up, args.probe_id))
    if bundle.get("ground") is not None and bundle["ground"].get("capturedSimulationTick") != bundle["tape"].get("capturedSimulationTick"):
        ground_views = ("top", "front", "left", "three_quarter")
        for view in ground_views:
            out = args.output_dir / f"land-ground-{view}.png"
            images.append(render_ground_view(bundle, view, out))
    snapshot_path = args.output_dir / "land-geometry-observatory-snapshot-v1.json"
    snapshot_path.write_text(json.dumps(bundle, indent=2) + "\n", encoding="utf-8")
    manifest = {**{k: v for k, v in bundle.items() if k not in ("tape", "ground", "preflight", "agent", "agentSnapshot")},
                "tapeSummary": {"tick": bundle["tape"].get("capturedSimulationTick"),
                                "samples": len(bundle["tape"].get("samples", [])),
                                "measuredSamples": bundle["tape"].get("measuredSamples"),
                                "wheelCount": len(bundle["tape"].get("wheels", [])),
                                "forwardPathStatus": bundle["tape"].get("forwardPathStatus")},
                "groundSummary": None if bundle["ground"] is None else {
                    "tick": bundle["ground"].get("capturedSimulationTick"), "sampleCount": bundle["ground"].get("sampleCount"),
                    "terrainHits": bundle["ground"].get("terrainHits"), "otherHits": bundle["ground"].get("otherHits"),
                    "sampleSetComplete": bundle["ground"].get("sampleSetComplete")},
                "agentSummary": None if bundle.get("agent") is None else {
                    "tick": (bundle.get("agentSnapshot") or {}).get("capturedSimulationTick"),
                    "coreEntityId": bundle["agent"].get("coreEntityId"),
                    "rootGridEntityId": bundle["agent"].get("rootGridEntityId"),
                    "gridCoverageComplete": bundle["agent"].get("gridCoverageComplete"),
                    "blockCoverageComplete": bundle["agent"].get("blockCoverageComplete"),
                    "physicalGridCount": len(bundle["agent"].get("physicalGrids", [])),
                    "blockCount": sum(len(g.get("blocks", [])) for g in bundle["agent"].get("physicalGrids", []))},
                "preflightSummary": {side: None if data is None else {
                    "runId": data.get("run_id"), "summary": data.get("summary"),
                    "checks": [{"name": check.get("name"), "status": check.get("status"), "reason": check.get("reason"), "evidence": check.get("evidence")}
                               for check in data.get("checks", [])]}
                    for side, data in bundle["preflight"].items()},
                "snapshot": str(snapshot_path), "images": images,
                "renderedAtUtc": datetime.now(timezone.utc).isoformat()}
    (args.output_dir / "land-geometry-observatory-v1.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
