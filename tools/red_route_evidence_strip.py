#!/usr/bin/env python3
"""Render a provenance-bound Red Truck route strip from archived planner logs.

This is a visualization only. It does not infer footprint, corridor width,
clearance, support, or a blocked interval from 2D route points or sensor rays.
"""
from __future__ import annotations

import argparse
import hashlib
import html
import json
import math
import re
from pathlib import Path

WAYPOINTS = re.compile(r"routeSketch=([^;]+)")
EVENT = re.compile(r"Voidwright evidence: type=depth-controller operation=([^ ]+).*?routeValidation=([^; ]+);.*?routeSketch=([^;]+);terrainProbe=([^;]+).*?segment=(\d+)")
KV = re.compile(r"([A-Za-z][A-Za-z0-9]*)=([^; ]*)")


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_route(value: str) -> list[tuple[float, float]]:
    points = []
    for pair in value.split("|"):
        x, z = pair.split(",", 1)
        points.append((float(x), float(z)))
    if len(points) < 2:
        raise ValueError("route sketch has fewer than two waypoints")
    return points


def render(source: Path, out: Path, operation: str | None) -> dict:
    raw = source.read_text(errors="replace")
    selected = None
    # Keep the first valid route record, preferring an explicitly requested
    # operation. Every field shown comes from this one evaluator log event.
    for line_no, line in enumerate(raw.splitlines(), 1):
        m = EVENT.search(line)
        if not m or m.group(2) != "valid":
            continue
        if operation and m.group(1) != operation:
            continue
        selected = (line_no, m, line)
        break
    if not selected:
        raise ValueError("no routeValidation=valid planner event found")
    line_no, m, line = selected
    points = parse_route(m.group(3))
    probe = dict(KV.findall(m.group(4)))
    # Coordinates are the planner's recorded local grid coordinates. Distances
    # are reported in grid units because this log line has no bound cell scale.
    stations = [0.0]
    for a, b in zip(points, points[1:]):
        stations.append(stations[-1] + math.dist(a, b))
    trace = {
        "schema": "voidwright.red-route-evidence-strip.v1",
        "source": str(source), "sourceSha256": sha(source), "sourceLine": line_no,
        "operationId": m.group(1), "routeValidation": m.group(2),
        "routeSketchRaw": m.group(3), "coordinateFrame": "planner local grid coordinates; cell scale unavailable",
        "waypoints": [{"index": i, "x": p[0], "z": p[1], "stationGridUnits": stations[i]} for i, p in enumerate(points)],
        "terrainProbe": probe,
        "vehicleSweptFootprint": "UNKNOWN: no evaluator footprint geometry in this record",
        "lateralWidthAndMargins": "UNKNOWN: no route-station width profile in this record",
        "clearanceAndSupport": "UNKNOWN: this planner event does not bind clearance/support evidence to each route station",
        "blockedInterval": "UNKNOWN: no first-offending station/interval is recorded",
        "plannedRoute": "recorded planner route sketch",
        "executedPath": "not shown by this artifact",
    }
    W, H = 1000, 600
    pad = 90
    xs, zs = [p[0] for p in points], [p[1] for p in points]
    spanx, spanz = max(max(xs)-min(xs), 1), max(max(zs)-min(zs), 1)
    scale = min((W-2*pad)/spanx, (H-2*pad)/spanz)
    xy = [(W/2+(x-(min(xs)+max(xs))/2)*scale, H/2-(z-(min(zs)+max(zs))/2)*scale) for x,z in points]
    path = " ".join(("M" if i == 0 else "L") + f" {x:.1f} {y:.1f}" for i,(x,y) in enumerate(xy))
    marks = "".join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="7" fill="#42a5f5"/><text x="{x+10:.1f}" y="{y-9:.1f}">P{i} · s={stations[i]:.1f} grid units</text>' for i,(x,y) in enumerate(xy))
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">
<rect width="100%" height="100%" fill="#101820"/><style>text{{font:14px sans-serif;fill:#e6edf3}}.small{{font-size:12px;fill:#bac7d5}}</style>
<text x="28" y="32" font-size="20">Red Truck · recorded planner route</text>
<text class="small" x="28" y="55">Operation {html.escape(m.group(1))} · source line {line_no} · planner local grid coordinates</text>
<path d="{path}" fill="none" stroke="#42a5f5" stroke-width="5" stroke-linejoin="round"/>{marks}
<rect x="28" y="500" width="944" height="76" rx="8" fill="#342b16" stroke="#e6b94c"/>
<text x="44" y="524">Swept footprint: UNKNOWN · width/margins: UNKNOWN · clearance/support: UNKNOWN</text>
<text x="44" y="548">Blocked interval: UNKNOWN · executed path: not shown · no clearance inferred from this map</text>
<text class="small" x="28" y="585">Terrain probe summary: {html.escape(m.group(4)[:115])}</text></svg>'''
    out.mkdir(parents=True, exist_ok=True)
    (out / "route-strip.svg").write_text(svg)
    (out / "trace.json").write_text(json.dumps(trace, indent=2) + "\n")
    manifest = {"schema":"voidwright.red-route-evidence-manifest.v1", "sourceSha256": trace["sourceSha256"], "traceSha256": sha(out/"trace.json"), "svgSha256": sha(out/"route-strip.svg"), "sourceLine": line_no, "operationId": m.group(1)}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    return manifest


def main() -> None:
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, required=True)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--operation")
    a=p.parse_args()
    print(json.dumps(render(a.source,a.output_dir,a.operation), indent=2))


if __name__ == "__main__":
    main()
