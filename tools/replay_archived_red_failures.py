#!/usr/bin/env python3
"""Replay logged Red Truck route-validation failures without inferring geometry."""
import argparse
import hashlib
import html
import json
import math
import re
from pathlib import Path


def field(line, name):
    match = re.search(r"(?:^|[\s;])" + re.escape(name) + r"=([^ ;]+)", line)
    return match.group(1) if match else None


def parse_number(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def parse_counter_group(line, name):
    match = re.search(re.escape(name) + r"\([^)]*\)=([^;]+)", line)
    if not match:
        return {}
    names = re.search(re.escape(name) + r"\(([^)]*)\)=", line).group(1).split(",")
    values = match.group(1).split(",")
    if len(names) != len(values):
        return {}
    output = {}
    for key, value in zip(names, values):
        try:
            output[key] = int(value)
        except ValueError:
            continue
    return output


def parse_height_samples(line):
    match = re.search(r"missingSurfaceHeightCells=(.*?)(?:;wheelbaseMeters=|$)", line)
    if not match:
        return []
    output = []
    for sample in match.group(1).split("|"):
        values = dict(part.split("=", 1) for part in sample.split(";") if "=" in part)
        cell = values.get("cell", "").split(",")
        local = values.get("local", "").split(",")
        if len(cell) != 2 or len(local) != 2:
            continue
        try:
            cell_x, cell_z = int(cell[0]), int(cell[1])
        except ValueError:
            continue
        x, z = parse_number(local[0]), parse_number(local[1])
        if x is None or z is None:
            continue
        output.append({
            "cellX": cell_x, "cellZ": cell_z, "x": x, "z": z,
            "observed": values.get("observed") == "1",
            "obstacle": values.get("obstacle") == "1",
            "heightKnown": values.get("heightKnown") == "1",
            "heightSource": values.get("heightSource", "UNKNOWN"),
            "attempt": values.get("attempt", "UNKNOWN"),
            "surface": values.get("surface", "UNKNOWN"),
        })
    return output


def extract_failures(log_text, operation_id):
    failures = []
    for line_number, line in enumerate(log_text.splitlines(), 1):
        if (field(line, "operation") != operation_id or field(line, "route") != "nopath" or
                field(line, "routeValidation") != "input-invalid"):
            continue
        terrain_match = re.search(r"terrainProbe=(.*?)(?:;missingSurfaceHeightCells=|;wheelbaseMeters=|$)", line)
        terrain = {}
        if terrain_match:
            for part in terrain_match.group(1).split(";"):
                if "=" not in part:
                    continue
                key, value = part.split("=", 1)
                try:
                    terrain[key] = int(value)
                except ValueError:
                    terrain[key] = value
        vehicle = (field(line, "vehicleLocal") or "").split(",")
        target = (field(line, "targetLocal") or "").split(",")
        expanded = field(line, "expanded")
        try:
            expanded = int(expanded)
        except (TypeError, ValueError):
            expanded = None
        failures.append({
            "line": line_number,
            "elapsedTicks": parse_number(field(line, "elapsedTicks")),
            "expanded": expanded,
            "status": field(line, "routeValidation"),
            "vehicle": [parse_number(x) for x in vehicle] if len(vehicle) == 2 else None,
            "target": [parse_number(x) for x in target] if len(target) == 2 else None,
            "edgeReject": parse_counter_group(line, "edgeReject"),
            "footprintReject": parse_counter_group(line, "footprintReject"),
            "terrainProbe": terrain,
            "unknownHeightSamples": parse_height_samples(line),
        })
    return failures


def build_report(log_bytes, receipt, operation_id, source_log="UNKNOWN"):
    log_hash = hashlib.sha256(log_bytes).hexdigest()
    text = log_bytes.decode("utf-8", errors="replace")
    failures = extract_failures(text, operation_id)
    if not failures:
        raise ValueError("no input-invalid route=nopath records found for operation")
    return {
        "schema": "voidwright.archived-red-route-failures.v1",
        "operationId": operation_id,
        "coordinateFrame": "logged planner-local x/z meters; no world transform or gravity-up proof",
        "failures": failures,
        "archive": {
            "sourceLog": source_log,
            "sourceLogSha256": log_hash,
            "sourceLogBytes": len(log_bytes),
            "receiptGameLogSha256": receipt.get("game_log_sha256"),
            "receiptGameLogBytes": receipt.get("game_log_bytes"),
            "receiptHashMatchesArchiveCopy": receipt.get("game_log_sha256") == log_hash,
        },
        "widthProfile": "UNKNOWN: archived route failures contain no evaluator-owned station widths",
        "sweptClearance": "UNKNOWN: planner terrain probes do not measure the vehicle swept volume",
        "wheelSupport": "UNKNOWN: no route-bound wheel-contact evidence was recorded",
    }


def render(report):
    failures = report["failures"]
    samples = [(failure, sample) for failure in failures
               for sample in failure["unknownHeightSamples"]]
    vehicle_positions = [failure["vehicle"] for failure in failures if failure["vehicle"]]
    target_positions = [failure["target"] for failure in failures if failure["target"]]
    coordinates = [(sample["x"], sample["z"]) for _, sample in samples]
    coordinates += [(p[0], p[1]) for p in vehicle_positions + target_positions]
    if not coordinates:
        raise ValueError("failure records have no logged local coordinates")
    lo_x = min(p[0] for p in coordinates) - 4
    hi_x = max(p[0] for p in coordinates) + 4
    lo_z = min(p[1] for p in coordinates) - 4
    hi_z = max(p[1] for p in coordinates) + 4
    scale = min(840 / max(hi_x - lo_x, 1), 560 / max(hi_z - lo_z, 1))
    left, top = 48, 38
    width = max(900, left + (hi_x - lo_x) * scale + 48)
    height = max(620, top + (hi_z - lo_z) * scale + 45)

    def point(x, z):
        return left + (x - lo_x) * scale, top + (hi_z - z) * scale

    markers = []
    for failure, sample in samples:
        x, y = point(sample["x"], sample["z"])
        klass = "known" if sample["heightKnown"] else "unknown"
        title = (f"line {failure['line']}, tick {failure['elapsedTicks']}: cell "
                 f"({sample['cellX']}, {sample['cellZ']}) local ({sample['x']}, {sample['z']}), "
                 f"heightKnown={str(sample['heightKnown']).lower()}, source={sample['heightSource']}")
        markers.append(f'<circle class="{klass}" cx="{x:.1f}" cy="{y:.1f}" r="5"><title>{html.escape(title)}</title></circle>')
    vehicle = vehicle_positions[0] if vehicle_positions else None
    target = target_positions[0] if target_positions else None
    vehicle_mark = ""
    target_mark = ""
    if vehicle:
        x, y = point(*vehicle)
        vehicle_mark = f'<path class="truck" d="M{x-7:.1f},{y-7:.1f}h14v14h-14z"><title>Logged vehicleLocal at failure</title></path>'
    if target:
        x, y = point(*target)
        target_mark = f'<path class="goal" d="M{x:.1f},{y-8:.1f}l8,8 -8,8 -8,-8z"><title>Logged targetLocal</title></path>'

    rows = []
    for failure in failures:
        terrain = failure["terrainProbe"]
        reject = failure["footprintReject"].get("heightUnknown", "UNKNOWN")
        samples_count = len(failure["unknownHeightSamples"])
        rows.append("<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}/{}</td><td>{}</td></tr>".format(
            failure["line"], failure["elapsedTicks"], failure["expanded"], reject,
            terrain.get("surfaceHits", "?"), terrain.get("casts", "?"), samples_count))
    archive = report["archive"]
    hash_note = "matches" if archive["receiptHashMatchesArchiveCopy"] else "DOES NOT MATCH"
    return f'''<!doctype html><meta charset="utf-8"><title>Archived Red Truck route failure diagnostics</title>
<style>body{{background:#111820;color:#eee;font:15px sans-serif;margin:22px}}svg{{background:#18222c;border:1px solid #53606d;max-width:100%}}.unknown{{fill:#d85aff;stroke:#fff;stroke-width:1}}.known{{fill:#56c5a4;stroke:#fff;stroke-width:1}}.truck{{fill:#f05d5e}}.goal{{fill:#e5b84b}}table{{border-collapse:collapse;margin:12px 0}}th,td{{border:1px solid #53606d;padding:6px 10px;text-align:right}}th:first-child,td:first-child{{text-align:left}}.note{{padding:12px;background:#263544;border-left:4px solid #e5b84b}}code{{overflow-wrap:anywhere}}</style>
<h1>Archived Red Truck: route-validation failures</h1>
<p>Operation {html.escape(report['operationId'])} · {len(failures)} matching failure records · {html.escape(report['coordinateFrame'])}</p>
<p class="note">This map plots only explicitly logged terrain-height sample coordinates. Magenta means the captured record said height was unknown; teal means the captured sample said height was known. The log lists only a bounded subset of samples per event. These marks are not obstacle bounds, corridor width, swept clearance, or proof of support.</p>
<svg width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}" role="img" aria-label="Logged local terrain-height samples during archived route failures">
{''.join(markers)}{vehicle_mark}{target_mark}</svg>
<p>Magenta: explicit height-unknown sample · teal: explicit height-known sample · red square: logged vehicleLocal · yellow diamond: logged targetLocal. Axes are the archived planner-local x/z plane.</p>
<h2>Failure timeline</h2><table><thead><tr><th>Log line</th><th>Tick</th><th>Expanded</th><th>Footprint height-unknown rejects</th><th>Surface hits / casts</th><th>Listed height samples</th></tr></thead><tbody>{''.join(rows)}</tbody></table>
<h2>Evidence limits</h2><ul><li>Available width: {html.escape(report['widthProfile'])}</li><li>3D swept clearance: {html.escape(report['sweptClearance'])}</li><li>Wheel support: {html.escape(report['wheelSupport'])}</li></ul>
<p>Source log: <code>{html.escape(archive['sourceLog'])}</code>; SHA-256 {archive['sourceLogSha256']}; {archive['sourceLogBytes']} bytes. Receipt hash {hash_note}: {html.escape(str(archive['receiptGameLogSha256']))}.</p>
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--receipt", type=Path, required=True)
    parser.add_argument("--operation", required=True)
    parser.add_argument("--json-output", type=Path, required=True)
    parser.add_argument("--html-output", type=Path, required=True)
    args = parser.parse_args()
    log_bytes = args.log.read_bytes()
    report = build_report(log_bytes, json.loads(args.receipt.read_text()), args.operation, str(args.log))
    args.json_output.parent.mkdir(parents=True, exist_ok=True)
    args.html_output.parent.mkdir(parents=True, exist_ok=True)
    args.json_output.write_text(json.dumps(report, indent=2) + "\n")
    args.html_output.write_text(render(report))
    print(args.json_output)
    print(args.html_output)


if __name__ == "__main__":
    main()
