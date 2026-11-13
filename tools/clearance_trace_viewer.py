#!/usr/bin/env python3
"""Render evaluator JSON traces without doing collision or clearance math."""
import argparse, html, json
from pathlib import Path

def render(trace):
    if trace.get('schema') != 'voidwright.clearance-decision-trace.v1':
        raise ValueError('unsupported clearance trace schema')
    path=trace.get('candidatePath') or []
    obstacles=trace.get('observedObstacles') or []
    if not path: raise ValueError('trace has no candidate path')
    xs=[p['x'] for p in path]; zs=[p['z'] for p in path]
    for o in obstacles:
        b=o.get('bounds')
        if b:
            xs += [b['min']['x'],b['max']['x']]; zs += [b['min']['z'],b['max']['z']]
    lo_x,hi_x=min(xs),max(xs); lo_z,hi_z=min(zs),max(zs)
    sx=760/max(hi_x-lo_x,1); sz=480/max(hi_z-lo_z,1); scale=min(sx,sz)
    def xy(x,z): return (440+(x-(lo_x+hi_x)/2)*scale, 330-(z-(lo_z+hi_z)/2)*scale)
    pp=[xy(p['x'],p['z']) for p in path]
    route=' '.join(('M' if i==0 else 'L')+f'{x:.1f},{y:.1f}' for i,(x,y) in enumerate(pp))
    shapes=[]
    for s in trace.get('segments') or []:
        b=s.get('sweptBounds')
        if not b: continue
        x1,y1=xy(b['min']['x'],b['max']['z']); x2,y2=xy(b['max']['x'],b['min']['z'])
        shapes.append(f'<g><title>Evaluator swept bound · segment {s["index"]} · {html.escape(str(s.get("status")))}</title><rect x="{min(x1,x2):.1f}" y="{min(y1,y2):.1f}" width="{abs(x2-x1):.1f}" height="{abs(y2-y1):.1f}" fill="#48a9ff" fill-opacity=".12" stroke="#48a9ff" stroke-dasharray="5 4"/></g>')
    for o in obstacles:
        b=o.get('bounds')
        if not b: continue
        x1,y1=xy(b['min']['x'],b['max']['z']); x2,y2=xy(b['max']['x'],b['min']['z'])
        conflict=trace.get('status')=='BLOCKED' and o.get('identity')==trace.get('obstacleIdentity')
        color='#e5484d' if conflict else '#77808b'
        title=html.escape(str(o.get('identity') or b.get('identity') or 'obstacle'))
        shapes.append(f'<g><title>{title}{" · evaluator conflict" if conflict else " · observed geometry"}</title><rect x="{min(x1,x2):.1f}" y="{min(y1,y2):.1f}" width="{abs(x2-x1):.1f}" height="{abs(y2-y1):.1f}" fill="{color}" fill-opacity=".55" stroke="{color}" stroke-width="2"/></g>')
    status=html.escape(str(trace.get('status','UNKNOWN'))); reason=html.escape(str(trace.get('reasonCode','UNKNOWN')))
    rows=[]; station=0.0
    for i,s in enumerate(trace.get('segments') or []):
        a=s.get('start') or {}; z=s.get('end') or {}
        if i and a and z:
            # Chain distance is display stationing only; no collision math.
            prev=(trace.get('segments') or [])[i-1].get('end') or a
            station += sum((a[k]-prev[k])**2 for k in ('x','y','z'))**0.5
        fmt=lambda v: 'UNKNOWN' if v is None else f'{v:.3f} m'
        rows.append('<tr><td>'+str(i)+'</td><td>'+fmt(station)+'</td><td>'+html.escape(str(s.get('profileClass',s.get('status','UNKNOWN'))))+
                    '</td><td>'+fmt(s.get('requiredHalfWidthMeters')*2 if s.get('requiredHalfWidthMeters') is not None else None)+
                    '</td><td>'+fmt(s.get('availableLeftMeters'))+'</td><td>'+fmt(s.get('availableRightMeters'))+
                    '</td><td>'+fmt(s.get('leftMarginMeters'))+'</td><td>'+fmt(s.get('rightMarginMeters'))+'</td></tr>')
    if not rows: rows.append('<tr><td colspan="8">UNKNOWN · no evaluator segment records</td></tr>')
    profile='<table><thead><tr><th>Segment</th><th>Station</th><th>Evaluator</th><th>Required width</th><th>Available left</th><th>Available right</th><th>Left margin</th><th>Right margin</th></tr></thead><tbody>'+''.join(rows)+'</tbody></table>'
    return f'''<!doctype html><meta charset="utf-8"><title>Clearance trace</title><style>body{{background:#111820;color:#eee;font:15px sans-serif;margin:20px}}svg{{background:#18222c;border:1px solid #53606d}}.route{{fill:none;stroke:#48a9ff;stroke-width:5}}.unknown{{fill:#666;opacity:.2}}pre{{white-space:pre-wrap}}</style>
<h2>Evaluator decision: {status}</h2><p>Reason: <code>{reason}</code> · run {html.escape(str(trace.get('runId') or 'UNKNOWN'))} · tick {trace.get('decisionTick')}</p>
<svg width="880" height="430" viewBox="0 0 880 430">{''.join(shapes)}<path class="route" d="{route}"/>{''.join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="#48a9ff"/>' for x,y in pp)}</svg>
<h3>Width profile by route station</h3>{profile}
<h3>Decision evidence</h3><pre>{html.escape(json.dumps({k:trace.get(k) for k in ('summary','obstacleIdentity','conflictSegment','minimumClearanceLowerBoundMeters','supportVerified','supportCapturedTick','supportConfidence','supportEvidenceSource','unknownRegions','lateralWidthProfile','coordinateFrame','units','observationSource','observationTick','sourceBuildHash','sourceArtifactHash')},indent=2))}</pre>'''

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trace',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    trace=json.loads(a.trace.read_text());a.output.write_text(render(trace));print(a.output)
if __name__=='__main__':main()
