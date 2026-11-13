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
    up=trace.get('gravityUp') or {'x':0,'y':1,'z':0}
    if trace.get('gravityUpKnown'):
        norm=sum(up[k]*up[k] for k in ('x','y','z'))**0.5
        if norm <= 1e-9: raise ValueError('invalid gravity-up projection axis')
        up={k:up[k]/norm for k in ('x','y','z')}
    else: up={'x':0,'y':1,'z':0}
    ref={'x':1,'y':0,'z':0} if abs(up['x']) < .9 else {'x':0,'y':0,'z':1}
    cross=lambda a,b:{'x':a['y']*b['z']-a['z']*b['y'],'y':a['z']*b['x']-a['x']*b['z'],'z':a['x']*b['y']-a['y']*b['x']}
    right=cross(ref,up); rn=sum(right[k]*right[k] for k in ('x','y','z'))**0.5; right={k:right[k]/rn for k in right}
    forward=cross(up,right)
    project=lambda p:(sum(p[k]*right[k] for k in right),sum(p[k]*forward[k] for k in forward))
    projected=[project(p) for p in path]
    xs=[p[0] for p in projected]; zs=[p[1] for p in projected]
    for o in obstacles:
        b=o.get('bounds')
        if b:
            corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
            pr=[project(c) for c in corners]; xs += [q[0] for q in pr]; zs += [q[1] for q in pr]
    lo_x,hi_x=min(xs),max(xs); lo_z,hi_z=min(zs),max(zs)
    sx=760/max(hi_x-lo_x,1); sz=480/max(hi_z-lo_z,1); scale=min(sx,sz)
    def xy(x,z): return (440+(x-(lo_x+hi_x)/2)*scale, 330-(z-(lo_z+hi_z)/2)*scale)
    pp=[xy(x,z) for x,z in projected]
    route=' '.join(('M' if i==0 else 'L')+f'{x:.1f},{y:.1f}' for i,(x,y) in enumerate(pp))
    shapes=[]
    for s in trace.get('segments') or []:
        b=s.get('sweptBounds')
        if not b: continue
        corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
        pr=[xy(*project(c)) for c in corners]; px=[q[0] for q in pr]; py=[q[1] for q in pr]; x1,y1=min(px),min(py);x2,y2=max(px),max(py)
        shapes.append(f'<g><title>Evaluator swept bound · segment {s["index"]} · {html.escape(str(s.get("status")))}</title><rect x="{min(x1,x2):.1f}" y="{min(y1,y2):.1f}" width="{abs(x2-x1):.1f}" height="{abs(y2-y1):.1f}" fill="#48a9ff" fill-opacity=".12" stroke="#48a9ff" stroke-dasharray="5 4"/></g>')
    for o in obstacles:
        b=o.get('bounds')
        if not b: continue
        corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
        pr=[xy(*project(c)) for c in corners]; px=[q[0] for q in pr]; py=[q[1] for q in pr]; x1,y1=min(px),min(py);x2,y2=max(px),max(py)
        conflict=trace.get('status')=='BLOCKED' and o.get('identity')==trace.get('obstacleIdentity')
        color='#e5484d' if conflict else '#77808b'
        title=html.escape(str(o.get('identity') or b.get('identity') or 'obstacle'))
        shapes.append(f'<g><title>{title}{" · evaluator conflict" if conflict else " · observed geometry"}</title><rect x="{min(x1,x2):.1f}" y="{min(y1,y2):.1f}" width="{abs(x2-x1):.1f}" height="{abs(y2-y1):.1f}" fill="{color}" fill-opacity=".55" stroke="{color}" stroke-width="2"/></g>')
    status=html.escape(str(trace.get('status','UNKNOWN'))); reason=html.escape(str(trace.get('reasonCode','UNKNOWN')))
    rows=[]
    for i,s in enumerate(trace.get('segments') or []):
        fmt=lambda v: 'UNKNOWN' if v is None else f'{v:.3f} m'
        station=fmt(s.get('stationStartMeters'))+'–'+fmt(s.get('stationEndMeters'))
        rows.append('<tr><td>'+str(i)+'</td><td>'+station+'</td><td>'+html.escape(str(s.get('profileClass',s.get('status','UNKNOWN'))))+
                    '</td><td>'+fmt(s.get('requiredHalfWidthMeters')*2 if s.get('requiredHalfWidthMeters') is not None else None)+
                    '</td><td>'+fmt(s.get('availableLeftMeters'))+'</td><td>'+fmt(s.get('availableRightMeters'))+
                    '</td><td>'+fmt(s.get('leftMarginMeters'))+'</td><td>'+fmt(s.get('rightMarginMeters'))+'</td></tr>')
    if not rows: rows.append('<tr><td colspan="8">UNKNOWN · no evaluator segment records</td></tr>')
    profile='<table><thead><tr><th>Segment</th><th>Station</th><th>Evaluator</th><th>Required width</th><th>Available left</th><th>Available right</th><th>Left margin</th><th>Right margin</th></tr></thead><tbody>'+''.join(rows)+'</tbody></table>'
    return f'''<!doctype html><meta charset="utf-8"><title>Clearance trace</title><style>body{{background:#111820;color:#eee;font:15px sans-serif;margin:20px}}svg{{background:#18222c;border:1px solid #53606d}}.route{{fill:none;stroke:#48a9ff;stroke-width:5}}.unknown{{fill:#666;opacity:.2}}pre{{white-space:pre-wrap}}</style>
<h2>Evaluator decision: {status}</h2><p>Reason: <code>{reason}</code> · run {html.escape(str(trace.get('runId') or 'UNKNOWN'))} · tick {trace.get('decisionTick')}</p>
<svg width="880" height="430" viewBox="0 0 880 430">{''.join(shapes)}<path class="route" d="{route}"/>{''.join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="#48a9ff"/>' for x,y in pp)}</svg>
<h3>Width profile by route station</h3>{profile}
<h3>Decision evidence</h3><pre>{html.escape(json.dumps({k:trace.get(k) for k in ('summary','obstacleIdentity','conflictSegment','minimumClearanceLowerBoundMeters','supportVerified','supportCapturedTick','supportConfidence','supportEvidenceSource','unknownRegions','lateralWidthProfile','coordinateFrame','units','observationSource','observationTick','sourceBuildHash','sourceArtifactHash','segments')},indent=2))}</pre>'''

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trace',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    trace=json.loads(a.trace.read_text());a.output.write_text(render(trace));print(a.output)
if __name__=='__main__':main()
