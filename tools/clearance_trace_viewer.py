#!/usr/bin/env python3
"""Render evaluator JSON traces without doing collision or clearance math."""
import argparse, html, json, math
from pathlib import Path

def render(trace):
    if trace.get('schema') != 'voidwright.clearance-decision-trace.v1':
        raise ValueError('unsupported clearance trace schema')
    path=trace.get('candidatePath') or []
    executed_path=trace.get('executedPath') or []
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
    executed_projected=[project(p) for p in executed_path]
    xs=[p[0] for p in projected]; zs=[p[1] for p in projected]
    xs += [p[0] for p in executed_projected]; zs += [p[1] for p in executed_projected]
    for o in obstacles:
        b=o.get('bounds')
        if b:
            corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
            pr=[project(c) for c in corners]; xs += [q[0] for q in pr]; zs += [q[1] for q in pr]
    for s in trace.get('segments') or []:
        b=s.get('sweptBounds')
        if b:
            corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
            pr=[project(c) for c in corners]; xs += [q[0] for q in pr]; zs += [q[1] for q in pr]
    lo_x,hi_x=min(xs),max(xs); lo_z,hi_z=min(zs),max(zs)
    sx=760/max(hi_x-lo_x,1); sz=380/max(hi_z-lo_z,1); scale=min(sx,sz)
    def xy(x,z): return (440+(x-(lo_x+hi_x)/2)*scale, 215-(z-(lo_z+hi_z)/2)*scale)
    pp=[xy(x,z) for x,z in projected]
    route=' '.join(('M' if i==0 else 'L')+f'{x:.1f},{y:.1f}' for i,(x,y) in enumerate(pp))
    ep=[xy(x,z) for x,z in executed_projected]
    executed_route=' '.join(('M' if i==0 else 'L')+f'{x:.1f},{y:.1f}' for i,(x,y) in enumerate(ep))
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
    provenance=' · '.join(html.escape(str(trace.get(k))) for k in ('instance','fixtureId') if trace.get(k)) or 'provenance UNKNOWN'
    rows=[]
    for i,s in enumerate(trace.get('segments') or []):
        fmt=lambda v: 'UNKNOWN' if v is None else f'{v:.3f} m'
        station=fmt(s.get('stationStartMeters'))+'–'+fmt(s.get('stationEndMeters'))
        left=s.get('availableLeftMeters'); right=s.get('availableRightMeters')
        available_width=s.get('availableWidthLowerBoundMeters')
        rows.append('<tr><td>'+str(i)+'</td><td>'+station+'</td><td>'+html.escape(str(s.get('profileClass',s.get('status','UNKNOWN'))))+
                    '</td><td>'+fmt(s.get('requiredHalfWidthMeters')*2 if s.get('requiredHalfWidthMeters') is not None else None)+
                    '</td><td>'+fmt(available_width)+
                    '</td><td>'+fmt(s.get('availableLeftMeters'))+'</td><td>'+fmt(s.get('availableRightMeters'))+
                    '</td><td>'+fmt(s.get('leftMarginMeters'))+'</td><td>'+fmt(s.get('rightMarginMeters'))+'</td></tr>')
    if not rows: rows.append('<tr><td colspan="9">UNKNOWN · no evaluator segment records</td></tr>')
    profile='<table><thead><tr><th>Segment</th><th>Station</th><th>Clearance</th><th>Required width</th><th>Available width lower bound</th><th>Available left lower bound</th><th>Available right lower bound</th><th>Left margin</th><th>Right margin</th></tr></thead><tbody>'+''.join(rows)+'</tbody></table>'
    prof=trace.get('lateralWidthProfile') or {}
    measured=[]
    for s in trace.get('segments') or []:
        start=s.get('stationStartMeters'); end=s.get('stationEndMeters')
        available=s.get('availableWidthLowerBoundMeters')
        required=s.get('requiredHalfWidthMeters')
        if all(isinstance(v,(int,float)) and math.isfinite(v) for v in (start,end)):
            measured.append((start,end,available if isinstance(available,(int,float)) and math.isfinite(available) else None,
                             required*2 if isinstance(required,(int,float)) and math.isfinite(required) else None,
                             s.get('status','UNKNOWN'),s.get('profileClass','UNKNOWN')))
    if measured:
        x0,y0,w,h=70,20,760,150
        lo=min(s[0] for s in measured); hi=max(s[1] for s in measured); span=max(hi-lo,1e-9)
        vmax=max([v for s in measured for v in (s[2],s[3]) if isinstance(v,(int,float)) and math.isfinite(v)]+[1.0])
        px=lambda x:x0+(x-lo)/span*w
        py=lambda v:y0+h-(v/vmax)*h
        bands=[]; req=[]; avail=[]
        colors={'TRAVERSABLE':'#3aa675','NARROW':'#e5b84b','BLOCKED':'#e5484d'}
        for a,b,available,required,segment_status,classification in measured:
            x1,x2=px(a),px(b); color=colors.get(classification,colors.get(segment_status,'#78828d'))
            bands.append(f'<rect x="{x1:.1f}" y="{y0}" width="{max(1,x2-x1):.1f}" height="{h}" fill="{color}" opacity=".12"><title>segment {segment_status} / {classification}</title></rect>')
            if required is not None:
                req.append(f'M{ x1:.1f},{py(required):.1f} L{x2:.1f},{py(required):.1f}')
            if available is not None:
                avail.append(f'M{x1:.1f},{py(available):.1f} L{x2:.1f},{py(available):.1f}')
        chart=f'<svg width="880" height="205" viewBox="0 0 880 205">{ "".join(bands)}<path d="{ " ".join(req)}" fill="none" stroke="#f5f5f5" stroke-width="2" stroke-dasharray="6 4"/><path d="{ " ".join(avail)}" fill="none" stroke="#48a9ff" stroke-width="3"/><text x="70" y="195" fill="#ddd">{lo:.2f} m</text><text x="770" y="195" fill="#ddd">{hi:.2f} m</text></svg>'
    else:
        chart='<p>UNKNOWN · no route stations with bounded profile evidence</p>'
    width_profile=f'<p>Profile status: {html.escape(str(prof.get("status","UNKNOWN")))} · {html.escape(str(prof.get("reason","No profile explanation supplied.")))}</p>{chart}<p>Blue: available width lower bound (left + right). Dashed white: required width. Shading follows evaluator segment classification; gray means UNKNOWN.</p>'
    execution_svg=f'<path class="executed" d="{executed_route}"/>' if executed_route else ''
    execution_legend='<p>Blue solid: planned · orange dashed: executed. '+html.escape(str(trace.get('executedPathEvidence','Recorded execution samples; continuity is not guaranteed.')))+'</p>' if executed_route else '<p>Blue: planned route · executed trajectory was not recorded</p>'
    return f'''<!doctype html><meta charset="utf-8"><title>Clearance trace</title><style>body{{background:#111820;color:#eee;font:15px sans-serif;margin:20px}}svg{{background:#18222c;border:1px solid #53606d}}table{{border-collapse:collapse;margin:12px 0;max-width:100%}}th,td{{border:1px solid #53606d;padding:6px;text-align:left}}th{{background:#253441}}.route{{fill:none;stroke:#48a9ff;stroke-width:5}}.executed{{fill:none;stroke:#f59e0b;stroke-width:4;stroke-dasharray:8 5}}.unknown{{fill:#666;opacity:.2}}pre{{white-space:pre-wrap}}</style>
<h2>Evaluator decision: {status}</h2><p>Reason: <code>{reason}</code> · run {html.escape(str(trace.get('runId') or 'UNKNOWN'))} · tick {trace.get('decisionTick')} · {provenance}</p>
<svg width="880" height="430" viewBox="0 0 880 430">{''.join(shapes)}<path class="route" d="{route}"/>{execution_svg}{''.join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="#48a9ff"/>' for x,y in pp)}</svg>{execution_legend}
<h3>Width lower-bound profile by route station</h3>{width_profile}{profile}
<h3>Decision evidence</h3><pre>{html.escape(json.dumps({k:trace.get(k) for k in ('summary','obstacleIdentity','conflictSegment','minimumClearanceLowerBoundMeters','supportVerified','supportCapturedTick','supportConfidence','supportEvidenceSource','unknownRegions','lateralWidthProfile','executedPathEvidence','archiveEvidence','coordinateFrame','units','observationSource','observationTick','sourceBuildHash','sourceArtifactHash','segments')},indent=2))}</pre>'''

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trace',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    trace=json.loads(a.trace.read_text());a.output.write_text(render(trace));print(a.output)
if __name__=='__main__':main()
