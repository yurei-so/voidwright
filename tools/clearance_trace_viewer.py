#!/usr/bin/env python3
"""Render evaluator JSON traces without doing collision or clearance math."""
import argparse, html, json, math
from pathlib import Path

try:
    from .planner_route_transform import verify_planner_pose_transform
except ImportError:
    from planner_route_transform import verify_planner_pose_transform

LOG_MARKER = 'type=land-clearance-decision data='
ROUTE_INPUT_MARKER = 'type=land-route-search-input data='
GLOBAL_ROUTE_MARKER = 'type=land-global-route '
GLOBAL_ROUTE_POSE_MARKER = 'type=land-global-route-pose '

def _log_fields(text):
    fields = {}
    for token in text.split():
        if '=' in token:
            key, value = token.split('=', 1)
            fields[key] = value
    return fields

def _world_point(text):
    try:
        values = [float(value) for value in text.split(',')]
    except (AttributeError, ValueError):
        return None
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        return None
    return {'x': values[0], 'y': values[1], 'z': values[2]}

def _attach_global_plan_context(trace, route_results, route_poses, route_inputs):
    plan_id = trace.get('globalPlannerPlanId')
    if not plan_id or str(plan_id).startswith('UNKNOWN:'):
        return
    result = route_results.get(plan_id)
    pose_candidates = route_poses.get(plan_id, [])
    input_id = result.get('inputId') if result else None
    planner_input = route_inputs.get(input_id) if input_id else None
    run_matches = bool(result and result.get('run') == trace.get('runId'))
    input_matches = bool(result and trace.get('globalPlannerInputId') == input_id)
    snapshot_matches = bool(planner_input and planner_input.get('runId') == trace.get('runId') and
                            planner_input.get('mapSnapshotId') == trace.get('globalPlannerMapSnapshotId'))
    grid_matches = bool(result and planner_input and
                        str(result.get('grid')) == str(planner_input.get('gridId')) and
                        str(result.get('grid')) == str(trace.get('gridId')))
    transform_known = trace.get('gravityUpKnown') is True
    try:
        expected = int(result.get('waypoints', '')) if result else None
    except (TypeError, ValueError):
        expected = None
    poses_by_index = {}
    duplicate_indices = set()
    pose_sequence_issue = False
    for item in pose_candidates:
        if (item.get('run') != (result.get('run') if result else None) or
                str(item.get('grid')) != str(result.get('grid') if result else None)):
            continue
        try:
            index = int(item.get('index', ''))
            x, z = float(item['x']), float(item['z'])
        except (KeyError, TypeError, ValueError):
            pose_sequence_issue = True
            continue
        if index < 0 or not math.isfinite(x) or not math.isfinite(z):
            pose_sequence_issue = True
            continue
        if index in duplicate_indices:
            pose_sequence_issue = True
            continue
        if index in poses_by_index:
            duplicate_indices.add(index)
            del poses_by_index[index]
            pose_sequence_issue = True
            continue
        poses_by_index[index] = item
    ordered_items = [poses_by_index[index] for index in sorted(poses_by_index)]
    transform = verify_planner_pose_transform(planner_input or {}, ordered_items)
    pose_indices = sorted(poses_by_index)
    poses = []
    for item in ordered_items:
        world = _world_point(item.get('world'))
        if world is None:
            pose_sequence_issue = True
            continue
        poses.append({'index': int(item['index']), 'world': world})
    pose_complete = bool(result and result.get('status') == 'found' and expected is not None and
                         expected > 0 and not pose_sequence_issue and
                         pose_indices == list(range(expected)) and len(poses) == expected)
    transform_matches = transform.get('status') == 'MATCH'
    binding_matches = run_matches and input_matches and snapshot_matches and grid_matches and transform_known
    complete = bool(binding_matches and pose_complete and transform_matches)
    captured_pose_count = len(poses)
    if not binding_matches or not complete:
        poses = []
    trace['globalPlannerRoute'] = {
        'planId': plan_id,
        'inputId': trace.get('globalPlannerInputId'),
        'mapSnapshotId': trace.get('globalPlannerMapSnapshotId'),
        'relation': trace.get('globalPlannerRelation', 'UNKNOWN'),
        'runMatches': run_matches,
        'inputMatches': input_matches,
        'mapSnapshotMatches': snapshot_matches,
        'gridMatches': grid_matches,
        'projectionKnown': transform_known,
        'bindingMatches': binding_matches,
        'poseSequenceComplete': pose_complete,
        'worldTransform': transform,
        'worldTransformMatches': transform_matches,
        'status': result.get('status', 'UNKNOWN') if result else 'UNKNOWN',
        'reason': result.get('reason', 'UNKNOWN') if result else 'UNKNOWN',
        'targetWorld': _world_point(result.get('targetWorld')) if result else None,
        'candidateAlignmentStatus': trace.get('globalPlannerCandidateAlignmentStatus', 'UNKNOWN'),
        'candidateAlignmentReason': trace.get('globalPlannerCandidateAlignmentReason', 'UNKNOWN: no alignment diagnostic'),
        'candidateHeadingDeltaRadians': trace.get('globalPlannerCandidateHeadingDeltaRadians'),
        'nextWaypointIndex': trace.get('globalPlannerNextWaypointIndex', -1),
        'nextWaypointWorld': trace.get('globalPlannerNextWaypointWorld'),
        'poseCountExpected': expected,
        'poseCountCaptured': captured_pose_count,
        'complete': complete,
        'worldPath': [pose['world'] for pose in poses],
    }

def display_class(trace, segment):
    """Classify this station only from evaluator status and required support proof."""
    status = str(segment.get('status', 'UNKNOWN')).upper()
    if status == 'BLOCKED':
        return 'BLOCKED'
    if status != 'TRAVERSABLE' or not trace.get('supportVerified', False):
        return 'UNKNOWN'
    profile = str(segment.get('profileClass', 'UNKNOWN')).upper()
    if profile == 'NARROW':
        return 'NARROW'
    if profile == 'TRAVERSABLE':
        return 'TRAVERSABLE'
    return 'UNKNOWN'

def read_trace(path, decision_id=None):
    """Read one evaluator trace JSON document or select a record from a game log."""
    text = Path(path).read_text(encoding='utf-8')
    stripped = text.lstrip()
    if stripped.startswith('{'):
        trace = json.loads(text)
        if decision_id and trace.get('decisionId') != decision_id:
            raise ValueError(f"decision id {decision_id!r} does not match trace")
        return trace

    records = []
    route_inputs = {}
    route_results = {}
    route_poses = {}
    for line_number, line in enumerate(text.splitlines(), 1):
        input_marker = line.find(ROUTE_INPUT_MARKER)
        if input_marker >= 0:
            try:
                planner_input = json.loads(line[input_marker + len(ROUTE_INPUT_MARKER):].strip())
            except json.JSONDecodeError:
                planner_input = None
            if planner_input and planner_input.get('recordType') == 'header' and planner_input.get('inputId'):
                route_inputs[planner_input['inputId']] = planner_input
        route_marker = line.find(GLOBAL_ROUTE_MARKER)
        if route_marker >= 0:
            fields = _log_fields(line[route_marker + len(GLOBAL_ROUTE_MARKER):])
            if fields.get('planId'):
                route_results[fields['planId']] = fields
        pose_marker = line.find(GLOBAL_ROUTE_POSE_MARKER)
        if pose_marker >= 0:
            fields = _log_fields(line[pose_marker + len(GLOBAL_ROUTE_POSE_MARKER):])
            if fields.get('planId') and fields.get('index') is not None:
                try:
                    index = int(fields['index'])
                except ValueError:
                    index = -1
                if index >= 0:
                    route_poses.setdefault(fields['planId'], []).append(fields)
        marker = line.find(LOG_MARKER)
        if marker < 0:
            continue
        payload = line[marker + len(LOG_MARKER):].strip()
        try:
            record = json.loads(payload)
        except json.JSONDecodeError as exc:
            raise ValueError(f"invalid clearance trace JSON on log line {line_number}: {exc}") from exc
        if record.get('schema') != 'voidwright.clearance-decision-trace.v1':
            raise ValueError(f"unsupported clearance trace schema on log line {line_number}")
        records.append(record)

    if decision_id is not None:
        matches = [record for record in records if record.get('decisionId') == decision_id]
        if not matches:
            raise ValueError(f"decision id {decision_id!r} was not found in {path}")
        trace = matches[-1]
    elif records:
        trace = records[-1]
    else:
        raise ValueError(f"no {LOG_MARKER.strip()} records found in {path}")
    _attach_global_plan_context(trace, route_results, route_poses, route_inputs)
    return trace

def render(trace):
    if trace.get('schema') != 'voidwright.clearance-decision-trace.v1':
        raise ValueError('unsupported clearance trace schema')
    path=trace.get('candidatePath') or []
    executed_path=trace.get('executedPath') or []
    global_plan=trace.get('globalPlannerRoute') or {}
    global_plan_world_path=global_plan.get('worldPath') or []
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
    global_plan_projected=[project(p) for p in global_plan_world_path]
    xs=[p[0] for p in projected]; zs=[p[1] for p in projected]
    xs += [p[0] for p in executed_projected]; zs += [p[1] for p in executed_projected]
    xs += [p[0] for p in global_plan_projected]; zs += [p[1] for p in global_plan_projected]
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
    gpp=[xy(x,z) for x,z in global_plan_projected]
    planner_route=' '.join(('M' if i==0 else 'L')+f'{x:.1f},{y:.1f}' for i,(x,y) in enumerate(gpp))
    route_segments=[]
    route_colors={'TRAVERSABLE':'#3aa675','NARROW':'#e5b84b','BLOCKED':'#e5484d','UNKNOWN':'#89919a'}
    for index,segment in enumerate(trace.get('segments') or []):
        start=segment.get('start'); end=segment.get('end')
        if not start or not end: continue
        x1,y1=xy(*project(start)); x2,y2=xy(*project(end))
        classification=display_class(trace,segment)
        dash=' stroke-dasharray="4 4"' if classification=='UNKNOWN' else ''
        title=html.escape(f"station {segment.get('stationStartMeters')}–{segment.get('stationEndMeters')} m · {classification} · {segment.get('obstacleIdentity') or 'no named obstacle'}")
        segment_index=segment.get('index', index)
        label=html.escape(f"Inspect segment {segment_index} at {segment.get('stationStartMeters')} to {segment.get('stationEndMeters')} m · {classification}")
        route_segments.append(f'<g class="inspect-target" data-inspect-kind="station" data-index="{segment_index}" data-clearance-class="{classification}" tabindex="0" role="button" aria-label="{label}"><title>{title}</title><line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{route_colors[classification]}" stroke-width="8" stroke-linecap="round"{dash}/></g>')
    shapes=[]
    for s in trace.get('segments') or []:
        b=s.get('sweptBounds')
        if not b: continue
        corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
        pr=[xy(*project(c)) for c in corners]; px=[q[0] for q in pr]; py=[q[1] for q in pr]; x1,y1=min(px),min(py);x2,y2=max(px),max(py)
        shapes.append(f'<g class="inspect-target" data-inspect-kind="station" data-index="{s.get("index", 0)}" tabindex="0" role="button" aria-label="Inspect evaluator swept bound for segment {s.get("index")}"><title>Evaluator swept bound · segment {s["index"]} · {html.escape(str(s.get("status")))}</title><rect x="{min(x1,x2):.1f}" y="{min(y1,y2):.1f}" width="{abs(x2-x1):.1f}" height="{abs(y2-y1):.1f}" fill="#48a9ff" fill-opacity=".12" stroke="#48a9ff" stroke-dasharray="5 4"/></g>')
    for obstacle_index,o in enumerate(obstacles):
        b=o.get('bounds')
        if not b: continue
        corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
        pr=[xy(*project(c)) for c in corners]; px=[q[0] for q in pr]; py=[q[1] for q in pr]; x1,y1=min(px),min(py);x2,y2=max(px),max(py)
        conflict=trace.get('status')=='BLOCKED' and o.get('identity')==trace.get('obstacleIdentity')
        color='#e5484d' if conflict else '#77808b'
        title=html.escape(str(o.get('identity') or b.get('identity') or 'obstacle'))
        relation="evaluator conflict" if conflict else "observed geometry"
        shapes.append(f'<g class="inspect-target" data-inspect-kind="obstacle" data-index="{obstacle_index}" tabindex="0" role="button" aria-label="Inspect obstacle {title}, {relation}"><title>{title} · {relation}</title><rect x="{min(x1,x2):.1f}" y="{min(y1,y2):.1f}" width="{abs(x2-x1):.1f}" height="{abs(y2-y1):.1f}" fill="{color}" fill-opacity=".55" stroke="{color}" stroke-width="2"/></g>')
    conflict_is_in_observation=any(o.get('identity')==trace.get('obstacleIdentity') for o in obstacles)
    if trace.get('obstacleIdentity') and not conflict_is_in_observation:
        for segment in trace.get('segments') or []:
            b=segment.get('obstacleBounds')
            if segment.get('obstacleIdentity')!=trace.get('obstacleIdentity') or not b: continue
            corners=[{'x':x,'y':y,'z':z} for x in (b['min']['x'],b['max']['x']) for y in (b['min']['y'],b['max']['y']) for z in (b['min']['z'],b['max']['z'])]
            pr=[xy(*project(c)) for c in corners]; px=[q[0] for q in pr]; py=[q[1] for q in pr]
            title=html.escape(str(trace.get('obstacleIdentity'))+' · evaluator conflict geometry retained on blocked station')
            shapes.append(f'<g class="inspect-target" data-inspect-kind="blocked-obstacle" data-index="0" tabindex="0" role="button" aria-label="Inspect retained evaluator conflict geometry"><title>{title}</title><rect x="{min(px):.1f}" y="{min(py):.1f}" width="{max(px)-min(px):.1f}" height="{max(py)-min(py):.1f}" fill="#e5484d" fill-opacity=".55" stroke="#e5484d" stroke-width="2"/></g>')
            break
    status=html.escape(str(trace.get('status','UNKNOWN'))); reason=html.escape(str(trace.get('reasonCode','UNKNOWN')))
    provenance=' · '.join(html.escape(str(trace.get(k))) for k in ('instance','fixtureId') if trace.get(k)) or 'provenance UNKNOWN'
    rows=[]
    for i,s in enumerate(trace.get('segments') or []):
        fmt=lambda v: f'{v:.3f} m' if isinstance(v,(int,float)) and math.isfinite(v) else 'UNKNOWN'
        station=fmt(s.get('stationStartMeters'))+'–'+fmt(s.get('stationEndMeters'))
        left=s.get('availableLeftMeters'); right=s.get('availableRightMeters')
        available_width=s.get('availableWidthLowerBoundMeters')
        rows.append('<tr class="inspect-target station-row" data-inspect-kind="station" data-index="'+str(s.get('index',i))+'" data-clearance-class="'+display_class(trace,s)+'" tabindex="0" role="button" aria-label="Inspect segment '+str(s.get('index',i))+' at '+html.escape(station)+'"><td>'+str(s.get('index',i))+'</td><td>'+station+'</td><td>'+display_class(trace,s)+
                    '</td><td>'+fmt(s.get('requiredHalfWidthMeters')*2 if s.get('requiredHalfWidthMeters') is not None else None)+
                    '</td><td>'+fmt(available_width)+
                    '</td><td>'+fmt(s.get('availableLeftMeters'))+'</td><td>'+fmt(s.get('availableRightMeters'))+
                    '</td><td>'+fmt(s.get('leftMarginMeters'))+'</td><td>'+fmt(s.get('rightMarginMeters'))+
                    '</td><td>'+fmt(s.get('centerlineToObstacleDistanceMeters'))+
                    '</td><td>'+fmt(s.get('centerlineToEnvelopeClearanceMeters'))+'</td></tr>')
    if not rows: rows.append('<tr><td colspan="11">UNKNOWN · no evaluator segment records</td></tr>')
    profile='<table><thead><tr><th>Segment</th><th>Station</th><th>Clearance</th><th>Required width</th><th>Available width lower bound</th><th>Available left lower bound</th><th>Available right lower bound</th><th>Left margin</th><th>Right margin</th><th>Centerline to obstacle</th><th>Centerline envelope margin</th></tr></thead><tbody>'+''.join(rows)+'</tbody></table>'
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
            visible_class=display_class(trace,{'status':segment_status,'profileClass':classification})
            x1,x2=px(a),px(b); color=colors.get(visible_class,'#78828d')
            bands.append(f'<rect x="{x1:.1f}" y="{y0}" width="{max(1,x2-x1):.1f}" height="{h}" fill="{color}" opacity=".12"><title>segment {segment_status} / {classification}</title></rect>')
            if required is not None:
                req.append(f'M{ x1:.1f},{py(required):.1f} L{x2:.1f},{py(required):.1f}')
            if available is not None:
                avail.append(f'M{x1:.1f},{py(available):.1f} L{x2:.1f},{py(available):.1f}')
        chart=f'<svg width="880" height="205" viewBox="0 0 880 205">{ "".join(bands)}<path d="{ " ".join(req)}" fill="none" stroke="#f5f5f5" stroke-width="2" stroke-dasharray="6 4"/><path d="{ " ".join(avail)}" fill="none" stroke="#48a9ff" stroke-width="3"/><text x="70" y="195" fill="#ddd">{lo:.2f} m</text><text x="770" y="195" fill="#ddd">{hi:.2f} m</text></svg>'
    else:
        chart='<p>UNKNOWN · no route stations with bounded profile evidence</p>'
    width_profile=f'<p>Profile status: {html.escape(str(prof.get("status","UNKNOWN")))} · {html.escape(str(prof.get("reason","No profile explanation supplied.")))}</p>{chart}<p>Blue: available width lower bound (left + right). Dashed white: required width. Shading follows evaluator segment classification; gray means UNKNOWN.</p>'
    execution_svg=f'<path class="planner-route" d="{planner_route}"/>' if planner_route else ''
    if executed_route: execution_svg += f'<path class="executed" d="{executed_route}"/>'
    plan_status = html.escape(str(global_plan.get('status', 'UNKNOWN')))
    if global_plan.get('complete'):
        planner_note = (f'Global planner route: {plan_status}, all {global_plan.get("poseCountExpected")} recorded waypoints present. '
                        'This is planner-belief context only; target equivalence and full-route evaluator coverage remain UNKNOWN.')
    elif global_plan.get('worldPath'):
        planner_note = (f'Global planner route: {plan_status}, showing {global_plan.get("poseCountCaptured")} captured waypoints; '
                        'the pose record is incomplete. Clearance remains governed only by the evaluator decision.')
    elif trace.get('globalPlannerPlanId') and not str(trace.get('globalPlannerPlanId')).startswith('UNKNOWN:'):
        planner_note = f'Global planner route: {plan_status}; no complete waypoint path with a verified same-run projection was available.'
    else:
        planner_note = 'Global planner route: UNKNOWN; this decision has no linked same-run plan context.'
    world_transform = global_plan.get('worldTransform') or {}
    if global_plan.get('complete'):
        planner_note += (f' World transform {world_transform.get("status", "UNKNOWN")} '
                         f'({world_transform.get("matched", 0)}/{global_plan.get("poseCountExpected")} poses; '
                         f'axis basis {world_transform.get("basisStatus", "UNKNOWN")}; '
                         f'tolerance {world_transform.get("toleranceMeters", "UNKNOWN")} m).')
    elif global_plan and world_transform.get('status') == 'MISMATCH':
        planner_note = ('Global planner path withheld: world transform MISMATCH; '
                        f'{world_transform.get("matched", 0)} pose transforms matched within '
                        f'{world_transform.get("toleranceMeters", "UNKNOWN")} m.')
    elif global_plan and not global_plan.get('gridMatches'):
        planner_note = 'Global planner path withheld: planner grid does not match the evaluator trace grid.'
    if global_plan.get('bindingMatches'):
        alignment_status = html.escape(str(global_plan.get('candidateAlignmentStatus', 'UNKNOWN')))
        alignment_reason = html.escape(str(global_plan.get('candidateAlignmentReason', 'UNKNOWN: no alignment diagnostic')))
        try:
            delta = float(global_plan.get('candidateHeadingDeltaRadians'))
        except (TypeError, ValueError):
            delta = float('nan')
        if math.isfinite(delta):
            alignment_note = (f'Immediate planner-waypoint/candidate alignment: {alignment_status} '
                              f'({math.degrees(delta):.1f}°); {alignment_reason}. This is directional context, '
                              'not a clearance or permission result.')
        else:
            alignment_note = (f'Immediate planner-waypoint/candidate alignment: {alignment_status}; '
                              f'{alignment_reason}. This is directional context, not a clearance or permission result.')
    else:
        alignment_note = ('Immediate planner-waypoint/candidate alignment: UNKNOWN because exact same-run '
                          'planner bindings are not verified.')
    execution_legend=('<p>Green: evaluator-clear with support verified · yellow: narrow · red: evaluator blocked · gray dashed: UNKNOWN · '
                      'cyan dashed: global planner route (planner belief only) · orange dashed: executed. '+
                      html.escape(str(trace.get('executedPathEvidence','Executed trajectory was not recorded.'))) + '</p><p>' +
                      html.escape(planner_note) + '</p><p>' + alignment_note + '</p>')
    trace_script=json.dumps(trace,ensure_ascii=True).replace('<','\\u003c')
    inspector='''<section id="decision-inspector" aria-live="polite"><h3>Decision inspector</h3><p>Choose a route station or obstacle on the map or in the station table.</p><pre id="decision-inspector-data">No station selected.</pre></section>
<script type="application/json" id="evaluator-trace-data">'''+trace_script+'''</script>
<script>(function(){
const trace=JSON.parse(document.getElementById('evaluator-trace-data').textContent);
const output=document.getElementById('decision-inspector-data');
function inspect(target){
  const kind=target.dataset.inspectKind, index=Number(target.dataset.index||0);
  let station=null, obstacle=null;
  if(kind==='station') station=(trace.segments||[]).find(s=>Number(s.index)===index)||(trace.segments||[])[index]||null;
  if(kind==='obstacle') obstacle=(trace.observedObstacles||[])[index]||null;
  if(kind==='blocked-obstacle'){
    const matching=(trace.segments||[]).find(s=>s.obstacleIdentity===trace.obstacleIdentity&&s.obstacleBounds);
    obstacle=matching?{identity:matching.obstacleIdentity,bounds:matching.obstacleBounds,source:'retained on blocked evaluator station'}:null;
    station=matching||null;
  }
  if(obstacle&& !station) station=(trace.segments||[]).find(s=>s.obstacleIdentity===obstacle.identity)||null;
  const result={
    selected:kind==='station'?'evaluator route station':'evaluator obstacle geometry',
    evidenceType:'Authoritative VehicleAwareClearancePolicy evaluator decision',
    plannerBeliefRelationship:'This view renders the independent evaluator record. Planner occupancy belief is a separate evidence source and does not establish clearance.',
    decision:{runId:trace.runId,routeId:trace.routeId,decisionId:trace.decisionId,status:trace.status,reasonCode:trace.reasonCode,summary:trace.summary,decisionTick:trace.decisionTick,observationTick:trace.observationTick,observationAgeTicks:trace.observationAgeTicks??'UNKNOWN: age not recorded',maximumObservationAgeTicks:trace.maximumObservationAgeTicks??'UNKNOWN: limit not recorded',coordinateFrame:trace.coordinateFrame,units:trace.units,globalPlannerPlanId:trace.globalPlannerPlanId??'UNKNOWN',globalPlannerInputId:trace.globalPlannerInputId??'UNKNOWN',globalPlannerMapSnapshotId:trace.globalPlannerMapSnapshotId??'UNKNOWN',globalPlannerStatus:trace.globalPlannerStatus??'UNKNOWN',globalPlannerRelation:trace.globalPlannerRelation??'UNKNOWN',globalPlannerCandidateAlignmentStatus:trace.globalPlannerCandidateAlignmentStatus??'UNKNOWN',globalPlannerCandidateAlignmentReason:trace.globalPlannerCandidateAlignmentReason??'UNKNOWN',globalPlannerCandidateHeadingDeltaRadians:trace.globalPlannerCandidateHeadingDeltaRadians??'UNKNOWN',globalPlannerNextWaypointIndex:trace.globalPlannerNextWaypointIndex??'UNKNOWN',globalPlannerNextWaypointWorld:trace.globalPlannerNextWaypointWorld??null,globalPlannerRoute:trace.globalPlannerRoute??null},
    station:station,
    obstacle:obstacle,
    envelope:{known:trace.envelopeKnown,version:trace.envelopeVersion,referenceEntityId:trace.envelopeReferenceEntityId,vehicleBoundingRadiusMeters:trace.vehicleBoundingRadiusMeters,collisionMarginMeters:trace.collisionMarginMeters,assemblyInventoryComplete:trace.envelopeAssemblyInventoryComplete,wheelCollisionExtentBounded:trace.envelopeWheelCollisionExtentBounded,articulationAndSuspensionBounded:trace.envelopeArticulationAndSuspensionBounded},
    evaluatorGateInputs:{maximumStartPoseErrorMeters:trace.maximumStartPoseErrorMeters??'UNKNOWN: limit not recorded',trajectoryReferenceEntityId:trace.trajectoryReferenceEntityId??null,trajectoryDeviationBoundKnown:trace.trajectoryDeviationBoundKnown??false,trajectoryMaximumDeviationMeters:trace.trajectoryMaximumDeviationMeters??null,stoppingDistanceBoundKnown:trace.stoppingDistanceBoundKnown??false,trajectoryStoppingDistanceMeters:trace.trajectoryStoppingDistanceMeters??null,observationVehicleReferenceEntityId:trace.observationVehicleReferenceEntityId??null,observationVehicleReferencePositionKnown:trace.observationVehicleReferencePositionKnown??false,observationVehicleReferencePosition:trace.observationVehicleReferencePosition??null},
    support:{status:trace.wheelSupportStatus,reason:trace.wheelSupportReason,verified:trace.supportVerified,capturedTick:trace.supportCapturedTick,evidenceSource:trace.supportEvidenceSource,confidence:trace.supportConfidence},
    source:{observationSource:trace.observationSource,sourceBuildHash:trace.sourceBuildHash,sourceArtifactHash:trace.sourceArtifactHash,archiveEvidence:trace.archiveEvidence},
    unknownRegions:trace.unknownRegions
  };
  output.textContent=JSON.stringify(result,null,2);
}
document.querySelectorAll('[data-inspect-kind]').forEach(target=>{
  target.addEventListener('click',()=>inspect(target));
  target.addEventListener('keydown',event=>{if(event.key==='Enter'||event.key===' '){event.preventDefault();inspect(target);}});
});
})();</script>'''
    return f'''<!doctype html><meta charset="utf-8"><title>Clearance trace</title><style>body{{background:#111820;color:#eee;font:15px sans-serif;margin:20px}}svg{{background:#18222c;border:1px solid #53606d}}table{{border-collapse:collapse;margin:12px 0;max-width:100%}}th,td{{border:1px solid #53606d;padding:6px;text-align:left}}th{{background:#253441}}.route{{fill:none;stroke:#89919a;stroke-width:2}}.planner-route{{fill:none;stroke:#42c9ed;stroke-width:3;stroke-dasharray:9 5}}.executed{{fill:none;stroke:#f59e0b;stroke-width:4;stroke-dasharray:8 5}}.unknown{{fill:#666;opacity:.2}}pre{{white-space:pre-wrap}}.inspect-target{{cursor:pointer}}.inspect-target:focus{{outline:2px solid #f5f5f5;outline-offset:2px}}.station-row:hover,.station-row:focus{{background:#344758}}#decision-inspector{{border:1px solid #53606d;padding:12px;margin-top:18px;max-width:880px}}#decision-inspector-data{{max-height:460px;overflow:auto}}</style>
<h2>Evaluator decision: {status}</h2><p>Reason: <code>{reason}</code> · run {html.escape(str(trace.get('runId') or 'UNKNOWN'))} · tick {trace.get('decisionTick')} · {provenance}</p>
<svg width="880" height="430" viewBox="0 0 880 430" role="img" aria-label="Evaluator route, swept bounds, and observed obstacles. Click a station or obstacle for details.">{''.join(shapes)}<path class="route" d="{route}"/>{''.join(route_segments)}{execution_svg}{''.join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="#89919a"/>' for x,y in pp)}</svg>{execution_legend}<p>Click a colored route segment, swept bound, obstacle, or station row to inspect its exact recorded evaluator evidence.</p>
<h3>Width lower-bound profile by route station</h3>{width_profile}{profile}
<h3>Decision evidence</h3><pre>{html.escape(json.dumps({k:trace.get(k) for k in ('summary','obstacleIdentity','conflictSegment','minimumClearanceLowerBoundMeters','envelopeKnown','envelopeReferenceEntityId','envelopeVersion','vehicleBoundingRadiusMeters','collisionMarginMeters','envelopeAssemblyInventoryComplete','envelopeWheelCollisionExtentBounded','envelopeArticulationAndSuspensionBounded','supportVerified','supportCapturedTick','supportConfidence','supportEvidenceSource','wheelSupportStatus','wheelSupportReason','chassisClearanceStatus','chassisClearanceReason','chassisClearanceEvidenceSource','minimumChassisClearanceMeasuredMeters','minimumChassisClearanceLowerBoundMeters','minimumTreadSupportFraction','candidatePathPointsOmitted','freeVolumeRecordsOmitted','observedObstacleRecordsOmitted','segmentRecordsOmitted','unknownRegionRecordsOmitted','unknownRegions','lateralWidthProfile','globalPlannerPlanId','globalPlannerInputId','globalPlannerMapSnapshotId','globalPlannerStatus','globalPlannerRelation','globalPlannerCandidateAlignmentStatus','globalPlannerCandidateAlignmentReason','globalPlannerCandidateHeadingDeltaRadians','globalPlannerNextWaypointIndex','globalPlannerNextWaypointWorld','globalPlannerRoute','executedPathEvidence','archiveEvidence','coordinateFrame','units','observationSource','observationTick','sourceBuildHash','sourceArtifactHash','segments')},indent=2))}</pre>{inspector}'''

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trace',type=Path);p.add_argument('output',type=Path);p.add_argument('--decision-id');a=p.parse_args()
    trace=read_trace(a.trace, a.decision_id);a.output.write_text(render(trace));print(a.output)
if __name__=='__main__':main()
