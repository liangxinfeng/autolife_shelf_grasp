"""Progress belongs to a task and cleanup step; detection IDs belong to one image."""
from math import isfinite
from datetime import datetime
import json

CURRENT = '当前桌面'
POSE_GOAL = '__manual_map_goal__'


def locations(row):
    names = row.get('tables', [])
    if not isinstance(names, list) or any(not isinstance(n, str) or not n.strip() or len(n)>160 for n in names):
        raise ValueError('清理地点列表无效')
    if len(set(names)) != len(names) or any(n in (CURRENT, POSE_GOAL) for n in names):
        raise ValueError('清理地点重复或与系统地点重名')
    return names or [CURRENT]


def state(cursor):
    key = str(cursor.index)
    visits = cursor.metadata.setdefault('table_visits', {})
    if key not in visits:
        sites = locations(cursor.step)
        if cursor.metadata.get('automatic', {}).get('mode') != 'loop':
            sites = sites[:1]
        visits[key] = dict(order=sites, index=0, tables={})
    return visits[key]


def active_site(visit):
    return visit['order'][visit['index']] if visit['index'] < len(visit['order']) else None


def needs_anchor(cursor):
    return cursor.metadata.get('automatic', {}).get('mode') == 'loop' and any(
        row['kind'] in ('navigate','base') or row.get('bin_waypoint') or row.get('tables')
        for row in cursor.record['steps'])


def valid_pose(pose):
    return isinstance(pose,(list,tuple)) and len(pose)==3 and all(type(v) in (float,int) and isfinite(v) for v in pose)


def record_result(cursor, result, unavailable):
    visit = state(cursor)
    site = active_site(visit)
    if site is None:return
    info = visit['tables'].setdefault(site, {'picked':0})
    if info.get('receipt') == cursor.step_id:return
    info.update(receipt=cursor.step_id, items=result['items'], last_result=result['text'])
    if result['picked'] is not None:
        info['picked'] += 1
        info['status'] = '待复查'
    else:
        info['status'] = '有遗留或待复查' if unavailable else '已清完'
        visit['index'] += 1


def finished(record, metadata):
    steps = [str(i) for i,r in enumerate(record['steps']) if r['kind']=='cleanup']
    visits = metadata.get('table_visits', {})
    return bool(steps) and all(i in visits and active_site(visits[i]) is None for i in steps)


def summary(metadata):
    lines = []
    for visit in metadata.get('table_visits', {}).values():
        for site in visit['order']:
            entry = visit['tables'].get(site,{})
            lines.append(f"{site} · 已抓{entry.get('picked',0)}件 · {entry.get('status','待清理')}")
            if entry.get('status')=='有遗留或待复查':
                lines.append(entry['last_result'])
    return '\n'.join(lines)


def save_latest(root,map_name,visit,site,task_id):
    from .core import atomic_json
    path=root/'data/table_cleanup_log.json'
    rows=json.loads(path.read_text(encoding='utf8')) if path.exists() else {}
    by_map=rows.setdefault(map_name or '未关联地图',{})
    by_map[site]=dict(visit['tables'][site],task_id=task_id,updated=datetime.now().astimezone().isoformat(timespec='seconds'))
    atomic_json(path,rows)


def latest_text(root):
    from pathlib import Path
    path=root/'data/table_cleanup_log.json'
    if not path.exists():return '尚无桌面清理记录'
    rows=json.loads(path.read_text(encoding='utf8'));lines=[]
    for map_name,sites in rows.items():
        for site,entry in sites.items():
            lines.append(f"{Path(map_name).stem} · {site} · {entry['updated']}\n已抓{entry['picked']}件 · {entry['status']}\n{entry['last_result']}")
    return '\n\n'.join(lines) or '尚无桌面清理记录'
