"""自动丢垃圾：用当轮抓取回执选择示教动作，再松持物爪和复位。"""
from copy import deepcopy
import json
from .arm_selection import gripper_name
from .teaching_motion import measured_position
from .task_pause import archive_held,defer_call

SOURCES={'either':'抓取或自动清理桌面','grasp':'抓取','cleanup':'自动清理桌面'}
ARMS={'left':'左手','right':'右手','both':'左右手'}


def options(row):
    names=row.get('candidates',[]);source=row.get('pick_source','either')
    if not isinstance(names,list) or not names or any(not isinstance(n,str) or not n.strip() for n in names):
        raise ValueError('请为自动丢垃圾勾选候选动作')
    if source not in SOURCES:raise ValueError('自动丢垃圾的绑定来源无效')
    return dict(candidates=list(dict.fromkeys(names)),pick_source=source)


def choose(names,records,side):
    for arm in (side,'both'):
        for name in names:
            if records.get(name,{}).get('bound_arm')==arm:return name
    return None


def normalize_hold(hold):
    from control_center_joint_control.joint_definitions import GRIPPER_JOINTS
    if len(hold)!=1 or not set(hold)<=set(GRIPPER_JOINTS):raise ValueError('持物夹爪无效')
    return {n:measured_position(n,v) for n,v in hold.items()}


def carrying_action(record,receipt):
    result=deepcopy(record);jaw=gripper_name(receipt['arm'])
    hold=normalize_hold({jaw:receipt['q'][jaw]})
    for row in result['keyframes']:row['joints_deg'].update(hold)
    if 'trajectory' in result:result['trajectory']['disposal_hold']=hold
    return result


def current_receipt(run):
    path=run/'held_object.json'
    return json.loads(path.read_text()) if path.exists() else {}


def remember_pick(cursor,result,run):
    arm=result.get('arm')
    if arm not in ('left','right'):
        receipt=current_receipt(run)
        if receipt.get('plan_id')==result['plan_id']:arm=receipt.get('arm')
    cursor.metadata['disposal_pick']=dict(kind=cursor.step['kind'],step_id=cursor.step_id,index=cursor.index,
                                        plan_id=result['plan_id'],arm=arm)


def empty_disposal_trip(cursor):
    steps=cursor.record['steps'];index=cursor.index
    if not 0<index<len(steps)-1:return False
    following=steps[index+1]
    if (steps[index-1]['kind']!='cleanup' or following['kind']!='dispose'
            or following.get('pick_source','either') not in ('either','cleanup')):return False
    result=cursor.metadata.get('cleanup_result',{})
    return (result.get('step_id')==f'{cursor.task_id}:{cursor.cycle_index}:{index-1}'
            and 'picked' in result and result['picked'] is None)


def select_for_step(flow):
    c=flow.cursor;row=c.step;p=c.metadata.get('disposal_pick',{})
    prior=next((i for i in reversed(range(c.index)) if c.record['steps'][i]['kind'] in ('grasp','cleanup')),None)
    if (prior is None or p.get('step_id')!=f'{c.task_id}:{c.cycle_index}:{prior}' or c.metadata.get('pick_empty')
            or p.get('arm') not in ('left','right') or row['pick_source'] not in ('either',p['kind'])):
        return None,'本轮没有来自所选步骤的待丢物品'
    receipt=current_receipt(flow.owner.run)
    if receipt.get('plan_id')!=p['plan_id'] or receipt.get('arm')!=p['arm'] or receipt.get('status')!='completed':
        return None,'原抓取已释放或当前持物记录已变化'
    name=choose(row['candidates'],flow.actions,p['arm'])
    if name is None:return None,'没有与持物手匹配的候选动作，保留当前持物'
    return dict(step_id=c.step_id,stage='action',name=name,arm=p['arm'],plan_id=p['plan_id']),''


def reset_targets(flow):
    from .workspace_reset import resolve
    cfg=resolve(flow.owner.root,flow.owner.studio.cfg)
    if 'workspace_reset_joints' not in cfg:raise ValueError('请在姿态库设置抓取复位姿态')
    return cfg['workspace_reset_joints'],cfg['workspace_pose_speed_percent']


def dispatch(flow):
    if defer_call(flow.owner,flow.start_disposal):return
    from control_center_joint_control.joint_definitions import JOINT_LIMITS,GRIPPER_JOINTS
    from .pose_execution_profile import pose_record
    c=flow.cursor;o=flow.owner;state=c.metadata.get('disposal',{})
    if state.get('step_id')!=c.step_id:
        state,note=select_for_step(flow)
        if state is None:
            c.warn(note);o.status.setText('自动丢垃圾已跳过：'+note);flow.advance();return
        c.metadata['disposal']=state
    if c.step.get('bin_waypoint') and c.metadata.get('bin_arrival')!=c.step_id and state['stage']=='action':
        flow.site_navigation(c.step['bin_waypoint']);return
    phase=state['stage']
    if phase=='done':flow.advance();return
    jaw=gripper_name(state['arm']);receipt=current_receipt(o.run)
    if phase=='reset':
        if receipt:
            if receipt.get('plan_id')!=state['plan_id']:raise ValueError('持物记录已更换，请核对后复位')
            archive_held(o.run)
    elif receipt.get('plan_id')!=state['plan_id'] or receipt.get('arm')!=state['arm'] or receipt.get('status')!='completed':
        raise ValueError('本轮持物记录已变化，请核对后继续')
    goal,speed=reset_targets(flow)
    kwargs=dict(keep_session=True)
    if phase=='action':
        record=carrying_action(flow.actions[state['name']],receipt)
        kwargs['pickup_hold']={jaw:record['keyframes'][0]['joints_deg'][jaw]}
    else:
        opened={jaw:JOINT_LIMITS[jaw][0]}
        targets=opened if phase=='release' else {**{n:v for n,v in goal.items() if n not in GRIPPER_JOINTS},**opened}
        entry={**flow.actions[state['name']]['keyframes'][-1]['joints_deg'],**goal}
        record=pose_record(goal,entry,speed,'丢垃圾收尾')
        kwargs['disposal_targets']=targets
    flow.phase='dispose_'+phase
    label={'action':'执行','release':'松开持物夹爪','reset':'抓取复位'}[phase]
    o.flow_label.setText(f'自动丢垃圾 · {state["name"]} · {ARMS[state["arm"]]}持物 · {label}')
    flow.mark_dispatch(flow.phase)
    o.studio.execute(c.token+':'+flow.phase,record,**kwargs)


def finished(flow,token,ok,text):
    c=flow.cursor;state=c.metadata.get('disposal',{})
    if state.get('step_id')!=c.step_id:return
    stage=state['stage']
    if flow.phase!='dispose_'+stage or token!=c.token+':'+flow.phase:return
    if not ok:flow.fail(text);return
    state['stage']={'action':'release','release':'reset','reset':'done'}[stage]
    if stage=='release':c.metadata['pick_empty']=True
    c.persist()
    flow.start_disposal()

