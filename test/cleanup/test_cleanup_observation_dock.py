from types import SimpleNamespace as NS
import time
import numpy as np
import pytest
from autolife_shelf_grasp_306 import operation_docking as dock
from autolife_shelf_grasp_306.worker import plan_before_docking,DockReviewPending,reposition_proposal
from autolife_shelf_grasp_306.planning_control import PlanningTimeout,PlanningCancelled

def test_navigate_only_after_grasp_path_passes(tmp_path,monkeypatch):
    context=dict(visited=[],map='m',chain={'name':'table'},chain_sha256='a'*64,pose=[0,0,0])
    monkeypatch.setattr(dock,'context',lambda *_:context.copy())
    monkeypatch.setattr(dock,'arm_envelope',lambda *_:(np.zeros(3),1.))
    monkeypatch.setattr(dock,'waist_allowance',lambda *_:.05)
    row=dict(adjustment_effect=2.,T=np.eye(4),candidate=dict(index=3,x=.2,y=0.,yaw=0.),arm='left',point=np.array([.5,0,0]),
             score=0.,margin_m=.1,visibility={'pixel':[200,100]})
    monkeypatch.setattr(dock,'shortlist',lambda *a:[row])
    monkeypatch.setattr(dock,'navigation_filter',lambda *a:[row])
    paths=[]
    def plan(*args):
        if paths==['timeout']:raise PlanningTimeout('预测抓取超时')
        if not paths:raise ValueError('腰臂自碰撞')
        return dict(native_checked_states=42,segments=[{},dict(waypoints=[{}])],approach_yaw_deg=0.)
    monkeypatch.setattr('autolife_shelf_grasp_306.vendor_grasp_trajectory.validate_blocks',lambda path:None)
    pool=NS(native_planner=lambda *args:NS(plan=plan,names=[]),fk=NS(fk=lambda *a:np.eye(4)),arm_config=lambda *a:({"approach_yaw_deg":0.},np.zeros(3)))
    cmd=dict(cleanup_step='task:1',request_id=9)
    args=(tmp_path,cmd,pool,{},np.zeros(3),{},dict(auto_arm_selection=False,arm='left'),[0.,0.,0.])
    import json
    latest=tmp_path/'grasp_input.json'
    latest.write_text(json.dumps(dict(request_id=9,source_q={'neck':2.},product={'diameter_m':.13})))
    with pytest.raises(ValueError,match='腰臂自碰撞.*底盘保持原位'):
        dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})
    saved=json.loads((tmp_path/'operation_diagnostics_9.json').read_text())
    assert saved['stationary_input']['product']['diameter_m']==.13
    assert saved['stationary_input']['arm_products']=={'left':{}}
    assert saved['key_pose_checks'][0]['status']=='rejected'
    latest.write_text(json.dumps(dict(request_id=8)))
    paths.append('timeout')
    timed=dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})
    preview=reposition_proposal(timed,{},cmd,9,np.eye(4))
    assert dock.validate(preview,preview['token'])['decision_stage']=='cleanup_observation'
    assert not preview['path_checked'] and preview['checked_states']==0
    timed_diag=json.loads((tmp_path/'operation_diagnostics_9.json').read_text())
    assert 'stationary_input' not in timed_diag
    assert timed_diag['key_pose_checks'][0]['status']=='timeout'
    row['adjustment_effect']=.3
    with pytest.raises(ValueError,match='底盘保持原位'):
        dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})
    row['adjustment_effect']=2.
    second=dict(row,candidate=dict(index=4,x=.33,y=0.,yaw=0.),point=np.array([.42,0,0]))
    monkeypatch.setattr(dock,'navigation_filter',lambda *a:[row,second])
    def second_plan(*args):
        if args[2][0]>.45:raise PlanningTimeout('first predicted pose timed out')
        return dict(native_checked_states=43,segments=[{},dict(waypoints=[{}])],approach_yaw_deg=0.)
    original=pool.native_planner
    pool.native_planner=lambda *a:NS(plan=second_plan,names=[])
    better=dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})
    assert better['checked_states']==43 and better['goal_pose']==[.33,0.,0.]
    pool.native_planner=original
    monkeypatch.setattr(dock,'navigation_filter',lambda *a:[row])
    paths[:]=[True]
    result=dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})
    proposal=reposition_proposal(result,{},cmd,9,np.eye(4))
    assert dock.validate(proposal,proposal['token'])['checked_states']==42
    for bad in ({'navigation_screened':False},{'resume':{'cleanup_step':'stale'}},{'kind':'place'}):
        with pytest.raises(ValueError):dock.validate({**proposal,**bad},proposal['token'])
    with pytest.raises(PlanningCancelled):dock.grasp(*args,lambda:True,lambda msg:None,None,view={'width':400})
    monkeypatch.setattr(dock,'navigation_filter',lambda *a:[])
    with pytest.raises(ValueError,match='导航净空'):dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})

@pytest.mark.parametrize('status',['key_poses_passed','unresolved','reposition_review'])
def test_cleanup_stationary_timeout_handoff_only_after_local_pass(status):
    called=[]
    def local(**kwargs):
        kwargs['on_reach']({'status':status})
        raise PlanningTimeout('local budget')
    def move():
        called.append('dock');return 'proposal'
    kw=dict(on_reach=lambda *_:None)
    with pytest.raises(DockReviewPending):plan_before_docking(local,None,defer_dock_review=True,**kw)
    assert called==[]
    assert plan_before_docking(local,move,**kw)=='proposal' and called==['dock']
    assert plan_before_docking(lambda **_: 'local plan',move,**kw)=='local plan' and called==['dock']



def test_navigable_adjustment_changes_the_next_grasp():
    ctx=dict(pose=[0,0,0],cleanup=True,
             samples=[dict(index=i,x=x,y=0.,yaw=0.) for i,x in enumerate([.032,.06,.20])])
    rows=dock.shortlist(ctx,np.eye(4),{'left':np.array([.8,0,.3])},
                        {'left':(np.array([0.,0,.3]),1.)})
    assert [r['candidate']['index'] for r in rows]==[2,1]
    assert rows[0]['adjustment_effect']>=1>rows[1]['adjustment_effect']
