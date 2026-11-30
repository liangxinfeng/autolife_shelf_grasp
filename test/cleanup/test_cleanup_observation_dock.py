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
    row=dict(T=np.eye(4),candidate=dict(index=3,x=.2,y=0.,yaw=0.),arm='left',point=np.array([.5,0,0]),
             score=0.,margin_m=.1,visibility={'pixel':[200,100]})
    monkeypatch.setattr(dock,'shortlist',lambda *a:[row])
    monkeypatch.setattr(dock,'navigation_filter',lambda *a:[row])
    paths=[]
    def plan(*args):
        if not paths:raise ValueError('腰臂自碰撞')
        return dict(native_checked_states=42,segments=[{},dict(waypoints=[{}])],approach_yaw_deg=0.)
    monkeypatch.setattr('autolife_shelf_grasp_306.vendor_grasp_trajectory.validate_blocks',lambda path:None)
    pool=NS(native_planner=lambda *args:NS(plan=plan,names=[]),fk=NS(fk=lambda *a:np.eye(4)),arm_config=lambda *a:({"approach_yaw_deg":0.},np.zeros(3)))
    cmd=dict(cleanup_step='task:1',request_id=9)
    args=(tmp_path,cmd,pool,{},np.zeros(3),{},dict(auto_arm_selection=False,arm='left'),[0.,0.,0.])
    with pytest.raises(ValueError,match='底盘保持原位'):
        dock.grasp(*args,lambda:False,lambda msg:None,None,view={'width':400})
    paths.append(True)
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
