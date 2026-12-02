"""Drive the Qt workflow end to end. All device edges are memory-backed."""
import json
import time
import uuid
import pytest
from test.workflow.test_task_combinations import window,qt,action_record,held,finish_motion
from test.cleanup.test_table_cleanup import seen
from autolife_shelf_grasp_306 import disposal, parallel_prepare_ui
from autolife_shelf_grasp_306.cleanup_catalog import save_types
from autolife_shelf_grasp_306.task_flow import validate_navigation_step,Cursor
from autolife_shelf_grasp_306.task_flow_ui import FlowDialog
from autolife_shelf_grasp_306.table_visits import CURRENT,POSE_GOAL

@pytest.mark.parametrize('sites,loop,counts,expected',[
    (['A'],False,[2],['A','桶']),
    (['A','B链'],False,[2,1],['A','桶']),
    (['A'],True,[2],['A','桶','A','桶','A']),
    (['A','B链'],True,[2,1],['A','桶','A','桶','A','B链','桶','B链']),
    ([],True,[1],['桶',POSE_GOAL]),
    ([],False,[1],['桶']),
    (['A','B链'],True,[0,1],['A','B链','桶','B链']),
    (['A','B链'],False,[0,1],['A']),
    (['A','B链'],True,[-1,1],['A','B链','桶','B链']),
])
def test_editor_table_to_bin_and_back(window,qt,monkeypatch,sites,loop,counts,expected):
    w=window;f=w.workflow;auto=w.automatic;nav=w.navigation
    monkeypatch.setattr(parallel_prepare_ui,'start',lambda *args,**kw:None)
    save_types(w.root,['纸团']);action=dict(action_record(),bound_arm='left')
    w.studio.records=lambda names=None:{'丢弃':action}
    monkeypatch.setattr(disposal,'reset_targets',lambda flow:(action['keyframes'][0]['joints_deg'],40))
    auto.show_display=lambda:pytest.fail('编排循环打开了 Logo')
    receipts=[]
    f.results.enqueue=lambda receipt,text:receipts.append((receipt,text))
    nav.data.update(names=['A','B链','桶'],parking_chains={'B链':{'points':[[1,1],[2,1]]}},pose=[1.,2.,.3])
    start_pose=list(nav.data['pose'])
    dlg=FlowDialog(w);dlg.add('cleanup','',tables=sites,navigation_map='map');dlg.add('dispose','',candidates=['丢弃'],bin_waypoint='桶',navigation_map='map')
    dlg.auto_loop.setChecked(loop)
    saved=dlg.record();dlg.library['saved']=saved;dlg.load('saved');assert dlg.record()==saved
    dlg.start();stock=dict(zip(sites or [CURRENT],counts));goals=[];scans=[];actions=[];events=0;restored=False
    for unused in range(130):
        qt.processEvents()
        nav.data['snapshot_time']=time.time()
        if f.waiting:pytest.fail(f.cursor.reason)
        if f.cursor.state=='completed':
            if not auto.active:break
            if sites==['A','B链'] and counts==[2,1] and not restored:
                restored=True;auto.active=False;auto.run_id=None;f.cursor=None;f.restore_pending()
                assert f.waiting and f.cursor.metadata['table_visits']['0']['tables']['A']['picked']==1
                f.retry_current();continue
            auto.deadline=0;auto.tick();continue
        if f.phase=='site_navigation':
            cmd=w.calls[-1][1];context=json.loads((w.run/'task_flow.json').read_text())
            validate_navigation_step(cmd,context)
            with pytest.raises(ValueError):validate_navigation_step({**cmd,'name':'假目标'},context)
            old=f.phase;f.navigation_done(dict(success=True,run_id='old',leg=cmd['leg'],name=cmd['name'],map='map'));assert f.phase==old
            goals.append(cmd['name']);nav.inflight=False
            if cmd['name']==POSE_GOAL:assert cmd['return_pose']==start_pose
            nav.data['pose']=start_pose if cmd['name']==POSE_GOAL else [5.,6.,0.]
            f.navigation_done(dict(success=True,run_id=cmd['run_id'],leg=cmd['leg'],name=cmd['name'],map='map'))
        elif f.phase=='scan':
            visit=f.cursor.metadata['table_visits']['0'];site=visit['order'][visit['index']];scans.append(site)
            seen(w,['']*abs(stock[site]))
        elif f.phase=='plan':
            assert w.process.commands[-1]['action']=='plan'
            if sites:assert w.process.commands[-1]['operation_chain_name']==('B链' if site=='B链' else '')
            if stock[site]<0:
                w.receive_event(dict(event='error',request_id=w.request,text='本桌停靠位置已用尽',candidate_unavailable=True));continue
            pid=uuid.uuid4().hex
            w.receive_event(dict(event='planned',request_id=w.request,plan_id=pid,filename='plan_'+pid+'.json',
                requires_reset=False,target=dict(name='纸团',**w.expected_target),blockers=[],shape=[200,400,3],pixels=[],seconds=1,arm='left'))
            qt.processEvents()
            if f.phase=='confirm':w.start_execution()
            qt.processEvents();assert f.phase=='grasp',(f.phase,f.cursor.reason,w.status.text())
            held(w,pid,'left');finish_motion(w,dict(status='completed',plan_id=pid,arm='left'))
            stock[site]-=1;events+=1
        elif f.phase.startswith('dispose_'):
            phase=f.phase;actions.append(phase)
            token=w.calls[-1][1]['token'];f.action_done(token,True,'')
        elif f.phase=='confirm':pytest.fail('抓取未进入执行')
    else:pytest.fail(f'流程未结束 {f.phase} {f.cursor.state}')
    log=json.loads((w.root/'data/table_cleanup_log.json').read_text())['map']
    assert sum(entry['picked'] for entry in log.values())==events
    assert len({r for r,_ in receipts})==len(receipts)
    assert [text for _,text in receipts]==['已从桌上取走一件物品。']*events+(['循环任务已完成。'] if loop else [])
    assert goals==expected and actions==['dispose_action','dispose_release','dispose_reset']*events
    visit=f.cursor.metadata['table_visits']['0']
    assert sum(t['picked'] for t in visit['tables'].values())==events
    if loop:
        assert [visit['tables'][name]['status'] for name in visit['order']]==[('有遗留或待复查' if n<0 else '已清完') for n in counts]
        assert visit['index']==len(visit['order'])
        assert Cursor.restore(f.store) is None
    else:assert set(scans)=={(sites or [CURRENT])[0]}
    dlg.deleteLater()



def test_return_pose_uses_real_service_and_actual_manager_status_label():
    from autolife_shelf_grasp_306.navigation_bridge import navigation_request
    from autolife_shelf_grasp_306.navigation_logic import GoalProgress
    service,request,label=navigation_request(dict(name=POSE_GOAL,workflow=True,return_pose=[1.,2.,.3]))
    assert (service,request.frame_id,request.x,request.y,request.yaw)==('return_pose','map',1.,2.,.3)
    progress=GoalProgress(label,0.)
    progress.update(dict(state='navigating',stamp=1.,active_waypoint='地图指定位置'))
    assert progress.update(dict(state='succeeded',stamp=2.,active_waypoint='地图指定位置'))=='arrived'
    service,request,label=navigation_request(dict(name='B链'))
    assert (service,request.name,label)==('navigate','B链','B链')


def test_current_table_without_navigation(window,qt,monkeypatch):
    w=window;w.automatic.show_display=lambda:None;w.navigation.data={};w.navigation.proc=None
    save_types(w.root,['纸团']);d=FlowDialog(w);d.add('cleanup','');d.auto_loop.setChecked(True);d.start()
    seen(w,[]);qt.processEvents()
    assert not w.automatic.active and w.workflow.cursor.state=='completed'
    assert not any(k=='navigate' for k,v in w.calls)


def test_loop_without_cleanup_continues_until_stopped(window,qt):
    w=window;w.automatic.show_display=lambda:None;d=FlowDialog(w);d.add('tts','完成');d.auto_loop.setChecked(True);d.start()
    for cycle in range(2):
        f=w.workflow;assert f.phase=='tts' and f.cursor.cycle_index==cycle
        f.speech_done(f.cursor.token,True,'');qt.processEvents()
        assert w.automatic.active;w.automatic.deadline=0;w.automatic.tick()
    w.automatic.abort('用户结束仿真')
