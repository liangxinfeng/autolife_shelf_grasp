from types import SimpleNamespace
import numpy as np
import pytest
from autolife_shelf_grasp_306.table_cleanup import review_region,candidates

def test_rescan_skips_only_previously_attempted_object():
    from autolife_shelf_grasp_306.table_cleanup import previous_failures
    def item(i,x,kind):return dict(id=i,box=[x,0,x+20,20],cleanup=dict(kind=kind,on_table=True,reason=''))
    old=[item(1,0,'纸团'),item(2,60,'疑似垃圾')]
    new=[item(9,1,'纸团'),item(10,60,'纸团'),item(11,120,'纸团')]
    failures=previous_failures(old,{1:'深度不足'},new)
    assert failures=={9:'深度不足'}
    assert set(candidates(new))-failures.keys()=={10,11}


def test_suspect_only_requests_one_more_scan_then_advances(tmp_path,monkeypatch):
    from autolife_shelf_grasp_306.task_flow_ui import Workflow
    from autolife_shelf_grasp_306 import cleanup_catalog
    events=[]
    monkeypatch.setattr(cleanup_catalog,'library',lambda root:{'types':['纸团']})
    owner=SimpleNamespace(root=tmp_path,items=[],flow_label=SimpleNamespace(setText=lambda msg:None),
                          send=lambda action,**kw:events.append(action))
    flow=SimpleNamespace(active=True,owner=owner,cursor=SimpleNamespace(step={'kind':'cleanup'}),
        candidate_index=0,candidates=[],stationary_only=True,dock_candidates=[],
        cleanup_items=[{'id':3,'cleanup':{'on_table':True,'kind':'疑似垃圾'}}],
        write_context=lambda:None,finish_cleanup=lambda picked:events.append(('finish',picked)))
    Workflow.plan_next_candidate(flow)
    Workflow.plan_next_candidate(flow)
    assert events==['scan_task',('finish',None)]


@pytest.mark.parametrize('response,opposition,accepted',[
    ('crumpled paper',.25,True),('crumpled paper',.8,False),('food scraps crumpled paper',.1,False),('',0.,False)])
def test_uncertain_table_item_requires_local_evidence(response,opposition,accepted):
    mask=np.zeros((80,80),bool);mask[30:45,30:45]=True
    local=mask[15:60,15:60]
    def proposals(frame,mode,prompt):
        if 'food scraps' in prompt:label,score=response,.6
        elif 'sponge' in prompt:label,score='sponge',opposition
        else:label,score='crumpled tissue',.72
        return [dict(mask=local,semantic_label=label,detection_score=score)] if label else []
    p=SimpleNamespace(cfg={'match_margin':.06},segmenter=SimpleNamespace(proposals=proposals))
    review=review_region(p,{'image':np.zeros((80,80,3),np.uint8)},dict(mask=mask,box=[30,30,45,45]),set(),{'crumpled tissue':'纸巾团'},True)
    assert bool(review.get('accepted'))==accepted
    assert not review_region(p,{'image':np.zeros((80,80,3),np.uint8)},dict(mask=mask,box=[30,30,45,45]),{' phone '},{},True)
