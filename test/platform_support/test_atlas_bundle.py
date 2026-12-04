import json
from pathlib import Path
from autolife_atlas_operations.bundle_layout import location, navigation_map_path, reset_bundle
from autolife_atlas_operations.core import atomic_json
from autolife_atlas_operations.task_session import open_session

def test_field_libraries_and_runtime_have_independent_owners(tmp_path):
    root=tmp_path/'new bundle'
    (root/'assets/defaults').mkdir(parents=True)
    for group in ('machine','library','runtime'):
        (root/'data'/group).mkdir(parents=True)
    poses=location(root,'data/fixed_actions/manual_reset_pose.json')
    assert reset_bundle(poses)==root
    assert poses==root/'data/library/fixed_actions/manual_reset_pose.json'
    for relative,group in [('target_offsets.json','machine'),('task_flows.json','library'),
                           ('last_reset_plan.json','runtime')]:
        path=location(root,'data/'+relative)
        assert path==root/'data'/group/relative
        atomic_json(path,{'round':1});atomic_json(path,{'round':2})
        assert json.loads(path.read_text())=={'round':2}
    run,warning=open_session(root)
    assert run.parent==root/'data/runtime/sessions' and not warning

def test_saved_navigation_map_follows_new_workspace(monkeypatch,tmp_path):
    nav=tmp_path/'remote workspace/control_center_navigation'
    monkeypatch.setenv('NAVIGATION_ROOT',str(nav))
    assert navigation_map_path('/previous/src/control_center_navigation/maps/site/demo.yaml')==str(nav/'maps/site/demo.yaml')
    assert navigation_map_path('/user/maps/demo.yaml')=='/user/maps/demo.yaml'
