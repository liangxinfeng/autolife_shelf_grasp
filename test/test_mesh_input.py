from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from autolife_shelf_grasp_306.mesh_input import mesh_input


def test_relocated_snapshot_keeps_source_and_relative_assets(tmp_path, monkeypatch):
    from ament_index_python import packages

    share = tmp_path / 'share'
    asset = share / 'meshes/robot_v3_1/finger.STL'
    asset.parent.mkdir(parents=True)
    asset.touch()
    def lookup(name):
        assert name == 'openarmx_teleop_vr_306_v5'
        return str(share)
    monkeypatch.setattr(packages, 'get_package_share_directory', lookup)
    file = tmp_path / 'robot.urdf'
    source = '<robot><mesh filename="/absent/openarmx_teleop_vr_v5/meshes/robot_v3_1/finger.STL"/><mesh filename="other.STL"/></robot>'
    file.write_text(source)
    with mesh_input(file) as moved:
        assert [m.get('filename') for m in ET.parse(moved).iter('mesh')] == [str(asset), str(tmp_path/'other.STL')]
    assert file.read_text() == source
    assert not moved.exists()
    asset.unlink()
    with pytest.raises(FileNotFoundError), mesh_input(file):
        pass


def test_available_mesh_uses_original_model(tmp_path):
    asset = tmp_path / 'model.STL'
    asset.touch()
    file = tmp_path / 'robot.urdf'
    file.write_text(f'<robot><mesh filename="{asset}"/></robot>')
    with mesh_input(file) as result:
        assert result == file
