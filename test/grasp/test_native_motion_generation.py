import pytest
from autolife_shelf_grasp_306.vendor_grasp_trajectory import NativeTrajectoryAdapter


def adapter():
    return NativeTrajectoryAdapter(None, {'source_q': {}, 'config': {'arm':'right'}}, None, None)


def test_generation_expires_between_blocks_and_after_return():
    a = adapter()
    tokens, writes = [], []
    def native(owner, path):
        token = owner._motion_generation()
        if tokens:
            assert not owner._motion_write(tokens[-1], writes.append, 'expired')
        assert owner._motion_current(token)
        assert owner._motion_write(token, writes.append, 'current')
        tokens.append(token)
        return True
    for _ in range(2):
        a.run(native, [])
        assert not a._motion_write(tokens[-1], writes.append, 'late')
    assert tokens[0] != tokens[1]
    assert writes == ['current', 'current']


def test_sdk_abort_and_operator_stop_expire_block():
    a = adapter()
    with pytest.raises(ValueError, match='原厂轨迹已中止'):
        a.run(lambda owner, path: False, [])
    def cancelled(owner, path):
        def write():
            raise RuntimeError('operator stop')
        owner._motion_write(owner._motion_generation(), write)
    with pytest.raises(RuntimeError, match='operator stop'):
        a.run(cancelled, [])
    assert not a._motion_current(a._motion_generation())


def test_older_procedure_can_complete_without_return_value():
    adapter().run(lambda owner, path: None, [])
