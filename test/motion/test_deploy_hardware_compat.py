from pathlib import Path
import importlib.util
import os
import sys
import threading
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location('hardware_compat',
    Path(__file__).resolve().parents[2]/'deployment/hardware_compat.py')
compat = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compat)


def test_backup_and_repeat(tmp_path):
    target = tmp_path/'driver.py'
    target.write_bytes(b'x=0\n')
    def changes():
        return [compat.replacement(target, lambda data: data.replace(b'x=0', b'x=1'))]
    compat.install_changes(changes(), tmp_path/'backup')
    stamp = target.stat().st_mtime_ns
    compat.install_changes(changes(), tmp_path/'backup')
    assert target.stat().st_mtime_ns == stamp
    assert [p.read_bytes() for p in (tmp_path/'backup').rglob('*.py')] == [b'x=0\n']


@pytest.mark.parametrize('adapt', [compat.arm_adapter, compat.tf_adapter,
                                   lambda d: compat.lidar_launcher(d,'367','0','/wheel')])
def test_unknown_version_is_preserved(adapt):
    with pytest.raises(ValueError):
        adapt(b'# unknown\n')


def test_reference_drivers_and_other_robot():
    root = os.environ.get('ATLAS_TEST_DRIVER_FIXTURES')
    if not root:
        pytest.skip('requires archived pre-migration driver files')
    root = Path(root)
    for name, function, expected in [
        ('hold_session_adapter-4d990770.py', compat.arm_adapter, compat.ARM_FIXED),
        ('odometry_tf.py.original', compat.tf_adapter, compat.TF_FIXED)]:
        new = function((root/name).read_bytes())
        assert compat.digest(new) == expected and function(new) == new
    for robot, domain in [('366','0'),('387','12')]:
        original = (root/'s3_lidar_bridge_366.py.original').read_text().replace('_0_366','_'+domain+'_366').replace('366',robot)
        topic = f'/wheel/robot_{robot}'
        fixed = compat.lidar_launcher(original.encode(), robot, domain, topic)
        compile(fixed, 'lidar.py', 'exec')
        assert fixed.count(topic.encode()) == 1 and compat.lidar_launcher(fixed,robot,domain,topic) == fixed


@pytest.mark.parametrize('part,confirm', [('arm', True),('arm', False),('tf', True),('tf', False)])
def test_missing_capability_only_then_repeat(tmp_path, monkeypatch, part, confirm):
    root = os.environ.get('ATLAS_TEST_DRIVER_FIXTURES')
    if not root:
        pytest.skip('requires archived pre-migration driver files')
    originals = Path(root)
    sdk = tmp_path/'env/lib/python3.12/site-packages'
    driver = sdk/'autolife_robot_arm/hold_session_adapter.py'
    driver.parent.mkdir(parents=True)
    driver.write_bytes((originals/'hold_session_adapter-4d990770.py').read_bytes())
    laser = tmp_path/'s3_lidar_bridge_366.py'
    laser.write_bytes((originals/'s3_lidar_bridge_366.py.original').read_bytes())
    for key,value in dict(ROBOT_ID='366',ROS_DOMAIN_ID='0',ATLAS_WORKSPACE=str(tmp_path),
                          ATLAS_VENDOR_PYTHON=str(sdk),XDG_STATE_HOME=str(tmp_path/'state')).items():
        monkeypatch.setenv(key,value)
    monkeypatch.delenv('ROBOT_PLATFORM_PROFILE',raising=False)
    state = dict(state=0,services={'hold_session'} if part=='arm' else set(compat.SERVICE_NAMES),
                 tf=(part!='tf'),wheel=True)
    monkeypatch.setattr(compat,'probe',lambda *a:state.copy())
    monkeypatch.setattr(compat,'unit_process',lambda names:(names[0],[str(tmp_path/'env/bin/python'), 'autolife_robot_arm.main']))
    def tf_files(ws,robot,domain,topic):
        return 'autolife-s3-front-scan.service',[compat.replacement(laser,lambda d:compat.lidar_launcher(d,robot,domain,topic))]
    monkeypatch.setattr(compat,'lidar_changes',tf_files)
    monkeypatch.setitem(sys.modules,'rclpy',SimpleNamespace(init=lambda:None,shutdown=lambda:None))
    monkeypatch.setattr(sys,'stdin',SimpleNamespace(isatty=lambda:confirm))
    monkeypatch.setattr('builtins.input',lambda _: 'y')
    original_run = compat.subprocess.run
    restarted = []
    def run(args,**kw):
        if args[0]=='patch':
            return original_run(args,**kw)
        assert args[:3]==['systemctl','--user','restart']
        restarted.append(args[-1])
        state.update(services=set(compat.SERVICE_NAMES),tf=True)
    monkeypatch.setattr(compat.subprocess,'run',run)
    untouched = driver if part=='tf' else laser
    stamp = untouched.stat().st_mtime_ns
    if confirm:
        compat.main()
        compat.main()
        assert restarted==[('arm-control-service.service' if part=='arm' else 'autolife-s3-front-scan.service')]
    else:
        with pytest.raises(ValueError,match='待现场确认'):
            compat.main()
        assert not restarted
    assert untouched.stat().st_mtime_ns==stamp


@pytest.mark.parametrize('has_arm,has_tf,has_wheel', [(True,True,True),(True,False,True),(False,True,False)])
def test_observe_isolated_ros_graph(has_arm, has_tf, has_wheel):
    # Never publish a simulated transform on an operator's ROS domain.
    if not os.environ.get('ATLAS_TEST_ROS_DOMAIN') or os.getenv('ATLAS_TEST_ROS_DOMAIN') != os.getenv('ROS_DOMAIN_ID'):
        pytest.skip('requires a dedicated test domain')
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster
    from std_srvs.srv import SetBool
    from std_msgs.msg import String
    rclpy.init()
    n = Node('atlas_simulated_s3')
    suffix = 'sim'
    if has_arm:
        for name in compat.SERVICE_NAMES:
            n.create_service(SetBool, f'/control_independent_sync_{name}_{suffix}',
                             lambda *_: pytest.fail('probe sent a hardware request'))
    wheel = n.create_publisher(Odometry,'/test_wheel',10)
    state = n.create_publisher(String,'/robot_state_topic_sim',10)
    broadcaster = TransformBroadcaster(n)
    stop = threading.Event()
    def send():
        while not stop.wait(.04):
            tf = TransformStamped()
            tf.header.stamp = n.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = 'odom','base_link'
            tf.transform.rotation.w = 1.
            if has_tf:
                broadcaster.sendTransform(tf)
            if has_wheel:
                msg = Odometry()
                msg.header, msg.child_frame_id = tf.header, tf.child_frame_id
                msg.pose.pose.orientation.w = 1.
                wheel.publish(msg)
            state.publish(String(data='{"state":0}'))
    thread = threading.Thread(target=send); thread.start()
    try:
        live = compat.probe('/test_wheel',suffix,seconds=2.)
        assert (live['tf'],live['wheel'],len(live['services']),live['state']) == (has_tf,has_wheel,3 if has_arm else 0,0)
    finally:
        stop.set();thread.join();n.destroy_node();rclpy.shutdown()
