"""Read the live ROS graph before applying a known S3 driver adaptation."""
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time


ARM_OLD = '4d990770d872b4a3c990b0ab6aeecf05e8dcce239215a7aef7131ae8010ee35d'
ARM_FIXED = '3bedd3198bad8472ee06346fbdd517fa2aa9bb8136935b00456d2461b3ec9e7d'
TF_OLD = 'feccb059531126f85581a3083f5f7153e8f3ec6ee4e1e784ee1b22b6c95b1a51'
TF_FIXED = '89701d8e6c08580789cc678140e694ffd142d6c438a20e73856eb9dea626419c'
CUSTOM = 'e28c027c00369fede06533d889e0ad387bb878216e2a83a339cb2debdfd8c0c4'
STANDARD = '41a30478853d01c2f6c58a924b113e78afec4c480a912e05bd96c150440c37a5'
EXISTING = '102138957e330df75370f213adde58e75836f59203e6eeba5dd9ea903e35d1a3'
SERVICE_NAMES = ('hold_session', 'loaded_session', 'grasp_finish')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def replacement(path, convert):
    path = path.resolve(strict=True)
    before = path.read_bytes()
    after = convert(before)
    compile(after, str(path), 'exec')
    return path, before, after


def install_changes(changes, backup_root):
    for path, before, after in changes:
        if before == after:
            continue
        if path.read_bytes() != before:
            raise ValueError(f'准备期间文件已变化：{path}')
        backup = backup_root / digest(str(path).encode())[:16] / (digest(before) + '.py')
        backup.parent.mkdir(parents=True, exist_ok=True)
        if not backup.exists():
            with tempfile.NamedTemporaryFile(dir=backup.parent) as tmp:
                tmp.write(before)
                tmp.flush()
                os.link(tmp.name, backup)
        if backup.read_bytes() != before:
            raise ValueError(f'原件备份校验失败：{backup}')
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
            temp = Path(tmp.name)
        try:
            temp.write_bytes(after)
            shutil.copymode(path, temp)
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)
        print(f'已适配 {path}，原件 {backup}', flush=True)


def arm_adapter(data):
    if digest(data) == ARM_FIXED:
        return data
    if digest(data) != ARM_OLD:
        raise ValueError('当前机械臂驱动版本未验证，保留原件')
    patch = Path(__file__).parent / 'vendor/loaded-hold.patch'
    with tempfile.TemporaryDirectory() as folder:
        target = Path(folder) / 'hold_session_adapter.py'
        target.write_bytes(data)
        subprocess.run(['patch', '--batch', '--forward', '--fuzz=0', '-p1', '-i', str(patch.resolve())],
                       cwd=folder, check=True, stdout=subprocess.DEVNULL)
        result = target.read_bytes()
    if digest(result) != ARM_FIXED:
        raise ValueError('保持补丁结果与已验证驱动不一致')
    return result


def tf_adapter(data):
    if digest(data) == TF_FIXED:
        return data
    if digest(data) != TF_OLD:
        raise ValueError('里程计转换模块版本未验证，保留原件')
    result = data.replace(b'def __init__(self, node):',
                          b"def __init__(self, node, odom_topic='/topic_gv_wheel_odom_0_348'):")
    result = result.replace(b"Odometry, '/topic_gv_wheel_odom_0_348', self.on_odometry",
                            b'Odometry, odom_topic, self.on_odometry')
    if digest(result) != TF_FIXED:
        raise ValueError('里程计适配结果校验失败')
    return result


def lidar_launcher(data, robot, domain, topic):
    text = data.decode()
    marker = '    odometry_tf = OdometryTfBridge(node, ' + repr(topic) + ')'
    if marker in text:
        # Reconstruct and validate the supported stock entry on a retry.
        original = text.replace(marker, '    odometry_tf = OdometryTfBridge(node)')
        if 'from autolife_s3_support.odometry_tf import OdometryTfBridge' in original:
            original = original.replace('from autolife_s3_support.odometry_tf import OdometryTfBridge\n', '')
            original = original.replace('    odometry_tf = OdometryTfBridge(node)\n', '')
        if lidar_launcher(original.encode(), robot, domain, topic) != data:
            raise ValueError('已有的激光入口与已验证版本不同')
        return data
    neutral = re.sub('_' + domain + '_' + robot + r'\b', '_{domain}_{robot}', text).replace(robot, '{robot}')
    version = digest(neutral.encode())
    if version == EXISTING:
        return data
    if version == STANDARD:
        return text.replace('    odometry_tf = OdometryTfBridge(node)', marker).encode()
    if version == CUSTOM:
        text = text.replace('from autolife_s3_support.geometry import',
                            'from autolife_s3_support.odometry_tf import OdometryTfBridge\nfrom autolife_s3_support.geometry import')
        return text.replace('    broadcaster.sendTransform(transforms)\n',
                            '    broadcaster.sendTransform(transforms)\n' + marker + '\n').encode()
    raise ValueError('当前激光服务的入口与已验证的 S3 版本不同，保留原件')


def wheel_topic(robot, domain):
    profile = os.environ.get('ROBOT_PLATFORM_PROFILE')
    if profile:
        from robot_platform_profile import load_profile
        p = load_profile(profile)
        if (str(p.robot_id), str(p.domain_id)) != (robot, domain):
            raise ValueError('导航配置与本机原厂编号或 ROS 域不一致')
        return p.interface('odom_topic')
    return f'/topic_gv_wheel_odom_{domain}_{robot}'


def probe(topic, suffix, seconds=5):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from tf2_ros import Buffer, TransformListener, TransformException
    n = Node('atlas_deploy_probe_' + str(os.getpid()))
    buffer = Buffer()
    listener = TransformListener(buffer, n)
    clients = {name: n.create_client(SetBool, f'/control_independent_sync_{name}_{suffix}')
               for name in SERVICE_NAMES}
    stamps = {'wheel': set(), 'tf': set()}
    result = {'state': None, 'state_time': 0., 'services': set()}
    def record(key, stamp, pose, rotation):
        ts = stamp.sec + stamp.nanosec * 1e-9
        if (-.1 <= n.get_clock().now().nanoseconds * 1e-9 - ts <= .75
                and all(math.isfinite(v) for v in (pose.x, pose.y, pose.z))
                and abs(sum(v*v for v in (rotation.x, rotation.y, rotation.z, rotation.w)) - 1) < .02):
            stamps[key].add(ts)
    def wheel(m):
        if m.header.frame_id == 'odom' and m.child_frame_id == 'base_link':
            record('wheel', m.header.stamp, m.pose.pose.position, m.pose.pose.orientation)
    def state(m):
        try:
            value = json.loads(m.data)['state']
        except (ValueError, TypeError, KeyError):
            return
        if type(value) is int:
            result.update(state=value, state_time=time.monotonic())
    n.create_subscription(Odometry, topic, wheel, qos_profile_sensor_data)
    n.create_subscription(String, '/robot_state_topic_' + suffix, state, 10)
    try:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=.08)
            try:
                tf = buffer.lookup_transform('odom', 'base_link', Time())
                record('tf', tf.header.stamp, tf.transform.translation, tf.transform.rotation)
            except TransformException:
                pass
            result['services'] = {name for name,client in clients.items() if client.service_is_ready()}
            if len(result['services']) == 3 and len(stamps['tf']) >= 3 and len(stamps['wheel']) >= 3 and result['state'] is not None:
                break
        now = n.get_clock().now().nanoseconds * 1e-9
        result.update({k: len(s) >= 3 and now-max(s) < .75 for k,s in stamps.items()})
        if time.monotonic() - result['state_time'] > 1:
            result['state'] = None
        return result
    finally:
        listener.unregister()
        n.destroy_node()


def unit_process(names):
    for name in names:
        pid = subprocess.check_output(['systemctl','--user','show',name,'-p','MainPID','--value'], text=True).strip()
        if pid.isdigit() and int(pid) > 0:
            argv = Path('/proc', pid, 'cmdline').read_bytes().decode().rstrip('\0').split('\0')
            return name, argv
    raise ValueError('未找到运行中的服务：' + ' / '.join(names))


def lidar_changes(ws, robot, domain, topic):
    import autolife_s3_support.odometry_tf as module
    unit, argv = unit_process(['autolife-s3-front-scan.service'])
    files = [Path(a) for a in argv[1:] if a.startswith('/') and Path(a).is_file()]
    if len(files) != 1:
        raise ValueError('无法唯一确认前激光服务的活动入口')
    library = Path(module.__file__).resolve()
    entry = files[0].resolve()
    if entry.name == 's3_lidar_bridge':
        entry = library.with_name('lidar.py')
    paths = {library: tf_adapter, entry: lambda data: lidar_launcher(data, robot, domain, topic)}
    # On a copied colcon install, keep the source and the installed module in sync.
    for target, convert in list(paths.items()):
        if target.parent == library.parent:
            copies = list((ws/'src').glob('**/autolife_s3_support/' + target.name))
            if len(copies) > 1:
                raise ValueError('存在多个 S3 支持包源码，请确认当前构建来源')
            for copy in copies:
                paths[copy.resolve()] = convert
    return unit, [replacement(path, convert) for path,convert in paths.items()]


def capability_ready(part, live):
    if part == '机械臂保持':
        return set(SERVICE_NAMES) == live['services'] and live['state'] is not None
    return live['tf']


def main():
    import rclpy
    robot, domain = os.environ['ROBOT_ID'], os.environ['ROS_DOMAIN_ID']
    if not robot.isdecimal() or not domain.isdecimal():
        raise ValueError('本机编号或 ROS 域无效')
    topic = wheel_topic(robot, domain)
    suffix = f'{domain}_{robot}'
    backup = Path(os.environ.get('XDG_STATE_HOME', Path.home()/'.local/state'))/'autolife-atlas/vendor-rollback'
    rclpy.init()
    try:
        live = probe(topic, suffix)
        errors = []
        for part in ('机械臂保持', '里程计坐标链'):
            arm = part == '机械臂保持'
            if capability_ready(part,live):
                print(part + '已就绪，复用本机接口')
                continue
            try:
                if arm:
                    if 'hold_session' not in live['services'] or live['state'] is None:
                        raise ValueError('普通保持或实时状态不可用，请检查原厂机械臂服务')
                    if len(live['services']) == 3 or live['state'] != 0:
                        raise ValueError('原厂反馈异常或控制会话正在使用')
                    unit, argv = unit_process(['arm-control-service.service','autolife-v3-arm.service'])
                    target = Path(os.environ['ATLAS_VENDOR_PYTHON'])/'autolife_robot_arm/hold_session_adapter.py'
                    if ('autolife_robot_arm.main' not in argv or
                            Path(argv[0]).parent.parent.resolve() not in target.resolve().parents):
                        raise ValueError('无法确认运行中的驱动与目标 SDK 对应')
                    changes = [replacement(target, arm_adapter)]
                else:
                    if not live['wheel']:
                        raise ValueError('未收到有效且持续更新的本机轮式里程计：' + topic)
                    unit, changes = lidar_changes(Path(os.environ['ATLAS_WORKSPACE']), robot, domain, topic)
                install_changes(changes, backup)
                notice = ('请确认双臂与身体有支撑、空爪、无人操作；重启可能释放保持力并校准夹爪'
                          if arm else '请确认导航空闲、底盘停稳；重启会短暂中断激光')
                if not sys.stdin.isatty() or input(f'{notice}。现在重启 {unit}？[y/N] ').strip().lower() != 'y':
                    raise ValueError('适配文件已准备，待现场确认后重新执行 ./deploy')
                live = probe(topic, suffix)
                if not capability_ready(part,live):
                    if arm and live['state'] != 0:
                        raise ValueError('机械臂状态已变化，已取消重启')
                    subprocess.run(['systemctl','--user','restart',unit], check=True, timeout=90)
                    for _ in range(4):
                        live = probe(topic, suffix)
                        if capability_ready(part,live):
                            break
                    if not capability_ready(part,live):
                        raise ValueError('重启后仍未通过实时验证，请检查服务日志和上方备份')
                print(part + '已通过实时验证')
            except (OSError, ValueError, ImportError, RuntimeError, subprocess.SubprocessError) as exc:
                errors.append(f'{part}：{exc}')
        if errors:
            raise ValueError('；'.join(errors))
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, RuntimeError, ImportError, subprocess.SubprocessError) as exc:
        sys.exit('Atlas 硬件适配未完成：' + str(exc))
