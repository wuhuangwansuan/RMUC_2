#!/usr/bin/env python3
"""Read-only ROS 2 speed recorder for rm_navigation_reality_launch.py."""
import argparse
from array import array
import csv
from datetime import datetime
import fcntl
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import stat
import tempfile
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml'
HISTORY = Path(__file__).with_name('tuning_history.md')
DATA = Path('/tmp/mppi_tuning')
CAP = 50_000_000
RUN = re.compile(r'(run_[0-9]{19})\.(json|csv\.gz)')
AXES = ('vx', 'vy', 'wz')
NAN = float('nan')
TWIST = 'geometry_msgs/msg/Twist'
ODOM = 'nav_msgs/msg/Odometry'
STALE = '数据已过期，请先重新跑车'
REFEREE = {
    'robot_status': ('RobotStatus', 'robot_id current_hp projectile_allowance_17mm'),
    'game_status': ('GameStatus', 'game_progress stage_remain_time'),
    'event_data': ('EventData', 'base_hp fortress_gain_zone'),
    'rfid_status': ('RfidStatus', 'friendly_supply_zone_non_exchange '
                    'friendly_supply_zone_exchange friendly_fortress_gain_point'),
}


def iso(ns):
    return datetime.fromtimestamp(ns / 1e9).astimezone().isoformat(timespec='milliseconds')


def config_snapshot():
    with CONFIG.open('rb') as src:
        data = src.read()
        stamp = os.fstat(src.fileno()).st_mtime_ns
    doc = yaml.safe_load(data)
    params = {k: v['ros__parameters'] for k, v in doc.items() if 'ros__parameters' in v}
    ctrl = params['controller_server']
    return dict(path=str(CONFIG), mtime_ns=stamp, mtime=iso(stamp),
                sha256=hashlib.sha256(data).hexdigest(),
                controller_frequency=ctrl['controller_frequency'], FollowPath=ctrl['FollowPath'],
                smoother=params['velocity_smoother'], transform=params['fake_vel_transform'],
                imu_topic=params['fastlio']['common']['imu_topic'],
                mapped=params['loam_interface']['state_estimation_topic'])


def topics(cfg, namespace):
    # Relative navigation names follow PushRosNamespace. The driver uses absolute inputs.
    tf = cfg['transform']
    names = {
        'controller': ('cmd_vel_controller', TWIST),
        'smooth': (tf['input_cmd_vel_topic'], TWIST),
        'base': (tf['output_cmd_vel_topic'], TWIST),
        'sent': ('/rm_serial_driver/sent_twist', TWIST + 'Stamped'),
        'spin': (tf['cmd_spin_topic'], 'example_interfaces/msg/Float32'),
        'plan': (tf.get('local_plan_topic', 'local_plan'), 'nav_msgs/msg/Path'),
        'fake_tf': ('tf', 'tf2_msgs/msg/TFMessage'),
        'limit': ('speed_limit', 'nav2_msgs/msg/SpeedLimit'),
        'mapped': (cfg['mapped'], ODOM), 'high': ('Odometry_high_freq', ODOM),
        'lidar': ('lidar_odometry', ODOM), 'odom': (tf['odom_topic'], ODOM),
        'imu': (cfg['imu_topic'], 'sensor_msgs/msg/Imu'),
        'mode': ('/sentry_status', 'std_msgs/msg/Int32'),
        'echo': ('/rm_serial_driver/received_robot_mode', 'std_msgs/msg/Int32'),
        'aux': ('cmd_vel', TWIST),
        'test_spin': ('/test_disabled_spin', 'example_interfaces/msg/Float32'),
        'converted': ('/test_velocity/converted', TWIST),
        'stop': ('/safety_stop', TWIST),
        'gate': ('/test_velocity_gate/status', 'std_msgs/msg/String'),
    }
    for key, (kind, _) in REFEREE.items():
        names[key] = ('/referee/' + key, 'pb_rm_interfaces/msg/' + kind)
    result = {k: (n if n.startswith('/') else namespace + '/' + n, kind)
              for k, (n, kind) in names.items()}
    if result['base'][0] != '/cmd_vel_base_real_yaw':
        result['serial_input'] = ('/cmd_vel_base_real_yaw', TWIST)
    return result


def inventory():
    """Never follow links. Count foreign files too, even when ineligible for deletion."""
    files = {}
    for root, dirs, names in os.walk(DATA, followlinks=False):
        for name in names:
            path = Path(root) / name
            info = path.lstat()
            if stat.S_ISREG(info.st_mode):
                files[path] = (info.st_size, info.st_mtime_ns)
    return files


def cleanup(keep, active=None):
    files = inventory()
    total = sum(s for s, _ in files.values())
    rounds = sorted({m[1] for p in files if p.parent == DATA and (m := RUN.fullmatch(p.name))
                     and m[1] != active}, reverse=True)
    removed = []
    budget = CAP - 500_000 if active else CAP  # Leave room for the report and gzip trailer.
    remaining = total
    for path, (size, _) in sorted(files.items(), key=lambda pair: pair[1][1]):
        match = RUN.fullmatch(path.name) if path.parent == DATA else None
        if match and match[1] == active:
            continue
        # Only our own round files, loose samples and rosbag payloads in this data directory.
        legacy = (path.name.endswith(('.bag', '.csv', '.csv.gz', '.db3', '.mcap'))
                  and (path.parent == DATA or (path.parent / 'metadata.yaml').is_file()))
        expired = match and match[1] in rounds[keep:]
        if not expired and not (remaining >= budget and (match or legacy)):
            if legacy and not match and not active:
                print('发现遗留采样文件', path, size, 'B')
            continue
        try:
            path.unlink()
        except OSError as exc:
            print('清理失败', exc)
            continue
        removed.append(str(path))
        remaining -= size
    if removed or not active:
        print(f'已清理文件列表 {removed}，释放空间 {total-remaining} B，当前目录占用 {remaining} B')
    if remaining >= CAP:
        print('容量达到 50 MB，受保护文件不会被删除。请核查目录。')
    return remaining


def unpack(key, msg):
    """Missing components stay null. Low-rate FAST_LIO and LOAM publish pose only."""
    x = y = w = yaw = NAN
    extra = None
    if key == 'fake_tf' or (hasattr(msg, 'pose') and hasattr(msg, 'child_frame_id')):
        q = msg.transform.rotation if key == 'fake_tf' else msg.pose.pose.orientation
        if q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z > 1e-9:
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    if key in ('mapped', 'lidar', 'fake_tf'):
        pass
    elif key in REFEREE:
        extra = {n: getattr(msg, n) for n in REFEREE[key][1].split()}
    elif key in ('spin', 'test_spin'):
        w = msg.data
    elif key == 'limit':
        extra = dict(limit=msg.speed_limit, percentage=msg.percentage)
    elif key == 'imu':
        w = msg.angular_velocity.z
    elif key == 'plan':
        extra = len(msg.poses)
    elif hasattr(msg, 'data'):
        extra = msg.data
    else:
        twist = getattr(msg, 'twist', msg)
        twist = getattr(twist, 'twist', twist)
        if hasattr(twist, 'linear'):
            x, y, w = twist.linear.x, twist.linear.y, twist.angular.z
        elif hasattr(twist, 'vx') and hasattr(twist, 'vy'):
            x, y = twist.vx, twist.vy
            w = getattr(twist, 'wz', getattr(twist, 'w', NAN))
    return x, y, w, yaw, extra


class Recorder:
    def __init__(self, node, specs, writer, cfg, namespace):
        from rcl_interfaces.srv import GetParameters
        self.node, self.specs, self.writer = node, specs, writer
        self.tf = cfg['transform']
        self.start = time.monotonic_ns()
        self.rows = {key: array('d') for key in specs}
        self.meta = {k: dict(topic=name, expected_type=kind, publishers=[], frames=[])
                     for k, (name, kind) in specs.items()}
        self.subs, self.live, self.requests = {}, {}, {}
        for name, keys in {
            'controller_server': ['controller_frequency'] + [
                'FollowPath.' + k for k, v in cfg['FollowPath'].items()
                if isinstance(v, (int, float, str))],
            'velocity_smoother': ['smoothing_frequency', 'max_velocity', 'min_velocity',
                                  'max_accel', 'max_decel', 'feedback'],
            'fake_vel_transform': ['init_spin_speed', 'cmd_spin_topic', 'output_cmd_vel_topic'],
        }.items():
            client = node.create_client(GetParameters, f'{namespace}/{name}/get_parameters')
            self.requests[name] = (client, GetParameters.Request(names=keys), None)
        self.discover()
        node.create_timer(0.5, self.discover)

    def discover(self):
        from rclpy.parameter import parameter_value_to_python
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message
        for name, (client, query, future) in list(self.requests.items()):
            if future is None and client.service_is_ready():
                self.requests[name] = (client, query, client.call_async(query))
            elif future is not None and future.done():
                if not future.exception():
                    self.live[name] = {k: parameter_value_to_python(v)
                                       for k, v in zip(query.names, future.result().values) if v.type}
                del self.requests[name]
        graph = dict(self.node.get_topic_names_and_types())
        for key, (name, default) in self.specs.items():
            meta = self.meta[key]
            info = self.node.get_publishers_info_by_topic(name) if name in graph else []
            pubs = {i.node_namespace.rstrip('/') + '/' + i.node_name for i in info
                    if i.node_name and 'UNKNOWN' not in i.node_name}
            if len(pubs) >= len(meta['publishers']):
                meta['publishers'] = sorted(pubs)
            kinds = sorted({i.topic_type for i in info})
            if len(kinds) > 1:
                meta['conflict'] = kinds
                continue
            kind = kinds[0] if kinds else default
            if key in self.subs:
                if not kinds or meta['type'] == kind:
                    continue
                self.node.destroy_subscription(self.subs.pop(key))
            try:
                cls = get_message(kind)
                qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.subs[key] = self.node.create_subscription(
                    cls, name, lambda msg, k=key: self.record(k, msg), qos)
                meta['type'] = kind
                meta.pop('error', None)
            except (ImportError, AttributeError, RuntimeError, ValueError) as exc:
                meta['error'] = str(exc)

    def record(self, key, msg):
        t, wall = time.monotonic_ns() - self.start, time.time_ns()
        if key == 'fake_tf':
            msg = next((v for v in msg.transforms
                        if v.header.frame_id == self.tf['robot_base_frame'] and
                        v.child_frame_id == self.tf['fake_robot_base_frame']), None)
            if msg is None:
                return
        hdr = getattr(msg, 'header', None)
        stamp = hdr.stamp.sec * 10**9 + hdr.stamp.nanosec if hdr else None
        frame, child = getattr(hdr, 'frame_id', ''), getattr(msg, 'child_frame_id', '')
        meta = self.meta[key]
        if frame and [frame, child] not in meta['frames'] and len(meta['frames']) < 5:
            meta['frames'].append([frame, child])
        try:
            x, y, w, yaw, extra = unpack(key, msg)
        except (AttributeError, TypeError, ValueError) as exc:
            meta['error'] = str(exc)
            x = y = w = yaw = NAN
            extra = None
        if extra is not None:
            meta['last'] = extra
        age = (wall - stamp) / 1e6 if stamp else NAN
        self.rows[key].extend((t / 1e9, x, y, w, yaw, age))
        self.writer.writerow([t, wall, stamp, key, meta['topic'], meta['type'], frame, child,
                              *[v if math.isfinite(v) else None for v in (x, y, w, yaw)],
                              json.dumps(extra, ensure_ascii=False) if extra is not None else ''])


def number(value):
    return round(float(value), 5) if np.isfinite(value) else None


def p95(values):
    return number(np.percentile(values, 95)) if len(values) else None


def timing(rows, hz=None, periodic=True):
    dt = np.diff(rows[:, 0])
    dt = dt[dt > 0]
    period = 1 / hz if hz else (np.median(dt) if periodic and len(dt) >= 3 else None)
    ages = rows[:, 5]
    ages = ages[np.isfinite(ages)]
    return dict(n=len(rows), mean_hz=number(1 / dt.mean()) if len(dt) else None,
                min_hz=number(1 / dt.max()) if len(dt) else None,
                dt_p95_ms=p95(dt * 1000), dt_max_ms=number(dt.max()*1000) if len(dt) else None,
                timeout_ms=number(1500*period) if period else None,
                gap_count=int(np.sum(dt > 1.5*period)) if period and len(dt) else None,
                estimated_missed=int(np.maximum(0, np.rint(dt/period)-1).sum())
                if period and len(dt) else None,
                header_age_p95_ms=p95(ages), basis='configured' if hz else
                ('median' if periodic else 'event'))


def waveform(rows, limits=None):
    result = {}
    for col, axis in enumerate(AXES, 1):
        t, x = rows[:, 0], rows[:, col]
        keep = np.isfinite(x)
        if not keep.any():
            continue
        t, x = t[keep], x[keep]
        dt = np.diff(t)
        valid = (dt >= 1e-4) & (dt <= .25)
        rate = np.diff(x)[valid] / dt[valid]
        strong = abs(x) >= .03
        flips = (np.diff(np.sign(x[strong])) != 0) & (np.diff(t[strong]) <= .2)
        values = dict(abs_p95=p95(abs(x)), abs_max=number(abs(x).max()),
                      abs_rate_p95=p95(abs(rate)), flips_200ms=int(flips.sum()))
        if limits:
            def near(v, hi, lo):
                bound = np.where(v >= 0, limits[hi][col-1], -limits[lo][col-1])
                ok = bound > 0
                return number(np.mean(abs(v[ok]) >= .95*bound[ok])) if ok.any() else None
            values['near_speed'] = near(x, 'max_velocity', 'min_velocity')
            values['near_accel'] = near(rate, 'max_accel', 'max_decel')
        result[axis] = values
    return result


def sample(rows, times, tolerance=.1):
    """Nearest receive time, bounded so that dropped messages cannot bridge long gaps."""
    if not len(rows):
        return np.full((len(times), 6), NAN)
    t = rows[:, 0]
    right = np.minimum(np.searchsorted(t, times), len(t)-1)
    left = np.maximum(right-1, 0)
    index = np.where(abs(t[left]-times) <= abs(t[right]-times), left, right)
    out = rows[index]
    out[abs(out[:, 0]-times) > tolerance] = NAN
    return out


def body_frame(rows, odom=None, spin=None, initial=0.):
    """World -> planar base, matching FakeVelTransform. Spin is a latched scalar."""
    out = rows.copy()
    yaw = rows[:, 4] if odom is None else sample(odom, rows[:, 0], .15)[:, 4]
    c, s = np.cos(yaw), np.sin(yaw)
    out[:, 1] = rows[:, 1]*c + rows[:, 2]*s
    out[:, 2] = rows[:, 2]*c - rows[:, 1]*s
    if spin is not None:
        idx = np.searchsorted(spin[:, 0], rows[:, 0], side='right')
        out[:, 3] += np.r_[initial, spin[:, 3]][idx]
    return out


def lag_estimate(a, b, step):
    """Normalized cross-correlation. Positive lag means downstream follows upstream."""
    best, base = None, None
    valid = np.isfinite(a) & np.isfinite(b)
    if valid.sum() < 25:
        return {}
    for shift in range(-round(.3/step), round(.8/step)+1):
        u = a[max(0, -shift):len(a)-max(0, shift)]
        v = b[max(0, shift):len(b)-max(0, -shift)]
        mask = np.isfinite(u) & np.isfinite(v)
        if mask.sum() < max(25, .65*valid.sum()):
            continue
        x, y = u[mask], v[mask]
        x, y = x - x.mean(), y - y.mean()
        xx, yy = np.mean(x*x), np.mean(y*y)
        if min(xx, yy) < .01**2:
            continue
        corr = np.mean(x*y) / np.sqrt(xx*yy)
        if shift == 0:
            base = corr
        if best is None or (corr, -abs(shift)) > (best[0], -abs(best[1])):
            best = corr, shift
    if best is None:
        return {}
    corr, shift = best
    return dict(lag_ms=number(shift*step*1000) if corr >= .4 else None,
                peak_corr=number(corr), corr_at_zero=number(base) if base is not None else None,
                at_search_edge=shift in (-round(.3/step), round(.8/step)))


def compare(up, down, limits=None):
    if not len(up) or not len(down):
        return {}
    first, last = max(up[0, 0], down[0, 0]), min(up[-1, 0], down[-1, 0])
    if first > last:
        return {}
    # Use downstream observations for errors and a shared grid only for correlation.
    ref = sample(up, down[:, 0])
    step = max(.01, (last-first)/60000)
    grid = np.arange(first, last, step)
    u, v = sample(up, grid), sample(down, grid)
    result = {}
    for i, axis in enumerate(AXES, 1):
        good = np.isfinite(ref[:, i]) & np.isfinite(down[:, i])
        x, y = ref[good, i], down[good, i]
        if not len(x):
            continue
        moving = abs(x) >= .05
        both = moving & (abs(y) >= .05)
        stats = dict(n=len(x), rmse=number(np.sqrt(np.mean((x-y)**2))),
                     gain_rms=number(np.sqrt(np.sum(y*y)/np.sum(x*x))) if np.sum(x*x) > 1e-6 else None,
                     attenuated_20pct=number(np.mean(abs(y[moving]) < .8*abs(x[moving])))
                     if moving.any() else None,
                     opposite_sign=number(np.mean(x[both]*y[both] < 0)) if both.any() else None)
        if limits:
            hi, lo = limits['max_velocity'][i-1], limits['min_velocity'][i-1]
            stats['clip_hits'] = int(np.sum(((x > hi) & (abs(y-hi) <= .02)) |
                                            ((x < lo) & (abs(y-lo) <= .02))))
        stats.update(lag_estimate(u[:, i], v[:, i], step))
        result[axis] = stats
    planar = np.isfinite(ref[:, 1:3]).all(axis=1) & np.isfinite(down[:, 1:3]).all(axis=1)
    if planar.any():
        x, y = ref[planar, 1:3], down[planar, 1:3]
        xy = dict(rmse=number(np.sqrt(np.mean(np.sum((x-y)**2, axis=1)))))
        moving = (np.linalg.norm(x, axis=1) > .1) & (np.linalg.norm(y, axis=1) > .1)
        if moving.any():
            cross = x[:, 0]*y[:, 1] - x[:, 1]*y[:, 0]
            angle = np.degrees(np.arctan2(cross, (x*y).sum(axis=1)))[moving]
            xy['abs_angle_p95_deg'] = p95(abs(angle))
            xy['over_45deg'] = number(np.mean(abs(angle) > 45))
        result['xy'] = xy
    return result


def snapshots(rows, duration):
    grid = np.linspace(0, duration, 27)
    columns = {k: sample(v, grid, .15) for k, v in rows.items()
               if np.isfinite(v[:, 1:4]).any()}
    return [dict(t_s=number(t), values={k: [number(n) for n in v[i, 1:4]]
                                        for k, v in columns.items() if np.isfinite(v[i, 0])})
            for i, t in enumerate(grid)]


def write_delay(inputs, sent):
    """Pair only changes, since status callbacks and repeated setpoints are ambiguous."""
    def changes(data):
        return data[1:][np.any(abs(np.diff(data[:, 1:4], axis=0)) > 1e-5, axis=1)]
    before, after = changes(inputs), changes(sent)
    delays = []
    last = -1
    for row in after:
        left, right = np.searchsorted(before[:, 0], [row[0]-.5, row[0]+.02])
        left = max(left, last+1)
        candidates = before[left:right]
        match = np.flatnonzero(np.all(abs(candidates[:, 1:4]-row[1:4]) <= 1e-5, axis=1))
        if len(match) == 1:
            last = left + match[0]
            delays.append((row[0]-before[last, 0])*1000)
    return dict(input_changes=len(before), written_changes=len(after), matched=len(delays),
                median_ms=number(np.median(delays)) if delays else None, p95_ms=p95(delays),
                negative_count=int(np.sum(np.asarray(delays) < 0)))


def analyze(report, rows):
    cfg, live = report['config'], report['live']
    smoother = {**cfg['smoother'], **live.get('velocity_smoother', {})}
    tf = {**cfg['transform'], **live.get('fake_vel_transform', {})}
    ctrl = live.get('controller_server', {})
    mppi = cfg['FollowPath']
    hz = dict(controller=ctrl.get('controller_frequency', cfg['controller_frequency']),
              smooth=smoother['smoothing_frequency'], fake_tf=50.)
    periodic = {'controller', 'smooth', 'base', 'sent', 'imu', 'high', 'odom', 'lidar',
                'mapped', 'converted', 'serial_input', 'fake_tf'}
    for key, data in rows.items():
        report['topics'][key]['timing'] = timing(data, hz.get(key), key in periodic)
    spin = rows['test_spin' if tf['cmd_spin_topic'] == '/test_disabled_spin' else 'spin']
    odom = body_frame(rows['odom'])
    expected = body_frame(rows['smooth'], rows['odom'], spin, tf['init_spin_speed'])
    vel = {ax: ctrl.get('FollowPath.'+ax+'_max', mppi[ax+'_max']) for ax in AXES}
    ctrl_limits = dict(smoother, max_velocity=list(vel.values()),
                       min_velocity=[ctrl.get('FollowPath.vx_min', mppi['vx_min']),
                                     -vel['vy'], -vel['wz']])
    report['waveform'] = {key: waveform(data, ctrl_limits if key == 'controller' else smoother)
                          for key, data in {**rows, 'odom_body': odom}.items()
                          if key in periodic | {'odom_body', 'aux', 'stop', 'spin'} and len(data)}
    base, sent = rows['base'], rows['sent']
    serial = rows.get('serial_input', base)
    report['serial_change_delay'] = write_delay(serial, sent)
    fake = rows['fake_tf']
    diff = fake[:, 4] + sample(rows['odom'], fake[:, 0], .15)[:, 4]
    report['fake_tf_yaw_error_p95_deg'] = p95(
        abs(np.degrees(np.angle(np.exp(1j*diff[np.isfinite(diff)])))))
    stages = {'controller_to_smooth': compare(rows['controller'], rows['smooth'], smoother),
              'transform_to_base': compare(expected, base),
              'serial_input_to_sent': compare(serial, sent),
              'sent_to_odom_body': compare(sent, odom)}
    if len(rows['converted']):
        stages['transform_to_converted'] = compare(expected, rows['converted'])
        stages['converted_to_base'] = compare(rows['converted'], base)
    if not len(sent):
        stages['proxy_input_to_odom_body'] = compare(serial, odom)
    report['stages'] = stages
    report['samples'] = snapshots({**rows, 'odom_body': odom, 'expected_base': expected},
                                  report['duration_s'])
    report['method'] = {
        'axes': ['vx m/s', 'vy m/s', 'wz rad/s'],
        'clock': '接收单调钟，最近邻误差≤100ms，yaw/快照≤150ms。header_age 用主机墙钟，需时钟同步。',
        'gaps': '间隔>1.5倍配置周期或实测中位周期。停发、空闲与接收丢包无法区分，事件流不推断掉帧。',
        'lag': '归一化互相关 -300..800ms，正值为下游滞后。弱激励、低相关或样本不足不估计。',
        'limits': '≥95% 占比。controller 速度参考 MPPI，其余速度和所有加速度参考平滑器各轴上下限，'
                  '变换后仅作参考。变化率忽略 <0.1ms 和 >250ms 间隔，翻转死区 0.03。',
        'frames': 'controller/smooth 为 gimbal_yaw_fake。expected_base 按最近 odom yaw 旋转并加已见自旋。'
                  'odom_body 将 odom 世界系线速度转至底盘。high 为 LIO 世界系线速度和 IMU 角速度。',
        'serial': 'sent 为主机完整写入，含状态触发重发。串口无速度 ACK 和实测功率。proxy 仅为串口输入。'
                  'serial_change_delay 按唯一变化值匹配接收时差，负数提示回调乱序，包含 DDS 开销。',
    }


def flatten(values, prefix=''):
    result = {}
    for key, v in values.items():
        if isinstance(v, dict):
            result.update(flatten(v, prefix + key + '.'))
        else:
            result[prefix + key] = v
    return result


def summarize(report):
    t = report['topics']['controller']['timing']
    tracking = report['stages']['sent_to_odom_body']
    return dict(controller_hz=t['mean_hz'], dt_p95_ms=t['dt_p95_ms'], gaps=t['gap_count'],
                writes=report['topics']['sent']['timing']['n'],
                xy_rmse=tracking.get('xy', {}).get('rmse'),
                lag_ms=[tracking.get(k, {}).get('lag_ms') for k in AXES])


def compare_previous(report):
    history = []
    def settings(r):
        cfg = r['config']
        return flatten({k: cfg[k] for k in ('controller_frequency', 'FollowPath', 'smoother', 'transform')})
    current = settings(report)
    for path in sorted(DATA.glob('run_*.json'), reverse=True):
        if not RUN.fullmatch(path.name) or path.is_symlink() or not path.is_file():
            continue
        try:
            prior = json.loads(path.read_text())
            if not prior.get('fresh') or not prior.get('summary'):
                continue
            old = settings(prior)
            changes = {k: [old.get(k), current.get(k)] for k in sorted(old.keys() | current.keys())
                       if old.get(k) != current.get(k)}
            history.append(dict(run=path.stem, case=prior['case'], same_case=prior['case']==report['case'],
                                summary=prior['summary'], yaml_changes=changes,
                                config_changed=prior['config']['sha256'] != report['config']['sha256']))
        except (ValueError, KeyError, AttributeError, TypeError, OSError) as exc:
            print('忽略无法读取的历史报告', path, exc)
        if len(history) == 2:
            break
    report['previous'] = history


def append_history(r):
    def cell(value):
        return str(value).replace('|', r'\|').replace('\n', ' ').replace('\r', ' ')[:240]
    s = r['summary']
    changes = '无可比基线'
    if r['previous']:
        prev = r['previous'][0]
        changes = ', '.join(f'{k} {a}→{b}' for k, (a, b) in prev['yaml_changes'].items())
        changes = changes or ('其他配置变化' if prev['config_changed'] else '无')
    row = [r['ended_at'], r['run'], r['case'], r['note'], r['config']['sha256'][:10],
           s['controller_hz'], s['dt_p95_ms'], s['gaps'], s['writes'], s['xy_rmse'],
           s['lag_ms'], changes, '待对话分析']
    with HISTORY.open('a', encoding='utf-8') as stream:
        stream.write('| ' + ' | '.join(map(cell, row)) + ' |\n')


def finish(report, rows, keep):
    report['fresh'] = report['started_ns'] > report['config']['mtime_ns']
    current = config_snapshot()
    if current['mtime_ns'] != report['config']['mtime_ns'] or current['sha256'] != report['config']['sha256']:
        report['fresh'] = False
    if report['fresh']:
        analyze(report, rows)
        report['summary'] = summarize(report)
        compare_previous(report)
    report['report_ns'] = time.time_ns()
    if CONFIG.stat().st_mtime_ns != report['config']['mtime_ns']:
        report['fresh'] = False
    path = DATA / (report['run'] + '.json')
    with tempfile.NamedTemporaryFile('w', dir=DATA, delete=False, encoding='utf-8') as out:
        json.dump(report, out, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    os.replace(out.name, path)
    print('指标已保存', path)
    try:
        if report['fresh']:
            append_history(report)
        else:
            print(STALE)
    finally:
        cleanup(keep)


def capture(args):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    namespace = '/' + args.namespace.strip('/') if args.namespace.strip('/') else ''
    cfg = config_snapshot()
    start = time.time_ns()
    run = f'run_{start}'
    raw = DATA / (run + '.csv.gz')
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = rclpy.create_node('mppi_recorder', enable_rosout=False)
    reason = 'signal'
    try:
        with gzip.open(raw, 'xt', encoding='utf-8', newline='', compresslevel=1) as out:
            writer = csv.writer(out)
            writer.writerow('elapsed_ns wall_ns header_ns key topic type frame child vx vy wz yaw extra'.split())
            rec = Recorder(node, topics(cfg, namespace), writer, cfg, namespace)
            print('采集中', raw, '按 Ctrl+C 保存数据', flush=True)
            check = time.monotonic() + 2
            while not stop and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
                if time.monotonic() >= check:
                    out.flush()
                    if cleanup(args.keep, run) >= CAP - 500_000:
                        reason = 'capacity'
                        print('接近容量上限，提前结束本轮')
                        break
                    check = time.monotonic() + 2
            duration = (time.monotonic_ns()-rec.start)/1e9
            end = time.time_ns()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    report = dict(run=run, case=args.case, note=args.note, keep=args.keep, namespace=namespace,
                  started_ns=start, started_at=iso(start), ended_ns=end, ended_at=iso(end),
                  duration_s=number(duration), stop=reason, config=cfg, live=rec.live, topics=rec.meta)
    rows = {k: np.frombuffer(v, dtype='d').reshape(-1, 6) for k, v in rec.rows.items()}
    finish(report, rows, args.keep)


def main():
    parser = argparse.ArgumentParser(description='实车速度全链路采集，Ctrl+C 生成压缩 CSV 和 JSON')
    parser.add_argument('--case', required=True, help='工况，例如 straight/slalom/corner/stop/spin')
    parser.add_argument('--note', default='', help='现场体感')
    parser.add_argument('--keep', choices=[3, 4, 5], type=int, default=3, help='保留轮数，默认 3')
    parser.add_argument('--namespace', default='', help='导航节点命名空间，默认根命名空间')
    args = parser.parse_args()
    DATA.mkdir(mode=0o700, exist_ok=True)
    fd = os.open(DATA, os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY)
    try:
        info = os.fstat(fd)
        if info.st_uid != os.getuid() or info.st_mode & 0o022:
            parser.error('临时目录必须归当前用户所有且不可由其他用户写入')
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('另一轮采集仍在运行')
        capture(args)
    finally:
        os.close(fd)


if __name__ == '__main__':
    main()
