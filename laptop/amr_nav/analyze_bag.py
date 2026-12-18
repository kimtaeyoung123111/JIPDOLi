#!/usr/bin/env python3
"""
Nav2 주행 녹화(rosbag) 분석

출력
  - 녹화마다 그림 1장 (<이름>_analysis.png)
      1) 지도 위 계획 경로 vs 실제 경로
      2) 시간에 따른 경로 이탈 거리
      3) 명령 전진 속도 vs 실제 전진 속도
      4) 명령 회전 속도 vs 실제 회전 속도
  - 전체 요약: summary.csv, summary.md, comparison.png

사용법 (ROS 2 Jazzy가 source된 터미널)
  python3 analyze_bag.py ~/bags/run1 ~/bags/run2 --map room2.yaml
  python3 analyze_bag.py ~/bags/* --map room2.yaml --out ~/bags/analysis

필요한 토픽: /tf /tf_static /plan /cmd_vel /cmd_vel_nav /odom (없으면 해당 항목만 건너뜀)
그래프 글자는 한글 폰트 문제를 피하려고 영어로 표시
"""
import argparse
import csv
import math
import os
import sys

import numpy as np
import yaml

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

WANTED = ['/tf', '/tf_static', '/plan', '/cmd_vel', '/cmd_vel_nav', '/odom']
MOVE_EPS = 1e-3          # 이보다 큰 명령이 있으면 "주행 중"
APPROACH_RADIUS = 0.30   # 목표 이 거리(m) 안에서 회전 오버슈트 계산
LAG_MAX = 1.0            # 명령-실제 지연 탐색 범위(초)


# ---------------------------------------------------------------- 기본 계산
def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    """2D 변환 합성: a(x,y,yaw) 다음 b(x,y,yaw)."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, ath + bth)


def point_to_polyline(px, py, xs, ys):
    """점 (px, py)에서 꺾은선 (xs, ys)까지 가장 가까운 거리."""
    if len(xs) == 1:
        return math.hypot(px - xs[0], py - ys[0])
    x0, y0, x1, y1 = xs[:-1], ys[:-1], xs[1:], ys[1:]
    dx, dy = x1 - x0, y1 - y0
    l2 = dx * dx + dy * dy
    t = np.where(l2 > 0, ((px - x0) * dx + (py - y0) * dy) / np.where(l2 > 0, l2, 1), 0.0)
    t = np.clip(t, 0.0, 1.0)
    cx, cy = x0 + t * dx, y0 + t * dy
    return float(np.min(np.hypot(px - cx, py - cy)))


def latest_before(times, t):
    """times(정렬됨)에서 t 이하인 마지막 인덱스. 없으면 -1."""
    return int(np.searchsorted(times, t, side='right')) - 1


# ---------------------------------------------------------------- 녹화 파일 읽기
def load_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage_id = ''
    meta = os.path.join(path, 'metadata.yaml')
    if os.path.exists(meta):
        with open(meta) as f:
            storage_id = yaml.safe_load(f)['rosbag2_bagfile_information'].get('storage_identifier', '')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage_id),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr',
                                            output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in WANTED if t in types]
    missing = [t for t in WANTED if t not in types]
    if missing:
        print(f'  [주의] 녹화에 없는 토픽: {", ".join(missing)} -- 관련 항목은 건너뜁니다')
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    msg_types = {t: get_message(types[t]) for t in present}

    d = {'map_odom': [], 'odom_base': [], 'plans': [], 'cmd': [], 'cmd_nav': [], 'odom': []}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        t = t_ns * 1e-9
        msg = deserialize_message(raw, msg_types[topic])
        if topic in ('/tf', '/tf_static'):
            for tr in msg.transforms:
                parent = tr.header.frame_id.lstrip('/')
                child = tr.child_frame_id.lstrip('/')
                v = (tr.transform.translation.x, tr.transform.translation.y,
                     yaw_from_quat(tr.transform.rotation))
                if parent == 'map' and child == 'odom':
                    d['map_odom'].append((t, v))
                elif parent == 'odom' and child == 'base_link':
                    d['odom_base'].append((t, v))
        elif topic == '/plan':
            if msg.poses:
                xs = np.array([p.pose.position.x for p in msg.poses])
                ys = np.array([p.pose.position.y for p in msg.poses])
                gyaw = yaw_from_quat(msg.poses[-1].pose.orientation)
                d['plans'].append((t, xs, ys, gyaw))
        elif topic == '/cmd_vel':
            d['cmd'].append((t, msg.linear.x, msg.angular.z))
        elif topic == '/cmd_vel_nav':
            d['cmd_nav'].append((t, msg.linear.x, msg.angular.z))
        elif topic == '/odom':
            d['odom'].append((t, msg.twist.twist.linear.x, msg.twist.twist.angular.z))
    return d


# ---------------------------------------------------------------- 분석
def analyze(d):
    r = {}
    if not d['odom_base']:
        raise RuntimeError('odom -> base_link TF가 없습니다 (EKF가 켜져 있었는지 확인)')

    ob_t = np.array([x[0] for x in d['odom_base']])
    mo_t = np.array([x[0] for x in d['map_odom']]) if d['map_odom'] else np.array([])
    use_map = len(mo_t) > 0
    if not use_map:
        print('  [주의] map -> odom TF가 없어 odom 기준으로 계산합니다 (AMCL이 꺼져 있었나요?)')

    # 지도 위 로봇 위치 (받은 순서 기준으로 가장 최근 map->odom 과 합성)
    pose_t, px, py, pyaw = [], [], [], []
    for t, ob in d['odom_base']:
        if use_map:
            i = latest_before(mo_t, t)
            if i < 0:
                continue
            p = compose(d['map_odom'][i][1], ob)
        else:
            p = ob
        pose_t.append(t)
        px.append(p[0])
        py.append(p[1])
        pyaw.append(p[2])
    pose_t, px, py, pyaw = map(np.array, (pose_t, px, py, pyaw))

    # 주행 구간 (명령이 0이 아닌 첫 시각 ~ 마지막 시각)
    cmd = np.array([(t, v, w) for t, v, w in d['cmd']]) if d['cmd'] else np.zeros((0, 3))
    moving = np.where((np.abs(cmd[:, 1]) > MOVE_EPS) | (np.abs(cmd[:, 2]) > MOVE_EPS))[0] if len(cmd) else []
    if len(moving):
        t_start, t_end = cmd[moving[0], 0], cmd[moving[-1], 0] + 0.5
    else:
        t_start, t_end = pose_t[0], pose_t[-1]
    t0 = t_start
    r['duration_s'] = t_end - t_start - 0.5

    # 목표 = 마지막 계획 경로의 끝점
    plans = d['plans']
    if plans:
        last = plans[-1]
        gx, gy, gyaw = last[1][-1], last[2][-1], last[3]
        r['goal'] = (gx, gy, gyaw)
        plan_t = np.array([p[0] for p in plans])
    else:
        r['goal'] = None

    # 경로 이탈 거리 (그 시각에 받은 가장 최근 계획 경로 기준)
    sel = (pose_t >= t_start) & (pose_t <= t_end)
    ct_t, ct = [], []
    if plans:
        for t, x, y in zip(pose_t[sel], px[sel], py[sel]):
            i = latest_before(plan_t, t)
            if i < 0:
                continue
            ct_t.append(t - t0)
            ct.append(point_to_polyline(x, y, plans[i][1], plans[i][2]) * 100.0)
    ct = np.array(ct)
    r['ct_t'], r['ct'] = np.array(ct_t), ct
    r['ct_mean_cm'] = float(np.mean(ct)) if len(ct) else float('nan')
    r['ct_rms_cm'] = float(np.sqrt(np.mean(ct ** 2))) if len(ct) else float('nan')
    r['ct_max_cm'] = float(np.max(ct)) if len(ct) else float('nan')

    # 도착 오차 (녹화 마지막 위치 기준)
    fx, fy, fyaw = px[-1], py[-1], pyaw[-1]
    if r['goal']:
        r['final_pos_err_cm'] = math.hypot(fx - gx, fy - gy) * 100.0
        r['final_yaw_err_deg'] = abs(math.degrees(wrap(fyaw - gyaw)))
        # 회전 오버슈트: 목표 근처에서 목표 방향을 반대쪽으로 넘어간 최대 각도
        near = np.hypot(px - gx, py - gy) < APPROACH_RADIUS
        near &= pose_t >= t_start
        ov = 0.0
        if np.any(near):
            err = wrap(pyaw[near] - gyaw)
            s0 = np.sign(err[0]) if err[0] != 0 else 1.0
            ov = max(0.0, float(np.max(-s0 * err)))
        r['yaw_overshoot_deg'] = math.degrees(ov)
    else:
        r['final_pos_err_cm'] = r['final_yaw_err_deg'] = r['yaw_overshoot_deg'] = float('nan')

    # 실제 지나간 거리
    r['traveled_m'] = float(np.sum(np.hypot(np.diff(px[sel]), np.diff(py[sel])))) if np.sum(sel) > 1 else 0.0

    # 명령 급변 정도 (명령 가속도의 RMS)
    if len(cmd) > 2:
        cw = cmd[(cmd[:, 0] >= t_start) & (cmd[:, 0] <= t_end)]
        if len(cw) > 2:
            dt = np.diff(cw[:, 0])
            dt[dt <= 0] = 1e-3
            r['cmd_lin_acc_rms'] = float(np.sqrt(np.mean((np.diff(cw[:, 1]) / dt) ** 2)))
            r['cmd_ang_acc_rms'] = float(np.sqrt(np.mean((np.diff(cw[:, 2]) / dt) ** 2)))
    r.setdefault('cmd_lin_acc_rms', float('nan'))
    r.setdefault('cmd_ang_acc_rms', float('nan'))

    # 명령-실제 속도 비교 + 지연 추정
    od = np.array(d['odom']) if d['odom'] else np.zeros((0, 3))
    r['cmd_series'], r['odom_series'], r['t0'] = cmd, od, t0
    r['lag_s'] = float('nan')
    r['speed_err_mean'] = float('nan')
    if len(cmd) > 5 and len(od) > 5 and t_end - t_start > 2.0:
        grid = np.arange(t_start, t_end, 0.02)
        ic = np.clip(np.searchsorted(cmd[:, 0], grid, side='right') - 1, 0, len(cmd) - 1)
        c = cmd[ic, 1]                                   # 명령: 계단식 유지
        o = np.interp(grid, od[:, 0], od[:, 1])          # 실제: 선형 보간
        best, best_lag = None, 0.0
        for k in range(0, int(LAG_MAX / 0.02) + 1):
            e = np.mean(np.abs(c[:len(c) - k] - o[k:])) if k else np.mean(np.abs(c - o))
            if best is None or e < best:
                best, best_lag = e, k * 0.02
        r['lag_s'] = best_lag
        r['speed_err_mean'] = float(np.mean(np.abs(c - o)))

    r['path'] = (px[sel], py[sel])
    r['plan_last'] = (plans[-1][1], plans[-1][2]) if plans else None
    r['plan_first'] = (plans[0][1], plans[0][2]) if plans else None
    r['cmd_nav_series'] = np.array(d['cmd_nav']) if d.get('cmd_nav') else np.zeros((0, 3))
    return r


# ---------------------------------------------------------------- 그림
def load_map(map_yaml):
    from PIL import Image
    with open(map_yaml) as f:
        m = yaml.safe_load(f)
    img_path = m['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(map_yaml), img_path)
    img = np.array(Image.open(img_path).convert('L'))
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]
    return img, extent


def plot_one(name, r, out_dir, mapdata):
    fig, axs = plt.subplots(2, 2, figsize=(12, 9))
    fig.suptitle(name, fontsize=14)

    ax = axs[0, 0]
    if mapdata is not None:
        ax.imshow(mapdata[0], cmap='gray', extent=mapdata[1], origin='upper', alpha=0.6)
    if r['plan_first'] is not None:
        ax.plot(r['plan_first'][0], r['plan_first'][1], '-', color='#85b7eb', lw=4, alpha=0.8, label='planned (first /plan)')
    if r['plan_last'] is not None:
        ax.plot(r['plan_last'][0], r['plan_last'][1], '-', color='#2a78d6', lw=2, label='planned (last /plan)')
    ax.plot(r['path'][0], r['path'][1], '--', color='#eb6834', lw=2, label='actual (/tf)')
    if r['goal']:
        gx, gy, gyaw = r['goal']
        ax.annotate('', xy=(gx + 0.25 * math.cos(gyaw), gy + 0.25 * math.sin(gyaw)), xytext=(gx, gy),
                    arrowprops=dict(arrowstyle='->', color='#1baf7a', lw=2))
        ax.plot(gx, gy, 'o', color='#1baf7a', label='goal')
    plans_xy = [p for p in (r['plan_first'], r['plan_last']) if p is not None]
    xs = np.concatenate([r['path'][0]] + [p[0] for p in plans_xy])
    ys = np.concatenate([r['path'][1]] + [p[1] for p in plans_xy])
    if len(xs):
        pad = 0.4
        ax.set_xlim(xs.min() - pad, xs.max() + pad)
        ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect('equal')
    ax.set_title('Path: planned vs actual (map frame, m)')
    ax.legend(loc='best', fontsize=9)
    ax.grid(alpha=0.3)

    ax = axs[0, 1]
    if len(r['ct']):
        ax.plot(r['ct_t'], r['ct'], color='#eb6834', lw=1.5)
        ax.fill_between(r['ct_t'], r['ct'], color='#eb6834', alpha=0.1)
        ax.axhline(3.0, color='#888780', ls='--', lw=1, label='3 cm reference')
        ax.legend(fontsize=9)
    ax.set_title(f'Cross-track error  (mean {r["ct_mean_cm"]:.1f} / max {r["ct_max_cm"]:.1f} cm)')
    ax.set_xlabel('time (s)')
    ax.set_ylabel('error (cm)')
    ax.grid(alpha=0.3)

    cmd, od, t0 = r['cmd_series'], r['odom_series'], r['t0']
    nav = r['cmd_nav_series']
    for col, ax, title, unit in ((1, axs[1, 0], 'Linear speed', 'm/s'), (2, axs[1, 1], 'Angular speed', 'rad/s')):
        if len(nav):
            ax.step(nav[:, 0] - t0, nav[:, col], where='post', color='#888780', lw=1, alpha=0.8,
                    label='controller (/cmd_vel_nav)')
        if len(cmd):
            ax.step(cmd[:, 0] - t0, cmd[:, col], where='post', color='#2a78d6', lw=1.5, label='command (/cmd_vel)')
        if len(od):
            ax.plot(od[:, 0] - t0, od[:, col], '--', color='#eb6834', lw=1.5, label='actual (/odom)')
        extra = f'  (lag ~{r["lag_s"]:.2f} s)' if col == 1 and not math.isnan(r['lag_s']) else ''
        ax.set_title(title + extra)
        ax.set_xlabel('time (s)')
        ax.set_ylabel(unit)
        ax.legend(fontsize=9)
        ax.grid(alpha=0.3)
        ax.set_xlim(left=-1)

    fig.tight_layout()
    path = os.path.join(out_dir, f'{name}_analysis.png')
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


COLS = [
    ('ct_mean_cm', '평균 이탈(cm)', 'Mean cross-track (cm)'),
    ('ct_max_cm', '최대 이탈(cm)', 'Max cross-track (cm)'),
    ('final_pos_err_cm', '도착 위치 오차(cm)', 'Final position error (cm)'),
    ('final_yaw_err_deg', '도착 방향 오차(°)', 'Final heading error (deg)'),
    ('yaw_overshoot_deg', '회전 오버슈트(°)', 'Yaw overshoot (deg)'),
    ('duration_s', '걸린 시간(s)', 'Duration (s)'),
    ('lag_s', '명령-실제 지연(s)', 'Command-actual lag (s)'),
    ('cmd_ang_acc_rms', '회전 명령 급변(rad/s²)', 'Angular cmd accel RMS'),
]


def write_summary(rows, out_dir):
    with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['bag'] + [c[0] for c in COLS])
        for name, r in rows:
            w.writerow([name] + [f'{r[c[0]]:.3f}' for c in COLS])
    lines = ['| 녹화 | ' + ' | '.join(c[1] for c in COLS) + ' |',
             '|' + '---|' * (len(COLS) + 1)]
    for name, r in rows:
        lines.append(f'| {name} | ' + ' | '.join(
            '-' if math.isnan(r[c[0]]) else f'{r[c[0]]:.2f}' for c in COLS) + ' |')
    md = '\n'.join(lines)
    with open(os.path.join(out_dir, 'summary.md'), 'w') as f:
        f.write(md + '\n')
    return md


def plot_comparison(rows, out_dir):
    keys = COLS[:5]
    names = [n for n, _ in rows]
    fig, axs = plt.subplots(1, len(keys), figsize=(4 * len(keys), max(4, 0.45 * len(names) + 2)))
    for ax, (k, _, en) in zip(axs, keys):
        vals = [0 if math.isnan(r[k]) else r[k] for _, r in rows]
        ax.barh(names, vals, color='#2a78d6')
        ax.set_title(en, fontsize=10)
        ax.invert_yaxis()
        ax.grid(axis='x', alpha=0.3)
        for i, v in enumerate(vals):
            ax.text(v, i, f' {v:.1f}', va='center', fontsize=8)
    for ax in axs[1:]:
        ax.set_yticklabels([])
    fig.tight_layout()
    path = os.path.join(out_dir, 'comparison.png')
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser(description='Nav2 rosbag 주행 분석')
    ap.add_argument('bags', nargs='+', help='녹화 폴더 경로 (여러 개 가능)')
    ap.add_argument('--map', default=None, help='지도 yaml (예: ~/amr_nav/room2.yaml)')
    ap.add_argument('--out', default=None, help='결과 저장 폴더 (기본: 첫 녹화 폴더 옆 analysis/)')
    a = ap.parse_args()

    bags = [os.path.abspath(os.path.expanduser(b.rstrip('/'))) for b in a.bags]
    out_dir = os.path.expanduser(a.out) if a.out else os.path.join(os.path.dirname(bags[0]), 'analysis')
    os.makedirs(out_dir, exist_ok=True)
    mapdata = load_map(os.path.expanduser(a.map)) if a.map else None

    rows = []
    for b in bags:
        name = os.path.basename(b)
        print(f'[분석] {name}')
        try:
            r = analyze(load_bag(b))
        except Exception as e:
            print(f'  [건너뜀] {e}')
            continue
        img = plot_one(name, r, out_dir, mapdata)
        rows.append((name, r))
        print(f'  평균 이탈 {r["ct_mean_cm"]:.1f}cm, 최대 {r["ct_max_cm"]:.1f}cm, '
              f'도착 위치 {r["final_pos_err_cm"]:.1f}cm, 방향 {r["final_yaw_err_deg"]:.1f}°, '
              f'시간 {r["duration_s"]:.1f}s  -> {img}')

    if not rows:
        print('분석된 녹화가 없습니다.')
        sys.exit(1)
    md = write_summary(rows, out_dir)
    if len(rows) > 1:
        plot_comparison(rows, out_dir)
    print('\n' + md)
    print(f'\n결과 폴더: {out_dir}')


if __name__ == '__main__':
    main()
