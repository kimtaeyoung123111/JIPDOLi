#!/usr/bin/env python3
"""
제자리 회전 보정: 브리지의 WHEEL_BASE(유효 바퀴 간격) 추천값을 계산한다.

같은 회전 명령을 일정 시간 보내고 IMU(/heading)로 실제 회전 각도를 잰다.
스키드 조향은 바퀴가 미끄러져 실제 회전이 명령보다 작다.
실제/명령 비율이 0.75면 WHEEL_BASE를 0.75로 나눈 값으로 키워야 명령만큼 돈다.

준비
  - cmd_vel_bridge, imu_publisher 실행 중
  - Nav2, 키보드 조종 등 /cmd_vel을 보내는 다른 노드는 끄기
  - 로봇은 바닥에 두고 주변 1m 비우기

사용법
  ros2 run amr_bringup wheelbase_calib                    # 0.6rad/s로 5초, 왼쪽·오른쪽 1번씩
  ros2 run amr_bringup wheelbase_calib --w 0.4 --t 6      # 회전 속도·시간 변경
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32

from amr_bringup.cmd_vel_bridge import WHEEL_BASE


class Calib(Node):
    def __init__(self):
        super().__init__('wheelbase_calib')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.prev = None
        self.unwrapped = 0.0      # ±180도 경계를 넘어도 이어지는 누적 각도 (도)
        self.create_subscription(Float32, '/heading', self.cb, 10)

    def cb(self, msg):
        h = msg.data
        if self.prev is not None:
            d = h - self.prev
            if d > 180.0:
                d -= 360.0
            elif d < -180.0:
                d += 360.0
            self.unwrapped += d
        self.prev = h


def spin_for(node, sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def rotate(node, w, t):
    """w(rad/s)로 t초 회전 → 정지 → 관성 회전이 끝난 뒤 실제 회전 각도(도) 반환."""
    start = node.unwrapped
    cmd = Twist()
    cmd.angular.z = w
    end = time.time() + t
    while time.time() < end:
        node.pub.publish(cmd)
        spin_for(node, 0.05)
    stop = Twist()
    for _ in range(10):
        node.pub.publish(stop)
        spin_for(node, 0.05)
    spin_for(node, 2.0)
    return node.unwrapped - start


def main():
    ap = argparse.ArgumentParser(description='제자리 회전으로 WHEEL_BASE 보정')
    ap.add_argument('--w', type=float, default=0.6, help='회전 명령 속도 rad/s (기본 0.6)')
    ap.add_argument('--t', type=float, default=5.0, help='회전 명령 시간 s (기본 5)')
    ap.add_argument('--wheel-base', type=float, default=WHEEL_BASE,
                    help=f'브리지의 현재 WHEEL_BASE (기본 {WHEEL_BASE})')
    a = ap.parse_args()

    rclpy.init()
    node = Calib()
    print('IMU /heading 기다리는 중...')
    t_wait = time.time() + 5.0
    while node.prev is None and time.time() < t_wait:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.prev is None:
        print('[실패] /heading 이 들어오지 않음. imu_publisher 실행 여부 확인')
        return
    spin_for(node, 1.0)

    cmd_deg = math.degrees(a.w * a.t)
    print(f'명령: {a.w} rad/s x {a.t}초 = {cmd_deg:.1f}도 (왼쪽, 오른쪽 각 1번)\n')
    ratios = []
    try:
        for name, sign in (('왼쪽(반시계)', 1.0), ('오른쪽(시계)', -1.0)):
            input(f'Enter를 누르면 {name} 회전 시작 (Ctrl+C로 중단)...')
            act = rotate(node, sign * a.w, a.t)
            ratio = abs(act) / cmd_deg
            ratios.append(ratio)
            print(f'  {name}: 실제 {act:+.1f}도 / 명령 {sign * cmd_deg:+.1f}도 -> 비율 {ratio:.2f}')
            if act * sign < 0:
                print('  [주의] 실제 회전 방향이 명령과 반대. IMU의 INVERT_YAW 설정 확인')
    except KeyboardInterrupt:
        node.pub.publish(Twist())
        print('\n중단')
    finally:
        for _ in range(5):
            node.pub.publish(Twist())
            time.sleep(0.05)

    if ratios:
        avg = sum(ratios) / len(ratios)
        rec = a.wheel_base / avg
        print(f'\n평균 비율(실제/명령): {avg:.2f}')
        print(f'추천 WHEEL_BASE = {a.wheel_base} / {avg:.2f} = {rec:.3f}')
        if 0.95 <= avg <= 1.05:
            print('-> 오차 5% 이내. 변경 불필요')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
