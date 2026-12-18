#!/usr/bin/env python3
"""
UM7 IMU 노드

UM7 자이로의 yaw 각속도를 적분해 방향을 만들고 발행한다.
지자기 센서는 모터 자기장 간섭이 커서 쓰지 않는다.
UM7 시리얼 포트는 이 노드만 연다. 다른 노드는 아래 토픽을 구독해서 쓴다.

발행
  /heading       std_msgs/Float32  시작 시점 기준 방향 (도)
  /heading_rate  std_msgs/Float32  바이어스 보정된 각속도 (도/초)
  /imu/data      sensor_msgs/Imu   EKF 입력 (yaw, yaw rate, frame: base_link)
구독
  /cmd_vel       정지 구간 판단(ZUPT)에 사용
"""
import math
import time
import threading
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from um7py import UM7Serial

PORT = '/dev/ttyTHS1'   # 40핀 UART

# UM7은 NED(시계방향 +), ROS는 ENU(반시계방향 +)라서 부호를 뒤집음
INVERT_YAW = True

BIAS_CALIB_SEC = 5.0    # 시작 시 정지 상태에서 자이로 바이어스 측정
PUBLISH_PERIOD = 0.05   # 20Hz

# um7py 0.5.18은 각속도를 각도용 배율(91.02222)로 나눔. 각속도 배율은 16.0이 맞음
# (실측: 360도 돌렸을 때 heading이 약 63도만 증가)
UM7PY_RATE_SCALE_FIX = 91.02222 / 16.0

# 연속 패킷의 센서 시각 차이가 0 < dt <= 1초를 벗어나면 시스템 시계로 대체
SENSOR_DT_MAX = 1.0

# ZUPT (정지 구간 보정)
# 정지 중에도 남은 바이어스가 적분돼 방향이 흐름 (실측 약 0.011도/초, 5분에 3도 이상).
# 확실히 정지했을 때는 적분을 멈추고, 그때 측정값으로 바이어스를 천천히 갱신함.
# 정지 판단: 정지 명령 후 ZUPT_SETTLE_SEC 경과 + 최근 ZUPT_WINDOW_SEC 동안 각속도가 모두 임계값 미만
ZUPT_SETTLE_SEC = 2.0     # 감속·관성 회전이 최대 1.8초 (실측)
ZUPT_WINDOW_SEC = 1.0
ZUPT_RATE_THRESH = 1.0    # 도/초. 느린 회전을 정지로 오판하지 않도록
ZUPT_BIAS_LIMIT = 0.2     # 시작 바이어스 대비 허용 변화량 (도/초)
ZUPT_ALPHA = 0.02         # 바이어스 갱신 비율 (15Hz 기준 시정수 약 3초)

# /imu/data 공분산
IMU_FRAME = 'base_link'   # IMU 방향을 로봇 몸체 방향과 같게 취급
YAW_VAR = math.radians(2.0) ** 2     # 방향 표준편차 약 2도
RATE_VAR = math.radians(0.5) ** 2    # 각속도 표준편차 약 0.5도/초
TILT_VAR = 1e6                        # roll/pitch 미사용


def normalize_angle(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


class ImuPublisher(Node):
    def __init__(self):
        super().__init__('imu_publisher')

        self.heading_pub = self.create_publisher(Float32, '/heading', 10)
        self.rate_pub = self.create_publisher(Float32, '/heading_rate', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)

        self.imu_msg = Imu()
        self.imu_msg.header.frame_id = IMU_FRAME
        self.imu_msg.orientation_covariance = [TILT_VAR, 0.0, 0.0,
                                               0.0, TILT_VAR, 0.0,
                                               0.0, 0.0, YAW_VAR]           # yaw만 사용
        self.imu_msg.angular_velocity_covariance = [TILT_VAR, 0.0, 0.0,
                                                    0.0, TILT_VAR, 0.0,
                                                    0.0, 0.0, RATE_VAR]     # yaw rate만 사용
        # 가속도계 미사용 (ROS 규칙: 첫 원소 -1)
        self.imu_msg.linear_acceleration_covariance = [-1.0, 0.0, 0.0,
                                                       0.0, 0.0, 0.0,
                                                       0.0, 0.0, 0.0]

        self.get_logger().info(f'{PORT}에 IMU 연결 중...')
        self.um7 = UM7Serial(port_name=PORT)

        self.lock = threading.Lock()
        self.bias = 0.0
        self.heading = 0.0
        self.rate = 0.0
        self.last_stamp = None
        self.last_sensor_ts = None
        self.calibrating = True
        self.samples = []
        self.fallback_count = 0   # 시스템 시계로 대체한 횟수

        # ZUPT 상태
        self.last_nonzero_cmd_time = 0.0
        self.zupt_buf = deque()
        self.zupt_active = False
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        self.imu_thread = threading.Thread(target=self.read_imu_loop, daemon=True)
        self.imu_thread.start()

        self.get_logger().info(
            f'자이로 바이어스 측정 중 ({BIAS_CALIB_SEC}초) -- 차를 완전히 정지시켜 두세요...')
        time.sleep(BIAS_CALIB_SEC)

        with self.lock:
            if self.samples:
                self.bias = sum(self.samples) / len(self.samples)
            self.bias0 = self.bias
            self.calibrating = False
            self.heading = 0.0
            self.last_stamp = None
            self.last_sensor_ts = None
        self.get_logger().info(
            f'바이어스 = {self.bias:.4f} 도/초 -- 발행 시작 (heading 0에서 출발, /imu/data 포함)')

        self.timer = self.create_timer(PUBLISH_PERIOD, self.publish_state)

    def cmd_cb(self, msg: Twist):
        if abs(msg.linear.x) > 1e-6 or abs(msg.angular.z) > 1e-6:
            self.last_nonzero_cmd_time = time.time()

    def read_imu_loop(self):
        packet_count = 0
        last_count_log = time.time()
        for p in self.um7.recv_euler_broadcast():
            raw = p.yaw_rate * UM7PY_RATE_SCALE_FIX   # 실제 도/초로 보정
            rate = -raw if INVERT_YAW else raw
            now = time.time()          # 시스템 시계 (ZUPT 판단, 센서 시각 대체용)
            sensor_ts = p.time_stamp   # 센서가 측정한 시각 (적분에 사용)
            zupt_event = None
            with self.lock:
                if self.calibrating:
                    self.samples.append(rate)
                    self.last_stamp = now
                    self.last_sensor_ts = sensor_ts
                    continue
                corrected = rate - self.bias

                # ZUPT: 정지 상태면 적분을 멈추고 바이어스 갱신
                self.zupt_buf.append((now, rate))
                while now - self.zupt_buf[0][0] > ZUPT_WINDOW_SEC:
                    self.zupt_buf.popleft()
                window_full = (now - self.zupt_buf[0][0]) >= ZUPT_WINDOW_SEC * 0.8
                cmd_idle = (now - self.last_nonzero_cmd_time) > ZUPT_SETTLE_SEC
                quiet = all(abs(r - self.bias) < ZUPT_RATE_THRESH for _, r in self.zupt_buf)
                if cmd_idle and window_full and quiet:
                    mean_r = sum(r for _, r in self.zupt_buf) / len(self.zupt_buf)
                    self.bias += ZUPT_ALPHA * (mean_r - self.bias)
                    self.bias = max(self.bias0 - ZUPT_BIAS_LIMIT,
                                    min(self.bias0 + ZUPT_BIAS_LIMIT, self.bias))
                    corrected = 0.0
                    if not self.zupt_active:
                        self.zupt_active = True
                        zupt_event = self.bias
                else:
                    self.zupt_active = False

                self.rate = corrected

                # 적분 시간: 센서 시각 우선, 비정상이면 시스템 시계
                # (패킷이 몰려 도착해서 도착 시각으로 적분하면 값이 빠짐)
                dt = None
                if self.last_sensor_ts is not None:
                    d = sensor_ts - self.last_sensor_ts
                    if 0.0 < d <= SENSOR_DT_MAX:
                        dt = d
                if dt is None and self.last_stamp is not None:
                    self.fallback_count += 1
                    d = now - self.last_stamp
                    if d >= 3.0:
                        self.get_logger().warn(
                            f'[진단] 매우 큰 시간차 감지: {d:.2f}초 -- 이 구간은 반영하지 않음')
                    elif d > 0.0:
                        dt = d
                if dt is not None:
                    self.heading = normalize_angle(self.heading + corrected * dt)

                self.last_stamp = now
                self.last_sensor_ts = sensor_ts

            if zupt_event is not None:
                self.get_logger().info(
                    f'[ZUPT] 정지 감지 -- 방향 고정 ({self.heading:+.1f}도), '
                    f'바이어스 {zupt_event:+.4f}도/초 (시작 시 {self.bias0:+.4f})')

            # 30초마다 패킷 처리율 로그
            packet_count += 1
            if now - last_count_log >= 30.0:
                rate_hz = packet_count / (now - last_count_log)
                self.get_logger().info(
                    f'[진단] 초당 패킷 처리량: {rate_hz:.1f}Hz, '
                    f'센서 시각 대신 시스템 시계 사용: {self.fallback_count}회 '
                    f'(UM7 기본 브로드캐스트 주기 약 15Hz)')
                packet_count = 0
                self.fallback_count = 0
                last_count_log = now

    def publish_state(self):
        with self.lock:
            h, r = self.heading, self.rate
        self.heading_pub.publish(Float32(data=h))
        self.rate_pub.publish(Float32(data=r))

        yaw = math.radians(h)
        m = self.imu_msg
        m.header.stamp = self.get_clock().now().to_msg()
        m.orientation.x = 0.0
        m.orientation.y = 0.0
        m.orientation.z = math.sin(yaw / 2.0)
        m.orientation.w = math.cos(yaw / 2.0)
        m.angular_velocity.z = math.radians(r)
        self.imu_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ImuPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
