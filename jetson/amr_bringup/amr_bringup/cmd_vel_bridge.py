#!/usr/bin/env python3
"""
모터 브리지 노드 (Yahboom 4채널 엔코더 모터 드라이버 보드)

/cmd_vel을 좌우 바퀴 속도로 바꿔 시리얼로 보내고 (스키드 조향: M1·M2 좌, M3·M4 우),
보드가 보내는 엔코더 값으로 실제 속도를 계산해 /wheel/odom으로 발행한다.

- 명령이 WATCHDOG_SEC 동안 없으면 정지
- 연결이 끊기면 재연결하고 모터 설정을 다시 전송
- 설정 유실에 대비해 RESYNC_SEC마다 설정 재전송
- 엔코더 속도가 명령과 크게 다르면 긴급 정지 후 설정 재전송

구독: /cmd_vel (geometry_msgs/Twist)
발행: /wheel/odom (nav_msgs/Odometry, 속도만)
"""
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

PORT = '/dev/yahboom_motor'   # udev 규칙으로 만든 고정 이름 (jetson/udev)
BAUD = 115200

# 모터 설정 (L형 520 모터)
MOTOR_TYPE = 1
MOTOR_PHASE = 40          # 감속비
MOTOR_LINE = 11           # 엔코더 자석링 라인 수
WHEEL_DIAMETER = 65.66    # mm. 67.00에서 실측 보정 (2m 주행 시 약 4cm 부족)
DEADZONE = 1900

WHEEL_BASE = 0.246   # 유효 바퀴 간격 (m). 회전 미끄러짐을 반영하는 값 (wheelbase_calib로 보정)
# $spd 단위는 mm/s (실측: $spd:80 → 22.8RPM × 바퀴 둘레 21.0cm ≈ 80mm/s)
SCALE = 1000         # m/s → mm/s
MAX_CMD = 300        # 속도 상한 300mm/s
WATCHDOG_SEC = 0.5      # 명령이 이 시간 동안 없으면 정지
RECONNECT_SEC = 1.0     # 재연결 시도 주기
RESYNC_SEC = 3.0        # 모터 설정 재전송 주기

# 엔코더: 보드가 "$MAll:M1,M2,M3,M4#" 형식으로 누적 펄스를 계속 보냄
ENCODER_READ_SEC = 0.05    # 20Hz
ENCODER_LOG_SEC = 0.5
STOP_THRESHOLD_MM_S = 1.0  # 미만이면 양자화 잡음으로 보고 0

# 이상 감지
SANITY_IDLE_MM_S = 20.0          # 정지 명령 중 이보다 빠르면 이상
SANITY_MAX_MM_S = MAX_CMD * 1.8  # 이보다 빠르면 설정 유실·폭주로 판단
SANITY_STOP_GRACE_SEC = 1.0      # 정지 명령 후 감속 구간은 검사하지 않음
SANITY_PERSIST_SEC = 0.5         # 이상 상태가 이 시간 이상 계속돼야 판정
SANITY_COOLDOWN_SEC = 3.0        # 조치 후 이 시간 동안 재조치하지 않음

# 엔코더 오독으로 속도가 순간적으로 튀는 값 거르기 (녹화에서 1.8m/s 확인)
# 한 번이면 버리고, 연속이면 실제 이상으로 보고 안전장치로 넘김
OUTLIER_MM_S = 800.0     # 물리적으로 불가능한 속도
OUTLIER_CONFIRM = 3

# /wheel/odom 분산
#   vx: 엔코더 기반이라 정확 (표준편차 약 0.02 m/s)
#   vy: 스키드 조향은 옆으로 움직이지 않음
#   vyaw: 회전 시 바퀴가 미끄러져 부정확 (EKF에서 미사용)
WHEEL_ODOM_TOPIC = '/wheel/odom'
VAR_VX = 0.02 ** 2
VAR_VY = 0.01 ** 2
VAR_VYAW = 0.05
VAR_UNUSED = 1e6

TICKS_PER_REV = MOTOR_LINE * 4 * MOTOR_PHASE   # 1760
MM_PER_TICK = math.pi * WHEEL_DIAMETER / TICKS_PER_REV

MOTOR_PARAM_CMDS = [
    f'$mtype:{MOTOR_TYPE}#'.encode(),
    f'$mphase:{MOTOR_PHASE}#'.encode(),
    f'$mline:{MOTOR_LINE}#'.encode(),
    f'$wdiameter:{WHEEL_DIAMETER:.3f}#'.encode(),
    f'$deadzone:{DEADZONE}#'.encode(),
]


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')
        self.ser = None
        self.connected = False
        self.try_connect()

        self.sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        self.last_cmd_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.watchdog)
        self.reconnect_timer = self.create_timer(RECONNECT_SEC, self.check_connection)
        # 전류 노이즈, 부팅 타이밍 등으로 설정이 유실될 수 있어 주기적으로 재전송
        self.resync_timer = self.create_timer(RESYNC_SEC, self.resync_params)

        self.rx_buf = b''
        self.prev_ticks = None
        self.prev_tick_time = None
        self.last_cmd_pair = (0, 0)      # 마지막으로 보낸 (좌, 우) 명령
        self.last_moving_cmd_time = 0.0  # 마지막으로 0이 아닌 명령을 보낸 시각
        self.idle_violation_start = None
        self.last_sanity_trigger = 0.0
        self.distance_m = 0.0            # 누적 주행 거리 (로그용)

        # 바퀴 오도메트리: 속도만 채우고 위치는 EKF가 계산
        self.wodom_pub = self.create_publisher(Odometry, WHEEL_ODOM_TOPIC, 10)
        self.wodom = Odometry()
        self.wodom.header.frame_id = 'odom'
        self.wodom.child_frame_id = 'base_link'
        pose_cov = [0.0] * 36
        for i in range(6):
            pose_cov[i * 7] = VAR_UNUSED
        self.wodom.pose.covariance = pose_cov
        twist_cov = [0.0] * 36
        for i, v in enumerate([VAR_VX, VAR_VY, VAR_UNUSED, VAR_UNUSED, VAR_UNUSED, VAR_VYAW]):
            twist_cov[i * 7] = v
        self.wodom.twist.covariance = twist_cov

        self.enc_timer = self.create_timer(ENCODER_READ_SEC, self.read_encoders)
        self.enc_log_accum = 0.0
        self.outlier_count = 0

    def try_connect(self):
        try:
            if self.ser:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = serial.Serial(PORT, BAUD, timeout=0.1)
            # 보드 부팅이 끝나기 전에 설정을 보내면 무시됨
            # (같은 명령에 가끔 훨씬 빠르게 반응하던 원인)
            time.sleep(1.5)
            self.send_init_sequence()
            self.connected = True
            self.get_logger().info(f'{PORT} 연결됨 (모터 파라미터 재설정 완료)')
        except Exception as e:
            self.connected = False
            self.get_logger().warn(f'연결 실패: {e} -- {RECONNECT_SEC}초 뒤 재시도')

    def send_init_sequence(self):
        # 정지 후 설정 전송. 보드가 놓치지 않도록 간격을 두고 2번 보냄
        for _ in range(2):
            self.ser.write(b"$spd:0,0,0,0#")
            time.sleep(0.05)
            for cmd in MOTOR_PARAM_CMDS:
                self.ser.write(cmd)
                time.sleep(0.05)

    def check_connection(self):
        if not self.connected:
            self.try_connect()

    def resync_params(self):
        """주행 중에도 보낼 수 있도록 정지 명령 없이 설정만 다시 보낸다."""
        if not self.connected:
            return
        for cmd in MOTOR_PARAM_CMDS:
            self.safe_write(cmd)

    def sanity_check(self, speeds):
        """보드는 명령 수신 응답이 없어서, 엔코더 속도와 명령을 비교해 이상을 감지한다.

        - 정지 명령인데 계속 움직임: 정지 명령이 전달되지 않았거나 보드가 이전 명령을 유지
        - 명령보다 훨씬 빠름: 모터 설정이 유실돼 명령을 다른 의미로 해석
        감지하면 긴급 정지 후 설정을 다시 보낸다.
        """
        now = time.time()
        lc, rc = self.last_cmd_pair
        max_actual = max(abs(v) for v in speeds)

        reason = None
        if max_actual > SANITY_MAX_MM_S:
            reason = "명령 대비 비정상적으로 빠름"
            self.idle_violation_start = None
        elif (lc == 0 and rc == 0
              and now - self.last_moving_cmd_time > SANITY_STOP_GRACE_SEC
              and max_actual > SANITY_IDLE_MM_S):
            # 감속이 끝났어야 할 시점인데 움직임: 계속되는지 확인
            if self.idle_violation_start is None:
                self.idle_violation_start = now
            elif now - self.idle_violation_start >= SANITY_PERSIST_SEC:
                reason = "정지 명령 후에도 계속 움직임"
        else:
            self.idle_violation_start = None

        if reason is None:
            return
        if now - self.last_sanity_trigger < SANITY_COOLDOWN_SEC:
            return
        self.last_sanity_trigger = now
        self.idle_violation_start = None

        self.get_logger().error(
            f'[안전장치] 비정상 감지({reason}) -- 명령 L={lc} R={rc}, '
            f'실제 최대={max_actual:.0f}mm/s. 긴급 정지 + 설정 재전송합니다.')
        self.safe_write(b"$spd:0,0,0,0#")
        try:
            self.ser.flush()
        except Exception:
            pass
        self.resync_params()

    def safe_write(self, data: bytes):
        if not self.connected:
            return
        try:
            self.ser.write(data)
        except Exception as e:
            self.connected = False
            self.get_logger().error(f'쓰기 실패, 연결 끊김으로 표시: {e}')

    def cmd_vel_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z

        left = linear - angular * WHEEL_BASE / 2.0   # 좌측 = 전진 속도 - 각속도 × 바퀴 간격/2
        right = linear + angular * WHEEL_BASE / 2.0  # 우측 = 전진 속도 + 각속도 × 바퀴 간격/2

        left_cmd = max(min(int(left * SCALE), MAX_CMD), -MAX_CMD)
        right_cmd = max(min(int(right * SCALE), MAX_CMD), -MAX_CMD)

        self.last_cmd_pair = (left_cmd, right_cmd)
        if left_cmd != 0 or right_cmd != 0:
            self.last_moving_cmd_time = time.time()
        cmd = f"$spd:{left_cmd},{left_cmd},{right_cmd},{right_cmd}#"
        self.safe_write(cmd.encode())
        self.last_cmd_time = self.get_clock().now()

    def publish_wheel_odom(self, speeds):
        """4바퀴 속도(mm/s)로 전진·회전 속도를 계산해 /wheel/odom으로 발행한다.

        전진 = (좌 + 우) / 2, 회전 = (우 - 좌) / 바퀴 간격 (반시계방향 +)
        회전 속도는 미끄러짐 때문에 부정확해서 EKF에서는 쓰지 않는다.
        """
        v_left = (speeds[0] + speeds[1]) / 2.0 / 1000.0    # m/s
        v_right = (speeds[2] + speeds[3]) / 2.0 / 1000.0
        m = self.wodom
        m.header.stamp = self.get_clock().now().to_msg()
        m.twist.twist.linear.x = (v_left + v_right) / 2.0
        m.twist.twist.linear.y = 0.0
        m.twist.twist.angular.z = (v_right - v_left) / WHEEL_BASE
        self.wodom_pub.publish(m)

    def read_encoders(self):
        """$MAll 프레임으로 바퀴 속도와 누적 거리를 계산한다. 입력 버퍼를 비우는 역할도 한다."""
        if not self.connected:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.rx_buf += self.ser.read(n)
        except Exception as e:
            self.connected = False
            self.get_logger().error(f'읽기 실패, 연결 끊김으로 표시: {e}')
            return

        if len(self.rx_buf) > 8192:
            self.rx_buf = self.rx_buf[-2048:]

        ticks = self._latest_mall_frame()
        if ticks is None:
            return

        now = time.time()
        if self.prev_ticks is not None:
            dt = now - self.prev_tick_time
            if dt > 0:
                speeds = []
                dists_mm = []
                for i in range(4):
                    d_ticks = ticks[i] - self.prev_ticks[i]
                    d_mm = d_ticks * MM_PER_TICK
                    v = d_mm / dt
                    if abs(v) < STOP_THRESHOLD_MM_S:
                        v = 0.0
                        d_mm = 0.0
                    speeds.append(v)
                    dists_mm.append(d_mm)

                # 이상값 필터
                max_v = max(abs(v) for v in speeds)
                if max_v > OUTLIER_MM_S:
                    self.outlier_count += 1
                    if self.outlier_count < OUTLIER_CONFIRM:
                        # 튄 값은 기준으로 삼지 않음 (다음 값을 직전 정상 값과 비교)
                        self.get_logger().warn(
                            f'[필터] 엔코더 이상값 무시: 최대 {max_v:.0f}mm/s '
                            f'(M1={speeds[0]:+.0f} M2={speeds[1]:+.0f} M3={speeds[2]:+.0f} M4={speeds[3]:+.0f})')
                        return
                    # 연속 이상값: 폭주 또는 보드 재시작(누적값 초기화).
                    # 안전장치로 넘기고 현재 값을 새 기준으로 삼음
                    self.sanity_check(speeds)
                    self.prev_ticks = ticks
                    self.prev_tick_time = now
                    self.outlier_count = 0
                    return
                self.outlier_count = 0

                delta_m = (sum(dists_mm) / 4.0) / 1000.0   # 4바퀴 평균
                self.distance_m += delta_m

                self.sanity_check(speeds)
                self.publish_wheel_odom(speeds)

                self.enc_log_accum += dt
                if self.enc_log_accum >= ENCODER_LOG_SEC:
                    self.enc_log_accum = 0.0
                    lc, rc = self.last_cmd_pair
                    self.get_logger().info(
                        f'거리={self.distance_m:6.3f}m | 명령 L={lc:+4d} R={rc:+4d} | '
                        f'실제 M1={speeds[0]:+6.1f} M2={speeds[1]:+6.1f} '
                        f'M3={speeds[2]:+6.1f} M4={speeds[3]:+6.1f} mm/s')

        self.prev_ticks = ticks
        self.prev_tick_time = now

    def _latest_mall_frame(self):
        """버퍼에서 가장 최근의 완전한 $MAll 프레임을 파싱한다."""
        try:
            s = self.rx_buf.decode('utf-8', errors='ignore')
        except Exception:
            return None
        idx = s.rfind('$MAll:')
        if idx < 0:
            return None
        end = s.find('#', idx)
        if end < 0:
            return None
        body = s[idx + len('$MAll:'):end]
        try:
            parts = [int(x) for x in body.split(',')]
        except ValueError:
            return None
        if len(parts) < 4:
            return None
        self.rx_buf = self.rx_buf[-256:]
        return parts[:4]

    def watchdog(self):
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if elapsed > WATCHDOG_SEC:
            if self.last_cmd_pair != (0, 0):
                # 감속 유예 시간을 워치독이 멈춘 시점부터 계산
                self.last_cmd_pair = (0, 0)
                self.last_moving_cmd_time = time.time()
            self.safe_write(b"$spd:0,0,0,0#")

    def destroy_node(self):
        self.get_logger().info('모터 정지 후 종료')
        self.safe_write(b"$spd:0,0,0,0#")
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
