#!/usr/bin/env python3
import argparse
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Joy, LaserScan

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from hoge import labelingAll  # noqa: E402
from manual_drive import (  # noqa: E402
    TWIST_MAX_LINEAR as TWIST_DRIVE_MAX_LINEAR,
    TWIST_MAX_YAW as TWIST_DRIVE_MAX_YAW,
)

# ============================================================
# ユーザーが調整しやすい設定値（MVP用）
# ※ 速度をさらに上げたい場合は manual_drive.py の
#    TWIST_MAX_LINEAR / TWIST_MAX_YAW もあわせて引き上げてください
# ============================================================
MANUAL_MAX_LINEAR_MPS = 0.726  # PS4 左スティック最大時の並進速度 [m/s] (0.110 m/rad × 定格 6.6 rad/s)
MANUAL_MAX_YAW_RADPS = 6.60    # PS4 右スティック最大時の旋回速度 [rad/s] (モーター定格出力速度 6.6 rad/s)
JOY_DEADZONE = 0.12            # スティック不感帯（0.0〜1.0）

APPROACH_SPEED_MPS = 0.726     # ボール自動接近（前進）時の直進速度 [m/s] (定格 6.6 rad/s 相当)
KP_YAW = 6.6                   # 自動旋回の比例ゲイン（画面端で定格 6.6 rad/s に到達）
MAX_YAW = 6.60                 # 自動旋回の最大角速度 [rad/s] (モーター定格出力速度 6.6 rad/s)
MIN_YAW = 0.0                  # 摩擦対策の最低旋回速度（通常 0.0）

ALIGN_SETTLE_FRAMES = 3        # 0〜許容誤差内に連続 N フレーム入ったら前進開始
LOST_STOP_FRAMES = 5           # 前進中に None が連続 N フレーム続いたら停止・終了

BUTTON_TRIANGLE = 3            # △ボタン：ボール自動接近 開始
BUTTON_CROSS = 0               # ×ボタン：ボール自動接近 終了・中止
AXIS_FORWARD = 1               # 左スティック上下
AXIS_LEFT = 0                  # 左スティック左右
AXIS_YAW = 2                   # 右スティック左右

SENSOR_TIMEOUT_S = 0.3         # カメラ画像の鮮度切れ判定時間 [秒]
# ============================================================


def shape_axis(value: float, deadzone: float) -> float:
    """Apply symmetric deadzone and rescale remaining travel to [-1, 1]."""
    if not math.isfinite(value):
        return 0.0
    value = max(-1.0, min(1.0, value))
    if abs(value) <= deadzone:
        return 0.0
    return math.copysign((abs(value) - deadzone) / (1.0 - deadzone), value)


def compute_yaw_command(
    offset,
    tolerance: float,
    img_width: int,
    kp_yaw: float = KP_YAW,
    max_yaw: float = MAX_YAW,
    min_yaw: float = MIN_YAW,
) -> tuple[float, str]:
    """Return (angular_z [rad/s], status_label) to bring offset into [0, tolerance].

    offset = img_w / 2 - center_x:
      - offset < 0: ball is right of center -> turn right (angular.z < 0)
      - offset > tolerance: ball is left of tolerance -> turn left (angular.z > 0)
      - 0 <= offset <= tolerance: aligned -> stop (angular.z = 0.0)
    """
    if (
        offset is None
        or not math.isfinite(offset)
        or not math.isfinite(tolerance)
        or tolerance < 0
        or img_width <= 0
    ):
        return 0.0, '未検出（停止）'

    if 0.0 <= offset <= tolerance:
        return 0.0, '許容範囲内（停止）'

    if offset < 0.0:
        error_px = offset
        status = '右旋回'
    else:
        error_px = offset - tolerance
        status = '左旋回'

    capped_max_yaw = min(abs(max_yaw), TWIST_DRIVE_MAX_YAW)
    wz = kp_yaw * (error_px / (img_width / 2.0))
    if min_yaw > 0.0 and abs(wz) < min_yaw:
        wz = math.copysign(min_yaw, wz)
    wz = max(-capped_max_yaw, min(capped_max_yaw, wz))
    return float(wz), status


class SensorSubscriber(Node):
    def __init__(
        self,
        *,
        default_save_img: bool = False,
        default_verbose: bool = False,
        default_always_detect: bool = False,
        default_cmd_vel_topic: str = '/cmd_vel_preview',
    ):
        super().__init__('sensor_subscriber')
        self.declare_parameters('', [
            ('save_img', default_save_img),
            ('verbose', default_verbose),
            ('always_detect', default_always_detect),
            ('cmd_vel_topic', default_cmd_vel_topic),
            ('manual_max_linear', MANUAL_MAX_LINEAR_MPS),
            ('manual_max_yaw', MANUAL_MAX_YAW_RADPS),
            ('joy_deadzone', JOY_DEADZONE),
            ('approach_speed', APPROACH_SPEED_MPS),
            ('kp_yaw', KP_YAW),
            ('max_yaw', MAX_YAW),
            ('min_yaw', MIN_YAW),
            ('align_settle_frames', ALIGN_SETTLE_FRAMES),
            ('lost_stop_frames', LOST_STOP_FRAMES),
            ('sensor_timeout', SENSOR_TIMEOUT_S),
        ])
        self.save_img = bool(self.get_parameter('save_img').value)
        self.verbose = bool(self.get_parameter('verbose').value)
        self.always_detect = bool(self.get_parameter('always_detect').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.manual_max_linear = min(abs(float(self.get_parameter('manual_max_linear').value)), TWIST_DRIVE_MAX_LINEAR)
        self.manual_max_yaw = min(abs(float(self.get_parameter('manual_max_yaw').value)), TWIST_DRIVE_MAX_YAW)
        self.joy_deadzone = max(0.0, min(0.95, float(self.get_parameter('joy_deadzone').value)))
        self.approach_speed = min(abs(float(self.get_parameter('approach_speed').value)), TWIST_DRIVE_MAX_LINEAR)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_yaw = min(abs(float(self.get_parameter('max_yaw').value)), TWIST_DRIVE_MAX_YAW)
        self.min_yaw = max(0.0, float(self.get_parameter('min_yaw').value))
        self.align_settle_frames = max(1, int(self.get_parameter('align_settle_frames').value))
        self.lost_stop_frames = max(1, int(self.get_parameter('lost_stop_frames').value))
        self.sensor_timeout = max(0.05, float(self.get_parameter('sensor_timeout').value))

        self.bridge = CvBridge()
        self.latest_frame = None
        self.frame_received_at = None
        self.latest_scan = None

        self.state = 'MANUAL'  # MANUAL -> AUTO_ALIGN -> AUTO_APPROACH -> MANUAL
        self.manual_cmd = (0.0, 0.0, 0.0)
        self.prev_triangle = False
        self.prev_cross = False
        self.align_count = 0
        self.lost_count = 0

        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Joy, '/joy', self.on_joy, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)

        # 20Hz（0.05秒ごと）で制御ループを回す
        self.create_timer(0.05, self.process)
        self.get_logger().info(
            f'SensorSubscriber started (cmd_vel={self.cmd_vel_topic}, '
            f'save_img={self.save_img}, verbose={self.verbose}, '
            f'settle_N={self.align_settle_frames}, lost_N={self.lost_stop_frames})'
        )

    def on_image(self, msg: Image):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()
        self.frame_received_at = time.monotonic()

    def on_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def cancel_auto(self, reason: str):
        if self.state != 'MANUAL':
            self.get_logger().info(f'ボール自動接近終了 ({self.state} -> MANUAL): {reason}')
        self.state = 'MANUAL'
        self.align_count = 0
        self.lost_count = 0
        self.cmd_pub.publish(Twist())

    def on_joy(self, msg: Joy):
        if len(msg.axes) > max(AXIS_FORWARD, AXIS_LEFT, AXIS_YAW):
            vx = shape_axis(msg.axes[AXIS_FORWARD], self.joy_deadzone) * self.manual_max_linear
            vy = shape_axis(msg.axes[AXIS_LEFT], self.joy_deadzone) * self.manual_max_linear
            wz = shape_axis(msg.axes[AXIS_YAW], self.joy_deadzone) * self.manual_max_yaw
            self.manual_cmd = (vx, vy, wz)

        triangle = len(msg.buttons) > BUTTON_TRIANGLE and msg.buttons[BUTTON_TRIANGLE] == 1
        cross = len(msg.buttons) > BUTTON_CROSS and msg.buttons[BUTTON_CROSS] == 1
        triangle_edge = triangle and not self.prev_triangle
        cross_edge = cross and not self.prev_cross
        self.prev_triangle = triangle
        self.prev_cross = cross

        if (cross or cross_edge) and self.state != 'MANUAL':
            self.cancel_auto('×ボタンによる中止')
        elif triangle_edge and self.state == 'MANUAL':
            self.state = 'AUTO_ALIGN'
            self.align_count = 0
            self.lost_count = 0
            self.get_logger().info('△ボタン検出: ボール自動接近を開始します (AUTO_ALIGN)')

    def detect_ball(self, frame: np.ndarray):
        blurred = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        return labelingAll(hsv, save_img=self.save_img, verbose=self.verbose)

    def frame_is_fresh(self, now: float) -> bool:
        return (
            self.latest_frame is not None
            and self.frame_received_at is not None
            and (now - self.frame_received_at) <= self.sensor_timeout
        )

    def process(self):
        cmd = Twist()
        now = time.monotonic()

        if self.state == 'MANUAL':
            vx, vy, wz = self.manual_cmd
            cmd.linear.x = float(vx)
            cmd.linear.y = float(vy)
            cmd.angular.z = float(wz)
            if self.always_detect and self.frame_is_fresh(now):
                offset, tolerance = self.detect_ball(self.latest_frame)
                offset_text = 'None' if offset is None else f'{offset:+.1f}px'
                self.get_logger().info(
                    f'MANUAL(検出確認): offset={offset_text} (許容: 0..{tolerance:.1f}px)',
                    throttle_duration_sec=1.0,
                )
            self.cmd_pub.publish(cmd)
            return

        if not self.frame_is_fresh(now):
            if self.state == 'AUTO_APPROACH':
                self.cancel_auto('カメラ画像タイムアウトにより安全停止')
                return
            self.align_count = 0
            self.cmd_pub.publish(cmd)
            self.get_logger().warning(
                'AUTO_ALIGN: カメラ画像待ち/タイムアウトのため停止中',
                throttle_duration_sec=1.0,
            )
            return

        frame = self.latest_frame
        offset, tolerance = self.detect_ball(frame)

        if self.state == 'AUTO_ALIGN':
            if offset is None:
                self.align_count = 0
                wz, label = 0.0, '未検出（停止）'
            elif 0.0 <= offset <= tolerance:
                self.align_count += 1
                wz, label = 0.0, f'範囲内確認 ({self.align_count}/{self.align_settle_frames})'
                if self.align_count >= self.align_settle_frames:
                    self.state = 'AUTO_APPROACH'
                    self.align_count = 0
                    self.lost_count = 0
                    self.get_logger().info('旋回完了 → 直進接近へ移行 (AUTO_APPROACH)')
            else:
                self.align_count = 0
                wz, label = compute_yaw_command(
                    offset,
                    tolerance,
                    frame.shape[1],
                    kp_yaw=self.kp_yaw,
                    max_yaw=self.max_yaw,
                    min_yaw=self.min_yaw,
                )
            cmd.angular.z = wz
            offset_text = 'None' if offset is None else f'{offset:+.1f}px'
            self.get_logger().info(
                f'AUTO_ALIGN [{label}]: offset={offset_text} (0..{tolerance:.1f}px), wz={wz:+.3f}',
                throttle_duration_sec=0.5,
            )

        elif self.state == 'AUTO_APPROACH':
            if offset is None:
                self.lost_count += 1
                if self.lost_count >= self.lost_stop_frames:
                    self.cancel_auto(f'None が連続 {self.lost_count} フレーム続いたため接近完了')
                    return
                cmd.linear.x = float(self.approach_speed)
                self.get_logger().info(
                    f'AUTO_APPROACH: 未検出猶予 ({self.lost_count}/{self.lost_stop_frames}), vx={cmd.linear.x:+.2f}',
                    throttle_duration_sec=0.25,
                )
            else:
                self.lost_count = 0
                cmd.linear.x = float(self.approach_speed)
                self.get_logger().info(
                    f'AUTO_APPROACH: 直進中 offset={offset:+.1f}px, vx={cmd.linear.x:+.2f}',
                    throttle_duration_sec=0.5,
                )

        self.cmd_pub.publish(cmd)

    def destroy_node(self):
        if rclpy.ok():
            try:
                self.cmd_pub.publish(Twist())
            except Exception:
                pass
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description='PS4 manual drive + ball auto approach node')
    parser.add_argument('--save-img', action='store_true', help='labelingAllのデバッグ画像を保存する')
    parser.add_argument('--verbose', action='store_true', help='labelingAllの標準出力ログを有効化する')
    parser.add_argument('--always-detect', action='store_true', help='手動モード中も画像検出ログを出す')
    parser.add_argument('--cmd-vel', action='store_true', help='出力先を/cmd_velに切り替える（既定: /cmd_vel_preview）')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = SensorSubscriber(
        default_save_img=args.save_img,
        default_verbose=args.verbose,
        default_always_detect=args.always_detect,
        default_cmd_vel_topic='/cmd_vel' if args.cmd_vel else '/cmd_vel_preview',
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
