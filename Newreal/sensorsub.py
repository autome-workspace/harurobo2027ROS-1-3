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
from sensor_msgs.msg import Image, LaserScan

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from hoge import labelingAll  # noqa: E402

TWIST_DRIVE_MAX_YAW = 0.5


def compute_yaw_command(
    offset,
    tolerance: float,
    img_width: int,
    kp_yaw: float = 0.8,
    max_yaw: float = 0.35,
    min_yaw: float = 0.0,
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
        default_cmd_vel_topic: str = '/cmd_vel_preview',
    ):
        super().__init__('sensor_subscriber')
        self.declare_parameters('', [
            ('save_img', default_save_img),
            ('verbose', default_verbose),
            ('cmd_vel_topic', default_cmd_vel_topic),
            ('kp_yaw', 0.8),
            ('max_yaw', 0.35),
            ('min_yaw', 0.0),
            ('sensor_timeout', 0.3),
        ])
        self.save_img = bool(self.get_parameter('save_img').value)
        self.verbose = bool(self.get_parameter('verbose').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_yaw = min(abs(float(self.get_parameter('max_yaw').value)), TWIST_DRIVE_MAX_YAW)
        self.min_yaw = max(0.0, float(self.get_parameter('min_yaw').value))
        self.sensor_timeout = max(0.05, float(self.get_parameter('sensor_timeout').value))

        self.bridge = CvBridge()
        self.latest_frame = None   # OpenCV画像 (np.ndarray, BGR, shape=(H, W, 3))
        self.frame_received_at = None
        self.latest_scan = None    # sensor_msgs.msg.LaserScan

        # カメラは BEST_EFFORT で配信されているため qos_profile_sensor_data を指定
        self.create_subscription(
            Image,
            '/camera/image_raw',
            self.on_image,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan,
            '/scan',
            self.on_scan,
            qos_profile_sensor_data,
        )

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)

        # 20Hz（0.05秒ごと）に最新データを使って処理・速度指令配信する
        self.create_timer(0.05, self.process)
        self.get_logger().info(
            f'SensorSubscriber started (cmd_vel={self.cmd_vel_topic}, '
            f'save_img={self.save_img}, verbose={self.verbose})'
        )

    def on_image(self, msg: Image):
        # ROSのImageメッセージをOpenCV用NumPy配列(BGR)に変換
        # 画像に直接描き込む可能性があるため .copy() している
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()
        self.frame_received_at = time.monotonic()

    def on_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def process(self):
        cmd = Twist()
        now = time.monotonic()

        if (
            self.latest_frame is None
            or self.frame_received_at is None
            or now - self.frame_received_at > self.sensor_timeout
        ):
            self.cmd_pub.publish(cmd)
            if self.latest_frame is not None:
                self.get_logger().warning(
                    'カメラ画像がタイムアウトしたため停止指令を送信しています。',
                    throttle_duration_sec=1.0,
                )
            return

        frame = self.latest_frame  # np.ndarray (H, W, 3), uint8, BGR
        blurred = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        offset, tolerance = labelingAll(
            hsv,
            save_img=self.save_img,
            verbose=self.verbose,
        )
        wz, state_label = compute_yaw_command(
            offset,
            tolerance,
            frame.shape[1],
            kp_yaw=self.kp_yaw,
            max_yaw=self.max_yaw,
            min_yaw=self.min_yaw,
        )
        cmd.angular.z = wz

        # LiDAR データが受信されていれば後段の距離制御などに利用可能
        scan_count = len(self.latest_scan.ranges) if self.latest_scan is not None else 0

        self.cmd_pub.publish(cmd)
        offset_text = 'None' if offset is None else f'{offset:+.1f}px'
        self.get_logger().info(
            f'{state_label}: offset={offset_text} (許容: 0..{tolerance:.1f}px), '
            f'wz={wz:+.3f} rad/s, scan_points={scan_count}',
            throttle_duration_sec=0.5,
        )

    def destroy_node(self):
        self.cmd_pub.publish(Twist())
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description='Camera + LiDAR ball alignment subscriber')
    parser.add_argument('--save-img', action='store_true', help='labelingAllのデバッグ画像を保存する')
    parser.add_argument('--verbose', action='store_true', help='labelingAllの標準出力ログを有効化する')
    parser.add_argument('--cmd-vel', action='store_true', help='出力先を/cmd_velに切り替える（既定: /cmd_vel_preview）')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = SensorSubscriber(
        default_save_img=args.save_img,
        default_verbose=args.verbose,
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
