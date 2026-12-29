#!/usr/bin/env python3
"""假视觉目标发布器 —— 真机无桨静态 MISSION 测试专用 (替代 airsim_tracker)。

在 /fpv/gimbal (桥的云台融合位姿) 驱动下, 发布一个保持在相机 FOV 中心附近的
假 bbox 检测 + tracker 状态, 使 drone_interceptor 与 custom_link_bridge 的完整视觉链路在
没有任何相机/检测器的情况下运转 (云台瞄准用的视线由桥从框中心自己推, 2026-11-30 起):

  /fpv/target_bbox   vision_msgs/Detection2D  检测框 (像素, 中心 = 图像中心 + 偏移)
  /fpv/tracker_state std_msgs/Int8            0 检测中 / 1 发现 / 2 跟踪 / 3 丢失
  (订阅) /fpv/gimbal  sensor_msgs/Imu          发布节拍 + 时间戳来源
  (订阅) /fpv/tracker_trigger std_msgs/Header  ON 启动 / OFF 停止 / DISMISS 忽略
                                               (与真 tracker 的起桨边沿语义一致)

关键约定 (见 interceptor_node.cpp bbox_callback /
camera_pose_history.h at()):
  * bbox.header.stamp 必须与 /fpv/gimbal 的某帧 stamp 一致 —— 这里逐字复制驱动帧的
    stamp, 保证节点的 gimbal_history_ 精确匹配 (或落入 <=50 ms 的零阶保持窗)。
  * bbox 中心是绝对像素坐标: 拦截器节点自己减主点 (它所跑 profile 的 camera 段,
    config/interceptor_params.yaml), 再用匹配的相机位姿把像素反投影成视线
    (guidance_limits.h pixelToLosNav)。
  * 尺寸 (size_x/size_y) 不换算距离: 节点的距离是尺度无关距离 = 自机闭合速度 / 光学膨胀,
    框尺寸只是膨胀估计器 (leso_guidance.h EtaSlopeEstimator) 的输入。距离只在自机闭合速度
    >= 6 m/s (LesoParams::vc_own_floor) 时形成; 台架上机体平移锁死、闭合速度≈0, 所以无桨
    MISSION 测试里距离永远不会形成 (range_valid=false), 导引按"手中无距离"的发射段律跑
    (距离键控的律不动作, 限速用 controller.quarantine_speed_ceiling)。2026-12-28 前的
    imm_ukf 后端才按框宽单目测距 (r = focal * w_guess / size_x), 已随之删除。
  * 两个消费者各按自己的 camera 段减主点: drone_interceptor (interceptor_params.yaml,
    2026-12-07 起是真机相机 1920x1200 @ 71.51°, 主点 960/600) 和, 自 2026-11-30, 桥的
    MISSION 云台环 (apm_bridge README "Target box and line of sight";
    custom_link_parameters.yaml 的 camera 段, 2026-12-07 起同为 1920x1200)。
    --image-width/height 的默认值取拦截器那份 (test/leso_params_consistency_test.py 钉住两者
    一致); 换相机、或让拦截器跑别的 profile (bench_rig_params.yaml 仍是 1536x960) 时用
    --image-width/--image-height 指明, 否则默认的"画面中心"目标不在主点上。
  * frame_id 非空 = 有效检测 (空串 = 丢失)。

用法 (先 source ROS + 工作区):
  python3 fake_bbox_publisher.py                     # 等 arm 边沿 ON 后自动发布
  python3 fake_bbox_publisher.py --always-on         # 无需 ON 立即发布 (预检查用)
  python3 fake_bbox_publisher.py --bbox-width 120 --rate 30
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Header, Int8
from vision_msgs.msg import BoundingBox2D, Detection2D

STATE_DETECTING, STATE_FOUND, STATE_TRACKING, STATE_LOST = 0, 1, 2, 3


class FakeBboxPublisher(Node):
    def __init__(self, args):
        super().__init__("fake_bbox_publisher")
        self.args = args
        self.active = args.always_on
        self.activated_at = time.monotonic() if self.active else None
        self.state_sent = None
        self.last_pub_mono = 0.0
        self.last_pub_stamp = 0.0
        self.pub_count = 0
        self.gimbal_count = 0
        self.last_gimbal_mono = None
        self.min_period = 1.0 / args.rate if args.rate > 0 else 0.0
        self.next_heartbeat = 0.0
        self.next_report = time.monotonic() + 5.0

        qos_be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.detection_pub = self.create_publisher(Detection2D, "/fpv/target_bbox", 10)
        self.state_pub = self.create_publisher(Int8, "/fpv/tracker_state", 10)
        self.gimbal_sub = self.create_subscription(Imu, "/fpv/gimbal", self.gimbal_cb, qos_be)
        self.trigger_sub = self.create_subscription(
            Header, "/fpv/tracker_trigger", self.trigger_cb, 10)

        self.cx = args.image_width / 2.0 + args.offset_x
        self.cy = args.image_height / 2.0 + args.offset_y
        self.get_logger().info(
            "fake_bbox_publisher ready: center=(%.1f,%.1f) px size=%.0fx%.0f px "
            "rate=%.0f Hz lock_delay=%.1f s always_on=%d (box centre only: the node's range "
            "is its own scale-free one, never formed on a locked bench)"
            % (self.cx, self.cy, args.bbox_width, args.bbox_height, args.rate,
               args.lock_delay, self.active))
        if not self.active:
            self.get_logger().info("waiting for /fpv/tracker_trigger ON (arm edge) ...")

    # ---- /fpv/tracker_trigger: ON 启动 / OFF 停止 / DISMISS 忽略 ----
    def trigger_cb(self, msg):
        frame = msg.frame_id
        if frame == "ON" and not self.active:
            self.active = True
            self.activated_at = time.monotonic()
            self.state_sent = None
            self.publish_state(STATE_FOUND, "target found")
            self.state_sent = STATE_FOUND
            self.get_logger().info("ON received -> publishing fake detections")
        elif frame == "OFF" and self.active:
            self.active = False
            self.publish_state(STATE_LOST, "tracker off")
            self.get_logger().info("OFF received -> stopped")
        elif frame in ("MISSION", "DISMISS"):
            self.get_logger().info("%s frame ignored (tracker keeps running)" % frame)

    def publish_state(self, value, label):
        self.state_pub.publish(Int8(data=value))
        self.get_logger().info("tracker_state -> %d (%s)" % (value, label))

    # ---- /fpv/gimbal: 发布节拍 + 时间戳来源 ----
    def gimbal_cb(self, msg):
        self.gimbal_count += 1
        self.last_gimbal_mono = time.monotonic()
        if not self.active:
            return
        now = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0 or stamp <= self.last_pub_stamp:
            return
        if now - self.last_pub_mono < self.min_period:
            return

        # --- Detection2D: stamp 逐字复制 gimbal 帧 ---
        det = Detection2D()
        det.header.stamp = msg.header.stamp
        det.header.frame_id = "camera_frame"
        det.bbox = BoundingBox2D()
        det.bbox.center.position.x = float(self.cx)
        det.bbox.center.position.y = float(self.cy)
        det.bbox.size_x = float(self.args.bbox_width)
        det.bbox.size_y = float(self.args.bbox_height)
        self.detection_pub.publish(det)

        self.last_pub_mono = now
        self.last_pub_stamp = stamp
        self.pub_count += 1

        # --- tracker_state: FOUND -> TRACKING (锁存一次 + 心跳) ---
        if self.state_sent != STATE_TRACKING and self.activated_at is not None and \
                now - self.activated_at >= self.args.lock_delay:
            self.publish_state(STATE_TRACKING, "tracking")
            self.state_sent = STATE_TRACKING
            self.next_heartbeat = now + 5.0
        elif self.state_sent == STATE_TRACKING and now >= self.next_heartbeat:
            self.state_pub.publish(Int8(data=STATE_TRACKING))
            self.next_heartbeat = now + 5.0

    def report(self):
        now = time.monotonic()
        if now < self.next_report:
            return
        self.next_report = now + 5.0
        gimbal_age = (now - self.last_gimbal_mono) if self.last_gimbal_mono else None
        self.get_logger().info(
            "active=%d published=%d gimbal_msgs=%d gimbal_age=%s"
            % (self.active, self.pub_count, self.gimbal_count,
               ("%.2fs" % gimbal_age) if gimbal_age is not None else "never"))
        if gimbal_age is not None and gimbal_age > 3.0:
            self.get_logger().warn(
                "/fpv/gimbal stale (>3s): bridge or gimbal port down — detections stalled")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--rate", type=float, default=30.0,
                        help="detection publish rate (Hz, 挂靠 gimbal 帧)")
    parser.add_argument("--bbox-width", type=float, default=80.0,
                        help="bbox 宽 (px; 只是节点光学膨胀估计器的尺寸输入, 不换算距离)")
    parser.add_argument("--bbox-height", type=float, default=80.0, help="bbox 高 (px)")
    parser.add_argument("--offset-x", type=float, default=0.0,
                        help="目标相对图像中心的水平偏移 (px, +右)")
    parser.add_argument("--offset-y", type=float, default=0.0,
                        help="目标相对图像中心的垂直偏移 (px, +下)")
    parser.add_argument("--image-width", type=int, default=1920,
                        help="相机图像宽 (px): 默认是拦截器 yaml 的 camera.width_px, 两处须一致")
    parser.add_argument("--image-height", type=int, default=1200, help="相机图像高 (px)")
    parser.add_argument("--lock-delay", type=float, default=0.5,
                        help="ON 到 tracker_state=2(Tracking) 的延迟 (s)")
    parser.add_argument("--always-on", action="store_true",
                        help="启动即发布 (不等 arm 边沿 ON; 预检查用)")
    args = parser.parse_args()

    rclpy.init()
    node = FakeBboxPublisher(args)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.report()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
