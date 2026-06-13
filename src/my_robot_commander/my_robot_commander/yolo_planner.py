#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, CameraInfo
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import math


class YoloIKNode(Node):
    def __init__(self):
        super().__init__('yolo_ik_node')

        # ── D455 RGB 1280×720 defaults (overridden by /camera_info if received) ──
        self.fx = 642.29
        self.fy = 641.56
        self.cx_cam = 652.59
        self.cy_cam = 360.33
        self.intrinsics_received = False

        # ── Current joint angles ──
        self.q = [0.0, 0.0]   # [θ₀, θ₁, θ₂, θ_cam]
        self.got_joints = False

        # ── Latest detection (bbox centre in pixels, confidence flag) ──
        self.det_u = None
        self.det_v = None
        self.det_valid = False

    
        # ── Joint limits ──
        self.q0_lim = (-math.pi, math.pi)
        self.q1_lim = (-2*math.pi/3,2*math.pi/3 )

        # ── YOLO ──
        self.model = YOLO('/home/gurvesh/ros2_ws/hand_yolov8n.pt')
        self.bridge = CvBridge()
        self.prev_delta_u = 0.0
        self.prev_delta_v = 0.0
        self.kd_x = 0.5 # more is more damping less overshoot
        self.kd_y = 0.5
        self.kp_x= 0.8 #more is faster but more overshoot
        self.kp_y= 1.0

        # ── QoS: BEST_EFFORT for camera (drops frames rather than blocking) ──
        cam_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── Subscribers ──
        self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.image_callback,
            cam_qos
        )
        self.create_subscription(
            CameraInfo,
            '/camera/camera/color/camera_info',
            self.camera_info_callback,
            cam_qos
        )
        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # ── Publisher ──
        self.traj_pub = self.create_publisher(
            JointTrajectory,
            '/joint_trajectory_controller/joint_trajectory',
            10
        )

        # ── 50 Hz control timer ──
        self.create_timer(0.02, self.control_loop)

        self.get_logger().info('YoloIKNode ready — 50 Hz control loop running.')

    # ────────────────────────────────────────────────────────────────
    # Camera intrinsics — read once from /camera_info K matrix
    # K = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
    # ────────────────────────────────────────────────────────────────
    def camera_info_callback(self, msg: CameraInfo):
        if not self.intrinsics_received:
            self.fx     = msg.k[0]   # K[0,0]
            self.fy     = msg.k[4]   # K[1,1]
            self.cx_cam = msg.k[2]   # K[0,2]
            self.cy_cam = msg.k[5]   # K[1,2]
            self.intrinsics_received = True
            self.get_logger().info(
                f'Intrinsics set: fx={self.fx:.2f} fy={self.fy:.2f} '
                f'cx={self.cx_cam:.2f} cy={self.cy_cam:.2f}'
            )

    # ────────────────────────────────────────────────────────────────
    # Joint states — keep current θ₀ θ₁ θ₂ θ_cam
    # ────────────────────────────────────────────────────────────────
    def joint_state_callback(self, msg: JointState):
        for i, name in enumerate(msg.name):
            if name == 'yaw_joint':
                self.q[0] = msg.position[i]
            elif name == 'pitch_joint':
                self.q[1] = msg.position[i]
        self.got_joints = True

    # ────────────────────────────────────────────────────────────────
    # Image callback — run YOLO, store bbox centre pixels only
    # ────────────────────────────────────────────────────────────────
    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        display_scale = 1.8  # change to whatever size you want
        display_frame = cv2.resize(frame, None, fx=display_scale, fy=display_scale)

        results = self.model(frame, verbose=False)

        self.det_valid = False

        for result in results:
            for box in result.boxes:
                # Target class: 0 = person/hand
                if int(box.cls[0]) != 0:
                    continue
                if float(box.conf[0]) < 0.5:
                    continue

                x1, y1, x2, y2 = box.xyxy[0].tolist()
                self.det_u = (x1 + x2) / 2.0   # bbox centre u (pixels)
                self.det_v = (y1 + y2) / 2.0   # bbox centre v (pixels)
                self.det_valid = True

                # Overlay for debug window (scaled to display_frame)
                cv2.rectangle(display_frame,
                              (int(x1 * display_scale), int(y1 * display_scale)),
                              (int(x2 * display_scale), int(y2 * display_scale)),
                              (0, 255, 0), 2)
                cv2.circle(display_frame,
                           (int(self.det_u * display_scale), int(self.det_v * display_scale)),
                           5, (0, 0, 255), -1)
                break   # use first valid detection only

        cv2.imshow('YOLO', display_frame)
        cv2.waitKey(1)

    # ────────────────────────────────────────────────────────────────
    # 50 Hz control loop — all IK math lives here
    # ────────────────────────────────────────────────────────────────
    def control_loop(self):
        if not self.got_joints:
            self.get_logger().warn('Waiting for /joint_states...', throttle_duration_sec=2.0)
            return
        if not self.det_valid:
            return   # no detection — hold position, publish nothing
        self.det_valid = False  # consume detection — one command per detection

        # ── Step 1: pixel error ──────────────────────────────────────
        # δu = u_bbox - cx_image,  δv = v_bbox - cy_image
        delta_u = self.det_u - self.cx_cam
        delta_v = self.det_v - self.cy_cam

        #very high value too much overshoot # very low value too many inputs controller not process
        # ── Skip if pixel error hasn't changed significantly since last command ──
        if abs(delta_u - self.prev_delta_u) < 20 and abs(delta_v - self.prev_delta_v) < 20:
            return

        # ── D term — rate of change of error ────────────────────────
        # d_delta_u/dt: how fast error is changing, opposes overshoot
        d_delta_u = delta_u - self.prev_delta_u
        d_delta_v = delta_v - self.prev_delta_v
        self.prev_delta_u = delta_u
        self.prev_delta_v = delta_v



        # ── Step 2: angular error via pinhole model ──────────────────
        # α_x = arctan(δu / fx)   — horizontal angle to object
        # α_y = arctan(δv / fy)   — vertical angle to object
        alpha_x = self.kp_x * math.atan2(delta_u, self.fx) - self.kd_x * math.atan2(d_delta_u, self.fx)
        alpha_y = self.kp_y * math.atan2(-delta_v, self.fy) - self.kd_y * math.atan2(-d_delta_v, self.fy)

        # ── Step 3: solve θ₀ (yaw) ───────────────────────────────────
     
        q0_new = self.q[0] + alpha_x
        q1_new = self.q[1] + alpha_y
            
        # ── Step 5: clamp to joint limits ────────────────────────────
        q0_new    = max(self.q0_lim[0], min(self.q0_lim[1], q0_new))
        q1_new    = max(self.q1_lim[0], min(self.q1_lim[1], q1_new))


        self.get_logger().info(
            f' δu={delta_u:.1f} δv={delta_v:.1f} | '
            f'αx={math.degrees(alpha_x):.2f}° αy={math.degrees(alpha_y):.2f}° | '
            f'q0={q0_new:.3f} q1={q1_new:.3f}'
        )

        # ── Step 6: publish to joint trajectory controller ───────────
        # time_from_start = 0.1s (one timer period — always fresh short horizon)
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names  = ['yaw_joint', 'pitch_joint']
        pt = JointTrajectoryPoint()
        pt.positions  = [q0_new, q1_new]
        pt.velocities = [0.0, 0.0]
        pt.time_from_start.sec     = 0
        pt.time_from_start.nanosec = 100_000_000   # 0.1 s
        traj.points = [pt]
        self.traj_pub.publish(traj)


def main(args=None):
    rclpy.init(args=args)
    node = YoloIKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()