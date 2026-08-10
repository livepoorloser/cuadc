#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Independent bucket/color/auto visual-drop controller for CUADC ROS1.

The node does not change the tuned hover/waypoint controller. It is active only
in configured FSM states (normally EXEC_VISION), outputs horizontal local ENU
velocity, and publishes a completion signal after a stable drop condition.
"""

import math
import threading
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from fsm_msgs.msg import fsm
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse


class AxisPID:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = abs(integral_limit)
        self.integral = 0.0
        self.prev_error: Optional[float] = None

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        dt = max(dt, 1e-3)
        self.integral += error * dt
        self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral))
        derivative = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative


class VisualDropNode:
    VALID_MODES = ("bucket", "color", "auto")

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.bridge = CvBridge()

        # Mode / state gate
        self.mode = str(rospy.get_param("~Mode/value", "auto")).strip().lower()
        if self.mode not in self.VALID_MODES:
            rospy.logwarn("Unknown mode '%s', using auto", self.mode)
            self.mode = "auto"
        self.require_fsm = bool(rospy.get_param("~Mode/require_fsm", True))
        self.active_states = set(rospy.get_param("~Mode/active_states", ["EXEC_VISION"]))
        self.manual_enabled = bool(rospy.get_param("~Mode/enabled", True))
        self.auto_reset_on_state_entry = bool(rospy.get_param("~Mode/auto_reset_on_state_entry", True))
        self.current_fsm = ""
        self.was_active = False

        # Topics
        self.image_topic = rospy.get_param("~Topics/image", "camera/color/image_raw")
        self.pose_topic = rospy.get_param("~Topics/pose", "mavros/local_position/pose")
        self.velocity_topic = rospy.get_param("~Topics/velocity", "mavros/local_position/velocity_local")
        self.fsm_topic = rospy.get_param("~Topics/fsm", "cuadc/fsm")
        self.cmd_vel_topic = rospy.get_param("~Topics/cmd_vel", "control/visual_cmd_vel")
        self.servo1_topic = rospy.get_param("~Topics/servo1", "ServoControl1")
        self.servo2_topic = rospy.get_param("~Topics/servo2", "ServoControl2")
        self.bucket_target_topics = [
            rospy.get_param("~Topics/bucket_target1", "body/target1"),
            rospy.get_param("~Topics/bucket_target2", "body/target2"),
        ]
        self.bucket_detect_topics = [
            rospy.get_param("~Topics/bucket_detect1", "ellipse/body/detect1"),
            rospy.get_param("~Topics/bucket_detect2", "ellipse/body/detect2"),
        ]

        # Camera model and camera->body transform
        self.fx = float(rospy.get_param("~Camera/fx", 909.2332763671875))
        self.fy = float(rospy.get_param("~Camera/fy", 909.5986328125))
        self.cx = float(rospy.get_param("~Camera/cx", 643.4454956054688))
        self.cy = float(rospy.get_param("~Camera/cy", 375.08740234375))
        self.image_width = int(rospy.get_param("~Camera/width", 1280))
        self.image_height = int(rospy.get_param("~Camera/height", 720))
        t_bc_list = rospy.get_param(
            "~Camera/T_bc",
            [0.0, -1.0, 0.0, 0.0,
             -1.0, 0.0, 0.0, 0.0,
             0.0, 0.0, -1.0, 0.0,
             0.0, 0.0, 0.0, 1.0],
        )
        if len(t_bc_list) != 16:
            raise rospy.ROSException("~Camera/T_bc must contain 16 values")
        self.t_bc = np.array(t_bc_list, dtype=np.float64).reshape((4, 4))
        self.t_cb = np.linalg.inv(self.t_bc)

        # Color detection
        self.hsv_low = np.array(rospy.get_param("~Color/hsv_low", [90, 70, 40]), dtype=np.uint8)
        self.hsv_high = np.array(rospy.get_param("~Color/hsv_high", [135, 255, 255]), dtype=np.uint8)
        self.morph_kernel = self._odd(int(rospy.get_param("~Color/morph_kernel", 9)))
        self.open_iterations = int(rospy.get_param("~Color/open_iterations", 1))
        self.close_iterations = int(rospy.get_param("~Color/close_iterations", 2))
        self.min_area_px = float(rospy.get_param("~Color/min_area_px", 1500.0))
        self.max_area_ratio = float(rospy.get_param("~Color/max_area_ratio", 0.80))
        self.min_axis_ratio = float(rospy.get_param("~Color/min_axis_ratio", 0.20))
        self.min_fill_ratio = float(rospy.get_param("~Color/min_fill_ratio", 0.30))
        self.color_selection = str(rospy.get_param("~Color/selection", "nearest_center"))
        self.color_timeout = float(rospy.get_param("~Color/timeout_sec", 0.35))
        self.use_physical_filter = bool(rospy.get_param("~Color/use_physical_diameter_filter", False))
        self.target_diameter_m = float(rospy.get_param("~Color/target_diameter_m", 1.0))
        self.diameter_tolerance_ratio = float(rospy.get_param("~Color/diameter_tolerance_ratio", 0.35))

        # Bucket projection
        self.bucket_timeout = float(rospy.get_param("~Bucket/timeout_sec", 0.35))
        self.bucket_index = int(rospy.get_param("~Bucket/target_index", 1))
        self.bucket_index = 1 if self.bucket_index not in (1, 2) else self.bucket_index

        # PID / coordinate mapping
        self.rate_hz = float(rospy.get_param("~Control/rate_hz", 20.0))
        self.pixel_deadband = float(rospy.get_param("~Control/pixel_deadband", 8.0))
        self.smoothing_alpha = float(rospy.get_param("~Control/smoothing_alpha", 0.35))
        self.swap_uv = bool(rospy.get_param("~Control/swap_uv", False))
        self.u_output_sign = float(rospy.get_param("~Control/u_output_sign", -1.0))
        self.v_output_sign = float(rospy.get_param("~Control/v_output_sign", -1.0))
        self.rotate_body_to_local = bool(rospy.get_param("~Control/rotate_body_to_local", True))
        self.max_vx = abs(float(rospy.get_param("~Control/max_vx", 0.25)))
        self.max_vy = abs(float(rospy.get_param("~Control/max_vy", 0.25)))
        self.pid_u = AxisPID(
            float(rospy.get_param("~Control/kp_u", 0.0012)),
            float(rospy.get_param("~Control/ki_u", 0.0)),
            float(rospy.get_param("~Control/kd_u", 0.00020)),
            float(rospy.get_param("~Control/integral_limit_u", 2000.0)),
        )
        self.pid_v = AxisPID(
            float(rospy.get_param("~Control/kp_v", 0.0012)),
            float(rospy.get_param("~Control/ki_v", 0.0)),
            float(rospy.get_param("~Control/kd_v", 0.00020)),
            float(rospy.get_param("~Control/integral_limit_v", 2000.0)),
        )

        # Drop gate
        self.drop_enabled = bool(rospy.get_param("~Drop/enabled", False))
        self.drop_channel = str(rospy.get_param("~Drop/channel", "1")).lower()
        self.center_tol_u = float(rospy.get_param("~Drop/center_tolerance_u", 18.0))
        self.center_tol_v = float(rospy.get_param("~Drop/center_tolerance_v", 18.0))
        self.stable_frames_required = max(1, int(rospy.get_param("~Drop/stable_frames", 15)))
        self.require_altitude = bool(rospy.get_param("~Drop/require_altitude", True))
        self.min_altitude = float(rospy.get_param("~Drop/min_altitude", 0.8))
        self.max_altitude = float(rospy.get_param("~Drop/max_altitude", 4.0))
        self.require_low_speed = bool(rospy.get_param("~Drop/require_low_speed", False))
        self.max_horizontal_speed = float(rospy.get_param("~Drop/max_horizontal_speed_mps", 0.20))
        self.one_shot = bool(rospy.get_param("~Drop/one_shot", True))
        self.repeat_count = max(1, int(rospy.get_param("~Drop/repeat_count", 20)))

        # Runtime data
        self.latest_bgr: Optional[np.ndarray] = None
        self.latest_image_stamp = rospy.Time(0)
        self.color_pixel: Optional[Tuple[float, float]] = None
        self.color_ellipse: Optional[Tuple] = None
        self.color_area = 0.0
        self.color_stamp = rospy.Time(0)
        self.bucket_points: List[Optional[Point]] = [None, None]
        self.bucket_point_stamps = [rospy.Time(0), rospy.Time(0)]
        self.bucket_detect = [False, False]
        self.bucket_detect_stamps = [rospy.Time(0), rospy.Time(0)]
        self.pose: Optional[PoseStamped] = None
        self.velocity: Optional[TwistStamped] = None
        self.selected_pixel: Optional[Tuple[float, float]] = None
        self.filtered_pixel: Optional[Tuple[float, float]] = None
        self.source = "none"
        self.last_control_time = rospy.Time.now()
        self.stable_count = 0
        self.dropped = False
        self.drop_repeat_remaining = 0

        # Publishers
        self.cmd_pub = rospy.Publisher(self.cmd_vel_topic, TwistStamped, queue_size=1)
        self.servo1_pub = rospy.Publisher(self.servo1_topic, Bool, queue_size=10)
        self.servo2_pub = rospy.Publisher(self.servo2_topic, Bool, queue_size=10)
        self.selected_pixel_pub = rospy.Publisher("visual_drop/selected_pixel", Point, queue_size=1)
        self.pixel_error_pub = rospy.Publisher("visual_drop/pixel_error", Point, queue_size=1)
        self.detect_pub = rospy.Publisher("visual_drop/detect", Bool, queue_size=1)
        self.active_mode_pub = rospy.Publisher("visual_drop/active_mode", String, queue_size=1, latch=True)
        self.source_pub = rospy.Publisher("visual_drop/target_source", String, queue_size=1)
        self.dropped_pub = rospy.Publisher("visual_drop/dropped", Bool, queue_size=1, latch=True)
        self.done_pub = rospy.Publisher("visual_drop/done", Bool, queue_size=1, latch=True)
        self.debug_pub = rospy.Publisher("visual_drop/debug_image", Image, queue_size=1)

        # Subscribers
        rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1, buff_size=2**24)
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber(self.velocity_topic, TwistStamped, self.velocity_cb, queue_size=1)
        rospy.Subscriber(self.fsm_topic, fsm, self.fsm_cb, queue_size=1)
        for i in range(2):
            rospy.Subscriber(self.bucket_target_topics[i], Point, self.bucket_point_cb, callback_args=i, queue_size=1)
            rospy.Subscriber(self.bucket_detect_topics[i], Bool, self.bucket_detect_cb, callback_args=i, queue_size=1)
        rospy.Subscriber("visual_drop/mode_command", String, self.mode_cb, queue_size=1)
        rospy.Subscriber("visual_drop/target_index_command", Int32, self.target_index_cb, queue_size=1)

        rospy.Service("visual_drop/reset", Trigger, self.reset_srv)
        rospy.Service("visual_drop/set_enabled", SetBool, self.enable_srv)

        self.active_mode_pub.publish(String(data=self.mode))
        self.dropped_pub.publish(Bool(data=False))
        self.done_pub.publish(Bool(data=False))
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(self.rate_hz, 1.0)), self.control_cb)

        rospy.loginfo("visual_drop_node ready: mode=%s require_fsm=%s active_states=%s", self.mode, self.require_fsm, sorted(self.active_states))

    @staticmethod
    def _odd(value: int) -> int:
        value = max(1, value)
        return value if value % 2 == 1 else value + 1

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def is_active(self) -> bool:
        state_ok = (not self.require_fsm) or (self.current_fsm in self.active_states)
        shot_ok = not (self.one_shot and self.dropped)
        return self.manual_enabled and state_ok and shot_ok

    def reset_runtime(self, publish_false: bool = True) -> None:
        self.pid_u.reset()
        self.pid_v.reset()
        self.selected_pixel = None
        self.filtered_pixel = None
        self.source = "none"
        self.stable_count = 0
        self.dropped = False
        self.drop_repeat_remaining = 0
        self.last_control_time = rospy.Time.now()
        if publish_false:
            self.dropped_pub.publish(Bool(data=False))
            self.done_pub.publish(Bool(data=False))

    def reset_srv(self, _req) -> TriggerResponse:
        with self.lock:
            self.reset_runtime(True)
        return TriggerResponse(success=True, message="visual_drop reset")

    def enable_srv(self, req) -> SetBoolResponse:
        with self.lock:
            self.manual_enabled = bool(req.data)
            if not self.manual_enabled:
                self.publish_zero()
                self.pid_u.reset()
                self.pid_v.reset()
        return SetBoolResponse(success=True, message="enabled=%s" % self.manual_enabled)

    def mode_cb(self, msg: String) -> None:
        mode = msg.data.strip().lower()
        if mode not in self.VALID_MODES:
            rospy.logwarn("Ignoring invalid visual mode: %s", mode)
            return
        with self.lock:
            if mode != self.mode:
                self.mode = mode
                self.reset_runtime(True)
                self.active_mode_pub.publish(String(data=self.mode))
                rospy.loginfo("Visual mode changed to %s", self.mode)

    def target_index_cb(self, msg: Int32) -> None:
        if msg.data not in (1, 2):
            rospy.logwarn("Bucket target index must be 1 or 2")
            return
        with self.lock:
            self.bucket_index = int(msg.data)
            self.filtered_pixel = None
            self.pid_u.reset()
            self.pid_v.reset()

    def fsm_cb(self, msg: fsm) -> None:
        with self.lock:
            self.current_fsm = msg.fsm_state

    def pose_cb(self, msg: PoseStamped) -> None:
        with self.lock:
            self.pose = msg

    def velocity_cb(self, msg: TwistStamped) -> None:
        with self.lock:
            self.velocity = msg

    def bucket_point_cb(self, msg: Point, index: int) -> None:
        with self.lock:
            self.bucket_points[index] = msg
            self.bucket_point_stamps[index] = rospy.Time.now()

    def bucket_detect_cb(self, msg: Bool, index: int) -> None:
        with self.lock:
            self.bucket_detect[index] = bool(msg.data)
            self.bucket_detect_stamps[index] = rospy.Time.now()

    def image_cb(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logerr_throttle(2.0, "cv_bridge conversion failed: %s", exc)
            return
        with self.lock:
            self.latest_bgr = bgr
            self.latest_image_stamp = msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now()
            self.image_width = bgr.shape[1]
            self.image_height = bgr.shape[0]
            self.detect_color_locked(bgr)
            self.publish_debug_locked(msg.header)

    def detect_color_locked(self, bgr: np.ndarray) -> None:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_low, self.hsv_high)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (self.morph_kernel, self.morph_kernel))
        if self.open_iterations > 0:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=self.open_iterations)
        if self.close_iterations > 0:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=self.close_iterations)

        found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        contours = found[0] if len(found) == 2 else found[1]
        image_area = float(max(1, bgr.shape[0] * bgr.shape[1]))
        candidates: List[Tuple[Tuple, float, float]] = []
        altitude = self.pose.pose.position.z if self.pose is not None else None

        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < self.min_area_px or area > self.max_area_ratio * image_area:
                continue
            hull = cv2.convexHull(contour)
            if len(hull) < 5:
                continue
            ellipse = cv2.fitEllipse(hull)
            (_, _), (axis_a, axis_b), _ = ellipse
            long_axis = max(axis_a, axis_b)
            short_axis = min(axis_a, axis_b)
            if long_axis <= 1e-6:
                continue
            axis_ratio = short_axis / long_axis
            ellipse_area = math.pi * 0.25 * axis_a * axis_b
            fill_ratio = area / max(ellipse_area, 1.0)
            if axis_ratio < self.min_axis_ratio or fill_ratio < self.min_fill_ratio:
                continue
            if self.use_physical_filter and altitude is not None and altitude > 0.15:
                expected = self.fx * self.target_diameter_m / altitude
                relative_error = abs(long_axis - expected) / max(expected, 1.0)
                if relative_error > self.diameter_tolerance_ratio:
                    continue
            center = ellipse[0]
            dist2 = (center[0] - self.cx) ** 2 + (center[1] - self.cy) ** 2
            candidates.append((ellipse, area, dist2))

        if not candidates:
            self.color_pixel = None
            self.color_ellipse = None
            self.color_area = 0.0
            return

        if self.color_selection == "largest":
            best = max(candidates, key=lambda x: x[1])
        else:
            best = min(candidates, key=lambda x: x[2])
        self.color_ellipse, self.color_area, _ = best
        self.color_pixel = (float(best[0][0][0]), float(best[0][0][1]))
        self.color_stamp = rospy.Time.now()

    def project_bucket_locked(self) -> Optional[Tuple[float, float]]:
        idx = self.bucket_index - 1
        now = rospy.Time.now()
        if not self.bucket_detect[idx]:
            return None
        if (now - self.bucket_detect_stamps[idx]).to_sec() > self.bucket_timeout:
            return None
        if self.bucket_points[idx] is None or (now - self.bucket_point_stamps[idx]).to_sec() > self.bucket_timeout:
            return None
        p = self.bucket_points[idx]
        body_h = np.array([p.x, p.y, p.z, 1.0], dtype=np.float64)
        cam_h = self.t_cb.dot(body_h)
        x, y, z = float(cam_h[0]), float(cam_h[1]), float(cam_h[2])
        if not np.isfinite([x, y, z]).all() or z <= 1e-3:
            return None
        u = self.fx * x / z + self.cx
        v = self.fy * y / z + self.cy
        if not (0 <= u < self.image_width and 0 <= v < self.image_height):
            return None
        return (u, v)

    def select_target_locked(self) -> Tuple[Optional[Tuple[float, float]], str]:
        now = rospy.Time.now()
        bucket = self.project_bucket_locked()
        color_valid = self.color_pixel is not None and (now - self.color_stamp).to_sec() <= self.color_timeout
        color = self.color_pixel if color_valid else None
        if self.mode == "bucket":
            return bucket, "bucket" if bucket is not None else "none"
        if self.mode == "color":
            return color, "color" if color is not None else "none"
        if bucket is not None:
            return bucket, "bucket"
        if color is not None:
            return color, "color"
        return None, "none"

    def control_cb(self, _event) -> None:
        with self.lock:
            active = self.is_active()
            raw_state_active = self.manual_enabled and ((not self.require_fsm) or self.current_fsm in self.active_states)
            if raw_state_active and not self.was_active and self.auto_reset_on_state_entry:
                self.reset_runtime(True)
                active = self.is_active()
            if not raw_state_active and self.was_active:
                self.publish_zero()
                self.pid_u.reset()
                self.pid_v.reset()
                self.filtered_pixel = None
                self.stable_count = 0
            self.was_active = raw_state_active

            if self.drop_repeat_remaining > 0:
                self.publish_servo_once()
                self.drop_repeat_remaining -= 1

            if not active:
                self.source = "inactive"
                self.publish_status_locked(False, None, None)
                self.publish_zero()
                return

            target, source = self.select_target_locked()
            self.source = source
            if target is None:
                self.selected_pixel = None
                self.filtered_pixel = None
                self.stable_count = 0
                self.pid_u.reset()
                self.pid_v.reset()
                self.publish_status_locked(False, None, None)
                self.publish_zero()
                return

            if self.filtered_pixel is None or source != getattr(self, "_last_source", None):
                self.filtered_pixel = target
                self.pid_u.reset()
                self.pid_v.reset()
            else:
                a = max(0.0, min(1.0, self.smoothing_alpha))
                self.filtered_pixel = (
                    a * target[0] + (1.0 - a) * self.filtered_pixel[0],
                    a * target[1] + (1.0 - a) * self.filtered_pixel[1],
                )
            self._last_source = source
            self.selected_pixel = self.filtered_pixel

            error_u = self.filtered_pixel[0] - self.cx
            error_v = self.filtered_pixel[1] - self.cy
            control_u = 0.0 if abs(error_u) <= self.pixel_deadband else error_u
            control_v = 0.0 if abs(error_v) <= self.pixel_deadband else error_v
            if self.swap_uv:
                control_u, control_v = control_v, control_u

            now = rospy.Time.now()
            dt = max(1e-3, (now - self.last_control_time).to_sec())
            self.last_control_time = now
            out_u = self.pid_u.update(control_u, dt)
            out_v = self.pid_v.update(control_v, dt)
            vx_body = self.v_output_sign * out_v
            vy_body = self.u_output_sign * out_u

            if self.rotate_body_to_local:
                yaw = self.pose_yaw_locked()
                if yaw is None:
                    self.publish_status_locked(True, self.filtered_pixel, (error_u, error_v))
                    self.publish_zero()
                    return
                c, s = math.cos(yaw), math.sin(yaw)
                vx = c * vx_body - s * vy_body
                vy = s * vx_body + c * vy_body
            else:
                vx, vy = vx_body, vy_body
            vx = self._clamp(vx, self.max_vx)
            vy = self._clamp(vy, self.max_vy)

            safe = self.drop_conditions_locked(error_u, error_v)
            if safe:
                self.stable_count += 1
            else:
                self.stable_count = 0
            if self.stable_count >= self.stable_frames_required and not self.dropped:
                self.trigger_drop_locked()
                vx, vy = 0.0, 0.0

            self.publish_status_locked(True, self.filtered_pixel, (error_u, error_v))
            self.publish_velocity(vx, vy)

    def pose_yaw_locked(self) -> Optional[float]:
        if self.pose is None:
            return None
        q = self.pose.pose.orientation
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if norm < 1e-6:
            return None
        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
        return math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z))

    def drop_conditions_locked(self, error_u: float, error_v: float) -> bool:
        if abs(error_u) > self.center_tol_u or abs(error_v) > self.center_tol_v:
            return False
        if self.require_altitude:
            if self.pose is None:
                return False
            altitude = self.pose.pose.position.z
            if not (self.min_altitude <= altitude <= self.max_altitude):
                return False
        if self.require_low_speed:
            if self.velocity is None:
                return False
            vx = self.velocity.twist.linear.x
            vy = self.velocity.twist.linear.y
            if math.hypot(vx, vy) > self.max_horizontal_speed:
                return False
        return True

    def trigger_drop_locked(self) -> None:
        self.dropped = True
        self.drop_repeat_remaining = self.repeat_count if self.drop_enabled else 0
        self.dropped_pub.publish(Bool(data=True))
        self.done_pub.publish(Bool(data=True))
        if self.drop_enabled:
            rospy.logwarn("Visual target stable: triggering servo channel %s", self.drop_channel)
        else:
            rospy.logwarn("Visual target stable: dry-run completion (Drop/enabled=false)")

    def publish_servo_once(self) -> None:
        msg = Bool(data=True)
        if self.drop_channel in ("1", "both"):
            self.servo1_pub.publish(msg)
        if self.drop_channel in ("2", "both"):
            self.servo2_pub.publish(msg)

    def publish_velocity(self, vx: float, vy: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = 0.0
        self.cmd_pub.publish(msg)

    def publish_zero(self) -> None:
        self.publish_velocity(0.0, 0.0)

    def publish_status_locked(self, detected: bool, pixel, error) -> None:
        self.detect_pub.publish(Bool(data=detected))
        self.source_pub.publish(String(data=self.source))
        if pixel is not None:
            self.selected_pixel_pub.publish(Point(x=pixel[0], y=pixel[1], z=0.0))
        if error is not None:
            self.pixel_error_pub.publish(Point(x=error[0], y=error[1], z=float(self.stable_count)))

    def publish_debug_locked(self, header) -> None:
        if self.latest_bgr is None or self.debug_pub.get_num_connections() == 0:
            return
        canvas = self.latest_bgr.copy()
        cv2.drawMarker(canvas, (int(round(self.cx)), int(round(self.cy))), (255, 255, 255), cv2.MARKER_CROSS, 28, 2)
        if self.color_ellipse is not None:
            cv2.ellipse(canvas, self.color_ellipse, (255, 0, 0), 3)
        bucket = self.project_bucket_locked()
        if bucket is not None:
            cv2.circle(canvas, (int(bucket[0]), int(bucket[1])), 8, (0, 255, 255), 2)
        if self.filtered_pixel is not None:
            color = (0, 255, 0) if self.source == "bucket" else (255, 255, 0)
            cv2.circle(canvas, (int(self.filtered_pixel[0]), int(self.filtered_pixel[1])), 10, color, 3)
            cv2.line(canvas, (int(self.cx), int(self.cy)), (int(self.filtered_pixel[0]), int(self.filtered_pixel[1])), color, 2)
        text = "mode=%s source=%s fsm=%s stable=%d/%d dropped=%s" % (
            self.mode, self.source, self.current_fsm, self.stable_count,
            self.stable_frames_required, self.dropped)
        cv2.putText(canvas, text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(canvas, text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1, cv2.LINE_AA)
        try:
            msg = self.bridge.cv2_to_imgmsg(canvas, encoding="bgr8")
            msg.header = header
            self.debug_pub.publish(msg)
        except CvBridgeError as exc:
            rospy.logerr_throttle(2.0, "debug image conversion failed: %s", exc)


def main() -> None:
    rospy.init_node("visual_drop_node")
    VisualDropNode()
    rospy.spin()


if __name__ == "__main__":
    main()
