#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FSM-based setpoint arbiter for the legacy CUADC controller and visual PID."""

import threading
from typing import Optional

import rospy
from fsm_msgs.msg import fsm
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import PositionTarget


class SetpointMux:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.visual_states = set(rospy.get_param("~visual_states", ["EXEC_VISION"]))
        self.direct_states = set(rospy.get_param("~direct_states", ["TAKEOFF", "LANDING"]))
        self.rate_hz = float(rospy.get_param("~rate_hz", 30.0))
        self.main_timeout = float(rospy.get_param("~main_timeout_sec", 0.5))
        self.visual_timeout = float(rospy.get_param("~visual_timeout_sec", 0.35))
        self.fsm_state = ""
        self.main_raw: Optional[PositionTarget] = None
        self.main_raw_stamp = rospy.Time(0)
        self.main_vel: Optional[TwistStamped] = None
        self.main_vel_stamp = rospy.Time(0)
        self.visual_vel: Optional[TwistStamped] = None
        self.visual_vel_stamp = rospy.Time(0)

        self.raw_pub = rospy.Publisher("mavros/setpoint_raw/local", PositionTarget, queue_size=10)
        self.vel_pub = rospy.Publisher("mavros/setpoint_velocity/cmd_vel", TwistStamped, queue_size=10)
        rospy.Subscriber("cuadc/fsm", fsm, self.fsm_cb, queue_size=1)
        rospy.Subscriber("control/main_setpoint_raw", PositionTarget, self.main_raw_cb, queue_size=1)
        rospy.Subscriber("control/main_cmd_vel", TwistStamped, self.main_vel_cb, queue_size=1)
        rospy.Subscriber("control/visual_cmd_vel", TwistStamped, self.visual_vel_cb, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(1.0, self.rate_hz)), self.timer_cb)
        rospy.loginfo("setpoint_mux ready; visual_states=%s direct_states=%s",
                      sorted(self.visual_states), sorted(self.direct_states))

    def fsm_cb(self, msg: fsm) -> None:
        with self.lock:
            self.fsm_state = msg.fsm_state

    def main_raw_cb(self, msg: PositionTarget) -> None:
        with self.lock:
            self.main_raw = msg
            self.main_raw_stamp = rospy.Time.now()

    def main_vel_cb(self, msg: TwistStamped) -> None:
        with self.lock:
            self.main_vel = msg
            self.main_vel_stamp = rospy.Time.now()

    def visual_vel_cb(self, msg: TwistStamped) -> None:
        with self.lock:
            self.visual_vel = msg
            self.visual_vel_stamp = rospy.Time.now()

    @staticmethod
    def zero_velocity() -> TwistStamped:
        msg = TwistStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        return msg

    def timer_cb(self, _event) -> None:
        with self.lock:
            now = rospy.Time.now()
            # cuadc_takeoff publishes directly to MAVROS during these states.
            # Never replay a stale mission setpoint on top of takeoff/landing.
            if self.fsm_state in self.direct_states:
                return

            if self.fsm_state in self.visual_states:
                if self.visual_vel is not None and (now - self.visual_vel_stamp).to_sec() <= self.visual_timeout:
                    msg = self.visual_vel
                    msg.header.stamp = now
                    self.vel_pub.publish(msg)
                else:
                    self.vel_pub.publish(self.zero_velocity())
                return

            if self.main_raw is not None and (now - self.main_raw_stamp).to_sec() <= self.main_timeout:
                msg = self.main_raw
                msg.header.stamp = now
                self.raw_pub.publish(msg)
            elif self.main_vel is not None and (now - self.main_vel_stamp).to_sec() <= self.main_timeout:
                msg = self.main_vel
                msg.header.stamp = now
                self.vel_pub.publish(msg)
            else:
                # Stay silent outside visual mode when the legacy mission node is
                # not publishing. cuadc_takeoff owns TAKEOFF/LANDING directly; a
                # synthetic zero-velocity command here would conflict with it.
                return


def main() -> None:
    rospy.init_node("setpoint_mux_node")
    SetpointMux()
    rospy.spin()


if __name__ == "__main__":
    main()
