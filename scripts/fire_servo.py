#!/usr/bin/env python3
import rospy
import math
import random
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32
from std_srvs.srv import Trigger


class FireServo:
    """
    FINAL FireServo (multi-fire capable):
      - Vision + LiDAR servoing
      - Biased search (fire memory)
      - Recovery + orbit around obstacles
      - Correct extinguish gating
      - FIX: supports repeated fire respawn
    """

    def __init__(self):
        rospy.init_node("fire_servo")
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        self.detected = False
        self.u = None
        self.scan = None

        # Vision
        self.image_width = rospy.get_param("~image_width", 640)
        self.camera_fov_deg = rospy.get_param("~camera_fov_deg", 60.0)

        # Motion
        self.standoff = rospy.get_param("~standoff", 0.7)
        self.hard_contact_dist = rospy.get_param("~hard_contact_dist", 0.45)
        self.max_lin = rospy.get_param("~max_lin", 0.15)
        self.max_ang = rospy.get_param("~max_ang", 0.7)
        self.k_ang = rospy.get_param("~k_ang", 1.5)

        # Extinguish
        self.align_th = rospy.get_param("~align_th", 0.35)
        self.close_time_required = rospy.get_param("~close_time_required", 0.6)
        self.close_time = 0.0
        self.last_tick = rospy.Time.now()
        self.extinguish_called = False

        # Escape
        self.escape_until = rospy.Time(0)
        self.escape_duration = 1.5
        self.escape_lin = -0.15

        # Recovery / Orbit
        self.recover_until = rospy.Time(0)
        self.orbit_until = rospy.Time(0)
        self.recover_lin = -0.12
        self.recover_ang = 0.8
        self.orbit_lin = 0.08
        self.orbit_ang = 0.6
        self.recover_dir = 1.0

        # Fire memory
        self.last_fire_err = None
        self.last_fire_time = rospy.Time(0)
        self.fire_memory_timeout = 6.0

        rospy.Subscriber("/fire/detected", Bool, self.cb_detected)
        rospy.Subscriber("/fire/u", Int32, self.cb_u)
        rospy.Subscriber("/scan", LaserScan, self.cb_scan)

        rospy.loginfo("🔥 FireServo FINAL (multi-fire ready)")
        rospy.Timer(rospy.Duration(0.1), self.tick)

    # ------------------------------------------------
    def cb_detected(self, msg):
        # 🔥 NEW: reset state when a new fire appears
        if msg.data and not self.detected:
            rospy.loginfo("🔥 New fire detected → reset extinguish state")
            self.extinguish_called = False
            self.close_time = 0.0

        self.detected = msg.data

    def cb_u(self, msg):
        self.u = msg.data
        cx = self.image_width / 2.0
        self.last_fire_err = (self.u - cx) / cx
        self.last_fire_time = rospy.Time.now()

    def cb_scan(self, msg):
        self.scan = msg

    # ------------------------------------------------
    def get_fire_range(self, err):
        if self.scan is None:
            return float("nan")

        fov = math.radians(self.camera_fov_deg)
        theta = -err * (fov / 2.0)
        theta = max(self.scan.angle_min, min(theta, self.scan.angle_max))
        idx = int((theta - self.scan.angle_min) / self.scan.angle_increment)

        vals = [
            self.scan.ranges[i]
            for i in range(idx - 8, idx + 8)
            if 0 <= i < len(self.scan.ranges) and math.isfinite(self.scan.ranges[i])
        ]
        return min(vals) if vals else float("nan")

    # ------------------------------------------------
    def tick(self, _):
        now = rospy.Time.now()
        t = Twist()

        if now < self.escape_until:
            rospy.loginfo_throttle(1.0, "STATE: ESCAPE")
            t.linear.x = self.escape_lin
            self.cmd_pub.publish(t)
            return

        if not self.detected or self.u is None or self.scan is None:
            rospy.logwarn_throttle(1.0, "STATE: SEARCH")
            t.angular.z = (
                -0.5 * math.copysign(1, self.last_fire_err)
                if self.last_fire_err
                else 0.3
            )
            self.cmd_pub.publish(t)
            return

        err = self.last_fire_err
        fire_dist = self.get_fire_range(err)

        rospy.loginfo_throttle(
            1.0, "STATE: APPROACH | fire=%.2f err=%.2f", fire_dist, err
        )

        if math.isfinite(fire_dist) and fire_dist > self.standoff:
            t.linear.x = self.max_lin * max(0.0, 1 - abs(err))
            t.angular.z = -self.k_ang * err
        else:
            t.linear.x = 0.0
            t.angular.z = 0.0

        self.cmd_pub.publish(t)

        # 🔥 EXTINGUISH
        dt = (now - self.last_tick).to_sec()
        self.last_tick = now

        close = math.isfinite(fire_dist) and (
            (fire_dist <= self.standoff and abs(err) < self.align_th)
            or fire_dist <= self.hard_contact_dist
        )

        if close:
            self.close_time += dt
        else:
            self.close_time = max(0.0, self.close_time - 2 * dt)

        if self.close_time >= self.close_time_required and not self.extinguish_called:
            rospy.logwarn("🔥 EXTINGUISHING")
            self.extinguish_called = True
            try:
                ext = rospy.ServiceProxy("/fire/extinguish", Trigger)
                resp = ext()
                if resp.success:
                    rospy.loginfo("🔥 FIRE EXTINGUISHED")
                    self.escape_until = now + rospy.Duration(self.escape_duration)
            except:
                self.extinguish_called = False


if __name__ == "__main__":
    FireServo()
    rospy.spin()
