#!/usr/bin/env python3
import rospy, cv2, numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32
from cv_bridge import CvBridge

class FireDetectorU:
    def __init__(self):
        rospy.init_node("fire_detector_u")

        self.image_topic = rospy.get_param("~image_topic", "/camera/rgb/image_raw")
        self.vision_ratio_th = rospy.get_param("~vision_ratio_th", 0.0003)

        self.bridge = CvBridge()
        self.pub_detected = rospy.Publisher("/fire/detected", Bool, queue_size=10)
        self.pub_u = rospy.Publisher("/fire/u", Int32, queue_size=10)

        rospy.Subscriber(self.image_topic, Image, self.cb, queue_size=1)
        rospy.loginfo("FireDetectorU listening on %s", self.image_topic)

    def cb(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        # Orange-ish fire (Gazebo)
        lower = np.array([0, 150, 150])
        upper = np.array([35, 255, 255])
        mask = cv2.inRange(hsv, lower, upper)
        mask = cv2.medianBlur(mask, 7)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5,5), np.uint8))

        ratio = cv2.countNonZero(mask) / float(mask.size)

        if ratio < self.vision_ratio_th:
            self.pub_detected.publish(Bool(False))
            return

        M = cv2.moments(mask)
        if M["m00"] <= 0:
            self.pub_detected.publish(Bool(False))
            return

        u = int(M["m10"] / M["m00"])
        self.pub_detected.publish(Bool(True))
        self.pub_u.publish(Int32(u))

if __name__ == "__main__":
    FireDetectorU()
    rospy.spin()

