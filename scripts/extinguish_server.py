#!/usr/bin/env python3
import rospy
from std_srvs.srv import Trigger, TriggerResponse
from gazebo_msgs.srv import DeleteModel

class ExtinguishServer:
    def __init__(self):
        rospy.init_node("extinguish_server")
        self.model = rospy.get_param("~model", "fire")
        rospy.wait_for_service("/gazebo/delete_model")
        self.deleter = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        self.srv = rospy.Service("/fire/extinguish", Trigger, self.handle)
        rospy.loginfo("Extinguish server ready: /fire/extinguish (model=%s)", self.model)

    def handle(self, _req):
        try:
            self.deleter(self.model)
            return TriggerResponse(success=True, message="Fire model deleted")
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

if __name__ == "__main__":
    ExtinguishServer()
    rospy.spin()
