#!/usr/bin/env python3
import rospy
from dynamic_reconfigure.client import Client

def main():
    rospy.init_node('yaw_tolerance_setter', anonymous=True)
    client = Client("/move_base/DWAPlannerROS", timeout=5.0)
    client.update_configuration({"yaw_goal_tolerance": 3.14})  # 180 degrees
    rospy.loginfo("Yaw goal tolerance set to 3.14 rad")

if __name__ == '__main__':
    main()
