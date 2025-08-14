#!/usr/bin/env python3

import tf2_ros
import geometry_msgs.msg
import subprocess

from geometry_msgs.msg import PoseStamped

import rospy
from std_msgs.msg import Float32
from radiacode.core import RadiaCode
from radiacode.types import RealTimeData


class RadiaCodeWithPose:
    def __init__(self):
        rospy.init_node('radiacode_node')
        self.topic = rospy.get_param('~topic', '/radiacode/dose_rate')
        self.bt_mac = rospy.get_param('~bluetooth_mac', '52:43:06:70:06:58')
        self.usb_path = rospy.get_param('~usb_path', None)

        # TF listener initialization
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.dose_pub = rospy.Publisher(self.topic, Float32, queue_size=10)
        self.pose_pub = rospy.Publisher(self.topic + '_stamped', PoseStamped, queue_size=10)

        self.device = self.connect_device()

    def connect_device(self):
        kwargs = {}
        if self.bt_mac:
            kwargs['bluetooth_mac'] = self.bt_mac
        if self.usb_path:
            kwargs['port'] = self.usb_path
        return RadiaCode(**kwargs)

    def get_robot_pose(self):
        try:
            # Querying for the latest transform from 'map' to 'base_link'
            trans = self.tf_buffer.lookup_transform("map", "base_link", rospy.Time(0), rospy.Duration(1.0))
            pose = PoseStamped()
            pose.header = trans.header
            pose.pose.position.x = trans.transform.translation.x
            pose.pose.position.y = trans.transform.translation.y
            pose.pose.position.z = trans.transform.translation.z
            pose.pose.orientation = trans.transform.rotation
            return pose
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn(f"TF lookup failed: {e}")
            return None

    def run(self):
        rate = rospy.Rate(1)  # 1 Hz
        while not rospy.is_shutdown():
            try:
                for record in self.device.data_buf():
                    if isinstance(record, RealTimeData):
                        dose_uSv = record.dose_rate * 1e4
                        rospy.loginfo(f"Publishing dose rate: {dose_uSv}")
                        self.dose_pub.publish(dose_uSv)

                        # Retrieve pose for each dose measurement
                        pose = self.get_robot_pose()
                        if pose:
                            # Use radiation level as z-position in the pose message
                            pose.pose.position.z = record.dose_rate * 1e4 # Z encodes radiation level
                            rospy.loginfo(f"Dose at x={pose.pose.position.x:.2f}, y={pose.pose.position.y:.2f} -> {dose_uSv:.6f} µSv/h")
                            self.pose_pub.publish(pose)


            except Exception as e:
                rospy.logwarn(f"Error reading from Radiacode: {e}")
                error_msg = str(e).lower()

                rospy.sleep(2.0)

                if "bluetooth connection lost" in error_msg:
                    rospy.logwarn("Detected Bluetooth connection lost — attempting reconnection...")
                    try:
                        self.device = self.connect_device()
                        rospy.loginfo("Reconnection successful.")
                    except Exception as e2:
                        rospy.logerr(f"Reconnection failed: {e2}")

                elif "timeout" in error_msg:
                    rospy.logerr("Timeout error — restarting node...")

                    try:
                        # Gracefully shutdown current ROS node
                        rospy.signal_shutdown("Timeout error — restarting node")
                        rospy.sleep(1.0)  # Let ROS cleanup

                        # Relaunch the same node
                        subprocess.Popen(["rosrun", "radiacode_ros", "radiacode_node.py"])
                        os._exit(0)  # Immediately terminate this process
                    except Exception as restart_e:
                        rospy.logfatal(f"Failed to restart node: {restart_e}")
                        os._exit(1)

                else:
                    rospy.logwarn("Other error detected — resetting Bluetooth connection.")
                    try:
                        subprocess.call(["bluetoothctl", "disconnect", self.bt_mac])
                        subprocess.call(["bluetoothctl", "remove", self.bt_mac])
                        self.device = self.connect_device()
                        rospy.sleep(2.0)
                    except Exception as btctl_e:
                        rospy.logwarn(f"Bluetooth reset failed: {btctl_e}")

                try:
                    self.device = self.connect_device()
                    rospy.loginfo("Reconnection successful.")
                except Exception as e2:
                    rospy.logerr(f"Reconnection failed: {e2}")



            rate.sleep()


if __name__ == '__main__':
    node = RadiaCodeWithPose()
    node.run()
