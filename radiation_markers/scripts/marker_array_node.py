#!/usr/bin/env python3

import rospy
import pandas as pd
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
import std_msgs.msg
import numpy as np

def load_csv(csv_path):
    return pd.read_csv(csv_path)

def color_from_dose(dose, min_dose, max_dose):
    norm = (dose - min_dose) / (max_dose - min_dose + 1e-6)
    norm = np.clip(norm, 0.0, 1.0)
    return (norm, 1.0 - norm, 0.0, 0.8)  # RGBA: green → red

def create_marker_array(df):
    marker_array = MarkerArray()
    min_dose = df['avg_dose'].min()
    max_dose = df['avg_dose'].max()

    for i, row in df.iterrows():
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = rospy.Time.now()
        marker.ns = "radiation"
        marker.id = i
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = row['x']
        marker.pose.position.y = row['y']
        marker.pose.position.z = 0.1  # small height to be visible

        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2

        r, g, b, a = color_from_dose(row['avg_dose'], min_dose, max_dose)
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = a

        marker.lifetime = rospy.Duration(0)  # persistent

        marker_array.markers.append(marker)

    return marker_array

def main():
    rospy.init_node('radiation_marker_array_node')

    csv_path = rospy.get_param('~csv_file', '/home/administrator/catkin_ws/radiation/test_radiation.csv')
    pub = rospy.Publisher('radiation_markers', MarkerArray, queue_size=10)

    rate = rospy.Rate(0.5)  # update every 2 seconds

    while not rospy.is_shutdown():
        try:
            df = load_csv(csv_path)
            marker_array = create_marker_array(df)
            pub.publish(marker_array)
        except Exception as e:
            rospy.logerr("Failed to publish markers: %s", e)
        rate.sleep()

if __name__ == "__main__":
    main()
