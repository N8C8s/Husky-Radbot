#!/usr/bin/env python

import rospy
import numpy as np
import cv2

from nav_msgs.msg import OccupancyGrid

from grid_map_msgs.msg import GridMap
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Header

def main():
    rospy.init_node('heatmap_gridmap_node')
    pub = rospy.Publisher('/heatmap_gridmap', GridMap, queue_size=1, latch=True)
    latest_grid = None

    def map_callback(msg):
        nonlocal latest_grid
        latest_grid = msg

    rospy.Subscriber('/map', OccupancyGrid, map_callback)

    def timer_cb(event):
        if latest_grid is None:
            return

        # Extract map metadata
        width = latest_grid.info.width
        height = latest_grid.info.height
        resolution = latest_grid.info.resolution
        origin = latest_grid.info.origin  # Pose

        # Reshape and normalize occupancy grid
        arr = np.array(latest_grid.data, dtype=np.int8).reshape((height, width)).astype(np.float32)
        arr[arr < 0] = 0  # treat unknowns as 0

        # Normalize values to [0, 100] for heatmap layer
        mn, mx = arr.min(), arr.max()
        if mx > mn:
            norm_arr = (arr - mn) / (mx - mn) * 100.0
        else:
            norm_arr = arr

        # Upsample the heatmap to improve visualization (optional)
        upscale = 2
        interp_arr = cv2.resize(norm_arr, (width * upscale, height * upscale), interpolation=cv2.INTER_CUBIC)

        # Flatten data row-major (C order)
        flat_data = interp_arr.flatten(order='C')

        # Create GridMap message
    grid_msg = GridMap()
    grid_msg.header.stamp = rospy.Time.now()
    grid_msg.header.frame_id = "map"

    grid_msg.info.resolution = resolution / upscale
    grid_msg.info.length_x = interp_arr.shape[1] * grid_msg.info.resolution
    grid_msg.info.length_y = interp_arr.shape[0] * grid_msg.info.resolution
    grid_msg.info.pose = origin

    grid_msg.layers.append("heatmap")
    grid_msg.data.append(Float32MultiArray(data=flat_data))

    pub.publish(grid_msg)

    rospy.Timer(rospy.Duration(5.0), timer_cb)
    rospy.spin()

if __name__ == '__main__':
    main()
