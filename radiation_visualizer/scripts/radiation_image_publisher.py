#!/usr/bin/env python3
import rospy
import pandas as pd
import numpy as np
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

def main():
    rospy.init_node('radiation_image_publisher')

    # Params
    csv_path = rospy.get_param('~csv_file', '/home/administrator/radiation.csv')
    frame_id = rospy.get_param('~frame_id', 'map')
    topic = rospy.get_param('~image_topic', '/radiation_heatmap_image')
    rate_hz = rospy.get_param('~rate', 1.0)

    # ROS publisher
    pub = rospy.Publisher(topic, Image, queue_size=1, latch=True)
    bridge = CvBridge()

    # Load CSV
    rospy.loginfo("Loading CSV from %s", csv_path)
    df = pd.read_csv(csv_path)

    # Grid parameters
    grid_res = 0.2  # meters per pixel
    df['xg'] = (df['x'] / grid_res).round().astype(int)
    df['yg'] = (df['y'] / grid_res).round().astype(int)

    xs = sorted(df['xg'].unique())
    ys = sorted(df['yg'].unique())
    width, height = len(xs), len(ys)
    rospy.loginfo("Grid image size: %d×%d pixels", width, height)

    # Build raw float image
    img = np.zeros((height, width), dtype=np.float32)
    for _, row in df.iterrows():
        ix = xs.index(row['xg'])
        iy = ys.index(row['yg'])
        img[height - 1 - iy, ix] = row['avg_dose']

    # Normalize to 0–255 for visualization
    min_val, max_val = np.min(img), np.max(img)
    rospy.loginfo("Radiation min=%.2e, max=%.2e", min_val, max_val)
    if max_val > min_val:
        img_norm = ((img - min_val) / (max_val - min_val) * 255.0).astype(np.uint8)
    else:
        img_norm = np.zeros_like(img, dtype=np.uint8)

    # Apply colormap (hot)
    img_color = cv2.applyColorMap(img_norm, cv2.COLORMAP_HOT)

    # Publish loop
    rate = rospy.Rate(rate_hz)
    while not rospy.is_shutdown():
        ros_img = bridge.cv2_to_imgmsg(img_color, encoding='bgr8')
        ros_img.header.stamp = rospy.Time.now()
        ros_img.header.frame_id = frame_id
        pub.publish(ros_img)
        rate.sleep()

if __name__ == '__main__':
    main()
