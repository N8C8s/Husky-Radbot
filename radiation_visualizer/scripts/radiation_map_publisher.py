#!/usr/bin/env python3
import rospy
import pandas as pd
import numpy as np
from scipy.interpolate import griddata
from grid_map_msgs.msg import GridMap
from std_msgs.msg import Header, Float64MultiArray, MultiArrayLayout, MultiArrayDimension
from scipy.spatial import cKDTree


def main():
    rospy.init_node('radiation_grid_map_publisher')
    pub = rospy.Publisher('/radiation_grid_map', GridMap, queue_size=1, latch=True)

    df       = pd.read_csv(rospy.get_param('~csv_file','/home/administrator/catkin_ws/radiation/test_radiation.csv'))
    grid_res = 0.5  # your desired resolution

    # 1) Compute bounds
    min_x, max_x = df['x'].min(), df['x'].max()
    min_y, max_y = df['y'].min(), df['y'].max()

    # 2) Build a regular meshgrid
    x_range = np.arange(min_x, max_x + grid_res, grid_res)
    y_range = np.arange(min_y, max_y + grid_res, grid_res)
    xv, yv  = np.meshgrid(x_range, y_range)        # shape = (H, W)
    grid_xy = np.vstack([xv.ravel(), yv.ravel()]).T  # shape = (H*W, 2)

    # 3) Interpolate — with nearest fallback
#    pts   = df[['x','y']].values
#    vals  = df['avg_dose'].values
#    cub   = griddata(pts, vals, grid_xy, method='cubic',  fill_value=np.nan)
#    near  = griddata(pts, vals, grid_xy, method='nearest')
#    interp_flat = np.where(np.isnan(cub), near, cub)  # fill holes

    # 4) Reshape back to grid and flip Y if needed
#    data = interp_flat.reshape(xv.shape)  # shape = (H, W)
#    data = np.flipud(data)  # only if you see it upside-down



    # 3–4) Skip interpolation — fill grid only at known points

    data = np.full(xv.shape, np.nan)  # Initialize with NaNs

    # Map (x, y) to nearest grid cell and fill value
    for i in range(len(df)):
        x_idx = int((df.iloc[i]['x'] - min_x) / grid_res)
        y_idx = int((df.iloc[i]['y'] - min_y) / grid_res)

    # Make sure indices are within bounds
        if 0 <= x_idx < data.shape[1] and 0 <= y_idx < data.shape[0]:
            data[y_idx, x_idx] = df.iloc[i]['avg_dose']  # row = Y, col = X

    data = np.flipud(data)  # only if you see it upside-down

    # 5) Pack into Float64MultiArray
    H, W = data.shape
    flat = data.flatten().tolist()
    layout = MultiArrayLayout(dim=[
       MultiArrayDimension(label='column_index', size=W, stride=W*H),
       MultiArrayDimension(label='row_index',    size=H, stride=H)
    ], data_offset=0)
    fa = Float64MultiArray(layout=layout, data=flat)

    # 6) Build GridMap and publish
    msg = GridMap()
    msg.info.header = Header(stamp=rospy.Time.now(), frame_id='map')
    msg.info.resolution = grid_res
    msg.info.length_x   = W * grid_res
    msg.info.length_y   = H * grid_res

    # **ORIGIN** at bottom-left corner
    msg.info.pose.position.x = min_x + (grid_res * W)/2.0
    msg.info.pose.position.y = min_y + (grid_res * H)/2.0
    msg.info.pose.orientation.w = 1.0

    msg.layers = ['radiation']
    msg.data   = [fa]

    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        msg.info.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()


if __name__ == '__main__':
    main()
