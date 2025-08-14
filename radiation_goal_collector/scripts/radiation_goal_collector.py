#!/usr/bin/env python3
"""
radiation_goal_collector.py

This ROS node:
 1. Loads a list of map coordinates from a YAML file.
 2. Sends each as a MoveBaseGoal to /move_base.
 3. Once the robot reaches the goal, it pauses for `collection_duration` seconds,
    collecting radiation samples from `/radiacode/dose_rate_stamped`.
 4. Averages the samples and writes out a CSV line: x,y,avg_dose
 5. Proceeds to the next goal.

Usage:
  rosrun your_package radiation_goal_collector.py _points_file:=/path/to/points.yaml _collection_duration:=30.0 _output_csv:=/home/administrator/radiation_data.csv
"""
import rospy
import yaml
import csv
import time
import numpy as np
from scipy.spatial.distance import cdist
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import actionlib

from std_msgs.msg import Float32

def load_points(points_file):
    with open(points_file, 'r') as f:
        data = yaml.safe_load(f)
    # Expecting: points: [{x: 1.2, y: -0.5}, ...]
    return [(p['x'], p['y']) for p in data['points']]

def tsp_nearest_neighbor(points):
    """
    Returns points sorted in approximate TSP order using a greedy nearest neighbor heuristic.
    """
    if not points:
        return []

    points = np.array(points)
    n = len(points)
    visited = [False] * n
    order = [0]
    visited[0] = True

    dist_matrix = cdist(points, points)  # Euclidean distances

    for _ in range(1, n):
        last = order[-1]
        next_idx = np.argmin([
            dist_matrix[last][j] if not visited[j] else np.inf for j in range(n)
        ])
        order.append(next_idx)
        visited[next_idx] = True

    return [tuple(points[i]) for i in order]

class RadiationGoalCollector:
    def __init__(self):
        rospy.init_node('radiation_goal_collector')

        self.points_file = rospy.get_param('~points_file', '/home/administrator/catkin_ws/points/testpoints.yaml')
        self.collection_duration = rospy.get_param('~collection_duration', 10.0)
        self.output_csv = rospy.get_param('~output_csv', '/home/administrator/catkin_ws/radiation/test_radiation.csv')

        # Set up MoveBase action client
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        self.client.wait_for_server()

        # Subscribe to pose-stamped radiation readings
        self.samples = []
        rospy.Subscriber('/radiacode/dose_rate_stamped', PoseStamped, self.sample_callback)

        # Prepare CSV file
        self.csv_file = open(self.output_csv, 'w')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['x', 'y', 'avg_dose'])

    def sample_callback(self, msg):
        # msg.pose.position.z carries the dose value
        dose = msg.pose.position.z
        self.samples.append(dose)

    def goto(self, x, y, timeout=15.0):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.w = 1.0

        rospy.loginfo(f"Sending goal: x={x:.2f}, y={y:.2f}")
        self.client.send_goal(goal)

        finished_in_time = self.client.wait_for_result(rospy.Duration(timeout))
        if not finished_in_time:
            rospy.logwarn(f"Timed out after {timeout} seconds — canceling goal.")
            self.client.cancel_goal()
            return False

        result = self.client.get_state()
        if result == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("Reached goal.")
            return True
        else:
            rospy.logwarn(f"Failed to reach goal: status={result}")
            return False


    def collect_at_point(self, x, y):
        # Clear previous samples
        self.samples = []
        end_time = time.time() + self.collection_duration
        rospy.loginfo(f"Collecting radiation for {self.collection_duration} seconds...")

        rate = rospy.Rate(10)
        max_retries = 5
        retry_duration = 5.0
        retries = 0


        while not rospy.is_shutdown():
            rate.sleep()
            if time.time() >= end_time:
                if len(self.samples) == 0 and retries < max_retries:
                    retries += 1
                    end_time += retry_duration
                    rospy.logwarn(f"No samples yet - extending collection by {retry_duration} seconds (attempt {retries}/{max_retries})...")
                else:
                    break


        if len(self.samples) == 0:
            avg = 0.0
        else:
            avg = sum(self.samples) / len(self.samples)


        rospy.loginfo(f"Avg dose at ({x:.2f}, {y:.2f}) = {avg:.6f} µSv/h")
        self.csv_writer.writerow([x, y, avg])
        self.csv_file.flush()

    def run(self):
        raw_points = load_points(self.points_file)
        points = tsp_nearest_neighbor(raw_points)
        for x, y in points:
            if rospy.is_shutdown():
                break
            if self.goto(x, y):
                self.collect_at_point(x, y)
        rospy.loginfo("All points processed. Shutting down.")
        self.csv_file.close()
        rospy.signal_shutdown('Done')

        # Create the done flag file
        try:
            with open('/tmp/collection_done.flag', 'w') as f:
                f.write('done\n')
        except Exception as e:
            rospy.logerr(f"Failed to write collection_done flag: {e}")

        self.csv_file.close()
        rospy.signal_shutdown('Done')

if __name__ == '__main__':
    try:
        node = RadiationGoalCollector()
        node.run()
    except rospy.ROSInterruptException:
        pass
