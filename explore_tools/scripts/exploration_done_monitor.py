#!/usr/bin/env python3
import rospy
from visualization_msgs.msg import MarkerArray
from rosgraph_msgs.msg import Log
import rosnode
import subprocess
import time

class ExplorationMonitor:
    def __init__(self):
        rospy.init_node('exploration_done_monitor')

        self.frontier_sub = rospy.Subscriber('/explore/frontiers', MarkerArray, self.frontier_callback)
        self.log_sub = rospy.Subscriber('/rosout', Log, self.rosout_callback)

        self.empty_threshold = rospy.get_param('~empty_threshold', 3)
        self.stuck_timeout = rospy.get_param('~stuck_timeout', 15.0)
        self.map_name = rospy.get_param('~map_name', '/home/administrator/catkin_ws/maps/MAP')

        self.empty_count = 0
        self.last_frontier_count = None
        self.last_change_time = time.time()

        self.exploration_done = False

        rospy.loginfo("Exploration monitor started...")

    def is_explore_node_alive(self):
        try:
            return '/explore' in rosnode.get_node_names()
        except:
            return False

    def rosout_callback(self, msg):
        if (
            msg.name == "/explore" and
            msg.level <= Log.INFO and
            (
                "Finished exploring frontiers" in msg.msg or
                "Exploration stopped" in msg.msg
            )
        ):
            rospy.loginfo("🟢 Detected exploration finished/stopped message")
            self.handle_exploration_done()

    def frontier_callback(self, msg):
        if self.exploration_done:
            return

        total_points = sum(len(marker.points) for marker in msg.markers)
        rospy.loginfo("Frontier points: %d", total_points)

        if total_points == 0:
            self.empty_count += 1
            rospy.loginfo("Empty frontier count: %d/%d", self.empty_count, self.empty_threshold)
            if self.empty_count >= self.empty_threshold:
                rospy.loginfo("Exploration complete: no frontiers.")
                self.handle_exploration_done()
        else:
            self.empty_count = 0

        if total_points != self.last_frontier_count:
            self.last_frontier_count = total_points
            self.last_change_time = time.time()
        elif time.time() - self.last_change_time > self.stuck_timeout:
            rospy.logwarn("Frontier hasn't changed for %.1f seconds. Assuming stuck.", self.stuck_timeout)
            self.handle_exploration_done()

        if not self.is_explore_node_alive():
            rospy.logwarn("Explore node has died - assuming exploration is done.")
            self.handle_exploration_done()

    def handle_exploration_done(self):
        if self.exploration_done:
            return

        self.exploration_done = True

        try:
            rospy.loginfo("Saving map to {}".format(self.map_name))
            subprocess.call(['rosrun', 'map_server', 'map_saver', '-f', self.map_name])
        except Exception as e:
            rospy.logerr("Map saving failed: {}".format(e))

        try:
            rospy.loginfo("Cancelling current move_base goal...")
            subprocess.call(['rostopic', 'pub', '-1', '/move_base/cancel', 'actionlib_msgs/GoalID', '{}'])
        except Exception as e:
            rospy.logerr("Failed to cancel move_base goal: {}".format(e))

        try:
            rospy.loginfo("Killing explore node...")
            subprocess.call(['rosnode', 'kill', '/explore'])
        except Exception as e:
            rospy.logerr("Failed to kill explore node: {}".format(e))

        with open("/tmp/exploration_done.flag", "w") as f:
            f.write("done")

        rospy.signal_shutdown("Exploration complete.")


if __name__ == '__main__':
    try:
        ExplorationMonitor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
