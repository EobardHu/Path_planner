#!/usr/bin/env python3
import rospy
from move_base_msgs.msg import MoveBaseActionGoal

rospy.init_node("goal_publisher")

pub = rospy.Publisher("/move_base/goal", MoveBaseActionGoal, queue_size=1)

goal = MoveBaseActionGoal()
goal.header.stamp = rospy.Time.now()
goal.header.frame_id = "map"

# Set Target point!
goal.goal.target_pose.header.frame_id = "map"
goal.goal.target_pose.pose.position.x = 12.0
goal.goal.target_pose.pose.position.y = -5.0
goal.goal.target_pose.pose.orientation.w = 1.0 

rospy.sleep(1.0)
pub.publish(goal)
rospy.loginfo("Published goal to /move_base/goal")