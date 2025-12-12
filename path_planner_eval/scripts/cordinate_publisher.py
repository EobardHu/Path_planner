#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import tf.transformations as tft
import os
from datetime import datetime

def q2yaw(q):
    return tft.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

class PoseLogger:
    def __init__(self):
        rospy.init_node("pose_logger", anonymous=True)

        # --- 参数配置 ---
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.imu_topic = rospy.get_param("~imu_topic", "/imu")
        self.use_imu_for_yaw = rospy.get_param("~use_imu_for_yaw", True)

        self.pose = {
            'x': 0.0,
            'y': 0.0,
            'yaw': 0.0
        }

        # --- 创建 log 文件夹 ---
        self.log_dir = "log"
        os.makedirs(self.log_dir, exist_ok=True)

        # --- 日志文件命名：基于启动时间 ---
        timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_file_path = os.path.join(self.log_dir, f"pose_{timestamp_str}.log")

        with open(self.log_file_path, 'w') as f:
            f.write("timestamp\tx\ty\tyaw\n")  # 写入表头

        rospy.loginfo(f"Logging pose data to: {self.log_file_path}")

        # --- 订阅传感器数据 ---
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_callback, queue_size=1)
        if self.use_imu_for_yaw:
            rospy.Subscriber(self.imu_topic, Imu, self.imu_callback, queue_size=1)

        # --- 开始记录 ---
        self.timer = rospy.Timer(rospy.Duration(0.1), self.record_pose)  # 10 Hz

    def odom_callback(self, msg):
        self.pose['x'] = msg.pose.pose.position.x
        self.pose['y'] = msg.pose.pose.position.y
        if not self.use_imu_for_yaw:
            self.pose['yaw'] = q2yaw(msg.pose.pose.orientation)

    def imu_callback(self, msg):
        if self.use_imu_for_yaw:
            self.pose['yaw'] = q2yaw(msg.orientation)

    def record_pose(self, event):
        now = rospy.get_time()
        x = self.pose['x']
        y = self.pose['y']
        yaw = self.pose['yaw']

        line = f"{now:.6f}\t{x:.6f}\t{y:.6f}\t{yaw:.6f}\n"
        with open(self.log_file_path, 'a') as f:
            f.write(line)

if __name__ == "__main__":
    try:
        logger = PoseLogger()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass