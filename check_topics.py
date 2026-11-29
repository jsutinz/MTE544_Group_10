# Counts /odom, /imu and synchronized pairs. Run: python3 check_topics.py
from rclpy import init, spin
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import message_filters

qos = QoSProfile(reliability=2, durability=2, history=1, depth=10)


class Check(Node):
    def __init__(self):
        super().__init__("topic_check")
        self.n = {"odom": 0, "imu": 0, "synced": 0}
        self.stamp = {}

        odom = message_filters.Subscriber(self, Odometry, "/odom", qos_profile=qos)
        imu = message_filters.Subscriber(self, Imu, "/imu", qos_profile=qos)
        odom.registerCallback(lambda m: self.got("odom", m))
        imu.registerCallback(lambda m: self.got("imu", m))

        self.sync = message_filters.ApproximateTimeSynchronizer([odom, imu], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.synced)
        self.subs = [odom, imu]
        self.create_timer(2.0, self.report)

    def got(self, name, msg):
        self.n[name] += 1
        self.stamp[name] = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9

    def synced(self, o, i):
        self.n["synced"] += 1

    def report(self):
        text = f"totals: {self.n}"
        if len(self.stamp) == 2:
            text += f" | latest odom-imu stamp gap: {self.stamp['odom'] - self.stamp['imu']:.3f} s"
        print(text)


if __name__ == "__main__":
    init()
    spin(Check())