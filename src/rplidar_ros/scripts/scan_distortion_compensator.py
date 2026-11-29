#!/usr/bin/env python
import rospy
import math
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class ScanDistortionCompensator:
    def __init__(self):
        rospy.init_node('scan_distortion_compensator')

        self.scan_topic = rospy.get_param('~scan_topic', '/scan')
        self.output_topic = rospy.get_param('~output_topic', '/scan_undistorted')
        self.odom_topic = rospy.get_param('~odom_topic', '/wheel_odom')

        self.scan_sub = rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=1)
        self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=10)
        self.scan_pub = rospy.Publisher(self.output_topic, LaserScan, queue_size=10)

        self.last_odom = None  # (stamp, vx, vy, wz) in base_link frame
        rospy.loginfo("Scan distortion compensator ready, odom=%s", self.odom_topic)

    def odom_cb(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = msg.twist.twist.angular.z
        self.last_odom = (msg.header.stamp, vx, vy, wz)

    def scan_cb(self, scan):
        if self.last_odom is None:
            self.scan_pub.publish(scan)
            return

        odom_stamp, vx, vy, wz = self.last_odom

        # fix timestamp: driver stamps at scan start, correct to midpoint
        corrected_stamp = scan.header.stamp + rospy.Duration(scan.scan_time / 2.0)

        out = LaserScan()
        out.header.stamp = corrected_stamp
        out.header.frame_id = scan.header.frame_id
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment
        out.time_increment = scan.time_increment
        out.scan_time = scan.scan_time
        out.range_min = scan.range_min
        out.range_max = scan.range_max

        N = len(scan.ranges)
        out.ranges = [float('inf')] * N
        out.intensities = [0.0] * N

        if N == 0:
            self.scan_pub.publish(out)
            return

        half_N = (N - 1) / 2.0

        for i in range(N):
            r = scan.ranges[i]
            if math.isnan(r) or math.isinf(r) or r <= scan.range_min or r >= scan.range_max:
                out.ranges[i] = r
                out.intensities[i] = scan.intensities[i]
                continue

            # offset from scan midpoint
            dt = (i - half_N) * scan.time_increment

            # point in laser frame at capture time
            a = scan.angle_min + i * scan.angle_increment
            px = r * math.cos(a)
            py = r * math.sin(a)

            # robot pose offset at capture time relative to midpoint
            dx = vx * dt
            dy = vy * dt
            dwz = wz * dt

            # transform point from capture frame to midpoint frame
            cos_t = math.cos(-dwz)
            sin_t = math.sin(-dwz)
            cx = cos_t * px - sin_t * py - dx
            cy = sin_t * px + cos_t * py - dy

            out.ranges[i] = math.sqrt(cx * cx + cy * cy)
            out.intensities[i] = scan.intensities[i]

        self.scan_pub.publish(out)


if __name__ == '__main__':
    try:
        ScanDistortionCompensator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
