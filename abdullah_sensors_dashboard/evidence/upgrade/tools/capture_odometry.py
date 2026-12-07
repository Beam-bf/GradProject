import csv
import sys
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
rclpy.init()
node = Node('gp1_motion_evidence')
with open(sys.argv[1], 'w', buffering=1) as output:
    w = csv.writer(output)
    w.writerow(['stamp','x','y','v','w','frame','child'])
    def save(m):
        t = m.header.stamp
        w.writerow([f'{t.sec}.{t.nanosec:09d}',m.pose.pose.position.x,m.pose.pose.position.y,
                    m.twist.twist.linear.x,m.twist.twist.angular.z,m.header.frame_id,m.child_frame_id])
    sub = node.create_subscription(Odometry, '/odom', save, 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
