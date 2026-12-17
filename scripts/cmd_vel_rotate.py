#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist

# 车头朝世界 +Y：键盘前进(linear.x) → 世界 +Y
def cb(msg):
    out = Twist()
    out.linear.x = 0.0
    out.linear.y = msg.linear.x       # 前进 → 世界 +y
    out.linear.z = msg.linear.z
    out.angular.x = msg.angular.x
    out.angular.y = msg.angular.y
    out.angular.z = msg.angular.z
    pub.publish(out)

rospy.init_node('cmd_vel_rotate')
pub = rospy.Publisher('/cmd_vel_rotated', Twist, queue_size=10)
rospy.Subscriber('/cmd_vel', Twist, cb)
rospy.spin()
