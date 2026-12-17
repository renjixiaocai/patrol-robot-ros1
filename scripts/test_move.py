#!/usr/bin/env python3
import rospy
import math
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

rospy.init_node('test_move')
pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

cur_x, cur_y, cur_yaw = 0.0, 0.0, 0.0
got_odom = False

def odom_cb(msg):
    global cur_x, cur_y, cur_yaw, got_odom
    cur_x = msg.pose.pose.position.x
    cur_y = msg.pose.pose.position.y
    q = msg.pose.pose.orientation
    _, _, cur_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
    got_odom = True

rospy.Subscriber('/odom', Odometry, odom_cb)

print("等待 /odom ...")
while not got_odom and not rospy.is_shutdown():
    rospy.sleep(0.1)
print("收到 odom，开始测试")

LINEAR_SPEED  = 0.6
ANGULAR_SPEED = 1.5

def normalize_angle(a):
    while a > math.pi: a -= 2*math.pi
    while a < -math.pi: a += 2*math.pi
    return a

def move_linear(distance):
    global cur_x, cur_y
    start_x, start_y = cur_x, cur_y
    msg = Twist()
    msg.linear.x = LINEAR_SPEED if distance > 0 else -LINEAR_SPEED
    print(f"前进 {distance}m ...")
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        dx = cur_x - start_x
        dy = cur_y - start_y
        moved = math.sqrt(dx*dx + dy*dy)
        if moved >= abs(distance):
            break
        pub.publish(msg)
        rate.sleep()
    pub.publish(Twist())
    rospy.sleep(0.5)
    print(f"  实际移动: {moved:.3f}m")

def rotate(angle_deg):
    """累计角度方式，解决 ±180° 边界问题"""
    global cur_yaw
    target = math.radians(angle_deg)
    accumulated = 0.0
    prev_yaw = cur_yaw
    msg = Twist()
    msg.angular.z = ANGULAR_SPEED if angle_deg > 0 else -ANGULAR_SPEED
    print(f"旋转 {angle_deg}° ...")
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        delta = normalize_angle(cur_yaw - prev_yaw)
        accumulated += delta
        prev_yaw = cur_yaw
        if abs(accumulated) >= abs(target):
            break
        pub.publish(msg)
        rate.sleep()
    pub.publish(Twist())
    rospy.sleep(0.5)
    print(f"  实际旋转: {math.degrees(accumulated):.1f}°")

# ========== 执行序列 ==========
print("===== 开始测试 =====")
move_linear(1.0)
rotate(90)
move_linear(0.5)
rotate(-180)
print("===== 测试完成 =====")
pub.publish(Twist())
