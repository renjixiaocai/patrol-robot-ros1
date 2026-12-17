#!/usr/bin/env python3
import rospy
import actionlib
import math
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Quaternion, Twist, PoseWithCovarianceStamped
from std_msgs.msg import Int32, Bool
from tf.transformations import quaternion_from_euler, euler_from_quaternion


class Navigator:
    def __init__(self):
        rospy.init_node('simple_navigator', anonymous=True)

        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("等待 move_base 服务器...")
        if not self.client.wait_for_server(rospy.Duration(5.0)):
            rospy.logerr("move_base 未连接")
            rospy.signal_shutdown("move_base 未响应")
        rospy.loginfo("已连接 move_base")

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=100)

        # ★ 给视觉发点号
        self.current_point_pub = rospy.Publisher('/patrol_current_point',
                                                  Int32, queue_size=10, latch=True)
        self.arrived_point_pub = rospy.Publisher('/patrol_arrived_point',
                                                  Int32, queue_size=10, latch=False)

        # ★ 收绿灯信号
        self.traffic_green = False
        self.traffic_wait_points = {1, 14}
        # ★ 人物点位：到点后停车 2 秒供视觉截图
        self.people_points = {3, 6, 9, 10, 13}
        self.people_stop_seconds = 2.0
        # ★ 车牌点：17=1号位 18=2号位 19=3号位
        self.car_points = {17: 1, 18: 2, 19: 3}
        self.car_stop_seconds = 5.0    # ★ 车牌点停车 5 秒，等 OCR 完成
        rospy.Subscriber('/traffic_green', Bool, self.traffic_cb, queue_size=2)

        self.current_pose = None
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.pose_cb, queue_size=1)

        # 22 个点
        self.waypoints = [
            (0.0,   1.2,   1.57, "direct"),#1
            (0.0,   2.65,  1.57, "direct"),
            (0.0,   2.65,  3.14, "normal"),
            (0.0,   3.4,   3.14, "direct"),
            (-0.6,  3.4,   3.14, "direct"),
            (-0.6,  3.4,   4.71, "normal"),
            (-1.2,  3.4,   4.71, "direct"),
            (-1.2,  2.5,  4.71, "direct"),
            (-1.2,  2.5,  0.0,  "normal"),
            (-1.2,  2.5,  3.14, "normal"),
            (-1.2,  1.85,  3.14, "direct"),
            (-1.8,  1.85,  3.14, "direct"),
            (-1.8,  1.85,  1.57, "normal"),
            (-1.8,  1.85,  3.14, "normal"),
            (-3.35, 1.85,  3.14, "direct"),
            (-3.35, 0.5,   3.14, "direct"),
            (-3.35, 0.5,   4.71, "normal"),
            (-2.7,  0.5,   4.71, "direct"),
            (-2.15, 0.5,   4.71, "direct"),
            (0.0,   0.5,   4.71, "direct"),
            (0.0,   0.5,   1.57, "normal"),
            (0.0,   0.0,   1.57, "direct"),
        ]

        self.direct_speed = 0.4
        self.direct_slow_dist = 0.3
        self.direct_pos_tol = 0.08
        self.direct_yaw_tol = 0.05
        self.direct_yaw_speed = 4.0
        self.direct_timeout = 15.0

        rospy.loginfo(f"已加载 {len(self.waypoints)} 个导航点")

    def pose_cb(self, msg):
        self.current_pose = msg.pose.pose

    def traffic_cb(self, msg):
        self.traffic_green = msg.data

    def get_current_pose(self):
        if not self.current_pose:
            return None, None, None
        p = self.current_pose.position
        q = [self.current_pose.orientation.x, self.current_pose.orientation.y,
             self.current_pose.orientation.z, self.current_pose.orientation.w]
        _, _, yaw = euler_from_quaternion(q)
        return p.x, p.y, yaw

    def normalize_angle(self, a):
        while a > math.pi: a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a

    def send_goal_move_base(self, x, y, yaw):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.position.z = 0.0
        quat = quaternion_from_euler(0.0, 0.0, yaw)
        goal.target_pose.pose.orientation = Quaternion(*quat)
        rospy.loginfo(f"[normal] 发送目标: ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
        self.client.send_goal(goal)
        success = self.client.wait_for_result(rospy.Duration(30.0))
        if success and self.client.get_state() == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("[normal] ✅ 到达")
            return True
        rospy.logwarn("[normal] ❌ 未到达")
        return False

    def send_goal_direct(self, x, y, yaw):
        rospy.loginfo(f"[direct] 直接移动到 ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
        rate = rospy.Rate(30)
        start_time = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            if rospy.Time.now().to_sec() - start_time > self.direct_timeout:
                rospy.logwarn("[direct] 超时")
                self.cmd_pub.publish(Twist())
                return False
            cx, cy, cyaw = self.get_current_pose()
            if cx is None:
                rospy.sleep(0.02)
                continue
            dx = x - cx; dy = y - cy
            distance = math.hypot(dx, dy)
            if distance >= self.direct_pos_tol:
                if distance > 0.001:
                    dx /= distance; dy /= distance
                speed = self.direct_speed if distance > self.direct_slow_dist else 0.2
                cos_yaw = math.cos(cyaw); sin_yaw = math.sin(cyaw)
                vx = dx * cos_yaw + dy * sin_yaw
                vy = -dx * sin_yaw + dy * cos_yaw
                cmd = Twist()
                cmd.linear.x = vx * speed
                cmd.linear.y = vy * speed
                self.cmd_pub.publish(cmd)
                rate.sleep()
                continue
            yaw_err = self.normalize_angle(yaw - cyaw)
            if abs(yaw_err) < self.direct_yaw_tol:
                rospy.loginfo(f"[direct] ✅ 到达")
                self.cmd_pub.publish(Twist())
                return True
            cmd = Twist()
            cmd.angular.z = self.direct_yaw_speed if yaw_err > 0 else -self.direct_yaw_speed
            if abs(yaw_err) < 0.15:
                cmd.angular.z *= 0.5
            self.cmd_pub.publish(cmd)
            rate.sleep()
        return False

    def send_goal(self, x, y, yaw, mode):
        if mode == "direct":
            return self.send_goal_direct(x, y, yaw)
        return self.send_goal_move_base(x, y, yaw)

    def wait_for_green(self, point_number, timeout=120.0):
        rospy.loginfo(f"🚦 点 {point_number} 停车等待绿灯...")
        self.traffic_green = False
        self.cmd_pub.publish(Twist())
        rate = rospy.Rate(10)
        start = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            if rospy.Time.now().to_sec() - start > timeout:
                rospy.logwarn(f"点 {point_number} 等待绿灯超时，跳过")
                return False
            if self.traffic_green:
                rospy.loginfo(f"🟢 点 {point_number} 检测到绿灯，继续")
                return True
            self.cmd_pub.publish(Twist())
            rate.sleep()
        return False

    def stop_for_people(self, point_number):
        """到人物点后停车 N 秒"""
        rospy.loginfo(f"📸 点 {point_number} 停车 {self.people_stop_seconds}s 供视觉截图")
        self.cmd_pub.publish(Twist())
        rospy.sleep(self.people_stop_seconds)
        self.cmd_pub.publish(Twist())

    def stop_for_car(self, point_number):
        slot = self.car_points[point_number]
        rospy.loginfo(f"🚗 点 {point_number}（{slot}号停车位）停车 {self.car_stop_seconds}s")
        self.cmd_pub.publish(Twist())
        rospy.sleep(self.car_stop_seconds)
        self.cmd_pub.publish(Twist())

    def start_navigation(self):
        rospy.loginfo("===== 开始导航 =====")
        for i, (x, y, yaw, mode) in enumerate(self.waypoints):
            point_number = i + 1
            if point_number in self.traffic_wait_points:
                self.traffic_green = False

            self.current_point_pub.publish(Int32(data=point_number))
            rospy.loginfo(f"\n----- 第 {point_number}/{len(self.waypoints)} 个点 [{mode}] -----")

            self.send_goal(x, y, yaw, mode)

            self.arrived_point_pub.publish(Int32(data=point_number))
            rospy.loginfo(f"✅ 通知视觉：已完成点 {point_number}")

            # ★ 红绿灯点：等绿灯
            if point_number in self.traffic_wait_points:
                self.wait_for_green(point_number)

            # ★ 人物点：停车 2 秒供视觉截图
            if point_number in self.people_points:
                self.stop_for_people(point_number)

            # ★ 车牌点：停车 2 秒
            if point_number in self.car_points:
                self.stop_for_car(point_number)

            rospy.sleep(0.3)
        rospy.loginfo("\n===== 全部完成 =====")
        rospy.signal_shutdown("导航结束")


if __name__ == '__main__':
    try:
        Navigator().start_navigation()
    except rospy.ROSInterruptException:
        pass
