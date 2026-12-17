#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
通过 Gazebo Visual 消息，动态切换 traffic_light::base::face 的材质，
实现 10s 红 / 15s 绿 / 3s 黄。
"""
import rospy
from gazebo_msgs.msg import Visual
from std_msgs.msg import Bool

class TrafficLightCtl:
    def __init__(self):
        rospy.init_node('traffic_light_visual_ctl')

        self.pub = rospy.Publisher('/gazebo/default/visual',
                                   Visual, queue_size=10)
        self.green_pub = rospy.Publisher('/traffic_green', Bool,
                                         queue_size=2, latch=True)

        # ★ visual 的完整路径：model::link::visual
        self.parent_name = "traffic_light"
        self.visual_name = "traffic_light::base::face"

        self.rt = rospy.get_param('~red_time',    10.0)
        self.gt = rospy.get_param('~green_time',  15.0)
        self.yt = rospy.get_param('~yellow_time',  3.0)

        # 材质名 -> 显示时长
        self.seq = [
            ('TrafficLight/Red',    self.rt),
            ('TrafficLight/Green',  self.gt),
            ('TrafficLight/Yellow', self.yt),
        ]
        self.idx = 0
        self.last_switch = rospy.Time.now()

        # 给 Gazebo 一点时间加载模型
        rospy.sleep(1.0)
        self.set_material(self.seq[0][0])
        rospy.loginfo("红绿灯控制器已启动，初始 = 红灯")

    def set_material(self, mat_name):
        msg = Visual()
        msg.parent_name = self.parent_name
        msg.name = self.visual_name
        msg.material.script.name = mat_name
        # 同时清掉纯色字段，避免冲突
        msg.material.ambient.a = 0
        msg.material.diffuse.a = 0
        self.pub.publish(msg)
        rospy.loginfo("切换材质 → %s" % mat_name)

        state = mat_name.split('/')[-1].lower()
        self.green_pub.publish(Bool(data=(state == 'green')))

    def run(self):
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            e = (rospy.Time.now() - self.last_switch).to_sec()
            if e >= self.seq[self.idx][1]:
                self.idx = (self.idx + 1) % len(self.seq)
                self.last_switch = rospy.Time.now()
                self.set_material(self.seq[self.idx][0])
            rate.sleep()

if __name__ == '__main__':
    try:
        TrafficLightCtl().run()
    except rospy.ROSInterruptException:
        pass
