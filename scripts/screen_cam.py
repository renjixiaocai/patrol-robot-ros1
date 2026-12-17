#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""截取 gzclient 窗口，发布成 /camera/image_raw。
   这样相机话题能看到 anim_texture 动画。"""
import os
import subprocess
import rospy
import cv2
from sensor_msgs.msg import Image


class ScreenCam:
    def __init__(self):
        rospy.init_node('screen_cam')

        self.pub = rospy.Publisher('/camera/image_raw_screen', Image, queue_size=1)
        self.window = rospy.get_param('~window', 'Gazebo')
        self.tmp = '/tmp/gz_capture.png'
        self.crop_left  = rospy.get_param('~crop_left',  0)
        self.crop_top   = rospy.get_param('~crop_top',   0)
        self.crop_w     = rospy.get_param('~crop_w',     0)   # 0=全宽
        self.crop_h     = rospy.get_param('~crop_h',     0)   # 0=全高

        if not self.test():
            rospy.logerr("无法截取窗口，检查窗口名是否叫 '%s'", self.window)
            raise RuntimeError("截图失败")
        rospy.loginfo("截图发布已启动，窗口: %s", self.window)

    def test(self):
        try:
            subprocess.run(['import', '-window', self.window, self.tmp],
                           check=True, capture_output=True, timeout=3)
            return os.path.exists(self.tmp)
        except Exception as e:
            rospy.logerr("测试截图失败: %s", e)
            return False

    def run(self):
        rate = rospy.Rate(15)
        while not rospy.is_shutdown():
            try:
                subprocess.run(['import', '-window', self.window, self.tmp],
                               check=True, capture_output=True, timeout=1)
                img = cv2.imread(self.tmp)
                if img is None:
                    rate.sleep()
                    continue

                # 裁剪（可选）
                if self.crop_w > 0 and self.crop_h > 0:
                    img = img[self.crop_top:self.crop_top + self.crop_h,
                              self.crop_left:self.crop_left + self.crop_w]

                # 发布
                msg = Image()
                msg.header.stamp = rospy.Time.now()
                msg.header.frame_id = 'xi_Link'
                msg.height, msg.width = img.shape[:2]
                msg.encoding = 'bgr8'
                msg.is_bigendian = 0
                msg.step = msg.width * 3
                msg.data = img.tobytes()
                self.pub.publish(msg)

            except Exception as e:
                rospy.logwarn_throttle(5.0, "截图/发布失败: %s", e)

            rate.sleep()


if __name__ == '__main__':
    try:
        ScreenCam().run()
    except rospy.ROSInterruptException:
        pass
