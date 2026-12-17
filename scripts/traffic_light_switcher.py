#!/usr/bin/env python3
import rospkg
import rospy, os
from gazebo_msgs.srv import (SpawnModel, SpawnModelRequest,
                             DeleteModel, DeleteModelRequest,
                             GetModelState, GetModelStateRequest,
                             GetWorldProperties)
from std_msgs.msg import Bool

PKG_DIR = rospkg.RosPack().get_path("min_robot")
MODEL_DIR = os.path.join(PKG_DIR, "models", "gazebo", "traffic_light")

SEQ = [
    ("red",    "traffic_light_red.sdf",    10.0, False),
    ("green",  "traffic_light_green.sdf",  15.0, True),
    ("yellow", "traffic_light_yellow.sdf",  3.0, False),
]

class Switcher:
    def __init__(self):
        rospy.init_node('traffic_light_switcher')
        for s in ['/gazebo/spawn_sdf_model', '/gazebo/delete_model',
                  '/gazebo/get_model_state', '/gazebo/get_world_properties']:
            rospy.wait_for_service(s)
        self.spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        self.delete = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
        self.get_state = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        self.get_world = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)
        self.green_pub = rospy.Publisher('/traffic_green', Bool, queue_size=2, latch=True)

        # ★ 自动找所有原始红绿灯：名字含 traffic_light，且不以 _red/_green/_yellow 结尾
        suffixes = ('_red', '_green', '_yellow')
        all_models = self.get_world().model_names
        raw_lights = [n for n in all_models
                      if 'traffic_light' in n and not n.endswith(suffixes)]
        rospy.loginfo("发现红绿灯: %s" % raw_lights)

        if not raw_lights:
            rospy.logerr("场景里没有任何红绿灯，退出")
            raise RuntimeError("no light")

        # 记录位置，删掉原始静态模型
        self.poses = {}
        for name in raw_lights:
            req = GetModelStateRequest(); req.model_name = name
            r = self.get_state(req)
            if r.success:
                self.poses[name] = r.pose
                rospy.loginfo("读到 %s 位置 (%.2f, %.2f, %.2f)" % (
                    name, r.pose.position.x, r.pose.position.y, r.pose.position.z))
                try:
                    self.delete(DeleteModelRequest(model_name=name))
                except Exception as e:
                    rospy.logwarn("删除 %s: %s" % (name, e))

        # 每个灯当前实例名
        self.instances = {name: None for name in self.poses}

    def spawn_at(self, model_name, sdf_file, pose):
        with open(os.path.join(MODEL_DIR, sdf_file)) as f:
            xml = f.read()
        req = SpawnModelRequest()
        req.model_name = model_name
        req.model_xml = xml
        req.robot_namespace = ""
        req.initial_pose = pose
        req.reference_frame = "world"
        try:
            self.spawn(req)
        except Exception as e:
            rospy.logerr("spawn %s: %s" % (model_name, e))

    def switch_to(self, color, sdf_file, is_green):
        for base_name, pose in self.poses.items():
            new_name = "%s_%s" % (base_name, color)
            self.spawn_at(new_name, sdf_file, pose)
            old = self.instances[base_name]
            if old and old != new_name:
                try:
                    self.delete(DeleteModelRequest(model_name=old))
                except Exception as e:
                    rospy.logwarn("delete %s: %s" % (old, e))
            self.instances[base_name] = new_name
        rospy.loginfo("切换 → %s（%d 个灯）" % (color, len(self.poses)))
        self.green_pub.publish(Bool(data=is_green))

    def run(self):
        while not rospy.is_shutdown():
            for color, sdf_file, dur, is_green in SEQ:
                self.switch_to(color, sdf_file, is_green)
                rospy.sleep(dur)

if __name__ == '__main__':
    try: Switcher().run()
    except rospy.ROSInterruptException: pass
