cmake_minimum_required(VERSION 2.8.3)

project(min_robot)

find_package(catkin REQUIRED)

catkin_package()

find_package(roslaunch)

foreach(dir config launch maps meshes models rvizs urdf worlds)
	install(DIRECTORY ${dir}/
		DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
endforeach(dir)

# 把 Python 脚本安装到包里，roslaunch 才能通过 pkg/type 找到
catkin_install_python(PROGRAMS
  scripts/cmd_vel_rotate.py
  scripts/nav.py
  scripts/screen_cam.py
  scripts/test_move.py
  scripts/traffic_light_switcher.py
  scripts/view.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
