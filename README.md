# 社区巡检小车（ROS 1 / Noetic）

![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white)
![Gazebo](https://img.shields.io/badge/Simulation-Gazebo-FF6600)
![License](https://img.shields.io/badge/License-BSD--3--Clause-green)

一个基于 **ROS 1 Noetic + Gazebo** 的社区巡检小车仿真项目：小车沿固定路线（22 个巡航点）自主巡航，在指定点位停车完成视觉巡检任务——**红绿灯识别与通行决策**、**人物识别（区分社区人员 / 非社区人员）**、**车牌文字提取**，并自动保存带标注的结果图与结构化 JSON。

| 人物识别（社区 / 非社区人员） | 车牌 OCR |
| :---: | :---: |
| ![people](docs/images/people_demo.jpg) | ![car](docs/images/car_ocr_demo.jpg) |

## 功能特性

- **固定路线巡航**：`nav.py` 内置 22 个航点，支持两种到点方式：`direct`（基于 `/amcl_pose` 闭环直接驱动）与 `normal`（`move_base` 全局规划 + DWA 局部规划）。
- **红绿灯联动**：`traffic_light_switcher.py` 在 Gazebo 中循环切换红/绿/黄灯（红 10s → 绿 15s → 黄 3s）；小车到红绿灯点自动停车等待，`view.py` 检测到绿灯后发布 `/traffic_green=true` 放行（120s 超时保护）。
- **人物识别与抓拍**：到人物点位停车 2s，YOLOv8 区分“社区人员 / 非社区人员”，保存原图、标注图和 JSON。
- **车牌 OCR**：到车牌点位停车 5s，PaddleOCR 在独立线程中识别车牌（1.5s 间隔，不阻塞主推理），保存原图、OCR 标注图和 JSON。
- **统一视觉节点**：`view.py` 根据导航当前点位自动切换模型（红绿灯 / 人物 / 车牌），带跨类别 NMS 去重、OCR 后台预热、巡航结束后释放模型资源。
- **零路径配置**：所有模型、地图、Gazebo 场景模型和输出目录均按包内相对路径定位，`git clone` 后即可编译运行。

## 系统架构

```mermaid
flowchart LR
    CAM["/camera/image_raw"] --> VIEW["view.py<br/>统一视觉节点"]
    NAV["nav.py<br/>22 点固定路线巡航"] -- "/patrol_current_point<br/>/patrol_arrived_point" --> VIEW
    VIEW -- "/traffic_green" --> NAV
    TL["traffic_light_switcher.py<br/>红绿灯切换"] -- "/traffic_green" --> NAV
    MAP["map_server + amcl"] --> MB["move_base"] --> NAV
    NAV -- "move_base / /cmd_vel" --> BASE["小车底盘（Gazebo）"]
    VIEW --> OUT["outputs/people · outputs/car<br/>原图 + 标注图 + JSON"]
```

## 巡检任务与点位

| 点位编号 | 类型 | 停车行为 | 视觉任务 / 输出 |
| :---: | --- | --- | --- |
| 1、14 | 红绿灯等待点 | 停车等绿灯（120s 超时跳过） | 红绿灯识别 → 发布 `/traffic_green` |
| 3、6、9 | 人物抓拍点（A 街） | 停车 2s | 社区 / 非社区人员识别 → `outputs/people/` |
| 10、13 | 人物抓拍点（B 街） | 停车 2s | 社区 / 非社区人员识别 → `outputs/people/` |
| 16 | 预热 | 通过 | 后台预热 PaddleOCR |
| 17、18、19 | 车牌点（1 / 2 / 3 号停车位） | 停车 5s | PaddleOCR 车牌识别 → `outputs/car/` |
| 其余 | 普通巡航点 | 直接通过 | — |

## 话题接口

| 话题 / Action | 类型 | 发布者 | 订阅者 | 说明 |
| --- | --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | 仿真相机 | `view.py` | 车载相机图像 |
| `/patrol_current_point` | `std_msgs/Int32` | `nav.py` | `view.py` | 当前前往的点位编号 |
| `/patrol_arrived_point` | `std_msgs/Int32` | `nav.py` | `view.py` | 已到达的点位编号 |
| `/traffic_green` | `std_msgs/Bool` | `view.py` / `traffic_light_switcher.py` | `nav.py` | 绿灯通行信号 |
| `/cmd_vel` | `geometry_msgs/Twist` | `nav.py` | 底盘 | 速度指令 |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `amcl` | `nav.py` | 当前位姿（direct 模式闭环控制） |
| `move_base` | `move_base_msgs/MoveBaseAction` | `move_base` | `nav.py` | normal 模式路径规划导航 |

## 目录结构

```
min_robot/
├── launch/
│   ├── gazebo.launch              # Gazebo 场景 + 小车 + 红绿灯切换（自动配置 GAZEBO_MODEL_PATH）
│   ├── navigation.launch          # 地图 / AMCL / move_base / RViz
│   └── gmapping.launch            # 建图
├── scripts/
│   ├── view.py                    # 统一视觉：红绿灯 + 人物 + 车牌 OCR
│   ├── nav.py                     # 22 点固定路线巡航
│   ├── traffic_light_switcher.py  # Gazebo 红绿灯循环切换
│   ├── screen_cam.py              # 截取 Gazebo 窗口发布相机话题（备用）
│   ├── test_move.py               # 底盘移动 / 旋转测试
│   └── cmd_vel_rotate.py          # 速度轴转换
├── models/
│   ├── weights/                   # people_best.pt、traffic_light_best.pt
│   └── gazebo/                    # 场景模型：traffic_light(含红/绿/黄 SDF)、plate1-3、car_board、man_*、ground
├── config/                        # 代价地图、DWA / TEB 等规划参数
├── maps/                          # 688_map.yaml / 688_map.pgm
├── meshes/ urdf/ rvizs/ worlds/   # 车体模型、RViz 配置、Gazebo 世界（默认使用 4.world）
├── docs/images/                   # README 效果图
├── outputs/                       # 运行时生成（people/、car/），已 gitignore
├── CMakeLists.txt  package.xml
├── requirements.txt  LICENSE  .gitignore
```

## 环境依赖

| 组件 | 版本 / 说明 |
| --- | --- |
| 系统 | Ubuntu 20.04 |
| ROS | Noetic（`ros-noetic-desktop-full`，含 Gazebo、map_server、amcl、move_base、gmapping、rviz、gazebo_ros） |
| Python | 3.8（建议独立虚拟环境，如 `~/yolov8_env`） |
| 视觉依赖 | 见 `requirements.txt`：`ultralytics 8.4.173`、`torch 2.4.1`（CPU）、`paddleocr 2.7.0.3`、`paddlepaddle 3.0.0`、`opencv-python`、`numpy 1.24.4`、`rospkg` |
| OCR 模型 | 首次运行 PaddleOCR 自动联网下载中文检测 / 识别模型到 `~/.paddleocr` |

## 安装

```bash
# 1. 克隆到 catkin 工作空间
mkdir -p ~/dev_ws/src
cd ~/dev_ws/src
git clone <仓库地址> min_robot

# 2. 编译
cd ~/dev_ws
catkin_make
source devel/setup.bash

# 3. 准备视觉 Python 环境（示例使用 venv）
python3 -m venv ~/yolov8_env
source ~/yolov8_env/bin/activate
pip install -r ~/dev_ws/src/min_robot/requirements.txt -i https://pypi.tuna.tsinghua.edu.cn/simple
```

> 若脚本没有执行权限：`chmod +x scripts/*.py`（git 仓库一般已保留可执行位）。

## 运行

按顺序打开 4 个终端：

```bash
# 终端 1：Gazebo 场景 + 小车 + 红绿灯切换
roslaunch min_robot gazebo.launch

# 终端 2：地图 / AMCL / move_base / RViz
roslaunch min_robot navigation.launch

# 终端 3：视觉节点（必须使用装好 ultralytics / paddleocr 的 Python 环境）
source ~/yolov8_env/bin/activate
source /opt/ros/noetic/setup.bash
source ~/dev_ws/devel/setup.bash
rosrun min_robot view.py

# 终端 4：启动固定路线巡航
source /opt/ros/noetic/setup.bash
source ~/dev_ws/devel/setup.bash
rosrun min_robot nav.py
```

辅助脚本：

```bash
rosrun min_robot test_move.py     # 底盘移动 / 旋转测试
rosrun min_robot screen_cam.py    # 截取 Gazebo 窗口发布到 /camera/image_raw_screen（备用相机源）
```

## 视觉识别说明

### 模型与类别

| 权重文件 | 训练来源 | 基础模型 | 类别定义 |
| --- | --- | --- | --- |
| `models/weights/people_best.pt` | `train-3/weights/best.pt` | yolov8n，100 epochs | `0` 社区人员（绿框），`1` 非社区人员（红框） |
| `models/weights/traffic_light_best.pt` | `train-4/weights/best.pt` | yolov8n，100 epochs | `1` 黄灯（黄框），`4` 红灯（红框），`5` 绿灯（绿框） |

### 关键参数（`scripts/view.py` 顶部配置区）

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `IMAGE_TOPIC` | `/camera/image_raw` | 图像输入话题 |
| `CONF_THRES` / `INFER_SIZE` | `0.35` / `320` | YOLOv8 置信度阈值 / 推理尺寸 |
| `OCR_INTERVAL` | `1.5` s | 车牌 OCR 推理间隔，独立线程执行 |
| `PEOPLE_STOP_SECONDS` / `CAR_STOP_SECONDS` | `2.0` s / `5.0` s | 人物点 / 车牌点等待抓拍时间（与 `nav.py` 一致） |
| `TRAFFIC_WAIT_POINTS` | `{1, 14}` | 红绿灯等待点 |
| `A_STREET_POINTS` / `B_STREET_POINTS` | `{3, 6, 9}` / `{10, 13}` | 人物抓拍点（按街区分区） |
| `CAR_POINTS` | `{17: 1, 18: 2, 19: 3}` | 车牌点 → 停车位编号 |
| `WARMUP_POINTS` | `{16}` | 触发 PaddleOCR 后台预热的点位 |

### 处理逻辑

1. 红绿灯 / 人物：YOLOv8 推理后按类别过滤，再做跨类别 IoU + 包含关系 NMS 去重；检测到绿灯且处于等灯状态时发布 `/traffic_green=true`。
2. 车牌：PaddleOCR 中文模型识别，过滤置信度 < 0.5 的结果，在图上绘制检测框与文字后保存。
3. 离开车牌点或到达最后一个点位后停止 OCR 线程并释放模型资源。

## 输出结果

运行时自动在包根目录创建 `outputs/`：

```
outputs/
├── people/
│   └── point_03_A街_YYYYMMDD_HHMMSS_mmm.jpg / _annotated.jpg / .json
└── car/
    └── car_1_YYYYMMDD_HHMMSS_mmm.jpg / _ocr.jpg / .json
```

`outputs/car/car_1_xxx.json` 示例：

```json
{
  "schema_version": 1,
  "point": 17,
  "slot": 1,
  "created_at": "2026-10-12T23:18:10",
  "models": {
    "ocr": [
      { "class_id": -1, "label": "苏C·85L28", "confidence": 0.996, "bbox": [300, 226, 378, 251] }
    ]
  },
  "count": 1
}
```

`outputs/people/point_03_A街_xxx.json` 示例：

```json
{
  "schema_version": 1,
  "point": 3,
  "region": "A街",
  "created_at": "2026-10-12T23:13:07",
  "models": {
    "renwu": [
      { "class_id": 0, "label": "社区人员", "confidence": 0.892, "bbox": [353, 204, 403, 338] },
      { "class_id": 1, "label": "非社区人员", "confidence": 0.887, "bbox": [195, 210, 257, 339] }
    ]
  },
  "count": 2
}
```

## 路径说明

所有资源均通过 `rospkg.RosPack().get_path("min_robot")` 或 `$(find min_robot)` 按包内相对位置定位，无需修改任何 `/home/xxx` 路径：

| 资源 | 位置 |
| --- | --- |
| 模型权重 | `models/weights/people_best.pt`、`models/weights/traffic_light_best.pt` |
| Gazebo 场景模型 | `models/gazebo/`（`gazebo.launch` 已设置 `GAZEBO_MODEL_PATH`，无需拷到 `~/.gazebo/models`） |
| 地图 | `maps/688_map.yaml`，其中 `image: 688_map.pgm` |
| 运行输出 | `outputs/people/`、`outputs/car/` |

## 自定义配置

- **修改巡航路线**：编辑 `scripts/nav.py` 的 `waypoints`（`(x, y, yaw, mode)`，`mode` 取 `direct` / `normal`）以及 `traffic_wait_points`、`people_points`、`car_points`。
- **修改视觉点位 / 阈值**：编辑 `scripts/view.py` 顶部配置区（见上表）。
- **更换地图**：替换 `maps/` 下的地图文件，修改 `launch/navigation.launch` 中 `map_file` 的默认值，并重新标定 `waypoints`。
- **更换场景**：`launch/gazebo.launch` 中 `world_name` 当前指向 `worlds/4.world`（`worlds/1~4.world` 为四个版本的社区场景）。

## 常见问题

- **`ModuleNotFoundError: No module named rospkg / ultralytics`**：`view.py` 需用安装了视觉依赖的 Python 运行，先 `source ~/yolov8_env/bin/activate` 再 `rosrun`。
- **PaddleOCR 首次启动慢**：首次运行会下载中文模型到 `~/.paddleocr`，之后离线可用；节点已内置后台预热线程。
- **Gazebo 中场景模型缺失（黑块 / 模型加载失败）**：确认通过 `roslaunch min_robot gazebo.launch` 启动（会自动设置 `GAZEBO_MODEL_PATH`）；手动 `gazebo worlds/4.world` 时需自行导出该变量。
- **`rosrun` 报 Permission denied**：执行 `chmod +x scripts/*.py`。

## 作者与许可

- 作者：机器人工匠（suiyila2020@outlook.com）
- 许可证：BSD-3-Clause，详见 [LICENSE](LICENSE)
