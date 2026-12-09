# JetArm 任务 A 与任务 C

适用于本项目的 Jetson Nano、Ubuntu 18.04、ROS1 Melodic 和 JetArm。仓库保存任务 A 的基础动作演示，以及任务 C 的红、蓝、绿目标识别与 RGB-D 相机坐标计算。任务 B 不在此仓库中。这是部署到 Jetson 已有 `jetarm_example` 功能包的文件集合，不是独立的 catkin 功能包。

## 文件

| 文件 | 用途 |
| --- | --- |
| `jetarm_example/src/bus_servo/jetarm_task_a_three_poses.py` | 初始位 → 模拟夹取位 → 初始位；每一步需在终端输入 `YES` |
| `jetarm_example/src/4.pixel_coordinate_calculation/jetarm_multi_color.py` 与同名 `.launch` | 同时识别红、蓝、绿，输出像素中心 |
| `jetarm_example/src/4.pixel_coordinate_calculation/jetarm_multi_color_rgbd.py` 与同名 `.launch` | 同时识别三色，并输出深度相机坐标系下的 XYZ，单位为米；启动时移到校准的相机朝下姿态 |
| `jetarm_example/src/Simple_library/color_detection_base.py` | 先前从 JetArm 下载的 LAB 颜色分割源码快照 |
| `archive/` | 早期示例与原型，保留备查；其中旧任务 C 原型使用黄色与不兼容的 `cv_bridge`，不由部署脚本安装 |

运行中的任务 C 节点实际从 Jetson 的 `~/jetarm/src/jetarm_example/src/Simple_library/color_detection_base.py` 读取阈值。仓库里的版本是此前下载的快照，可能与实机后来调好的数值不同。部署脚本**不会覆盖** Jetson 上已有的该文件；要将最终阈值也纳入 GitHub，请从 Jetson 复制最新文件到本仓库的对应路径后提交。

若电脑已连接 JetArm 热点，可在本仓库根目录的 PowerShell 中同步实机阈值文件：

```powershell
scp hiwonder@192.168.149.1:/home/hiwonder/jetarm/src/jetarm_example/src/Simple_library/color_detection_base.py .\jetarm_example\src\Simple_library\color_detection_base.py
```

## 部署到 Jetson

将仓库复制或克隆到 Jetson，在 ROS1 终端执行：

```bash
cd ~/jetarm-tasks-a-c
bash deploy_to_jetson.sh
```

脚本通过 `rospack find jetarm_example` 定位现有功能包，并安装任务 A、C 的 Python 与 launch 文件；保留已有的颜色阈值文件。无需重新编译 catkin 工作空间。`archive/` 中的程序不会安装。

如果未使用部署脚本，手动把任务 A 文件放到 `~/jetarm/src/jetarm_example/src/bus_servo/`，任务 C 的四个文件放到 `~/jetarm/src/jetarm_example/src/4.pixel_coordinate_calculation/`，并给 Python 文件执行权限。

## 运行任务 A

结束其他正在使用机械臂的 launch，确认机械臂运动范围空旷。先在终端 1 启动控制节点：

```bash
~/.stop_ros.sh
roslaunch jetarm_sdk sdk_node_6dof.launch
```

在终端 2 运行：

```bash
python3 ~/jetarm/src/jetarm_example/src/bus_servo/jetarm_task_a_three_poses.py
```

脚本中的初始姿态来自本项目实机记录：`1:500, 2:700, 3:100, 4:100, 5:500, 10:0`。原记录的模拟夹取位 `ID2=300` 超出此前记录的 `400–900` 范围；仓库副本改为 `ID2=500`，与原工作区文件不同。运行前仍需在实机核对整段运动轨迹。

## 运行任务 C

先确认新终端显示 `CAMERA_TYPE: GEMINI`。结束其他相机 launch，二选一运行：

```bash
~/.stop_ros.sh
roslaunch jetarm_example jetarm_multi_color.launch
```

或运行 RGB-D 版：

```bash
~/.stop_ros.sh
roslaunch jetarm_example jetarm_multi_color_rgbd.launch
```

RGB-D 版启动时会发送一次相机朝下姿态：`1:500, 2:500, 3:150, 4:150, 5:500, 10:0`。它与任务 A 的初始姿态数值不同；仓库保留了共享工作区中最新的任务 C 设置。要临时跳过该动作，可在 `roslaunch` 命令末尾加 `move_to_initial:=false`。可在另一个终端查看结构化结果：

```bash
rostopic echo /jetarm_multi_color_rgbd/objects_json
```

`camera_xyz_m` 是**深度相机坐标系**下的目标可见表面位置，尚未转换成机械臂底座坐标。无效深度返回 `null`。该程序不按 XYZ 自动抓取。

## 上传到 GitHub

在电脑上打开本文件夹的终端。先在 GitHub 创建一个**空仓库**，然后执行：

```bash
git init
git add .
git commit -m "Add JetArm tasks A and C"
git branch -M main
git remote add origin https://github.com/你的用户名/你的仓库名.git
git push -u origin main
```

以后修改代码，执行 `git add .`、`git commit -m "说明本次修改"`、`git push`。本仓库包含一份 Hiwonder 提供的 `color_detection_base.py` 源码快照；公开发布前，请核对其再分发许可。
