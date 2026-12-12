# worm1～6 聚集、动捕和录包操作手册

本流程使用主机上的 ROS Noetic 算法和各 worm 车上的 ROS Melodic 驱动。六台车的 ROS 命名空间是 `/robot_1`～`/robot_6`。聚集程序读取各车 `/odom` 和 `map → robot_N/base_footprint` TF；VRPN 动捕另行发布位姿和轨迹，当前不会自动替代车端 AMCL 定位。

## 1. 当前代码状态与启动前准备

| 项目 | 当前仓库状态 |
| --- | --- |
| 六车主机聚集入口 | `scripts/start_worm_host.sh`、`config/host_start.worm.conf`、`config/worm_fleet/gather_param.yaml` |
| 主机单车导航与队形配置 | `config/portable_robot.worm1.conf`～`worm6.conf` 均已建立；worm4～6 参数由 worm1 模板复制，仍需逐车实测确认 |
| 车端入口 | worm1 的 `start_worm_robot.sh`、`worm_gather_bringup.launch` 和速度桥接源码在 `integration/worm_final/`；worm2、worm3 的车端 `start_gather_robot.sh` 见部署记录；仓库没有 worm4～6 的独立车端配置 |
| Host UI | `scripts/start_worm_host_ui.sh` 直接加载六车配置；监控、取消目标和 `Force MoveBase` 按 `/robot_N` 寻址 |

先确认六台车确实共享同一张现场地图，地图 YAML 中的图像路径存在，各车的 AMCL 初始位姿已在该地图中测量。仓库提供 `maps/worm/worm_exp2.yaml` 作为现有地图文件示例，使用前应确认它就是本次实验的共用地图。

**统一 ROS master 地址。** 仓库中的主机、单车启动配置和 worm 入口默认使用 `192.168.1.100`。已部署到车上的旧脚本或配置不会随仓库自动更新；启动前核对每台车实际使用的 `ROS_MASTER_URI=http://192.168.1.100:11311`，车端 `ROS_IP` 应是该车自身地址，主机 `ROS_IP` 应为 `.100`。

主机先做只读的配置检查：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
scripts/start_worm_host.sh check maps/worm/worm_exp2.yaml
for robot_id in {1..6}; do
  scripts/port_robot.sh check "config/portable_robot.worm${robot_id}.conf"
done
```

worm4～6 的主机侧配置已补齐，使用独立的 `config/worm_robot_4/`～`worm_robot_6/` 参数目录。它们目前沿用 worm1 的车体尺寸、雷达和控制参数，静态检查通过不等于实车适配完成。六车运动前仍要测量各车 footprint、雷达朝向、TF、速度方向和限速，并确认对应车端启动入口。

## 2. 启动 ROS master 和主机聚集程序

主机配置默认 `START_ROSCORE=false`，因此先确认 master 已运行。如果 master 就在本机，可在单独终端启动：

```bash
HOST_IP=192.168.1.100
export ROS_MASTER_URI="http://$HOST_IP:11311"
export ROS_IP="$HOST_IP"
roscore
```

后续每个手工运行 ROS 命令的终端也应设置相同的 `ROS_MASTER_URI`，并加载本工作空间环境。

### 命令行启动

共用地图已确认后，可直接用六车入口：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
scripts/start_worm_host.sh launch maps/worm/worm_exp2.yaml
```

入口加载六车名单 `[1,2,3,4,5,6]`、`robot_namespace_prefix:=robot_`、`/odom` 后缀，并启动地图服务器、地图融合、`fm2_gather_node`、`c_plan_monitor` 与 `shape_task_supervisor`。默认 `auto_start_gather=false`，启动主机不会立即发送导航目标。命令行与下述 UI 启动方式选一种，不要重复启动同一套主机节点。

### 使用 Host UI 启动

六车专用 UI 入口读取 `config/host_start.worm.conf`，默认指向 `maps/worm/worm_exp2.yaml`。确认地图就是本次现场地图后，在主机执行：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
./scripts/start_worm_host_ui.sh
```

在 UI 中选 `single` 模式，确认 Robot IDs 为 `1,2,3,4,5,6`、Robot Count 为 `6`。点击 **Parameters** 核对：

| 页签 | 参数 | worm 六车值 |
| --- | --- | --- |
| Start Script | `ros_master_uri`、`ros_ip` | `http://192.168.1.100:11311`、`192.168.1.100` |
| Start Script | `map_file` | 已确认的共用地图 YAML 绝对路径 |
| Start Script | `start_roscore`、`launch_map_server`、`auto_start_gather` | 已有 master 时为 `false`、`true`、`false` |
| Gather Launch | `gather_config` | `/home/bsrl-ubuntu/motion_planning_ws/config/worm_fleet/gather_param.yaml` |
| Gather Launch | `robot_namespace_prefix`、`robot_detect_topic_suffix`、`robot_odom_topic_suffix` | `robot_`、`/odom`、`/odom` |
| Gather Launch | `enable_map_combine`、`r_avoid` | `true`、`0.55`（后者需按实测修正） |
| 主窗口 | Shape、Scale、Gather Goal | 按本次实验选择；默认单组任务可选 `fastest` |

再点击 **Start Host**。设置可用 **Save Profile** 保存为独立 JSON；**Save Host Config** 写入本次加载的 `host_start.worm.conf`。UI 的 **Preview Gather** 与 **Send Gather=2** 发布全局聚集信号。Robot Status、取消目标和 **Force MoveBase ON/OFF** 都使用 `robot_namespace_prefix=robot_`；Force MoveBase 通过每车 `/robot_N/shape_assembly_swarm` 的 dynamic reconfigure 切换，任一车未确认时 UI 会报告失败。若已通过命令行启动主机，不要再在 UI 点击 **Start Host**。

## 3. 启动每辆车与主机侧单车算法

每辆车先启动其 Melodic 硬件、雷达、EKF、AMCL 和速度桥接。车端旧的 `multi_navigation.launch` 会另起供应商 `move_base`，本流程使用无供应商 `move_base` 的 worm bringup；FM2、`MyPlanner` 和队形控制由主机的 `port_robot.sh` 启动。

- **worm1**：车端 `~/worm_final/start_worm_robot.sh robot_name:=robot_1 run_amcl:=true initial_pose_x:=... initial_pose_y:=... initial_pose_yaw:=...`；另一个车端终端启动 `roslaunch wheeltec_robot_rc nav_twist_bridge.launch robot_name:=robot_1`。仓库中的脚本默认 master 是 `.100`；车上已有副本仍须检查并同步。
- **worm2、worm3**：部署记录中的车端入口为 `cd ~/worm_final && ./start_gather_robot.sh run_amcl:=true initial_pose_x:=... initial_pose_y:=... initial_pose_yaw:=...`，分别使用各车 `worm_vehicle.conf`；默认使用 `.100`，并启动初始关闭的桥接。确认车端实际安装版本及各自雷达参数。
- **worm4～6**：主机单车配置现已建立在 `config/portable_robot.worm4.conf`～`worm6.conf` 和 `config/worm_robot_4/`～`worm_robot_6/`。仓库仍无这三台车的专用车端启动文件；完成逐车部署、测量和配置后，使用各车实际入口启动。不要直接把 worm1 的雷达端口、朝向或初始位姿套用到其余车辆。

车端上线后，主机对每台车执行：

```bash
scripts/port_robot.sh test-hardware config/portable_robot.worm1.conf
scripts/port_robot.sh launch config/portable_robot.worm1.conf
# 在另一个主机终端做只读检查
scripts/port_robot.sh test config/portable_robot.worm1.conf
```

依次把 `worm1.conf` 换成 `worm2.conf`～`worm6.conf`；每个 `launch` 是持续运行的独立前台进程。每台车应看到 `/robot_N/scan`、`/robot_N/odom`、`/robot_N/robot_pose_ekf/odom_combined`、`/robot_N/move_base` 与 `map → robot_N/base_footprint` TF。速度桥接默认 `enabled=false`，确认定位、代价地图、速度方向和限速后，再逐车启用 `/robot_N/nav_twist_bridge/enabled`。开启桥接前不要发送真实聚集指令。

## 4. 启动动捕并发布轨迹

动捕服务端先开启 VRPN 输出。主机新终端加载 Noetic 工作空间并连接同一 master；将示例 `VRPN_IP` 换成 Motive/VRPN 服务地址：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
HOST_IP=192.168.1.100
VRPN_IP=192.168.1.102
export ROS_MASTER_URI="http://$HOST_IP:11311"
export ROS_IP="$HOST_IP"
./start_vrpn_client.sh server:="$VRPN_IP" tf_backend:=ui
```

脚本启动 `vrpn_client_ros sample.launch`，按动捕刚体名发布 `/vrpn_client_node/<刚体名>/pose`，并打开窗口发布、调整 `world → map` TF。默认 VRPN 服务地址为 `192.168.1.102`；使用 `./start_vrpn_tf_ui.sh` 是同一流程的快捷入口，不需同时运行两个客户端。先检查实际刚体名及 TF：

```bash
rostopic list | rg '^/vrpn_client_node/.*/pose$'
rostopic hz /vrpn_client_node/vrobot1/pose
rosrun tf tf_echo world map
```

**只有刚体名为 `vrobot1`～`vrobot6`** 时，现有轨迹节点才能直接订阅六车动捕数据；其 C++ 代码把 `vrobot` 前缀写死。符合命名时在主机另一终端运行：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
HOST_IP=192.168.1.100
export ROS_MASTER_URI="http://$HOST_IP:11311"
roslaunch move_base_client vrpn_traj.launch robot_ids:="[1,2,3,4,5,6]" save_dir:=/tmp/vrpn_traj
```

输入是 `/vrpn_client_node/vrobotN/pose`，输出是 `nav_msgs/Path` 类型的 `/vrpn_client_node/vrobotN/traj`。用 `rostopic hz /vrpn_client_node/vrobot1/traj` 验证。若 Motive 中名称不同，先按实际名称录制原始 `/pose`；现有轨迹节点需要改命名逻辑或配置对应重映射，不能仅改 `robot_ids`。

## 5. 录制实验数据

若需要把六车 `/odom` 累积为 RViz 的 `nav_msgs/Path`，先在主机另开终端启动可选转换节点；它需要各车里程计坐标系到 `map` 的 TF：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
HOST_IP=192.168.1.100
export ROS_MASTER_URI="http://$HOST_IP:11311"
rosrun fm2_gather path_record.py _robot_namespace_prefix:=robot_ _pose_source:=odom -r 1 2 3 4 5 6
```

它订阅 `/robot_1/odom`～`/robot_6/odom`，发布 `/robot_1/path`～`/robot_6/path`。在发送聚集信号之前开始录制。主机新终端执行以下命令，把 `BAG_DIR` 改成有足够空间的可写目录；话题名按本次六车与动捕刚体名核对：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
HOST_IP=192.168.1.100
export ROS_MASTER_URI="http://$HOST_IP:11311"
BAG_DIR=/sda2/exp_bags
mkdir -p "$BAG_DIR"
bag_file="$BAG_DIR/$(date +%Y%m%d_%H%M%S)_worm_gather.bag"
topics=(
  /tf /tf_static /map /combined_map_occ
  /gather_signal /gather_started /gather_center /gather_replan_event
  /shape_assembly/task /shape_assembly/target_markers /shape_assembly/markers
  /fm2_gather/preview_center /fm2_gather/estimated_gather_cost
)
for robot_id in {1..6}; do
  topics+=(
    "/robot_${robot_id}/scan" "/robot_${robot_id}/odom"
    "/robot_${robot_id}/robot_pose_ekf/odom_combined"
    "/robot_${robot_id}/path"
    "/robot_${robot_id}/move_base/GraphPlanner/plan"
    "/robot_${robot_id}/shape_assembly/status"
    "/robot_${robot_id}/nav_cmd_vel" "/robot_${robot_id}/cmd_vel"
    "/fm2_gather/preview_path/robot${robot_id}"
    "/vrpn_client_node/vrobot${robot_id}/pose"
    "/vrpn_client_node/vrobot${robot_id}/traj"
  )
done
rosbag record -O "$bag_file" "${topics[@]}"
```

`/robot_N/...` 是 worm 车端话题；FM2 的预览路径则由代码发布到 `/fm2_gather/preview_path/robotN`，没有下划线。未启动里程计转 Path 节点时 `/robot_N/path` 没有消息。若动捕刚体名不是 `vrobotN`，把数组中的 VRPN 话题改成实际名称。未启动轨迹节点时 `/traj` 不会有消息。`fm2_gather/record.launch` 的话题列表仍面向旧 `/robotN` 实验，不能直接用于本流程。`rosbag record -a` 可录所有话题，但六车扫描和代价地图会显著增大文件。

实验结束时在录包终端按 `Ctrl+C`，等待写盘结束，然后检查文件：

```bash
rosbag info "$bag_file"
```

确认 `/robot_1/odom`、`/tf`、动捕 `/pose`、`/gather_center` 等关键话题有消息。若还需单独保存动捕轨迹 CSV，在停止轨迹发布节点前调用 `rosservice call /vrpn_traj_publisher/save_traj`，默认目录为 `/tmp/vrpn_traj`。

## 6. 预览并触发聚集

主机、各车定位、单车导航和动捕都检查通过后，在 Host UI 点击 **Preview Gather**，先看 `/fm2_gather/preview_center` 与 `/fm2_gather/preview_path/robot1`～`robot6`；确认后点击 **Send Gather=2**。命令行等价操作：

```bash
rostopic pub -1 /gather_signal std_msgs/UInt8 '{data: 3}'
rostopic pub -1 /gather_signal std_msgs/UInt8 '{data: 2}'
```

`3` 仅预计算，`2` 才执行聚集。运行中检查 `/gather_center`、`/shape_assembly/task`、`/robot_1/move_base/status` 和 `/robot_1/shape_assembly/status`，其他车替换编号。Host UI 的 **Force MoveBase ON** 先停止重新规划并取消目标，再逐车通过 `/robot_N/shape_assembly_swarm` 的 dynamic reconfigure 设置强制模式；**OFF** 逐车恢复自动切换。该功能只改变导航控制状态，现场仍要保持车端遥控与底盘停机方式可用。

## 7. 代码入口

- 六车主机：[start_worm_host.sh](../scripts/start_worm_host.sh)、[host_start.worm.conf](../config/host_start.worm.conf)、[gather_param.yaml](../config/worm_fleet/gather_param.yaml)
- 主机 UI：[start_worm_host_ui.sh](../scripts/start_worm_host_ui.sh)、[host_control_ui.py](../src/formation_host/scripts/host_control_ui.py)
- 单车算法：[port_robot.sh](../scripts/port_robot.sh)、[portable_robot.launch](../src/formation_robot/launch/portable_robot.launch)、[worm1 配置](../config/portable_robot.worm1.conf)、[worm4 配置](../config/portable_robot.worm4.conf)、[worm5 配置](../config/portable_robot.worm5.conf)、[worm6 配置](../config/portable_robot.worm6.conf)
- 车端适配：[start_worm_robot.sh](../integration/worm_final/start_worm_robot.sh)、[worm_gather_bringup.launch](../integration/worm_final/worm_gather_bringup.launch)、[nav_twist_bridge.launch](../integration/worm_final/nav_twist_bridge.launch)
- 动捕与轨迹：[start_vrpn_client.sh](../start_vrpn_client.sh)、[vrpn_traj.launch](../src/move_base_client/launch/vrpn_traj.launch)、[vrpn_traj_publisher.cpp](../src/move_base_client/src/vrpn_traj_publisher.cpp)
