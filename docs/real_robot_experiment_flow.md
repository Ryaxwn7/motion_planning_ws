# 实机聚集、动捕与数据录制操作手册

适用于当前 `robot3`～`robot6` 的 Wheeltec 实机配置。按“ROS master → 主机 UI/聚集程序 → 各机器人 → 动捕与轨迹 → 录包 → 触发聚集”的顺序启动；录制完成后先停止 rosbag，再检查 bag 内容。不同机器人编号或动捕刚体名需要同步调整下面的配置与话题。

## 0. 实验前检查

主机和机器人都需要使用同一个 ROS master。确认：

- 主机、机器人、动捕主机在同一网络内。
- 主机和机器人互相能 `ping` 通。
- 每台机器人 `ROS_IP` 指向本机可被主机访问的网卡地址。
- 机器人配置文件中的 `agent_id` 和机器人编号一致。
- Motive/VRPN 中刚体名称为 `vrobot3`～`vrobot6`，才能直接使用下面的轨迹节点。
- `config/host_start.conf` 当前设置 `START_ROSCORE=false`、master 为 `http://192.168.1.100:11311`。该地址必须已有 ROS master；如果主机就是这台机器，可以先在主机另开终端执行 `roscore`。

主机工作区：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.100:11311
rosnode list
```

上面的环境设置用于后续手工执行的 `rostopic`、`roslaunch` 和 `rosbag` 命令；`start_host.sh` 与 `start_robot.sh` 会自行读取各自配置。主机及机器人都应使用实时时间（当前配置 `USE_SIM_TIME_VALUE=false`），实验时不要设置 `/use_sim_time=true`。

## 1. 主机启动 Host UI

主机执行：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
./start_host_ui.sh
```

UI 读取 `config/host_start.conf`。在 UI 中确认：

- `robot_ids`: 例如 `[3,4,5,6]`
- `Shape`: 队形类型
- `Scale`: 队形尺度
- `Gather Goal`: `fastest`、`energy` 或 `space`
- host 是否启动地图、聚集节点和监控节点
- `start_roscore` 是否与实际 master 状态一致；当前为 `false`，没有外部 master 时可在 UI 参数中改为 `true`，再点 `Start Host`

点击：

```text
Start Host
```

UI 会调用 `start_host.sh`，后者启动地图服务器和 `shape_assembly_host.launch`。其中包含 `fm2_gather_node`、地图融合与 `shape_task_supervisor`。默认 `auto_start_gather=false`，仅启动程序不会驱动机器人。若不使用 UI，可在主机执行 `./start_host.sh`。

## 2. 启动机器人

每台机器人在**各自终端**执行 `start_robot.sh`，不能在主机上连续运行四次来代替车端启动。示例：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
./start_robot.sh config:=config/robot_start.robot3.conf
```

robot4 到 robot6 分别使用自己的配置：

```bash
# 在 robot4 上
./start_robot.sh config:=config/robot_start.robot4.conf
# 在 robot5 上
./start_robot.sh config:=config/robot_start.robot5.conf
# 在 robot6 上
./start_robot.sh config:=config/robot_start.robot6.conf
```

`start_robot.sh` 会启动底盘、雷达、定位、`move_base`、队形控制等机器人侧节点，并会尝试从主机参数服务器同步 `/robot_ids`、`/shape_type`、`/shape_scale` 和 `/shape_source`。

先启动 host，再启动 robot。各车配置中的 `agent_id` 必须与车号一致，`agent_number=4`、`map_started=true`；主机负责发布一次 `/map`。脚本还会停止本机 NTP 服务并向 `192.168.1.100` 校时，运行前确认该地址可达及本机有 `sudo` 权限。

在主机检查一台车是否上线，其他车替换编号检查：

```bash
rostopic hz /robot3/odom
rosrun tf tf_echo map robot3/base_footprint
```

## 3. 启动 VRPN 动捕和 TF

主机执行：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
export ROS_MASTER_URI=http://192.168.1.100:11311
./start_vrpn_client.sh server:=192.168.1.102
```

也可以用等价的快捷入口启动（与上一条命令二选一）：

```bash
./start_vrpn_tf_ui.sh server:=192.168.1.102
```

检查 VRPN pose：

```bash
rostopic list | grep vrpn
rostopic hz /vrpn_client_node/vrobot3/pose
```

检查 `world -> map`：

```bash
rosrun tf tf_echo world map
```

`server` 是 Motive/VRPN 服务所在机器的实际 IP，`192.168.1.102` 是脚本当前默认值；若实验环境不同，替换为实际地址。`start_vrpn_client.sh` 启动 `vrpn_client_ros sample.launch` 并发布 `world → map` TF，默认打开 TF 调整窗口；`start_vrpn_tf_ui.sh` 是同一功能的快捷入口，**两条命令选一条执行**。确认 Motive 已开启 VRPN 数据流，并在调整窗口完成坐标系标定。

## 4. 发布 VRPN 机器人轨迹

主机执行：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.100:11311
roslaunch move_base_client vrpn_traj.launch robot_ids:="[3,4,5,6]" save_dir:=/tmp/vrpn_traj
```

默认输入：

```text
/vrpn_client_node/vrobot3/pose
/vrpn_client_node/vrobot4/pose
/vrpn_client_node/vrobot5/pose
/vrpn_client_node/vrobot6/pose
```

默认输出：

```text
/vrpn_client_node/vrobot3/traj
/vrpn_client_node/vrobot4/traj
/vrpn_client_node/vrobot5/traj
/vrpn_client_node/vrobot6/traj
```

检查轨迹：

```bash
rostopic echo /vrpn_client_node/vrobot3/traj/header
```

轨迹发布节点的 C++ `joinTopic()` 当前固定拼接 `vrobot` 加编号，只有修改 `vrpn_prefix` 或后缀无法把 `vrobot3` 改成 `robot3`。若 Motive 刚体名不同，需要改节点代码或先提供匹配的重映射。RViz 可添加 `Path`，订阅各 `/traj`；Fixed Frame 设为 `world`，或在 `world → map` 标定完成后设为 `map`。

## 5. 录制 ROS Bag

确认 VRPN pose、轨迹、机器人导航和聚集话题正常后，**在点击 `Send Gather=2` 前**开始录包。以下在主机的独立终端执行；先将 `BAG_DIR` 改为有足够空间、可写的目录：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.100:11311
BAG_DIR=/sda2/exp_bags
mkdir -p "$BAG_DIR"
rosbag record -O "$BAG_DIR/$(date +%Y%m%d_%H%M%S)_gather.bag" \
  /tf /tf_static /map /map_updates /combined_map_occ \
  /gather_signal /gather_started /gather_center /gather_replan_event \
  /fm2_gather/preview_center /fm2_gather/estimated_gather_cost \
  /fm2_gather/preview_path/robot3 /fm2_gather/preview_path/robot4 \
  /fm2_gather/preview_path/robot5 /fm2_gather/preview_path/robot6 \
  /shape_assembly/task /shape_assembly/target_markers /shape_assembly/markers \
  /vrpn_client_node/vrobot3/pose /vrpn_client_node/vrobot3/traj \
  /vrpn_client_node/vrobot4/pose /vrpn_client_node/vrobot4/traj \
  /vrpn_client_node/vrobot5/pose /vrpn_client_node/vrobot5/traj \
  /vrpn_client_node/vrobot6/pose /vrpn_client_node/vrobot6/traj \
  /robot3/odom /robot4/odom /robot5/odom /robot6/odom \
  /robot3/robot_pose_ekf/odom_combined /robot4/robot_pose_ekf/odom_combined \
  /robot5/robot_pose_ekf/odom_combined /robot6/robot_pose_ekf/odom_combined \
  /robot3/path /robot4/path /robot5/path /robot6/path \
  /robot3/move_base/GraphPlanner/plan /robot4/move_base/GraphPlanner/plan \
  /robot5/move_base/GraphPlanner/plan /robot6/move_base/GraphPlanner/plan \
  /robot3/shape_assembly/status /robot4/shape_assembly/status \
  /robot5/shape_assembly/status /robot6/shape_assembly/status
```

`rosbag record` 前台运行，实验结束按 `Ctrl+C`，等待 bag 文件写入完成，然后执行：

```bash
rosbag info "$BAG_DIR/实际文件名.bag"
```

将 `实际文件名.bag` 替换为刚生成的文件名。检查 `/tf`、`/robot3/odom`、`/vrpn_client_node/vrobot3/pose`、`/gather_center` 等关键话题有消息。`robot_pose_ekf` 当前在 `/robotN/robot_pose_ekf/odom_combined` 发布融合位姿；录制 `/odom` 和这一话题便于后续分析。完整保留所有运行话题时可用 `rosbag record -a -O ...`，但文件会明显增大。

上面的 `/robotN/path` 是可选话题。若要把 `/odom` 累积成 RViz 可显示、也能写入 bag 的 `nav_msgs/Path`，须在开始录包前另开终端启动：

```bash
cd /home/bsrl-ubuntu/motion_planning_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.100:11311
rosrun fm2_gather path_record.py _pose_source:=odom -r 3 4 5 6
```

该节点按 `map` 坐标系发布 `/robot3/path`～`/robot6/path`，需要各车从里程计坐标系到 `map` 的 TF 可用。仓库的 `fm2_gather/record.launch` 也会启动 `rosbag record`，但其话题列表主要面向 robot1～robot4，未包含上述完整的 robot3～robot6 里程计、动捕 pose 和 traj；本实验使用上面的显式命令。录包只保存已发布的话题，不会自动启动转换节点。

## 6. 启动聚集

在 Host UI 中先点击：

```text
Preview Gather
```

检查 RViz 中的预计算结果：

- `/fm2_gather/preview_center`
- `/fm2_gather/preview_path/robot<N>`
- `/fm2_gather/arrival_time/combined`
- `/shape_assembly/target_markers`

确认安全后点击：

```text
Send Gather=2
```

也可以使用倒计时：

```text
Countdown(s) -> Start Countdown
```

不用 UI 时可手动发布：

```bash
rostopic pub -1 /gather_signal std_msgs/UInt8 '{data: 3}'
rostopic pub -1 /gather_signal std_msgs/UInt8 '{data: 2}'
```

其中：

- `3`: 只预计算，不发送真实导航目标。
- `2`: 启动真实聚集。

## 7. 保存轨迹 CSV

实验结束前，如需保存 VRPN 轨迹 CSV：

```bash
rosservice call /vrpn_traj_publisher/save_traj
```

默认输出目录：

```text
/tmp/vrpn_traj
```

服务返回会包含每台机器人轨迹长度和总长度。

## 8. 中断聚集

需要中断聚集时，按这个顺序操作：

1. 在 Host UI 点击 `Stop Host`。
2. 在 Host UI 点击 `Force MoveBase ON`。

`Force MoveBase ON` 会对当前 `robot_ids` 执行：

- 停止 gather replanning。
- 取消各机器人当前 `move_base` goal。
- 发布 `/robotN/shape_assembly/force_move_base_mode = true`。
- 尝试通过 dynamic reconfigure 设置 `force_move_base_mode=true`。

这样机器人会退出当前聚集/队形控制逻辑，回到强制 `move_base` 模式，便于人工重新发送导航目标或安全处理。

恢复正常聚集/队形控制前，点击：

```text
Force MoveBase OFF
```

## 9. 停止实验

推荐停止顺序：

1. 停止聚集：`Stop Host`。
2. 如需要人工接管：`Force MoveBase ON`。
3. 停止 rosbag 录制。
4. 调用 `/vrpn_traj_publisher/save_traj` 保存 CSV。
5. 停止各机器人 `start_robot.sh`。
6. 停止 VRPN/TF 终端。
7. 关闭 Host UI。

## 10. 常用检查命令

```bash
rostopic echo /gather_center
rostopic echo /fm2_gather/estimated_gather_cost
rostopic echo /shape_assembly/task
rostopic echo /robot3/shape_assembly/status
rostopic echo /robot3/move_base/GraphPlanner/plan
rostopic hz /vrpn_client_node/vrobot3/pose
rostopic echo /vrpn_client_node/vrobot3/traj/header
```

FM2 计算调试数据默认保存到：

```text
~/.ros/fm2_gather_debug/run_*
```

如果设置了 `FM2_GATHER_DEBUG_DIR`，则保存到该环境变量指定的目录。

## 11. 对应的代码入口

- 主机 UI：[start_host_ui.sh](../start_host_ui.sh)、[host_control_ui.py](../src/formation_host/scripts/host_control_ui.py)、[host_start.conf](../config/host_start.conf)
- 机器人：[start_robot.sh](../start_robot.sh)、[robot3 配置示例](../config/robot_start.robot3.conf)、[motion_navigate_multi4.launch](../src/turn_on_ws/src/turn_on_wheeltec_robot/launch/motion_navigate_multi4.launch)
- 动捕与轨迹：[start_vrpn_client.sh](../start_vrpn_client.sh)、[vrpn_traj.launch](../src/move_base_client/launch/vrpn_traj.launch)、[vrpn_traj_publisher.cpp](../src/move_base_client/src/vrpn_traj_publisher.cpp)
- 录包模板与里程计轨迹：[record.launch](../src/fm2_gather/launch/record.launch)、[path_record.py](../src/fm2_gather/script/path_record.py)
