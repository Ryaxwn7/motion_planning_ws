# worm_final 车端导航与聚集移植记录

## 已实测的 robot_1（192.168.1.141）

- 系统为 Ubuntu 18.04／aarch64，ROS Melodic；主机工作空间为 ROS Noetic。算法包在主机编译运行，车端继续使用 `worm_final` 已验证的驱动、雷达、EKF 和 AMCL。
- 多机命名是 `/robot_1`，不是本仓库旧脚本默认的 `/robot1`。主机聚集参数应使用 `robot_namespace_prefix:=robot_`。
- `/robot_1/scan` 为 `sensor_msgs/LaserScan`，`header.frame_id=robot_1/laser`；实测 `robot_1/base_footprint → robot_1/laser` 为 `(0.06, 0, 0.20)m`、约 `+90°`。雷达驱动在该车使用现有 `rplidar_A1_A2` 分支（A2M8）。保留车上的雷达和 TF 文件。
- `/robot_1/odom` 为 `nav_msgs/Odometry`，`/robot_1/robot_pose_ekf/odom_combined` 为 `geometry_msgs/PoseWithCovarianceStamped`。前者供 FM2、重规划和速度估计，后者供形状控制；TF 里程计帧是 `robot_1/odom_combined`。
- 底盘订阅 `/robot_1/cmd_vel` 的类型是 `wheeltec_robot_rc/Command`，其 `motion` 字段才是 `geometry_msgs/Twist`。因此车端新增 `nav_twist_to_command.py`，只将 `/robot_1/nav_cmd_vel` 的速度转换为 `Command.motion`，机构字段 `lift/stretch/combine` 始终为零。输入超时会发送一次零速度。桥接默认 `enabled=false`；遥控与自主控制不要同时向底盘下发命令。
- 原 `multi_navigation.launch` 会启动自己的 `/robot_1/move_base`。新增 `worm_gather_bringup.launch` 使用现有底盘、雷达、EKF、AMCL 文件，但不启动供应商 `move_base`。主机 `portable_robot.launch` 才启动 FM2 + `MyPlanner` 和形状控制，输出重映射到 `/robot_1/nav_cmd_vel`。

## 新增文件及位置

源文件保存在本仓库 `integration/worm_final/`，同名文件已添加到车上 `/home/wheeltec/worm_final`，也添加到本机 `/home/bsrl-ubuntu/桌面/worm_final`。现有建图、键盘、雷达和 TF 文件未覆盖。

| 文件 | 车端相对路径 |
| --- | --- |
| `nav_twist_to_command.py` | `src/wheeltec_robot_rc/scripts/` |
| `nav_twist_bridge.launch` | `src/wheeltec_robot_rc/launch/` |
| `worm_gather_bringup.launch` | `src/turn_on_wheeltec_robot/launch/` |

主机单车配置为 `config/portable_robot.worm1.conf`，车队名单为 `[1,2,3,4,5,6]`，对应 worm1～worm6，实际 ROS 命名空间为 `/robot_1`～`/robot_6`。其余车可从该配置复制并调整 `ROBOT_ID`、`ROBOT_NAMESPACE`、话题、TF 和本车参数，不要直接假设六台车的雷达型号及朝向相同。

主机实验入口是独立的 `scripts/start_worm_host.sh`，使用 `config/host_start.worm.conf` 和 `config/worm_fleet/gather_param.yaml`；旧实验的 `config/host_start.conf` 保持原样。车端增量安装入口为 `scripts/install_worm_robot.sh`，只添加上述三个文件，遇到现存文件内容不同就停止，不会覆盖车端个性化设置：

```bash
scripts/install_worm_robot.sh install wheeltec@192.168.1.141
scripts/install_worm_robot.sh check wheeltec@192.168.1.141
```

其他车辆将 SSH 地址换为对应地址。可运行 `scripts/new_worm_profile.sh 2`（编号 2～6）生成独立的主机配置和参数副本，不覆盖已存在的配置；随后逐车确认雷达、TF、里程计、底盘接口和外廓，并运行 `scripts/port_robot.sh check config/portable_robot.worm2.conf` 与 `test-hardware`。

## 启动顺序（共用地图建成后）

1. 停止旧实验的主机节点。主机保存现场共用地图 YAML 与图像，用 `scripts/start_worm_host.sh check /path/to/shared_map.yaml` 静态检查，再用 `scripts/start_worm_host.sh launch /path/to/shared_map.yaml` 启动六车聚集中心和地图服务；默认不自动触发聚集。
2. 车端运行 `roslaunch turn_on_wheeltec_robot worm_gather_bringup.launch robot_name:=robot_1 ...`，用现场地图中的实测初始位姿覆盖 `initial_pose_x/y/yaw`。保留该车实际雷达型号、串口和 IMU 设置。车端运行 `roslaunch wheeltec_robot_rc nav_twist_bridge.launch robot_name:=robot_1`；桥接仍为关闭状态。
3. 主机运行 `scripts/port_robot.sh check config/portable_robot.worm1.conf`、`build`、`test-hardware`，再运行 `launch` 和 `test`。确认代价地图中的扫描方向、定位和 footprint 正确后，才执行 `rosparam set /robot_1/nav_twist_bridge/enabled true`。
4. 从低速、短距离单车导航开始，逐步检查规划轨迹、速度正负号与避障；所有车准备好后再人工触发 `/gather_signal`。

## 待确认

- 目前尚无现场共用地图；`5x10_2026.yaml` 是旧实验配置，不能当作六车现场地图。共用地图建成后还需测量每辆车在该地图中的 AMCL 初始位姿。
- 目前只实测 192.168.1.141 上的 `/robot_1` 接口；`/robot_2`～`/robot_6` 需要逐车核对雷达版本与朝向、TF、底盘速度话题类型和控制方向。
- 带升降、伸缩机构的真实外廓。当前代价地图与形状控制参数仍使用旧 `mini_mec` 示例尺寸，实车运动前需重新测量 footprint、`r_body`、`r_safe`、`r_avoid` 和速度上限。

已完成的验证：车端建图入口话题和 TF 实测、定制 bringup 和桥接 launch 静态解析、桥接关闭状态检查、主机 `test-hardware` 通过，主机算法包编译通过。测试过程中没有发送非零速度或聚集指令；临时启动的车端节点均已停止。

## 实验启动时的通信准备

每台机器首次运行 `sudo scripts/install_ros_network.sh`，安装固定的 root 网络助手、仅允许无参数执行该助手的 sudo 规则，以及 NetworkManager 的 Wi-Fi 省电禁用配置和重连钩子。安装不重连或重启网络；只修改 Wi-Fi 省电参数，不修改地址、路由、雷达或 TF。

主机 `scripts/start_worm_host.sh launch ...` 和 `scripts/port_robot.sh launch ...` 会在启动 ROS 前应用并验证省电关闭。车端使用 `~/worm_final/start_worm_robot.sh robot_name:=robot_1 run_amcl:=false`；有共用地图后再启用 AMCL。首次安装完成后无需每次输入 sudo 密码。直接运行旧 launch 不经过启动前检查，但 NetworkManager 的持久配置和重连钩子仍生效。

其他通信措施：主机优先有线连接 AP；车端支持时使用 5 GHz，减少重复 RViz 订阅。更换频段、重连网络和关闭用户的 RViz 不由脚本自动执行。省电关闭不能保证消除干扰、TCP 积压或 IMU 自身断流，设置后仍需对比两端 ROS 接收频率和最大间隔。不要使用全局 TCP 参数修改来掩盖链路问题。
