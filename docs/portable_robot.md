# 将导航与聚集移植到另一台车

当前真机系统分为两端：`start_host.sh` 在主机上运行地图、FM2 聚集中心、任务和重规划；每台车运行 `move_base`（FM2 全局规划 + `MyPlanner` 局部规划）及 `formation_robot`（接收任务、导航到聚集中心、切换形状控制）。本入口只替换车端 Wheeltec 底盘、雷达和定位启动部分，算法仍使用仓库现有实现。

## 1. 新车必须提供的接口

以 `robot7` 为例。新车的驱动或适配节点需要提供：

| 接口 | 用途 |
| --- | --- |
| `/robot7/scan`，`sensor_msgs/LaserScan` | AMCL、代价地图、局部规划 |
| `/robot7/odom_combined`，`nav_msgs/Odometry` 或 `geometry_msgs/PoseWithCovarianceStamped` | 聚集算法读取位姿；类型须与形状控制 YAML 一致 |
| `/robot7/odom`，`nav_msgs/Odometry` | 形状控制读取车速；可在配置中改名 |
| `/robot7/cmd_vel`，`geometry_msgs/Twist` | 导航与形状控制的速度输出，车端必须有接收者 |
| `map → robot7/odom_combined → robot7/base_footprint → robot7/laser` | 完整、持续更新的 TF 链；根据实际车体修改帧名 |
| `/map`，`nav_msgs/OccupancyGrid` | 主机发布，所有机器人共用 |

已有底盘接口若名称或消息类型不同，先在新车驱动侧添加适配节点。`portable_robot.launch` 会把供应商 launch 包在 `/robot7` 命名空间内；供应商 launch 中写死的绝对话题或 TF 帧不会自动改名。若底盘已有定位，`LOCALIZATION_LAUNCH` 留空；否则配置新车的 AMCL/SLAM launch，使它发布 `map → odom`。不要同时启动两个发布该 TF 的定位器。

主机 FM2 使用一个全车队通用的 `robot_odom_topic_suffix`。混合车型时建议让各车都提供 `/robotN/odom_combined` 和 `/robotN/odom` 标准别名；若改用其他后缀，须同步调整主机的 `gather_param_real_simaligned.yaml` 或 `HOST_LAUNCH_ARGS`，并确保其他车也提供相同后缀。

## 2. 配置主机与车端

在主机的 `config/host_start.conf` 中，把 `HOST_LAUNCH_ARGS` 的 `robot_ids` 和 `agent_number` 改为完整车队（例如 `[3,4,5,6,7]` 和 `5`）。确认地图文件、`ROS_MASTER_URI_VALUE`、聚集参数中的机器人半径、车速、障碍膨胀与新车匹配。主机先运行 `./start_host.sh`，所有车连接同一个 master。

在新车上复制 `config/portable_robot.example.conf` 为该车的配置文件，填入 `ROS_IP_VALUE`、车号、完整 `ROBOT_IDS`、驱动及定位 launch 路径、话题和 TF 帧。若驱动/定位已由其他进程启动，对应 launch 路径留空。配置文件是 Bash 文件，应只使用可信内容。

还需为新车型复制并修改：

- `config/portable_robot_costmap.example.yaml`：实测 footprint、雷达范围和膨胀半径。
- `shape_assembly_real_simaligned.yaml`：`robot_detect_topic_suffix`、`robot_odom_topic_suffix`、`robot_odom_msg_type`、`robot_velocity_topic_suffix`、`r_body`、`r_safe`、`r_avoid`、`vel_max`、`hvel_max` 等。新车位姿为 `nav_msgs/Odometry` 时，把 `robot_odom_msg_type` 改为对应类型；确认 `r_avoid` 至少覆盖车体间所需安全距离。
- `my_local_planner_params_real_simaligned.yaml`：`max_vel_trans`、`max_vel_rot`、加速度、底盘运动学与目标容差。
- 必要时复制全局与局部 costmap YAML，改传感器有效距离、频率和代价地图范围。

将复制后的路径填入车端配置文件。默认模板中的尺寸和速度来自原车，仅供参考；实车首次运行前须按新车测量值修改。当前 `MyPlanner` 及形状控制假定平面全向速度 `Twist` 可执行；差速或 Ackermann 底盘需要适配控制器并重新验证轨迹与避障，不能仅修改 topic 名称。

## 3. 一键检查、构建、启动和测试

以下命令在运行 Noetic 算法的**主机**工作空间根目录执行，配置文件可放在仓库外：

```bash
scripts/port_robot.sh check /path/to/robot7.conf
scripts/port_robot.sh build /path/to/robot7.conf
scripts/port_robot.sh launch /path/to/robot7.conf
```

`check` 只解析配置和 launch 图；`build` 限定构建算法所需的 ROS 包并检查 launch。供应商驱动包应在车端自己的工作空间先构建。`launch` 为前台进程；主机必须已启动，且 `/robot_ids` 与车端配置一致。

在另一个终端执行只读运行检查：

```bash
scripts/port_robot.sh test-hardware /path/to/robot7.conf
scripts/port_robot.sh test /path/to/robot7.conf
```

`test-hardware` 只检查扫描、位姿、速度、底盘 TF 和速度订阅；`test` 另外验证 `/map`、定位 TF、`move_base`、形状控制、任务桥接节点，以及任务话题是否有订阅者。它们不发送聚集信号、导航目标或速度命令。若硬件命名为 `robot_1`，设置 `ROBOT_NAMESPACE_PREFIX='robot_'`；若底盘速度接口不是 Twist，设置 `TWIST_CMD_TOPIC` 为独立话题并添加适配节点。检查通过后，在安全场地先分别验证底盘遥控、定位、单车导航，再由主机人工触发 `/gather_signal` 并观察聚集与形状控制；任何控制方向或尺度异常都应立即停机。

旧的 `start_robot.sh` 仍针对 Wheeltec，包含固定底盘、雷达和校时地址；新车使用本入口。

`worm_final` 车端的实测差异和专用桥接见 [worm_final 移植记录](worm_final_migration.md)。
