# 2026-12-12 定位导航模式

worm1 及新版安装脚本默认使用 `wheel`。车端 `~/worm_final/src/turn_on_wheeltec_robot/launch/include/base_serial.launch` 保留驱动标定，轮速和旋转只修正一次。
`~/worm_final/src/worm_odometry/config/ekf_wheel.yaml` 只选 vx、vy、wz。
`launch/ekf.launch` 的 wz_variance 初值 0.0025 (rad/s)²，待运动验证。
健康检查要求轮式输入和滤波输出均在 0.35 秒内更新。

需要恢复外置 IMU 时，在车端启动 roslaunch 的同一进程环境设置 `WORM_ODOMETRY_MODE=wheel_imu`，保持 use_witmotion_imu 为 true，重启定位。旧模式使用 ekf.yaml。主机菜单通过 SSH 启动，主机本地 export 不会自动传给车端。下面是旧模式的历史记录。

# worm1 轮式反馈、IMU 和二维融合升级（2026-12-05～06）

## 已完成与验证边界

新增 `src/turn_on_ws/src/worm_odometry`，已部署至 worm1 的 `~/worm_final/src/worm_odometry`，安装车端 `robot_localization 2.6.12` 并完成 Melodic 构建。新节点已在车辆停稳后启动，外置 IMU 有效 gyro 帧恢复约10Hz、观察到校验错误0、静止零偏估计完成。机器人重新联网后已再次选择性同步并启动硬件，完成新鲜数据、健康状态及唯一TF发布者的实车链路验收；静止漂移和运动精度仍需独立测量。

主机 Noetic 构建和5项catkin注册协议测试通过；桥接器7项保护测试通过。隔离ROS master上在真实车端Melodic/PTY输入验证二维速度、gyro融合、旧位姿接口、姿态帧不复用旧gyro、gyro缺失健康下降和桥接停车。最终5秒校零/单调时钟版本又通过主机隔离完整测试。

未自动驾驶、未进行带载运动精度验收。动捕导出姿态与NOKOV界面局部Z方向不一致仍待核对；本次反馈比例来自对固定安装yaw不敏感的路径长度等证据，属于初始标定参数，不能据此认定实际运动误差已经达标。

## 1. 新 IMU 驱动

节点保持 `/robot_1/witmotion_imu`，实现改为 `worm_odometry/witmotion_fresh.py`：

- 使用 pyserial raw 串口，关闭 ICRNL、IXON/IXOFF、硬件流控。旧驱动实测 ICRNL、IXON 开启，会转换0x0d或拦截0x11/0x13，破坏11字节二进制帧；新串口配置已实测关闭。
- 流式缓存支持断包、粘包、校验失败后逐字节重同步；分类型计数和记录年龄。
- 仅收到新的有效0x52陀螺帧才发布 `/imu`。0x53姿态不能给旧gyro续时间戳。UART积压过大时丢弃积压并等新帧，单批仅处理最新gyro供下游融合。
- `/imu_raw` 发布每个新gyro包的原始角速度，独立于校零进度；其姿态/加速度标记不可用。
- 默认保持静止约5秒自动估计三轴零偏，要求新鲜零速wheel odom、足够新gyro样本、均值/噪声在门槛内。不运动时初次观察std约 `[0.00095,0.00729,0.00843]rad/s`，因此使用噪声上限0.02rad/s，未用最初过严的0.005门槛。
- 只有校零完成才发布供融合的 `/imu`。每次串口重连重新校零，避免在运动中或断流后沿用未确认状态。校零时不要手推/转动车辆。
- `~estimated_gyro_bias_xyz`、`~stationary_gyro_std_xyz` 为本次运行估计；`/diagnostics` 输出帧数、校验失败、各字段年龄、原始gyro、静止窗口等。
- 通过 `/robot_1/witmotion_imu/reset_gyro_bias`（std_srvs/Trigger）可请求重新校零，服务非阻塞；UART线程执行重置，避免并发修改校零缓冲。

参数：`auto_bias=true`、`bias_window_s=5`、`bias_max_std=0.02`、`gyro_variance=0.0004`、`auxiliary_max_age=0.25`。辅助姿态仅供对照/旧模式比较；新EKF不融合模块yaw和加速度。gyro坐标仍使用原有 `robot_1/gyro_link`，没有改动安装TF。新gyro方向/动态比例需要实际正反转复测。

## 2. 轮式反馈修正

已修改车端 `turn_on_wheeltec_robot/launch/include/base_serial.launch`：

```text
odom_x_scale            0.978
odom_y_scale            0.860
odom_z_scale_positive   0.723
odom_z_scale_negative   0.719
```

现有底盘驱动已经在积分前乘这些系数，所以只修改启动参数，没有增加第二次乘法。修正后的速度仍发布 `/robot_1/odom`，姿态也按同一修正速度积分。STM32未改，控制指令侧补偿未实施，实际底盘走偏仍需要单独检查。

新融合入口不使用原始wheel pose/yaw，只使用修正的vx/vy。`fusion_output` 在 `/wheel_odom_for_fusion` 提供明确协方差：vx方差0.0004、vy方差0.0016，横移时vy再放大2倍。它们是保守初始值，需新录包调节，不是已完成的统计噪声标定。

## 3. 新二维融合

默认启动 `robot_localization/ekf_localization_node`，30Hz、`two_d_mode=true`：

- wheel输入：vx、vy；不使用同源积分位姿，暂不融合横移时可能反向的wheel wz。
- IMU输入：新鲜且静止校零后的gyro wz；不融合模块绝对yaw和加速度。
- 不使用cmd_vel作滤波预测，不假定麦轮vy=0。
- 新鲜度和消息frame检查先由adapter筛选；IMU安装旋转由原有base→gyro TF处理。

TF与输出：

```text
AMCL：map → robot_1/odom_combined（启动定位时）
新 EKF：robot_1/odom_combined → robot_1/base_footprint
/robot_1/odometry/filtered                  nav_msgs/Odometry
/robot_1/robot_pose_ekf/odom_combined         geometry_msgs/PoseWithCovarianceStamped
```

最后一个话题由兼容节点发布，供原聚集程序继续读取；它不发布第二条TF。旧 robot_pose_ekf 节点在新模式下不启动，静态雷达、相机、底盘TF不改动。当前硬件以 `run_amcl=false` 启动，与升级前一致；要定位导航仍按原菜单流程。

## 导航保护

`/robot_1/odometry_ready` 为Bool：wheel、gyro、filtered都新鲜才为true。新融合launch设置 `require_odometry_ready=true`；速度桥接器在运动路径中只读本地健康缓存，健康false或心跳超过0.35秒就停止输出非零指令。

保护要求支持晚到的启动参数并锁存开启，不因参数删除或启动顺序而绕过。健康订阅从启动即存在，避免“要求后来开启，却没有订阅健康信号”的死锁。旧模式没有要求时保持兼容。切换新/旧模式应停止并重启全部该车节点和桥接器。

## 使用方法

代码只在worm1部署，没有同步worm2～worm6。

1. 确保worm1联网。
2. 原基本菜单 `9` 停止该车旧进程，`14` 启动硬件（默认新融合）。启动后车辆保持静止至少5秒，等待校零。
3. 选 `3` 重新打开键盘遥控。升级中已关闭旧键盘launch，未重新开启运动。
4. 用新数据进行低速正反转、前后、左右测试。标定录包已补充 `/imu_raw`、`/odometry/filtered`、`/odometry_ready` 和 `/diagnostics`。
5. 做定位导航时仍依原菜单选择地图、`6→7→8`。gyro未就绪时桥接不会执行导航速度。

只读验收：

```bash
./scripts/check_worm_odometry.sh --robot-id 1 \
  --output analysis/worm_odometry_upgrade_20261205/live_acceptance.json
```

检查新鲜数据、旧接口、单一odom→base TF发布者、健康信号及实际加载参数。它只验证信号链路，不代表运动精度达标；静止gyro均值/标准差必须结合实际是否停稳解释。

## 安装与回退

选择性安装工具：

```bash
python3 scripts/install_worm_odometry.py --host 192.168.1.141
```

工具使用SSH key、`WORM_SSH_PASSWORD`或交互密码；仓库中不保存密码。依赖需预先安装车端 `ros-melodic-robot-localization` 和pyserial>=3.3。工具只新增包、备份并修改指定launch与桥接脚本，不重启进程，不覆盖雷达/相机/TF配置。首次安装写入上述反馈初值；再次安装不重置已有反馈系数。

旧EKF完整文件保存在车端 `launch/include/robot_pose_ekf_legacy.launch`。停止新模式所有节点后，在车端：

```bash
source ~/worm_final/devel/setup.bash
WORM_LEGACY_ODOMETRY=true roslaunch turn_on_wheeltec_robot worm_gather_bringup.launch \
  robot_name:=robot_1 run_amcl:=false
```

同时恢复旧IMU实现与旧EKF，仍保留新的反馈系数。若要完全恢复升级前文件，使用首份备份 `/home/wheeltec/worm_backups/odometry_20261205_231224_195443` 中的base_serial、robot_pose_ekf、nav_twist_to_command原文件；manifest `analysis/worm_odometry_upgrade_20261205/deployment.json` 列出全部修改路径。之后的代码修订也分别保留了备份。

## 验证记录及当前未完成项

- 主机与车端catkin构建通过；协议注册测试5项、桥接保护7项通过。
- 真实车端隔离输入vx=0.1、vy=0.05、gyro≈0.20027，滤波结果约 `[0.10009,0.05011,0.20027]`；兼容位姿正常，角度帧不产生旧gyro输出，gyro停发健康下降且桥接停车。
- 最终版本主机隔离输入结果约 `[0.10000,0.05001,0.20027]`，静止5秒偏置估计及健康恢复通过。
- 实车已观察新串口raw配置、新参数加载、10Hz完整有效帧且CRC错误0、新gyro输出及零偏/噪声估计。
- 2026-12-06重新联网后已同步最新桥接补丁，备份见 `deployment_reconnected.json`。实车8秒采样：wheel/IMU各80条、filtered 237条、兼容位姿236条、健康80条，验收通过；odom→base唯一发布者为 `/robot_1/ekf_localization`，四个反馈系数正确加载。证据见 `live_acceptance_reconnected.json`。
- 本次仅启动硬件和融合，未启动AMCL、move_base或导航速度桥接。导航入口配置引用 `robot_1/odom_combined` 与 `robot_1/base_footprint`，但完整地图定位导航链路需启动定位导航后再验收。新EKF实际融合修正后的wheel vx/vy和外置IMU wz；wheel wz修正仅影响wheel输出，不参与新EKF航向融合。
- 未进行自动行驶，也未完成新反馈/新融合的动捕独立运动精度验收。gyro自身长期漂移仍需AMCL地图修正；不能通过EKF保证无限期无漂移。
