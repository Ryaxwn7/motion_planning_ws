# worm2、worm3 增量部署记录（2026-12-01）

参考 worm1 已验证的车端适配代码，部署至 `wheeltec@192.168.1.142` 与 `.143` 的 `~/worm_final`。

- 两车均保留自己的底盘、雷达、TF、建图和 AMCL 文件。142 的 mini_mec 雷达静态 TF 为 `(0.06,0,0.20)`、yaw 0，与 141 的约 +90° 不同。
- 同步桥接 Python/launch、硬件 bringup launch、通用启动脚本、网络助手和安装器，共七个文件；同步后 SHA256 核对全部一致。
- 另外新增 `config/worm_vehicle.conf`、`start_gather_robot.sh` 和 `worm_gather_vehicle.launch`，分别使用 `robot_2`、`robot_3`，自动带起关闭状态的速度桥接。
- 部署时主机有线地址为 `192.168.1.100`；新入口显式使用 `http://192.168.1.100:11311`。当时的 `start_worm_robot.sh` 是 141 参考版本，默认地址为 `.104`；仓库现已将其默认值改为 `.100`。两台新车请使用 `start_gather_robot.sh`。
- 两车 Wi-Fi 省电已关闭并持久配置，启动前检查免密通过。安装未重启网络。
- 主机新增 `portable_robot.worm2.conf`、`portable_robot.worm3.conf` 和独立参数副本，地址为 `.100`。车体及避障参数来自模板，须按实车确认。

启动两车硬件和桥接（分别 SSH 后执行）：

```bash
cd ~/worm_final
./start_gather_robot.sh
```

默认 `run_amcl=false`，有共用地图及正确初始位姿后显式传入 `run_amcl:=true initial_pose_x:=... initial_pose_y:=... initial_pose_yaw:=...`。桥接启动后依然关闭，未发送速度或聚集指令。

完成的验证：车端消息导入、Python 编译、Shell 语法、两种 AMCL 开关的 launch 图解析、七文件哈希；主机两车导航与聚集 launch 图解析。不等于实车导航测试。此次未初始化两车 Git 仓库、未更改 141。

另发现 worm3 原 `multi_mapping.launch` 的 robot_names 中有 `rpbot_5` 拼写问题，未改动该原有建图文件；若使用六车建图，应修正为 `robot_5`。
