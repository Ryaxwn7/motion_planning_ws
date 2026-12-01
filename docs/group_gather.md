# 按位置分组后同时聚集

主机新增独立入口 `roslaunch formation_host group_gather.launch`。默认六台 `/robot_1`～`/robot_6`，固定人数 `[3,3]`；分组时使用共用 `map` 下的实时 TF，并检查每车里程计与 TF 新鲜度。分组在本轮冻结，重新触发才重新分组。尚未实现任务中的自动重规划和完成状态汇总。

## 配置

配置在 `src/formation_host/config/group_gather.yaml`，也可以复制后通过 `config:=/absolute/path.yaml` 传入。

- `mode: fixed_sizes`：`group_sizes: [3,3]`，枚举最小组内平方距离的分组，保证人数。当前支持至多十台。
- `mode: kmeans`：`group_count: 2`，确定性初始化的 Lloyd K-means，人数自由分配，修复空簇；不保证 K-means 全局最优。
- `min_center_distance: 2.0`：任意两个输出中心至少相隔此距离，单位米。
- `region_radius: 0.8`、`region_margin: 0.3`：中心间距必须满足 `distance >= 2*radius + margin`。中心周围要求地图具备该半径的保守空闲空间。请根据目标队形外廓（含车体半径）填写区域半径；该值不是运动轨迹的硬边界，不能替代跨组动态避障。
- `robot_radius`：路径障碍膨胀半径。未知区域视为障碍，禁止穿过对角障碍角点。
- `mission: fastest`：每组中心代价是组内最大到达时间；`energy` 使用组内平均到达代价。联合选择满足间距约束且组代价总和最小的中心组合。

本入口的中心计算采用**八邻域 Dijkstra 栅格到达时间场**，复用任务与执行链路，未复用原 C++ FM2 求解器。因此最优性限于当前栅格代价、已确定的分组和间距约束，不代表连续空间或分组与聚集联合全局最优。不能把任意中心直接向外推移：可能推入障碍或不可达区域。候选搜索超时、不可达、间距无解、位姿过期或计算期间车辆移动过大，均拒绝下发整轮新任务。

## 启动和触发

1. 重新编译 `formation_msgs`、`formation_host`、`formation_robot`、`sim_env` 并重启所有使用 ShapeTask 的节点：本次增加了消息字段，旧进程 MD5 不兼容。
2. 启动现场地图服务、六车驱动与定位，并在主机启动各车 `portable_robot.launch`（或对应的 `port_robot.sh launch`）。本轮由主机运行算法，车端 Melodic 驱动不用新增消息包。
3. **停止旧单组主机**的 `fm2_gather_node`、`c_plan_monitor`、`shape_task_supervisor`，然后启动独立多组入口。共享 `/map` 和每车 `move_base`，不启动旧单组主机入口 `start_worm_host.sh`。检测到上述旧节点时会拒绝任务。

```bash
roslaunch formation_host group_gather.launch
# 预览：只计算分组和中心，不发送机器人任务
rostopic pub -1 /group_gather/start std_msgs/UInt8 'data: 1'
rostopic echo /group_gather_coordinator/state
# 执行：重新采集位置、分组和计算，成功后同时下发各组任务
rostopic pub -1 /group_gather/start std_msgs/UInt8 'data: 2'
```

两组通过 `/shape_assembly/task` 接收带 `group_id`、`robot_ids` 的消息，桥接和形状控制只接受本组任务；空成员列表保留旧模式行为。成员覆盖优先于全局 `/robot_ids`，各组不会争写全局名单。中心另发布在 `/group_gather/group_N/center`，状态给出分组和中心。

默认参数中的车体半径和区域半径仍须按实车测量。中心最小间距不会保证两组行驶路径互不交叉，仍需要每车局部避障。当前车端网络此前有严重扫描积压，实车执行前须先解决通信问题。

## Host UI

运行 `./start_host_ui.sh`，主界面新增“分组聚集”栏：

1. 将 Robot IDs 设置为 `1,2,3,4,5,6`。选择 `fixed_sizes` 并填每组人数 `3,3`；或选择 `kmeans` 并填组数 `2`。`single` 保留原单组入口。
2. 填中心最小间距、组区域半径及余量。切换模式、修改编号或前缀后需要先 Stop Host，再 Start Host。
3. Parameters 中确认本次现场地图路径；`launch_map_server=true` 时多组入口启动独立地图服务，设为 false 则使用已发布的 `/map`。
4. 点击 Start Host 启动多组协调器；车端定位和各车导航节点仍需另行启动。然后点击 Preview Gather 只计算，结果显示在“分组结果”栏。Send Gather=2、Publish Shape 和倒计时结束都走多组执行入口。
5. Save Profile / Load Profile 会保存、恢复分组设置。Save host_start.conf 只保存原启动参数，分组参数请用 Profile 保存。多组启动时生成 `config/group_gather.ui.yaml`。

UI 显示 preview、planning、dispatched 或 failed 状态、成员名单和中心坐标。中心计算后再点击执行会按执行时位置重新计算，不直接执行旧预览。
