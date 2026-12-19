# ROS2 导航仿真作业
## 功能
基于 Nav2 + Point-LIO 实现机器人在仿真场景中的定位与导航。

## 环境
- ROS2
- Gazebo 仿真
- Nav2
- small_gicp / point_lio 点云定位

## 文件说明
- `launch/`：启动文件（仿真、定位、导航、rviz 配置）
- `map/`：2D 栅格地图 pgm + yaml
- `rviz/`：RViz 配置文件
- `package.xml`：功能包依赖声明

## 重要说明
点云地图 `rmuc_2025.pcd` 文件大小约 115 MB，超出 GitHub 单文件上传限制，**没有提交到本仓库**。
运行前，请自行从原项目获取该点云文件，放到路径：
`pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd`

## 启动命令
```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False

## 任务三：路点导航

### 1. 实现方式

在 SMBU / pb2025_sentry_nav 仓库现有功能的基础上补完路点导航。定位、全局规划、局部规划和底盘控制仍然直接使用上游模块，没有重新实现导航算法。

使用脚本 `waypoint_nav.py`，通过 Nav2 的 `FollowWaypoints` Action，按照指定顺序发送并执行至少 4 个路点。

- Action：`/red_standard_robot1/follow_waypoints`
- Action 类型：`nav2_msgs/action/FollowWaypoints`
- 目标坐标系：`map`
- 脚本查询机器人位姿使用的坐标系：`map → chassis`
- Nav2 使用的目标坐标系、全局坐标系和机器人坐标系：以配置原文为准【待核对：目标为 map，全局为 map，机器人为 base_footprint】
- `map → odom → base_footprint → chassis` 为当前实际 TF 链路，最终以导出的 TF 文件为准
- `cmd_vel` 话题：`/red_standard_robot1/cmd_vel`

### 2. 四个路点

| 顺序 | x（m） | y（m） | yaw（rad） | 说明 |
|---|---:|---:|---:|---|
| 1 | 0.5 | 0.5 | 0.00 | 靠近起点的第一个路点 |
| 2 | 2.0 | 0.5 | 0.00 | 沿地图移动 |
| 3 | 2.0 | 2.5 | 1.57 | 途中完成转弯 |
| 4 | 0.5 | 2.5 | 3.14 | 返回并完成整条路线 |

以上坐标均位于 `map` 坐标系中，四个路点按顺序执行。

### 3. 参数与判定标准

| 项目 | 数值 | 来源及说明 |
|---|---:|---|
| 位置到达容差 | 0.15 m | `nav2_params.yaml` 中的 `xy_goal_tolerance` |
| 朝向到达容差 | 6.28 rad | `nav2_params.yaml` 中的 `yaw_goal_tolerance` |
| GoalChecker | `stateful=True` | `nav2_params.yaml` 配置，保持不变 |
| 连续稳定时间 | 2.0 s | 脚本后置复核要求 |
| 单点超时 | 60 s | 本任务统一约定，配置原文未设置该参数 |
| `enable_rotation` | `false` | 保持上游配置不变 |
| 四个路点坐标 | 见上表 | 本次任务设置，没有通过缩短坐标来凑结果 |
| Nav2、定位、控制器 | 保持上游模块 | 没有为了结果修改上游导航算法 |

`60 s` 的计时口径为：

从脚本发送当前路点开始，到 Nav2 返回、机器人位姿满足要求，并完成连续 2 秒稳定确认为止。CSV 中的 `elapsed` 与硬超时使用同一个起点，均为 `time.monotonic() - point_start`。

- `point_start` 在每次 `send_point()` 中重新赋值，不是整条路线累计计时
- 如果达到 60 s 仍未完成，脚本如实记录超时，尝试取消目标，执行停止确认，并结束整条路线，不再发送后续路点
- `wp17～wp21` 使用的是之前的 40 s 标准，因此继续保留，不回填为成功
- `transform_timeout`、`default_server_timeout`、`wait_for_service_timeout`、`save_map_timeout`、`velocity_timeout` 是 Nav2 内部参数，不能写成“配置规定单点超时为 60 s”
- “60 s，包含后置稳定确认”是本任务统一约定，需要三项任务共同使用，最终是否认可由老师确认
- `settle_deadline = settle_start + settle_max（22 s）` 仅用于日志和观察提示。到达该时间但尚未连续稳定满 2 s 时，脚本只记录 WARN，继续观察，不会强制判成功或失败。最终成功仍须满足连续稳定 2.0 s、最终位置/朝向在容差内、Action status=4、missed=[]，并完成后续处理。真正的总超时为 `point_timeout=60 s`，从 `point_start` 开始计时（包含后置稳定确认）；超过该时间后触发取消流程。
- “超时/最终判定失败 → 停止”的代码链路已经确认：`request_cancel → cancel_done → begin_route_finish(False) → STOPPING → check_route_stopped → DONE`。最终判定失败时不再发送后续路点；脚本随后按照设定条件进行停止复核，复核结束后进入 DONE。停止检查达到上限但仍未满足全部条件时，如实记录警告（本次不得记为成功）。“停止复核”不等于已经彻底证明底盘残余速度为零（`cmd_vel` 判断在从未收到指令时也可能成立），最终物理停止情况结合实际日志确认。

最终判定必须同时满足：

1. `FollowWaypoints` 返回 `status=4`，`missed=[]`
2. `err_xy ≤ 0.15 m`
3. `err_yaw ≤ 6.28 rad`
4. 在固定基准下连续稳定达到 `settle_time=2.0 s`
5. `elapsed < 60 s`
6. 停止复核正常执行并记录

`cmd_vel` 继续计算并记录，也用于最后的停止复核，但不再作为“位姿稳定”的必要门槛。这样不会因为持续出现很小的速度指令，导致 `stable_since` 一直无法开始。

### 4. 调用方式

工作空间：`~/sentry_ws`

#### 终端 1：启动 Gazebo

```bash
cd ~/sentry_ws
source install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

等待 Gazebo 完全加载、画面正常并确认只有一辆车。

#### 终端 2：启动导航

```bash
cd ~/sentry_ws
source install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False 2>&1 | tee nav_wp_test_22.log
```

#### 终端 3：检查 TF 与 Action

```bash
cd ~/sentry_ws
source install/setup.bash

ros2 run tf2_ros tf2_echo map odom --ros-args \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static

ros2 action list | grep follow_waypoints
```

正常应看到：

```text
/red_standard_robot1/follow_waypoints
nav2_msgs/action/FollowWaypoints
```

#### 终端 4：运行路点脚本

```bash
cd ~/sentry_ws
source install/setup.bash
ros2 run pb2025_nav_bringup waypoint_nav.py --ros-args \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static \
  2>&1 | tee wp_test_22.log
```

### 5. CSV 输出格式

文件：`waypoint_log.csv`，测试后另存为 `wp_test_22.csv`

```text
index,target_x,target_y,target_yaw,actual_x,actual_y,actual_yaw,err_xy,err_yaw,elapsed,result,action_status,missed
```

| 字段 | 含义 |
|---|---|
| `index` | 当前路点序号 |
| `target_x / target_y / target_yaw` | `map` 坐标系中的目标位姿 |
| `actual_x / actual_y / actual_yaw` | 最终记录的实际位姿 |
| `err_xy` | 最终平面位置误差（m） |
| `err_yaw` | 最终朝向误差（rad） |
| `elapsed` | 从当前路点开始发送到最终记录的耗时（s） |
| `result` | 成功 / 超时 / 最终位置或朝向超出容差 / 未能确认最终稳定等 |
| `action_status` | Nav2 Action 返回状态，`4` 表示成功 |
| `missed` | Nav2 返回的遗漏路点列表 |

### 6. `wp22` 运行结果（60 s 标准）

- `wc = 5`（表头 + 正好 4 条记录）
- “整条路线：全部完成”
- “停止确认通过：位置变化=0.000 m，朝向变化=0.000 rad，速度指令稳定”
- `CSV / wp_test_22.log / nav_wp_test_22.log` 已保存到 `wp22_analysis/`

| 路点 | `elapsed`（s） | `err_xy`（m） | `err_yaw`（rad） | `result` | `status` | `missed` |
|---|---:|---:|---:|---|---:|---|
| 1 | 24.68 | 0.0741 | 0.2785 | 成功 | 4 | `[]` |
| 2 | 32.60 | 0.0386 | 2.5367 | 成功 | 4 | `[]` |
| 3 | 43.60 | 0.0795 | 2.7067 | 成功 | 4 | `[]` |
| 4 | 23.70 | 0.1274 | 2.5051 | 成功 | 4 | `[]` |

- 四个 `elapsed` 均小于 60 s
- `err_xy` 均不超过 0.15 m
- `err_yaw` 均不超过 6.28 rad
- `missed` 均为空
- `wp22` 是修改为 60 s 后重新运行得到的结果
- 第 3 点耗时为 43.60 s，在之前的 40 s 标准下不合格，因此没有反过来声称它原本合格

#### `wp22` 的稳定确认证据（最后一个路点）

- `stable_since = 47914.976`
- `now = 47916.98`
- `47916.98 - 47914.976 ≈ 2.00 s`，达到 `settle_time=2.0`
- 随后出现“最终位姿”
- `deadline=47930.95`，没有撞到该显示字段
- 后期 `quiet=True`
- `最终 err_xy≈0.127 m < 0.15 m`
- `最终 err_yaw≈2.505 rad < 6.28 rad`
- “整条路线全部完成”
- “停止确认通过”

因此，`wp22` 不是只根据 Nav2 的返回结果判定，也不是到观察上限后强行记录成功。

### 7. `wp16` 对照结果

`wp_test_16.csv` 和 `wp_test_16.log` 均已保留，`wc=5`。

- 四个路点均成功
- `elapsed` 分别为 24.93、25.50、38.90、29.00 s
- 均低于原来的 40 s，因此也满足现在的 60 s 约定
- `wp16` 可作为另一次完整路线成功记录

`wp16` 与 `wp22` 共同作为两次完整路线成功证据，但两次参数背景和运行结果不完全相同，README 中不写成“两次数字完全一致”。“再次运行可复现”已经有证据，但仍允许底盘控制存在小幅波动。

### 8. `wp17～wp21` 过程记录

以下文件/结果继续保留，不删除、不回填：

- `wp17/wp18`：早期的观察上限过早判定问题
- `wp19`：Nav2 已返回且误差达标，但 `cmd_vel quiet` 条件阻止了稳定计时
- 删除 `stable` 中的 `and quiet_ok` 后，位姿稳定判断恢复正常，`quiet` 继续记录并用于停止复核
- `wp20`：Nav2 在约 30 s 时成功，但“发送 → 最终稳定确认”约为 41～42 s，按照之前的 40 s 端到端标准判定失败
- `wp21`：情况基本相同，仍然差约 1～2 s
- `timeout_limit` 读取 `point_timeout`，CSV 的 `elapsed` 和超时判断使用同一个 `point_start`
- “超时 → 记录 → 尝试取消 → 停止 → 停止复核”整套机制得到验证
- `goals_canceling=[]` 出现在目标已经结束之后，不能据此伪造“成功取消”

### 9. 样例输入与预期输出

#### 样例输入

```text
路点 1：map (0.5, 0.5, yaw=0.00)
路点 2：map (2.0, 0.5, yaw=0.00)
路点 3：map (2.0, 2.5, yaw=1.57)
路点 4：map (0.5, 2.5, yaw=3.14)
```

#### 预期输出

```text
wp_test_22.csv：表头 + 4 条记录
第 1～4 点：result=成功，action_status=4，missed=[]
四个 err_xy ≤ 0.15 m
四个 err_yaw ≤ 6.28 rad
四个 elapsed < 60 s
日志：整条路线：全部完成
日志：停止确认通过
wp22_analysis/：CSV、wp_test_22.log、nav_wp_test_22.log
```

### 10. 本部分交付文件

- `wp_test_16.csv`、`wp_test_16.log`
- `wp_test_22.csv`
- `wp22_analysis/wp_test_22.log`
- `wp22_analysis/nav_wp_test_22.log`
- `wp17～wp21` 的 CSV 和日志
- `timeout60.diff`
- `waypoint_nav.py` 的最终版本
- 最终安装、运行及 Git 提交记录

## 任务记录
- [任务一记录表](evidence/task1/task1_record.md)（含 manual_01、task1_01、证据缺口说明）
- 任务一现状：单次部分达标（Nav2 SUCCEEDED、最终误差达标；耗时、稳定确认、起点、停止复核、复现证据不足），原始截图和日志已归档
- “记录已经归档”不等于“完整满足验收”；task1_01 为失败尝试
- 任务二：前期已有修改前/修改后 TF 图片材料与 TF 链路排查记录；正式逐条停发依据、修改清单、同目标复测未完成，按现状提交
- 任务三：脚本和测试日志已有；正式四点一次合格及复现尚未取得，测试记录不冒充正式记录
