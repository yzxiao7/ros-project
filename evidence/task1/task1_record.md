# 任务一记录表

## 共用配置
- 地图：rmuc_2025（pb2025_nav_bringup/map/simulation/rmuc_2025.yaml）
- 目标点坐标系：map
- 到达位置容差：xy_goal_tolerance = 0.15 m
- 到达朝向容差：yaw_goal_tolerance = 6.28 rad
- 单点超时约定：60 s（包含后置连续稳定确认；Nav2 配置原文中无此项）
- Gazebo 机器人出生位姿：(3.4, 9.5, z=0.28)，yaw=0
- small_gicp init_pose：[0, 0, 0, 0, 0, 0]（初始猜测，不是 Gazebo 出生位姿）
- 实测 map→chassis 起点：缺失，未在本次正式发送前记录
- 上述配置来自配置文件；实际启动命令、完整启动日志待补充

## 运行记录
| 编号 | 目标点 | 实际停止位姿 | 位置误差 | 朝向误差 | 耗时 | 结果 | 备注 |
|---|---|---|---|---|---|---|---|
| manual_01 | (0.5, 0.5, yaw=0)，frame=map | map→chassis：(0.524, 0.446, z=0.073)，RPY≈(-0.006, -0.003, 0.689) | ≈0.059 m（≤0.15，达标） | ≈0.689 rad（≤6.28，达标） | 缺失 | Nav2 返回 SUCCEEDED；单次部分达标，非完整合格 | Goal accepted、Result: {}、SUCCEEDED 见 manual_01_goal_succeeded.png / manual_send_01.png；“At time=62.7”是 TF 的 ROS 时间，不是本次耗时 |
| task1_01 | (0.5, 0.5)（脚本发送） | 起点缺失，最终位姿/有效误差不完整 | 无法计算 | 无法计算 | 约 60.04 s（脚本记录，稳定确认未完成） | 失败尝试，不顶替 manual_01 | Action status=4；settle_max 到期；取消时 goals_canceling=[]；停止复核未通过；CSV、日志单独保留在 failed_attempts |

## manual_01 核验明细
| 项目 | 实际情况 |
|---|---|
| Nav2 返回结果 | SUCCEEDED（截图已记录，待逐张核对归档文件） |
| 最终位置误差 | ≈0.059 m，符合 xy=0.15 m |
| 最终朝向误差 | ≈0.689 rad，符合 yaw=6.28 rad |
| 连续稳定确认 | 截图中连续两条 TF 数值完全一致，但 At time 同为 62.7，属于同一快照，不能证明间隔 2 s 稳定；“发送后连续稳定”证据缺失 |
| 发送→稳定确认≤60 s | 未计时，缺失；不能使用 62.7；不能认定达标 |
| 停止证据 | cmdvel_manual_01.txt 为 0 字节：事后 5 s 采样窗口内无输出，只能辅助说明，不能证明结束瞬间已停止，也不能替代停止复核 |
| 四段 TF 链路检查 | 本次正式记录缺失；此前曾观测到 map→odom→base_footprint→chassis；后期出现 TF 异常提示（two or more unconnected trees / map frame does not exist，画面待保存核对） |
| 实测起点 | 缺失 |
| 复现 | 未进行第二次完整运行 |
| 最终定性 | “Nav2 SUCCEEDED + 最终位置/朝向在容差内”已取得；稳定确认、总耗时、停止复核、起点、复现证据不足。按现状如实提交，不补写数字，不宣称任务一完整验收通过 |
