#!/usr/bin/env python3
import csv
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowWaypoints
from action_msgs.msg import GoalStatus
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class WaypointRunner(Node):
    def __init__(self):
        super().__init__("waypoint_runner")

        # ========== 作业统一配置（正式数值最后必须和配置原文对齐） ==========
        self.declare_parameter("action_name", "/red_standard_robot1/follow_waypoints")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "chassis")
        self.declare_parameter("cmd_vel_topic", "/red_standard_robot1/cmd_vel")
        self.declare_parameter("tolerance_xy", 0.15)    # 和仿真配置一致
        self.declare_parameter("tolerance_yaw", 6.28)  # 和仿真配置一致
        self.declare_parameter("point_timeout", 60.0)  # 本任务统一约定的硬超时（60 s，包含后置稳定确认；配置原文未设置，三项一致，最终由老师确认）
        self.declare_parameter("settle_time", 2.0)    # 连续稳定多久才确认
        self.declare_parameter("settle_max_time", 22.0)
        self.declare_parameter("stable_dxy", 0.08)     # m
        self.declare_parameter("stable_dyaw", 0.20)    # rad
        self.declare_parameter("stable_cmd", 0.02)
        self.declare_parameter("stop_check_time", 5.0)
        self.declare_parameter("log_file", "waypoint_log.csv")

        self.action_name = self.get_parameter("action_name").value
        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.tol_xy = self.get_parameter("tolerance_xy").value
        self.tol_yaw = self.get_parameter("tolerance_yaw").value
        self.timeout_limit = self.get_parameter("point_timeout").value
        self.settle_required = self.get_parameter("settle_time").value
        self.settle_max = self.get_parameter("settle_max_time").value
        self.stable_dxy = self.get_parameter("stable_dxy").value
        self.stable_dyaw = self.get_parameter("stable_dyaw").value
        self.stable_cmd = self.get_parameter("stable_cmd").value
        self.stop_check_limit = self.get_parameter("stop_check_time").value
        self.log_file = self.get_parameter("log_file").value

        # ========== 4 个正式路点（之后换成真实安全坐标） ==========
        # [x, y, yaw(rad)]，全部使用 map 坐标系
        self.pts_raw = [
            [0.5, 0.5, 0.0],
            [2.0, 0.5, 0.0],
            [2.0, 2.5, 1.57],
            [0.5, 2.5, 3.14],
        ]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_sub = self.create_subscription(
            Twist, self.cmd_vel_topic, self.cmd_callback, 10
        )
        self.latest_cmd = None
        self.latest_cmd_time = None

        self.client = ActionClient(self, FollowWaypoints, self.action_name)

        self.rows = []
        self.current_idx = -1
        self.point_start = None
        self.goal_handle = None

        # WAIT_RESULT -> SETTLING -> STOPPING -> DONE
        self.state = "IDLE"
        self.verdict_recorded = False
        self.cancel_sent = False
        self.route_ok = False
        self.settle_start = None
        self.stable_since = None
        self.settle_deadline = None
        self.last_stable_pose = None
        self.stable_ref_pose = None
        self.final_pose = None
        self.final_action_status = None
        self.final_missed = []
        self.stop_start = None
        self.last_stop_pose = None

        self.timer = self.create_timer(0.1, self.monitor)

    def yaw_from_quat(self, q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def normalize_angle(self, a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def make_waypoint(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.map_frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def cmd_callback(self, msg):
        self.latest_cmd = msg
        self.latest_cmd_time = time.monotonic()

    def get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0),
            )
        except TransformException as e:
            self.get_logger().warn(f"获取 {self.map_frame} -> {self.base_frame} 失败：{e}")
            return None

        t = tf.transform
        return {
            "x": t.translation.x,
            "y": t.translation.y,
            "yaw": self.yaw_from_quat(t.rotation),
        }

    def start_route(self):
        self.get_logger().info("等待 FollowWaypoints ...")
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("FollowWaypoints 不可用，任务结束")
            self.write_csv()
            self.state = "DONE"
            rclpy.shutdown()
            return

        self.get_logger().info("服务就绪，开始路点导航")
        self.send_point(0)

    def send_point(self, idx):
        self.current_idx = idx
        self.verdict_recorded = False
        self.cancel_sent = False
        self.point_start = time.monotonic()
        self.settle_start = None
        self.stable_since = None
        self.settle_deadline = None
        self.last_stable_pose = None
        self.stable_ref_pose = None
        self.final_pose = None
        self.final_action_status = None
        self.final_missed = []
        self.state = "WAIT_RESULT"

        x, y, yaw = self.pts_raw[idx]
        goal = FollowWaypoints.Goal()
        goal.poses = [self.make_waypoint(x, y, yaw)]

        self.get_logger().info(
            f"第 {idx + 1}/{len(self.pts_raw)} 个路点：x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}"
        )

        future = self.client.send_goal_async(goal)
        future.add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error(f"第 {self.current_idx + 1} 个路点目标被拒绝")
            self.rows.append(self.build_row("失败（目标被拒绝）"))
            self.write_csv()
            self.begin_route_finish(False)
            return

        self.get_logger().info("目标已接收，开始移动")
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(self.point_result)

    def monitor(self):
        if self.state in ("IDLE", "DONE") or self.point_start is None:
            return

        now = time.monotonic()
        total_elapsed = now - self.point_start

        # 从发送开始的硬超时（包括最后的稳定确认）
        if total_elapsed > self.timeout_limit and not self.cancel_sent and self.state != "STOPPING":
            self.get_logger().error(
                f"第 {self.current_idx + 1} 个路点超过硬超时（{total_elapsed:.1f}s）"
            )
            self.request_cancel("超时")
            return

        if self.state == "SETTLING":
            self.check_settling(now)
        elif self.state == "STOPPING":
            self.check_route_stopped(now)

    def point_result(self, future):
        if self.cancel_sent:
            return  # 取消流程会统一记录

        result_wrapper = future.result()
        action_result = result_wrapper.result
        self.final_action_status = result_wrapper.status
        self.final_missed = list(action_result.missed_waypoints)

        self.get_logger().info(
            f"FollowWaypoints 返回：status={self.final_action_status}, "
            f"missed={self.final_missed}；开始确认最终稳定状态"
        )

        result_pose = self.get_robot_pose()
        rx, ry, target_yaw = self.pts_raw[self.current_idx]
        if result_pose is not None:
            result_err_xy = math.hypot(
                result_pose["x"] - rx,
                result_pose["y"] - ry,
            )
            result_err_yaw = abs(
                self.normalize_angle(result_pose["yaw"] - target_yaw)
            )
            self.get_logger().info(
                f"Action返回时位姿 x={result_pose['x']:.3f}, "
                f"y={result_pose['y']:.3f}, yaw={result_pose['yaw']:.3f}"
            )
            self.get_logger().info(
                f"Action返回时误差 err_xy={result_err_xy:.3f}, "
                f"err_yaw={result_err_yaw:.3f}"
            )
        else:
            self.get_logger().warn("Action返回时无法获取位姿")

        self.state = "SETTLING"
        self.settle_start = time.monotonic()
        self.settle_deadline = self.settle_start + self.settle_max
        self.stable_since = None
        self.last_stable_pose = result_pose
        self.stable_ref_pose = result_pose

    def cmd_is_quiet(self):
        # Action 已经返回，但整个过程中从未收到 cmd_vel，
        # 不能默认底盘已经稳定
        if self.latest_cmd is None or self.latest_cmd_time is None:
            return False

        # 已经超过 0.5 秒没有新的速度指令，
        # 说明控制器不再继续发布速度
        if time.monotonic() - self.latest_cmd_time > 0.5:
            return True

        return (
            abs(self.latest_cmd.linear.x) < self.stable_cmd
            and abs(self.latest_cmd.linear.y) < self.stable_cmd
            and abs(self.latest_cmd.angular.z) < self.stable_cmd
        )



    def check_settling(self, now):
        pose = self.get_robot_pose()

        if pose is None:
                self.stable_since = None
                self.stable_ref_pose = None
                return

        # 稳定基准必须固定；还没有基准时，用当前位姿建立
        if self.stable_ref_pose is None:
            self.stable_ref_pose = dict(pose)

        ref_pose = self.stable_ref_pose

        # 始终拿当前位姿和稳定开始时的基准比较，
        # 不能每轮把基准刷新成当前位姿
        dxy = math.hypot(
            pose["x"] - ref_pose["x"],
            pose["y"] - ref_pose["y"],
        )
        dyaw = abs(
            self.normalize_angle(pose["yaw"] - ref_pose["yaw"])
        )

        quiet_ok = self.cmd_is_quiet()
        stable = (
            dxy <= self.stable_dxy
            and dyaw <= self.stable_dyaw
        )
        elapsed_settle = now - self.settle_start if self.settle_start is not None else -1.0
        self.get_logger().info(
            f"settle_monitor | state={self.state}, now={now:.2f}, "
            f"settle_start={self.settle_start:.2f}, "
            f"deadline={self.settle_deadline:.2f}, "
            f"elapsed_settle={elapsed_settle:.2f}, "
            f"dxy={dxy:.4f}, dyaw={dyaw:.4f}, "
            f"quiet={quiet_ok}, stable={stable}, "
            f"stable_since={self.stable_since}, "
            f"stable_ref={self.stable_ref_pose}"
        )

        if stable:
            if self.stable_since is None:
                # 第一次满足条件：固定计时起点和位姿基准
                self.stable_since = now
                self.stable_ref_pose = dict(pose)
        else:
            # 一旦中断，计时和基准全部重置，下一次从头计算
            self.stable_since = None
            self.stable_ref_pose = dict(pose)

        # 保留这个变量用于其他诊断，但不再用它刷新稳定基准
        self.last_stable_pose = dict(ref_pose)

        long_enough = (
            self.stable_since is not None
            and now - self.stable_since >= self.settle_required
        )

        if long_enough:
            self.final_pose = pose
            self.finish_verdict()
        elif now >= self.settle_deadline:
            # settle_max 只是观察提示，不是作业规定的失败线
            # 仍然要求连续稳定满 settle_time
            # 真正的失败由 point_timeout=60 控制
            self.get_logger().warn(
                f"观察期已到（{self.settle_max:.1f}s），"
                "尚未连续稳定满规定时间，继续观察至作业硬超时"
            )


    def finish_verdict(self, settle_failed=False):
        if self.verdict_recorded:
            return
        self.verdict_recorded = True

        x, y, target_yaw = self.pts_raw[self.current_idx]
        pose = self.final_pose
        err_xy = math.hypot(pose["x"] - x, pose["y"] - y)
        err_yaw = abs(self.normalize_angle(pose["yaw"] - target_yaw))

        self.get_logger().info(
            f"最终位姿 x={pose['x']:.3f}, y={pose['y']:.3f}, yaw={pose['yaw']:.3f}"
        )
        self.get_logger().info(
            f"位置误差={err_xy:.3f} m，朝向误差={err_yaw:.3f} rad"
        )

        within = err_xy <= self.tol_xy and err_yaw <= self.tol_yaw
        action_ok = (
            len(self.final_missed) == 0
            and self.final_action_status == GoalStatus.STATUS_SUCCEEDED
        )
        ok = within and action_ok and not settle_failed

        if ok:
            result_text = "成功"
        elif settle_failed:
            result_text = "失败（未能确认最终稳定）"
        elif not action_ok:
            result_text = "失败（动作状态异常/存在 missed）"
        else:
            result_text = "失败（最终位置/朝向超出容差）"

        self.rows.append({
            "index": self.current_idx + 1,
            "target_x": x,
            "target_y": y,
            "target_yaw": target_yaw,
            "actual_x": pose["x"],
            "actual_y": pose["y"],
            "actual_yaw": pose["yaw"],
            "err_xy": err_xy,
            "err_yaw": err_yaw,
            "elapsed": f"{time.monotonic() - self.point_start:.2f}",
            "result": result_text,
            "action_status": str(self.final_action_status),
            "missed": str(self.final_missed),
        })
        self.write_csv()

        if not ok:
            # 这里不再发送后面的点；如果 Action 还活着，则尝试取消
            if self.goal_handle is not None and not self.cancel_sent:
                self.request_cancel("最终判定失败")
            else:
                self.begin_route_finish(False)
        elif self.current_idx + 1 < len(self.pts_raw):
            self.send_point(self.current_idx + 1)
        else:
            self.begin_route_finish(True)

    def build_row(self, result):
        pose = self.get_robot_pose()
        x, y, target_yaw = self.pts_raw[self.current_idx]
        row = {
            "index": self.current_idx + 1,
            "target_x": x,
            "target_y": y,
            "target_yaw": target_yaw,
            "actual_x": pose["x"] if pose else "",
            "actual_y": pose["y"] if pose else "",
            "actual_yaw": pose["yaw"] if pose else "",
            "err_xy": "",
            "err_yaw": "",
            "elapsed": f"{time.monotonic() - self.point_start:.2f}"
                      if self.point_start is not None else "",
            "result": result,
            "action_status": "",
            "missed": "",
        }
        if pose is not None:
            row["err_xy"] = math.hypot(pose["x"] - x, pose["y"] - y)
            row["err_yaw"] = abs(self.normalize_angle(pose["yaw"] - target_yaw))
        return row

    def request_cancel(self, reason):
        if self.cancel_sent:
            return
        self.cancel_sent = True
        self.get_logger().error(f"{reason}：尝试取消当前目标，不再继续")

        if not self.verdict_recorded:
            self.verdict_recorded = True
            self.rows.append(self.build_row(f"{reason}/取消"))
            self.write_csv()

        if self.goal_handle is not None:
            cancel_future = self.goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done)
        else:
            self.begin_route_finish(False)

    def cancel_done(self, future):
        cancel_result = future.result()
        self.get_logger().info(f"取消请求结果：{cancel_result}")
        self.begin_route_finish(False)

    def begin_route_finish(self, ok):
        self.route_ok = ok
        self.state = "STOPPING"
        self.stop_start = time.monotonic()
        self.last_stop_pose = self.get_robot_pose()
        self.get_logger().info(
            f"整条路线：{'全部完成' if ok else '中途停止，不再发送后续路点'}"
        )
        self.write_csv()
    def check_route_stopped(self, now):
        pose = self.get_robot_pose()
        if pose is None or self.last_stop_pose is None:
            return

        moved = math.hypot(
            pose["x"] - self.last_stop_pose["x"],
            pose["y"] - self.last_stop_pose["y"],
        )
        yaw_change = abs(
            self.normalize_angle(pose["yaw"] - self.last_stop_pose["yaw"])
        )
        cmd_quiet = self.cmd_is_quiet()

        # 同时看 cmd_vel、位置、朝向，不能只看“1 秒位移”
        really_stopped = moved < self.stable_dxy and yaw_change < self.stable_dyaw and cmd_quiet
        timeout = now - self.stop_start > self.stop_check_limit
        self.get_logger().info(f"停止诊断: moved={moved:.3f}, yaw={yaw_change:.3f}, cmd_quiet={cmd_quiet}, waited={(now-self.stop_start):.1f}s, really={really_stopped}")

        if really_stopped or timeout:
            if timeout and not really_stopped:
                self.get_logger().warn(
                    "停止确认达到上限，仍未满足全部停止条件；"
                    "请确认 Nav2/仿真已关闭，本次不得记为成功"
                )
            else:
                self.get_logger().info(
                    f"停止确认通过：位置变化={moved:.3f} m，"
                    f"朝向变化={yaw_change:.3f} rad，速度指令稳定"
                )

            self.state = "DONE"
            self.write_csv()
            rclpy.shutdown()

        self.last_stop_pose = pose

    def write_csv(self):
        if not self.rows and self.current_idx < 0:
            return
        fields = [
            "index", "target_x", "target_y", "target_yaw",
            "actual_x", "actual_y", "actual_yaw",
            "err_xy", "err_yaw", "elapsed", "result",
            "action_status", "missed",
        ]
        with open(self.log_file, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(self.rows)
        self.get_logger().info(f"记录已保存到 {self.log_file}")


def main():
    rclpy.init()
    node = WaypointRunner()
    node.start_route()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
