#!/usr/bin/env python3
import argparse
import csv
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quat(yaw):
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class Task1Runner(Node):
    def __init__(self, args):
        super().__init__("task1_nav")
        self.map_frame = "map"
        self.base_frame = "chassis"
        self.cmd_topic = "/red_standard_robot1/cmd_vel"
        self.action_name = "/red_standard_robot1/navigate_to_pose"
        self.log_file = args.csv
        self.run_id = args.run_id
        self.target = (args.x, args.y, args.yaw)

        self.tol_xy = 0.15
        self.tol_yaw = 6.28
        self.point_timeout = 60.0
        self.settle_required = 2.0
        self.settle_max = 22.0
        self.stable_dxy = 0.08
        self.stable_dyaw = 0.15
        self.stable_cmd = 0.02
        self.stop_check_limit = 5.0

        self.state = "IDLE"
        self.point_start = None
        self.settle_start = None
        self.settle_deadline = None
        self.stable_since = None
        self.stable_ref_pose = None
        self.final_pose = None
        self.final_action_status = None
        self.cancel_sent = False
        self.verdict_recorded = False
        self.route_ok = False
        self.goal_handle = None
        self.send_future = None
        self.start_pose = None
        self.stop_start = None
        self.last_stop_pose = None
        self.last_cmd_time = None
        self.cmd_received = False
        self.rows = []
        self.settle_warned = False
        self.stop_result = ""
        self.csv_fields = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_sub = self.create_subscription(
            Twist, self.cmd_topic, self.cmd_callback, 10
        )
        self.action_client = ActionClient(
            self, NavigateToPose, self.action_name
        )
        self.timer = self.create_timer(0.1, self.monitor)
        self.write_header()

    def cmd_callback(self, msg):
        self.cmd_received = True
        self.last_cmd_time = time.monotonic()
        linear = math.hypot(msg.linear.x, msg.linear.y)
        angular = abs(msg.angular.z)
        quiet_now = linear < self.stable_cmd and angular < self.stable_cmd
        self.last_cmd_quiet = quiet_now

    def cmd_is_quiet(self):
        # 保留任务三的判断方式；从未收到 cmd_vel 时也可能成立
        if not self.cmd_received:
            return True
        return getattr(self, "last_cmd_quiet", False)

    def get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            return {"x": t.x, "y": t.y, "yaw": yaw}
        except Exception as e:
            self.get_logger().warn(f"获取 map->{self.base_frame} 失败: {e}")
            return None

    def write_header(self):
        fields = [
            "run_id", "map", "world_slam", "init_pose_config",
            "actual_start_x", "actual_start_y", "actual_start_yaw",
            "target_x", "target_y", "target_yaw",
            "send_time", "action_return_time", "final_x", "final_y",
            "final_yaw", "err_xy", "err_yaw", "elapsed_to_stable",
            "timeout", "xy_tolerance", "yaw_tolerance",
            "action_status", "result", "stop_check", "log_file",
        ]
        self.csv_fields = fields
        log_dir = os.path.dirname(self.log_file)
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
        with open(self.log_file, "w", newline="") as f:
            csv.DictWriter(f, fieldnames=fields).writeheader()

    def write_row(self, result, elapsed, pose, action_return_time):
        x, y, target_yaw = self.target
        err_xy = ""
        err_yaw = ""
        if pose is not None:
            err_xy = math.hypot(pose["x"] - x, pose["y"] - y)
            err_yaw = abs(normalize_angle(pose["yaw"] - target_yaw))
        row = {
            "run_id": self.run_id,
            "map": "rmuc_2025",
            "world_slam": "rmuc_2025, slam=False",
            "init_pose_config": "[0,0,0,0,0,0]",
            "actual_start_x": self.start_pose["x"] if self.start_pose else "",
            "actual_start_y": self.start_pose["y"] if self.start_pose else "",
            "actual_start_yaw": self.start_pose["yaw"] if self.start_pose else "",
            "target_x": x,
            "target_y": y,
            "target_yaw": target_yaw,
            "send_time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "action_return_time": action_return_time,
            "final_x": pose["x"] if pose else "",
            "final_y": pose["y"] if pose else "",
            "final_yaw": pose["yaw"] if pose else "",
            "err_xy": err_xy,
            "err_yaw": err_yaw,
            "elapsed_to_stable": elapsed,
            "timeout": self.point_timeout,
            "xy_tolerance": self.tol_xy,
            "yaw_tolerance": self.tol_yaw,
            "action_status": str(self.final_action_status),
            "result": result,
            "stop_check": "",
            "log_file": os.path.basename(self.log_file),
        }
        self.rows.append(row)
        self.rows.append(row)
        self.rewrite_csv()
        self.get_logger().info(f"记录已保存到 {self.log_file}")

    def rewrite_csv(self):
        with open(self.log_file, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=self.csv_fields)
            writer.writeheader()
            writer.writerows(self.rows)

    def start(self):
        self.get_logger().info("等待 Action 和 TF...")
        while not self.action_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("等待 navigate_to_pose Action")
        for _ in range(30):
            self.start_pose = self.get_robot_pose()
            if self.start_pose is not None:
                break
            rclpy.spin_once(self, timeout_sec=0.2)
        self.get_logger().info(
            f"实测起点: {self.start_pose}"
        )
        self.state = "SENDING"
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.pose.position.x = self.target[0]
        goal.pose.pose.position.y = self.target[1]
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation = yaw_to_quat(self.target[2])
        self.point_start = time.monotonic()
        self.send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self.feedback
        )
        self.send_future.add_done_callback(self.goal_sent)
        self.get_logger().info(f"发送单点目标: {self.target}")

    def feedback(self, msg):
        pass

    def goal_sent(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error("目标被拒绝")
            self.write_row(
                "失败（目标被拒绝）",
                f"{time.monotonic() - self.point_start:.2f}",
                self.get_robot_pose(),
                time.strftime("%H:%M:%S"),
            )
            self.begin_route_finish(False)
            return
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(self.point_result)
        self.state = "RUNNING"

    def monitor(self):
        if self.state in ("IDLE", "DONE") or self.point_start is None:
            return
        now = time.monotonic()
        total_elapsed = now - self.point_start
        if (
            total_elapsed > self.point_timeout
            and not self.cancel_sent
            and self.state != "STOPPING"
        ):
            self.get_logger().error(
                f"超过硬超时（{total_elapsed:.1f}s）"
            )
            self.request_cancel("超时")
            return
        if self.state == "SETTLING":
            self.check_settling(now)
        elif self.state == "STOPPING":
            self.check_route_stopped(now)

    def point_result(self, future):
        if self.cancel_sent:
            return
        result_wrapper = future.result()
        self.final_action_status = result_wrapper.status
        self.get_logger().info(
            f"Action 返回 status={self.final_action_status}"
        )
        self.state = "SETTLING"
        self.settle_start = time.monotonic()
        self.settle_deadline = self.settle_start + self.settle_max
        self.stable_since = None
        self.stable_ref_pose = None

    def check_settling(self, now):
        pose = self.get_robot_pose()
        if pose is None:
            return
        if self.stable_ref_pose is None:
            self.stable_ref_pose = dict(pose)
        ref = self.stable_ref_pose
        dxy = math.hypot(pose["x"] - ref["x"], pose["y"] - ref["y"])
        dyaw = abs(normalize_angle(pose["yaw"] - ref["yaw"]))
        stable = (
            dxy <= self.stable_dxy
            and dyaw <= self.stable_dyaw
            and self.cmd_is_quiet()
        )
        if stable:
            if self.stable_since is None:
                self.stable_since = now
                self.stable_ref_pose = dict(pose)
        else:
            self.stable_since = None
            self.stable_ref_pose = dict(pose)
        long_enough = (
            self.stable_since is not None
            and now - self.stable_since >= self.settle_required
        )
        if long_enough:
            self.final_pose = pose
            self.finish_verdict()
        elif now >= self.settle_deadline and not self.settle_warned:
            self.settle_warned = True
            self.get_logger().warn(
                "观察期已到，尚未连续稳定满规定时间，继续观察至硬超时"
            )

    def finish_verdict(self):
        if self.verdict_recorded:
            return
        self.verdict_recorded = True
        x, y, target_yaw = self.target
        pose = self.final_pose
        err_xy = math.hypot(pose["x"] - x, pose["y"] - y)
        err_yaw = abs(normalize_angle(pose["yaw"] - target_yaw))
        within = err_xy <= self.tol_xy and err_yaw <= self.tol_yaw
        action_ok = self.final_action_status == GoalStatus.STATUS_SUCCEEDED
        elapsed = time.monotonic() - self.point_start
        ok = within and action_ok and elapsed <= self.point_timeout
        if ok:
            result = "成功"
        elif not action_ok:
            result = "失败（Action 状态异常）"
        elif elapsed > self.point_timeout:
            result = "失败（发送到稳定确认超过 60 s）"
        else:
            result = "失败（最终位置/朝向超出容差）"
        self.get_logger().info(
            f"最终 err_xy={err_xy:.3f}, err_yaw={err_yaw:.3f}, "
            f"elapsed={elapsed:.2f}"
        )
        self.write_row(
            result,
            f"{elapsed:.2f}",
            pose,
            time.strftime("%H:%M:%S"),
        )
        if not ok:
            if self.goal_handle is not None and not self.cancel_sent:
                self.request_cancel("最终判定失败")
            else:
                self.begin_route_finish(False)
        else:
            self.begin_route_finish(True)

    def request_cancel(self, reason):
        if self.cancel_sent:
            return
        self.cancel_sent = True
        self.get_logger().error(f"{reason}：尝试取消目标")
        if not self.verdict_recorded:
            self.verdict_recorded = True
            self.write_row(
                f"{reason}/取消",
                f"{time.monotonic() - self.point_start:.2f}",
                self.get_robot_pose(),
                "",
            )
        if self.goal_handle is not None:
            f = self.goal_handle.cancel_goal_async()
            f.add_done_callback(self.cancel_done)
        else:
            self.begin_route_finish(False)

    def cancel_done(self, future):
        self.get_logger().info(f"取消请求结果：{future.result()}")
        self.begin_route_finish(False)

    def begin_route_finish(self, ok):
        self.route_ok = ok
        self.state = "STOPPING"
        self.stop_start = time.monotonic()
        self.last_stop_pose = self.get_robot_pose()
        self.get_logger().info(
            "单点成功" if ok else "中途停止，不再重试/发送"
        )

    def check_route_stopped(self, now):
        pose = self.get_robot_pose()
        if pose is None or self.last_stop_pose is None:
            return
        moved = math.hypot(
            pose["x"] - self.last_stop_pose["x"],
            pose["y"] - self.last_stop_pose["y"],
        )
        yaw_change = abs(
            normalize_angle(pose["yaw"] - self.last_stop_pose["yaw"])
        )
        really_stopped = (
            moved < self.stable_dxy
            and yaw_change < self.stable_dyaw
            and self.cmd_is_quiet()
        )
        timeout = now - self.stop_start > self.stop_check_limit
        self.get_logger().info(
            f"停止诊断 moved={moved:.3f}, yaw={yaw_change:.3f}, "
            f"cmd_quiet={self.cmd_is_quiet()}, really={really_stopped}"
        )
        if really_stopped or timeout:
            if timeout and not really_stopped:
                self.stop_result = "停止检查达到上限但条件未全部满足（不得记为成功）"
                self.get_logger().warn(self.stop_result)
            else:
                self.stop_result = "停止确认通过"
                self.get_logger().info(self.stop_result)

            if self.rows:
                self.rows[-1]["stop_check"] = self.stop_result
                self.rewrite_csv()

            self.state = "DONE"
            rclpy.shutdown()
        self.last_stop_pose = pose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--run-id", default="task1_01")
    parser.add_argument(
        "--csv",
        default=os.path.expanduser(
            "~/sentry_ws/src/hw-tmp/evidence/task1/task1_result.csv"
        ),
    )
    args, ros_unknown = parser.parse_known_args()
    rclpy.init()
    runner = Task1Runner(args)
    runner.start()
    rclpy.spin(runner)


if __name__ == "__main__":
    main()
