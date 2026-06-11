#!/usr/bin/env python3
"""
Sequential Waypoint Navigator — Long-Range with Skip-on-Failure
================================================================
Generates intermediate waypoints between the robot's current pose and a
distant goal, then navigates to each one sequentially using NavigateToPose.

Features:
  - Interactive input for goal coordinates at startup
  - Press 's' + Enter at any time to STOP the current navigation
  - Failed waypoints are skipped with retry support
  - Full mission report at the end

Usage:
    python3 main.py
"""

import math
import sys
import select
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
import tf2_ros


# ── Defaults ──────────────────────────────────────────────────────────────────
DEFAULT_GOAL_X = 5.0
DEFAULT_GOAL_Y = 5.0
DEFAULT_GOAL_YAW = 0.0
DEFAULT_WAYPOINT_SPACING = 3.0
DEFAULT_MAX_RETRIES = 1
# ──────────────────────────────────────────────────────────────────────────────

STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED:  'CANCELED',
    GoalStatus.STATUS_ABORTED:   'ABORTED',
}


def yaw_to_quaternion(yaw: float):
    """Convert a yaw angle (radians) to a quaternion (x, y, z, w)."""
    return (
        0.0,
        0.0,
        math.sin(yaw / 2.0),
        math.cos(yaw / 2.0),
    )


def prompt_float(prompt: str, default: float) -> float:
    """Prompt the user for a float value with a default."""
    try:
        raw = input(f'{prompt} [{default}]: ').strip()
        if raw == '':
            return default
        return float(raw)
    except ValueError:
        print(f'  Invalid input, using default: {default}')
        return default


def get_user_goals():
    """Interactive prompts for goal coordinates."""
    print('\n╔══════════════════════════════════════╗')
    print('║   WAYPOINT NAVIGATOR — GOAL SETUP    ║')
    print('╚══════════════════════════════════════╝\n')

    goal_x = prompt_float('  Goal X (meters)', DEFAULT_GOAL_X)
    goal_y = prompt_float('  Goal Y (meters)', DEFAULT_GOAL_Y)
    goal_yaw = prompt_float('  Goal Yaw (radians, 0=east)', DEFAULT_GOAL_YAW)
    spacing = prompt_float('  Waypoint spacing (meters)', DEFAULT_WAYPOINT_SPACING)

    print(f'\n  → Goal: ({goal_x}, {goal_y}), yaw={goal_yaw} rad')
    print(f'  → Spacing: {spacing} m\n')

    return goal_x, goal_y, goal_yaw, spacing


class KeyboardMonitor:
    """
    Background thread that listens for 's' + Enter on stdin.
    Calls the provided stop_callback when triggered.
    """
    def __init__(self, stop_callback):
        self._stop_callback = stop_callback
        self._running = True
        self._thread = threading.Thread(target=self._listen, daemon=True)
        self._thread.start()

    def _listen(self):
        print('[KeyboardMonitor] Press  s + Enter  to STOP navigation at any time.\n')
        while self._running:
            try:
                # Use select for a non-blocking check (works on Linux)
                ready, _, _ = select.select([sys.stdin], [], [], 0.5)
                if ready:
                    line = sys.stdin.readline().strip().lower()
                    if line == 's':
                        print('\n⛔  STOP requested by user!\n')
                        self._stop_callback()
            except Exception:
                break

    def shutdown(self):
        self._running = False


class SequentialWaypointNavigator(Node):
    def __init__(self, goal_x, goal_y, goal_yaw, spacing):
        super().__init__('sequential_waypoint_navigator')

        # ── Goal config ──────────────────────────────────────────────────
        self.goal_x = goal_x
        self.goal_y = goal_y
        self.goal_yaw = goal_yaw
        self.spacing = spacing
        self.max_retries = DEFAULT_MAX_RETRIES

        # ── Mission state ────────────────────────────────────────────────
        self.waypoints = []
        self.current_wp_index = 0
        self.results = []          # list of (index, x, y, status_str)
        self._retry_count = 0
        self._current_goal_handle = None
        self._mission_stopped = False

        # ── TF listener ──────────────────────────────────────────────────
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ── Action client ────────────────────────────────────────────────
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('Waiting for NavigateToPose action server...')
        self.nav_client.wait_for_server()
        self.get_logger().info('Action server available!')

        # ── Keyboard monitor (press 's' to stop) ────────────────────────
        self._kb_monitor = KeyboardMonitor(self.stop_mission)

        # Give TF time to populate
        self._nav_started = False
        self._startup_timer = self.create_timer(2.0, self._start_mission)

    # ─────────────────────────────────────────────────────────────────────
    def stop_mission(self):
        """Called when user presses 's' — cancel current goal and end."""
        self._mission_stopped = True
        if self._current_goal_handle is not None:
            self.get_logger().warn('Canceling current navigation goal...')
            self._current_goal_handle.cancel_goal_async()
        else:
            self.get_logger().warn('No active goal to cancel.')
            # Mark remaining waypoints as stopped
            self._mark_remaining_stopped()
            self._print_mission_report()

    def _mark_remaining_stopped(self):
        """Mark all unvisited waypoints as USER_STOPPED."""
        for i in range(self.current_wp_index, len(self.waypoints)):
            wp = self.waypoints[i]
            # Don't double-add if already in results
            if not any(r[0] == i for r in self.results):
                self.results.append((
                    i, wp.pose.position.x, wp.pose.position.y,
                    'USER_STOPPED',
                ))

    # ─────────────────────────────────────────────────────────────────────
    def _get_robot_pose(self):
        """Look up current robot pose (map → base_link)."""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=Duration(seconds=5.0),
            )
            return t.transform.translation.x, t.transform.translation.y
        except Exception as e:
            self.get_logger().error(f'TF lookup failed: {e}')
            return None

    # ─────────────────────────────────────────────────────────────────────
    def _generate_waypoints(self, start_x, start_y, goal_x, goal_y):
        """Create evenly-spaced waypoints from start to goal."""
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)

        if total_dist < self.spacing:
            return [self._make_pose(goal_x, goal_y, self.goal_yaw)]

        num_segments = int(math.ceil(total_dist / self.spacing))
        heading = math.atan2(dy, dx)

        waypoints = []
        for i in range(1, num_segments):
            frac = i / num_segments
            wx = start_x + frac * dx
            wy = start_y + frac * dy
            waypoints.append(self._make_pose(wx, wy, heading))

        waypoints.append(self._make_pose(goal_x, goal_y, self.goal_yaw))
        return waypoints

    # ─────────────────────────────────────────────────────────────────────
    @staticmethod
    def _make_pose(x, y, yaw):
        """Build a PoseStamped in the 'map' frame."""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    # ─────────────────────────────────────────────────────────────────────
    def _start_mission(self):
        """Called once after TF has had time to populate."""
        if self._nav_started:
            return
        self._nav_started = True
        self._startup_timer.cancel()

        pose = self._get_robot_pose()
        if pose is None:
            self.get_logger().error('Cannot determine robot pose — aborting.')
            return

        start_x, start_y = pose
        self.get_logger().info(
            f'Robot at ({start_x:.2f}, {start_y:.2f})  →  '
            f'Goal ({self.goal_x:.2f}, {self.goal_y:.2f})'
        )

        self.waypoints = self._generate_waypoints(
            start_x, start_y, self.goal_x, self.goal_y
        )
        self.get_logger().info(
            f'Generated {len(self.waypoints)} waypoints '
            f'(spacing ≈ {self.spacing:.1f} m):'
        )
        for i, wp in enumerate(self.waypoints):
            self.get_logger().info(
                f'  WP {i}: ({wp.pose.position.x:.2f}, '
                f'{wp.pose.position.y:.2f})'
            )

        self.current_wp_index = 0
        self._retry_count = 0
        self._navigate_to_current_waypoint()

    # ─────────────────────────────────────────────────────────────────────
    def _navigate_to_current_waypoint(self):
        """Send a NavigateToPose goal for the current waypoint."""
        if self._mission_stopped:
            self._mark_remaining_stopped()
            self._print_mission_report()
            return

        if self.current_wp_index >= len(self.waypoints):
            self._print_mission_report()
            return

        wp = self.waypoints[self.current_wp_index]
        is_last = (self.current_wp_index == len(self.waypoints) - 1)
        label = 'FINAL GOAL' if is_last else f'WP {self.current_wp_index}'

        self.get_logger().info(
            f'━━━ Navigating to {label} '
            f'({wp.pose.position.x:.2f}, {wp.pose.position.y:.2f}) '
            f'[{self.current_wp_index + 1}/{len(self.waypoints)}] ━━━'
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = wp

        send_future = self.nav_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_cb
        )
        send_future.add_done_callback(self._goal_response_cb)

    # ─────────────────────────────────────────────────────────────────────
    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            wp = self.waypoints[self.current_wp_index]
            self.get_logger().error(
                f'WP {self.current_wp_index} REJECTED — skipping!'
            )
            self.results.append((
                self.current_wp_index,
                wp.pose.position.x, wp.pose.position.y,
                'REJECTED',
            ))
            self._advance_to_next_waypoint()
            return

        self._current_goal_handle = goal_handle
        self.get_logger().info(
            f'WP {self.current_wp_index} accepted — navigating...'
        )
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    # ─────────────────────────────────────────────────────────────────────
    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        dist = fb.distance_remaining
        self.get_logger().info(
            f'  WP {self.current_wp_index} — distance remaining: {dist:.2f} m',
            throttle_duration_sec=5.0,
        )

    # ─────────────────────────────────────────────────────────────────────
    def _result_cb(self, future):
        self._current_goal_handle = None
        result = future.result()
        status = result.status
        status_str = STATUS_NAMES.get(status, f'UNKNOWN({status})')
        wp = self.waypoints[self.current_wp_index]

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'✅ WP {self.current_wp_index} SUCCEEDED')
            self.results.append((
                self.current_wp_index,
                wp.pose.position.x, wp.pose.position.y,
                'SUCCEEDED',
            ))
            self._retry_count = 0
            self._advance_to_next_waypoint()

        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(f'⛔ WP {self.current_wp_index} CANCELED by user')
            self.results.append((
                self.current_wp_index,
                wp.pose.position.x, wp.pose.position.y,
                'USER_STOPPED',
            ))
            # User stopped — don't continue
            self._mark_remaining_stopped()
            self._print_mission_report()

        elif status == GoalStatus.STATUS_ABORTED:
            if self._retry_count < self.max_retries:
                self._retry_count += 1
                self.get_logger().warn(
                    f'⚠️  WP {self.current_wp_index} ABORTED — '
                    f'retrying ({self._retry_count}/{self.max_retries})...'
                )
                self._navigate_to_current_waypoint()
            else:
                self.get_logger().error(
                    f'❌ WP {self.current_wp_index} FAILED after '
                    f'{self.max_retries} retries — SKIPPING'
                )
                self.results.append((
                    self.current_wp_index,
                    wp.pose.position.x, wp.pose.position.y,
                    'SKIPPED (ABORTED)',
                ))
                self._retry_count = 0
                self._advance_to_next_waypoint()

        else:
            self.get_logger().warn(
                f'⚠️  WP {self.current_wp_index} finished with '
                f'status: {status_str} — SKIPPING'
            )
            self.results.append((
                self.current_wp_index,
                wp.pose.position.x, wp.pose.position.y,
                f'SKIPPED ({status_str})',
            ))
            self._retry_count = 0
            self._advance_to_next_waypoint()

    # ─────────────────────────────────────────────────────────────────────
    def _advance_to_next_waypoint(self):
        """Move to the next waypoint or finish the mission."""
        self.current_wp_index += 1
        self._navigate_to_current_waypoint()

    # ─────────────────────────────────────────────────────────────────────
    def _print_mission_report(self):
        """Print a summary of the entire mission."""
        self._kb_monitor.shutdown()

        self.get_logger().info('')
        self.get_logger().info('╔══════════════════════════════════════╗')
        self.get_logger().info('║        MISSION REPORT                ║')
        self.get_logger().info('╠══════════════════════════════════════╣')

        succeeded = 0
        failed = 0
        stopped = 0
        for idx, x, y, status_str in self.results:
            if status_str == 'SUCCEEDED':
                icon = '✅'
                succeeded += 1
            elif 'STOPPED' in status_str:
                icon = '⛔'
                stopped += 1
            else:
                icon = '❌'
                failed += 1
            self.get_logger().info(
                f'║ {icon} WP {idx:2d}  ({x:7.2f}, {y:7.2f})  {status_str}'
            )

        self.get_logger().info('╠══════════════════════════════════════╣')
        self.get_logger().info(
            f'║ ✅ {succeeded} succeeded  ❌ {failed} failed  ⛔ {stopped} stopped'
        )
        self.get_logger().info('╚══════════════════════════════════════╝')

        if self._mission_stopped:
            self.get_logger().warn('Mission STOPPED by user.')
        elif failed == 0:
            self.get_logger().info('🎉 Mission COMPLETE — all waypoints reached!')
        else:
            self.get_logger().warn(
                f'⚠️  Mission PARTIAL — {failed} waypoint(s) were skipped.'
            )

        rclpy.shutdown()


def main():
    # ── Interactive input BEFORE rclpy.init ──────────────────────────────
    goal_x, goal_y, goal_yaw, spacing = get_user_goals()

    rclpy.init()
    node = SequentialWaypointNavigator(goal_x, goal_y, goal_yaw, spacing)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt — shutting down.')
    finally:
        node._kb_monitor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
