#!/usr/bin/env python3
"""
robo_waiter — ROS 2 Lifecycle Node
====================================

State machine
─────────────

  unconfigured
      │  on_configure
      ▼
  inactive          ← on_deactivate brings active back here
      │  on_activate
      ▼
  active
      │  on_deactivate  (pause)
      ▼
  inactive
      │  on_cleanup / on_shutdown
      ▼
  finalized

Behaviour per state
───────────────────

inactive  (after configure)
    The FindTable node is constructed and the image subscriber is running.
    The robot starts the exploration loop:
      • drives a lawnmower grid of waypoints,
      • spins in place at each waypoint so the camera sweeps 360°,
      • detects *every* QR code it sees and stores its map-frame pose.

    This phase runs even while the lifecycle node is "inactive" so that by the
    time the operator activates the node the robot may already have a map of
    QR locations.

active
    The mission loop runs every 2 s:
      • If the target QR has been confirmed → stop exploring and navigate there.
      • If the target has not been seen yet  → keep the exploration loop running
        and log the current QR map so the operator can monitor progress.

    On re-activation after a deactivate the same logic applies.

deactivate
    Exploration loop is paused and the robot is halted.

shutdown
    Full teardown.
"""

import threading
import time

import rclpy
from find_table import FindTable
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node, State, TransitionCallbackReturn

# ── mission target ────────────────────────────────────────────────────────────
TARGET_QR = "Table2"

# How often the active-state mission loop checks whether to navigate (seconds)
MISSION_TICK_S = 2.0


class RoboWaiter(Node):
    """
    Lifecycle node that orchestrates exploration and QR-code navigation.

    Child node  : FindTable  (regular rclpy.Node, runs in a MultiThreadedExecutor)
    Executor    : spun in a background thread so ROS callbacks are always live.
    """

    def __init__(self, **kwargs) -> None:
        super().__init__("robo_waiter", **kwargs)

        self._find_table: FindTable | None = None
        self._executor: MultiThreadedExecutor | None = None
        self._executor_thread: threading.Thread | None = None

        # Mission-loop control
        self._mission_active = False
        self._mission_stop = threading.Event()
        self._mission_thread: threading.Thread | None = None

    # ── helpers ───────────────────────────────────────────────────────────────

    def _start_executor(self):
        """Spin the child-node executor in a daemon thread."""
        if self._executor_thread and self._executor_thread.is_alive():
            return
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._find_table)
        self._executor_thread = threading.Thread(
            target=self._executor.spin, daemon=True
        )
        self._executor_thread.start()

    def _stop_executor(self):
        if self._executor:
            self._executor.shutdown()
            self._executor = None
        if self._executor_thread:
            self._executor_thread.join(timeout=2.0)
            self._executor_thread = None

    def _start_mission_loop(self):
        """Launch the active-state mission loop in a background thread."""
        self._mission_stop.clear()
        self._mission_active = True
        self._mission_thread = threading.Thread(
            target=self._mission_loop, daemon=True
        )
        self._mission_thread.start()

    def _stop_mission_loop(self):
        self._mission_stop.set()
        self._mission_active = False
        if self._mission_thread:
            self._mission_thread.join(timeout=3.0)
            self._mission_thread = None

    # ── active-state mission loop ─────────────────────────────────────────────

    def _mission_loop(self):
        """
        Ticks every MISSION_TICK_S seconds:

        • Target not yet found → keep exploring; log what has been seen so far.
        • Target found for the first time → stop exploration and navigate to it.
        • Already navigating → do nothing (Nav2 is in charge).
        """
        navigating = False

        while not self._mission_stop.is_set():
            ft = self._find_table
            if ft is None:
                time.sleep(MISSION_TICK_S)
                continue

            # ── log current QR map ────────────────────────────────────────
            with ft._qr_map_lock:
                seen = dict(ft.qr_map)

            if seen:
                entries = ", ".join(
                    f'"{k}" @ ({v.map_x:.2f}, {v.map_y:.2f})'
                    for k, v in seen.items()
                )
                self.get_logger().info(f"QR map so far: {entries}")
            else:
                self.get_logger().info("QR map: nothing detected yet — still exploring")

            # ── decide what to do ─────────────────────────────────────────
            if ft.target_found and not navigating:
                self.get_logger().info(
                    f'Target "{TARGET_QR}" confirmed — stopping exploration and navigating'
                )
                ft.stop_exploration()
                success = ft.navigate_to_target()
                if success:
                    navigating = True
                    self.get_logger().info("Navigation goal sent — waiting for arrival")
                else:
                    self.get_logger().warn(
                        "navigate_to_target() returned False despite target_found — retrying"
                    )

            elif not ft.target_found:
                self.get_logger().info(
                    f'Target "{TARGET_QR}" not yet found — continuing exploration'
                )
                # Ensure exploration is still running (it may have been paused)
                if not ft._explore_active:
                    ft.start_exploration()

            time.sleep(MISSION_TICK_S)

        self.get_logger().info("Mission loop exited")

    # ── lifecycle transitions ─────────────────────────────────────────────────

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """
        Create and configure the FindTable node.
        Start the executor + exploration loop immediately so the robot begins
        mapping QR codes while the lifecycle node is still 'inactive'.
        """
        self.get_logger().info(
            f"[{state.label}] on_configure → constructing FindTable and starting exploration"
        )

        try:
            self._find_table = FindTable(target_qr_data=TARGET_QR)
        except Exception as exc:
            self.get_logger().error(f"Failed to create FindTable: {exc}")
            return TransitionCallbackReturn.FAILURE

        self._start_executor()

        # Begin exploration immediately — the robot starts mapping QR codes
        # even before on_activate is called.
        self._find_table.start_exploration()

        self.get_logger().info(
            "Configuration complete — robot is exploring and scanning for QR codes"
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """
        Start (or resume) the mission decision loop.

        The loop will:
          • navigate to the target if already found, or
          • keep the exploration loop running until the target is found.
        """
        self.get_logger().info(
            f"[{state.label}] on_activate → starting mission loop"
        )

        if self._find_table is None:
            self.get_logger().error(
                "on_activate called before on_configure — aborting"
            )
            return TransitionCallbackReturn.FAILURE

        self._start_mission_loop()

        self.get_logger().info("Active: mission loop running")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """
        Pause the mission loop and stop the robot.
        Exploration state is preserved so activation can resume seamlessly.
        """
        self.get_logger().info(
            f"[{state.label}] on_deactivate → pausing mission and halting robot"
        )

        self._stop_mission_loop()

        if self._find_table:
            self._find_table.stop_exploration()
            self._find_table._nav2.stop()

        self.get_logger().info("Deactivated — robot halted")
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Tear down the FindTable node and executor."""
        self.get_logger().info(f"[{state.label}] on_cleanup")

        self._stop_mission_loop()

        if self._find_table:
            self._find_table.destroy_node()
            self._find_table = None

        self._stop_executor()

        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """Full shutdown — mirrors on_cleanup."""
        self.get_logger().info(f"[{state.label}] on_shutdown")

        self._stop_mission_loop()

        if self._find_table:
            self._find_table.destroy_node()
            self._find_table = None

        self._stop_executor()

        return TransitionCallbackReturn.SUCCESS


# ── entry point ───────────────────────────────────────────────────────────────

def main(args=None) -> None:
    rclpy.init(args=args)

    lifecycle_node = RoboWaiter()

    # Use a MultiThreadedExecutor for the lifecycle node itself so that
    # lifecycle service callbacks and the timer-based mission loop don't block
    # each other.
    executor = MultiThreadedExecutor()
    executor.add_node(lifecycle_node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        lifecycle_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
