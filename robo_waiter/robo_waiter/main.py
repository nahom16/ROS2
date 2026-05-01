#!/usr/bin/env python3
"""
robo_waiter — ROS2 Lifecycle Node
===================================
State machine:
  unconfigured  ──configure──►  inactive   (FindTable created, image sub started, QR scanning begins)
  inactive      ──activate───►  active     (navigate to target QR if found, else spin until found then navigate)
  active        ──deactivate─►  inactive   (stop motion, pause navigation)
  inactive      ──cleanup────►  unconfigured
  any           ──shutdown───►  finalized

While INACTIVE (configured but not yet active):
  • Image subscriber is running.
  • Robot spins in place via a timer.
  • Every detected QR code's pose is saved into FindTable's registry {data: bbox}.

While ACTIVE:
  • If the target QR is already in the registry → send navigation goal immediately.
  • If not yet found → continue spinning; as soon as it is found, stop and navigate.
"""

import threading

import rclpy
from find_table import FindTable
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node, State, TransitionCallbackReturn

# The QR code string the robot should navigate to.
TARGET_QR = "Table2"


class RoboWaiter(Node):
    """Lifecycle node that orchestrates QR scanning and navigation."""

    def __init__(self, **kwargs) -> None:
        super().__init__("robo_waiter", **kwargs)

        self._find_table: FindTable | None = None
        self._executor: MultiThreadedExecutor | None = None
        self._executor_thread: threading.Thread | None = None

        # Set by _on_qr_found when the target QR passes the detection threshold.
        self._target_found_event = threading.Event()

        # Navigation thread handle (used in active state).
        self._nav_thread: threading.Thread | None = None

    # ------------------------------------------------------------------
    # Lifecycle callbacks
    # ------------------------------------------------------------------

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """
        INACTIVE state setup:
          1. Instantiate FindTable with a found-callback wired to our event.
          2. Start a dedicated executor thread for the sub-node.
          3. Start the image subscriber and spinning search immediately so
             the robot is already building a QR registry before activation.
        """
        self.get_logger().info(f"[{state.label}] → configuring")

        try:
            self._find_table = FindTable(
                target_qr_data=TARGET_QR,
                on_qr_found_callback=self._on_qr_found,
            )

            # Run FindTable on its own executor so its subscriptions and
            # timers are serviced independently of the lifecycle node.
            self._executor = MultiThreadedExecutor()
            self._executor.add_node(self._find_table)
            self._executor_thread = threading.Thread(
                target=self._executor.spin, daemon=True
            )
            self._executor_thread.start()

            # Begin scanning immediately — robot spins and records all QR codes.
            scan_thread = threading.Thread(
                target=self._find_table.start_scanning, daemon=True
            )
            scan_thread.start()

        except Exception as exc:
            self.get_logger().error(f"on_configure failed: {exc}")
            return TransitionCallbackReturn.ERROR

        self.get_logger().info("Configuration complete — scanning for QR codes")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """
        ACTIVE state:
          • If the target QR is already in the registry, navigate now.
          • Otherwise keep spinning; _on_qr_found() triggers navigation
            as soon as the target appears.
        Navigation is launched in a daemon thread so this callback returns
        promptly (lifecycle transitions must not block).
        """
        self.get_logger().info(f"[{state.label}] → activating")

        if self._find_table is None:
            self.get_logger().error("FindTable not initialised — did configure succeed?")
            return TransitionCallbackReturn.ERROR

        self._nav_thread = threading.Thread(
            target=self._navigate_when_ready, daemon=True
        )
        self._nav_thread.start()

        self.get_logger().info("Active — will navigate once target QR is confirmed")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """
        Return to INACTIVE:
          • Stop any ongoing navigation.
          • Clear the found event so re-activation works correctly.
          • Passive scanning continues so the registry stays fresh.
        """
        self.get_logger().info(f"[{state.label}] → deactivating")

        if self._find_table:
            self._find_table.nav2.stop()
            self._target_found_event.clear()

        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{state.label}] → cleaning up")
        self._teardown()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f"[{state.label}] → shutting down")
        self._teardown()
        return TransitionCallbackReturn.SUCCESS

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _on_qr_found(self, qr_data: str, bbox):
        """
        Called by FindTable (on the executor thread) whenever a QR code
        crosses the detection threshold.  All QR codes are stored in
        FindTable's registry; we only signal navigation for the target.
        """
        self.get_logger().info(f"QR registered: '{qr_data}'")
        if qr_data == TARGET_QR:
            self.get_logger().info(
                f"Target QR confirmed: '{qr_data}' — signalling navigation"
            )
            self._target_found_event.set()

    def _navigate_when_ready(self):
        """
        Blocks until the target QR is confirmed, then navigates.
        Runs in a daemon thread so on_activate returns immediately.
        """
        self.get_logger().info("Navigation thread: waiting for target QR…")
        self._target_found_event.wait()

        if self._find_table is None:
            return

        self.get_logger().info("Navigation thread: target QR found — navigating")
        bbox = self._find_table.get_qr_bbox(TARGET_QR)
        if bbox is not None:
            self._find_table.nav2.stop()      # stop spinning first
            self._find_table.go_to_qr(bbox)  # delegate pose estimation + goal
        else:
            self.get_logger().error("QR registry entry missing — cannot navigate")

    def _teardown(self):
        """Cleanly shut down the sub-node and its executor."""
        if self._find_table:
            self._find_table.stop_scanning()
            self._find_table.nav2.stop()
            self._find_table.destroy_node()
            self._find_table = None

        if self._executor:
            self._executor.shutdown()
            self._executor = None


def main(args=None) -> None:
    rclpy.init(args=args)
    lifecycle_node = RoboWaiter()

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
