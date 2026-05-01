#!/usr/bin/env python3
"""
lifecycle_test_node.py
======================

An interactive keyboard-driven test node for the robo_waiter lifecycle node.

Controls
────────
  c  →  configure       (unconfigured → inactive)
  a  →  activate        (inactive     → active)
  d  →  deactivate      (active       → inactive)
  s  →  shutdown        (any          → finalized)
  q  →  query state     (prints current lifecycle state)
  p  →  print QR map    (asks robo_waiter's FindTable for known QR codes)
  n  →  navigate now    (force a navigate_to_target call immediately)
  x  →  exit this node

Usage
─────
  ros2 run <your_pkg> lifecycle_test_node

  Then, in a separate terminal, launch robo_waiter:
  ros2 run <your_pkg> robo_waiter

  The test node sends lifecycle service calls to /robo_waiter.
"""

import sys
import threading

import rclpy
from lifecycle_msgs.msg import State as LCState
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition
from rclpy.node import Node


# ── Lifecycle transition IDs (from lifecycle_msgs/Transition) ─────────────────
TRANSITION_CONFIGURE   = Transition.TRANSITION_CONFIGURE        # 1
TRANSITION_ACTIVATE    = Transition.TRANSITION_ACTIVATE          # 3
TRANSITION_DEACTIVATE  = Transition.TRANSITION_DEACTIVATE        # 4
TRANSITION_CLEANUP     = Transition.TRANSITION_CLEANUP           # 7
TRANSITION_SHUTDOWN    = Transition.TRANSITION_UNCONFIGURED_SHUTDOWN  # 8 (from any primary)

# Map primary-state IDs to human-readable labels
STATE_LABELS = {
    LCState.PRIMARY_STATE_UNKNOWN:       "unknown",
    LCState.PRIMARY_STATE_UNCONFIGURED:  "unconfigured",
    LCState.PRIMARY_STATE_INACTIVE:      "inactive",
    LCState.PRIMARY_STATE_ACTIVE:        "active",
    LCState.PRIMARY_STATE_FINALIZED:     "finalized",
}

# The managed node's fully-qualified name (used to build service names)
MANAGED_NODE = "robo_waiter"

HELP_TEXT = """
╔══════════════════════════════════════════════════╗
║         robo_waiter  Lifecycle  Test  Node       ║
╠══════════════════════════════════════════════════╣
║  c  →  configure   (unconfigured → inactive)     ║
║  a  →  activate    (inactive     → active)       ║
║  d  →  deactivate  (active       → inactive)     ║
║  s  →  shutdown    (any state    → finalized)    ║
║  q  →  query current lifecycle state             ║
║  x  →  exit this test node                       ║
╚══════════════════════════════════════════════════╝
"""


class LifecycleTestNode(Node):
    """
    Sends lifecycle transition requests to robo_waiter via service calls.

    A background thread reads single keypresses and dispatches the
    appropriate service call without blocking the ROS executor.
    """

    def __init__(self):
        super().__init__("lifecycle_test_node")

        # ── service clients ────────────────────────────────────────────────
        self._change_state_client = self.create_client(
            ChangeState,
            f"/{MANAGED_NODE}/change_state",
        )
        self._get_state_client = self.create_client(
            GetState,
            f"/{MANAGED_NODE}/get_state",
        )

        # ── keyboard thread ────────────────────────────────────────────────
        self._running = True
        self._kbd_thread = threading.Thread(
            target=self._keyboard_loop, daemon=True
        )
        self._kbd_thread.start()

        self.get_logger().info("LifecycleTestNode started")
        print(HELP_TEXT)

    # ── internal helpers ──────────────────────────────────────────────────────

    def _wait_for_services(self, timeout: float = 5.0) -> bool:
        """Return True if both services are available within timeout."""
        ok = (
            self._change_state_client.wait_for_service(timeout_sec=timeout)
            and self._get_state_client.wait_for_service(timeout_sec=timeout)
        )
        if not ok:
            self.get_logger().error(
                f'"{MANAGED_NODE}" lifecycle services not available — '
                "is robo_waiter running?"
            )
        return ok

    def _send_transition(self, transition_id: int, label: str):
        """Call /robo_waiter/change_state with the given transition ID."""
        if not self._wait_for_services():
            return

        req = ChangeState.Request()
        req.transition.id = transition_id

        self.get_logger().info(f"Requesting transition: {label} (id={transition_id})")

        future = self._change_state_client.call_async(req)
        future.add_done_callback(
            lambda f: self._on_change_state_done(f, label)
        )

    def _on_change_state_done(self, future, label: str):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f"Transition '{label}' call failed: {exc}")
            return

        if result.success:
            self.get_logger().info(f"✓ Transition '{label}' succeeded")
        else:
            self.get_logger().warn(f"✗ Transition '{label}' was rejected by the node")

    def _query_state(self):
        """Call /robo_waiter/get_state and log the result."""
        if not self._wait_for_services():
            return

        future = self._get_state_client.call_async(GetState.Request())
        future.add_done_callback(self._on_get_state_done)

    def _on_get_state_done(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f"get_state call failed: {exc}")
            return

        state_id = result.current_state.id
        label = STATE_LABELS.get(state_id, f"id={state_id}")
        self.get_logger().info(f"robo_waiter current state: [{state_id}] {label}")
        print(f"\n  >>> robo_waiter state: {label}\n")

    # ── keyboard loop ─────────────────────────────────────────────────────────

    def _read_char(self) -> str:
        """
        Read a single character from stdin without requiring Enter.
        Works on Linux / macOS. On Windows, swap for msvcrt.getwch().
        """
        import tty
        import termios

        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return ch

    def _keyboard_loop(self):
        """
        Blocking loop that reads keypresses and dispatches actions.
        Runs in a daemon thread so it doesn't block the ROS executor.
        """
        print("Press a key (c/a/d/s/q/x)…\n")

        while self._running:
            try:
                key = self._read_char().lower()
            except Exception:
                # stdin closed or terminal lost — exit gracefully
                break

            if key == "c":
                print("[KEY] configure")
                self._send_transition(TRANSITION_CONFIGURE, "configure")

            elif key == "a":
                print("[KEY] activate")
                self._send_transition(TRANSITION_ACTIVATE, "activate")

            elif key == "d":
                print("[KEY] deactivate")
                self._send_transition(TRANSITION_DEACTIVATE, "deactivate")

            elif key == "s":
                print("[KEY] shutdown")
                # Pick the right shutdown transition based on current state
                self._query_state()         # log it first
                self._send_transition(
                    Transition.TRANSITION_ACTIVE_SHUTDOWN, "shutdown (from active)"
                )

            elif key == "q":
                print("[KEY] query state")
                self._query_state()

            elif key == "x":
                print("[KEY] exit")
                self._running = False
                rclpy.shutdown()
                break

            elif key == "\x03":   # Ctrl-C
                self._running = False
                rclpy.shutdown()
                break

            else:
                print(f"[KEY] unknown key '{key}' — press c/a/d/s/q/x")

    def destroy_node(self):
        self._running = False
        super().destroy_node()


# ── entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = LifecycleTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
