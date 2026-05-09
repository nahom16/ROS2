#!/usr/bin/env python3
"""
Joint State Recorder  –  ROS 2 (Kilted)
-----------------------------------------
Subscribes to /joint_states, displays current values, and lets you
record named positions by pressing keys on the keyboard.

Usage:
  ros2 run <your_pkg> joint_state_recorder
  # or just:
  python3 joint_state_recorder.py

Controls:
  SPACE  – capture the current joint state into the active slot (auto-advances)
  n      – next slot
  p      – previous slot
  u      – undo / clear the active slot
  q      – quit and print the final Python snippet
"""

import sys
import threading
import termios
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# ──────────────────────────────────────────────────────────────────────────────
# Configuration – edit this to define what you want to record
# ──────────────────────────────────────────────────────────────────────────────

JOINT_NAMES = [
    "elbow_joint",
    "shoulder_lift_joint",
    "shoulder_pan_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Each entry is  (variable_name, number_of_items)
# Items are numbered 1 … n; single-value entries use n=1.
RECORDING_PLAN = [
    ("ITEM_POSITIONS", 3),
    ("ITEM_HOOK",      3),
    ("ITEM_LIFT",      3),
    ("ITEM_DROP",      3),
    ("DROP_OFF",       1),
    ("IDLE_STATE",     1),
]

# ──────────────────────────────────────────────────────────────────────────────

HEADER = """\
# ====================================================================
#  Item positions
#  Joint order: [{joints}]
# ====================================================================
""".format(joints=", ".join(j.replace("_joint", "") for j in JOINT_NAMES))


# ── helpers ───────────────────────────────────────────────────────────────────

def fmt_values(values):
    return "[" + ", ".join(repr(v) for v in values) + "]"


def fmt_dict(name, data):
    lines = [f"{name} = {{"]
    for k in sorted(data):
        lines.append(f"    {k}: {fmt_values(data[k])},")
    lines.append("}")
    return "\n".join(lines)


def fmt_single(name, values):
    inner = ", ".join(repr(v) for v in values)
    line = f"{name} = [{inner}]"
    if len(line) <= 88:
        return line
    joined = ",\n            ".join(repr(v) for v in values)
    return f"{name} = [{joined}]"


# ── recording state ───────────────────────────────────────────────────────────

class Slot:
    def __init__(self, var_name, item_count):
        self.var_name = var_name
        self.item_count = item_count
        self.is_dict = item_count > 1
        self.data: dict[int, list[float]] = {}

    @property
    def done(self):
        return len(self.data) == self.item_count

    def record(self, item_key, values):
        self.data[item_key] = list(values)

    def undo(self, item_key):
        self.data.pop(item_key, None)

    def render(self):
        if self.is_dict:
            return fmt_dict(self.var_name, self.data)
        vals = self.data.get(1)
        if vals is None:
            return f"{self.var_name} = <not recorded>"
        return fmt_single(self.var_name, vals)


# ── ROS 2 node ────────────────────────────────────────────────────────────────

class JointStateRecorderNode(Node):
    def __init__(self):
        super().__init__("joint_state_recorder")
        self._lock = threading.Lock()
        self._current: list[float] | None = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_cb,
            10,
        )
        self.get_logger().info("Subscribed to /joint_states")

    def _joint_cb(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        try:
            values = [name_to_pos[j] for j in JOINT_NAMES]
        except KeyError:
            return  # joints not all present yet
        with self._lock:
            self._current = values

    def get_current(self) -> list[float] | None:
        with self._lock:
            return list(self._current) if self._current else None


# ── UI / keyboard logic ───────────────────────────────────────────────────────

class Recorder:
    def __init__(self, node: JointStateRecorderNode):
        self._node = node

        self._slots: list[Slot] = []
        self._steps: list[tuple[Slot, int]] = []
        for var_name, count in RECORDING_PLAN:
            s = Slot(var_name, count)
            self._slots.append(s)
            if count == 1:
                self._steps.append((s, 1))
            else:
                for i in range(1, count + 1):
                    self._steps.append((s, i))

        self._step_idx = 0

    def _print_status(self):
        slot, item_key = self._steps[self._step_idx]
        label = slot.var_name if slot.item_count == 1 else f"{slot.var_name}[{item_key}]"
        total = len(self._steps)
        done_count = sum(1 for s, k in self._steps if k in s.data)
        cur = self._node.get_current()

        print("\033[2J\033[H", end="")  # clear screen
        print("=" * 62)
        print(f"  Joint State Recorder  –  step {self._step_idx + 1}/{total}  ({done_count} recorded)")
        print("=" * 62)
        print(f"  Recording  →  {label}")
        already = slot.data.get(item_key)
        if already:
            print(f"  Status     : RECORDED  {fmt_values(already)}")
        else:
            print("  Status     : pending")
        print("-" * 62)
        if cur:
            print("  Live joints:")
            for name, val in zip(JOINT_NAMES, cur):
                print(f"    {name:<22} {val: .6f}")
        else:
            print("  Waiting for /joint_states …")
        print("-" * 62)
        print("  SPACE=capture  n=next  p=prev  u=undo  q=quit")
        print("=" * 62)

    def run(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            while rclpy.ok():
                self._print_status()
                ch = sys.stdin.read(1)

                if ch == " ":
                    cur = self._node.get_current()
                    if cur is None:
                        continue
                    slot, item_key = self._steps[self._step_idx]
                    slot.record(item_key, cur)
                    if self._step_idx < len(self._steps) - 1:
                        self._step_idx += 1

                elif ch in ("n", "N"):
                    if self._step_idx < len(self._steps) - 1:
                        self._step_idx += 1

                elif ch in ("p", "P"):
                    if self._step_idx > 0:
                        self._step_idx -= 1

                elif ch in ("u", "U"):
                    slot, item_key = self._steps[self._step_idx]
                    slot.undo(item_key)

                elif ch in ("q", "Q", "\x03"):  # q or Ctrl-C
                    break

        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        self._print_output()

    def _print_output(self):
        print("\n")
        print(HEADER)
        for slot in self._slots:
            print(slot.render())
            print()
        jn_lines = "[\n" + "".join(f'    "{j}",\n' for j in JOINT_NAMES) + "]"
        print(f"JOINT_NAMES = {jn_lines}")


# ──────────────────────────────────────────────────────────────────────────────

def main():
    rclpy.init()
    node = JointStateRecorderNode()

    # Spin the node in a background thread so callbacks fire while
    # the main thread blocks on keyboard input.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    recorder = Recorder(node)
    try:
        recorder.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()



