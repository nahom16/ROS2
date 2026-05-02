# roboChef — Restaurant Order Fulfillment Robot

A ROS 2 system for autonomous restaurant order fulfillment using a UR3e robot arm and a TurtleBot4. The system takes customer orders through a web UI, assembles them using the robot arm with a hook end-effector, delivers them via the TurtleBot to the correct table using QR code navigation, and returns home after delivery.

## System Overview

The system operates as a pipelined state machine with three main stages:

1. **Ordering** — A customer selects items and a table number from a web UI. The order is sent to a Flask-based ROS 2 bridge node, which publishes it to the state machine.
2. **Making Order** — The robot arm moves to each item's position, hooks it, lifts it, and places it at the drop-off point on the TurtleBot. Uses MoveIt2 for motion planning via the MoveGroup action interface.
3. **Delivering Order** — The TurtleBot navigates to the correct table by detecting QR codes with OpenCV, delivers the order, waits for a finish signal, and returns to the arm station.

## Architecture

```
Web UI (browser)
    |
    | POST /order
    v
order_server.py  ---(/new_order)--->  state_machine.py
                                          |
                              (/make_order)   (/deliver_order)
                                  |                 |
                                  v                 v
                            grab_part.py      find_table.py
                                  |                 |
                          (/move_action)     (Nav2 /navigate_to_pose)
                                  |                 |
                                  v                 v
                              MoveIt2            Nav2
                                  |                 |
                                  v                 v
                              UR3e Arm          TurtleBot4
```

## Node Descriptions

| Node | File | Purpose |
|------|------|---------|
| **order_server** | `order_server.py` | Flask web server (port 5000) that bridges the web UI to ROS 2. Receives HTTP POST orders and publishes to `/new_order`. Serves robot state via GET `/status`. |
| **state_machine** | `state_machine.py` | Central coordinator. Cycles through IDLE → MAKING → DELIVERING. Publishes orders to `/make_order` and `/deliver_order`, listens for `/make_done` and `/deliver_done`. |
| **grab_part** | `grab_part.py` | Subscribes to `/make_order`. For each item, moves the arm through: item position → hook → lift → drop-off → release. Publishes to `/make_done` when all items are placed. |
| **find_table** | `findTable.py` | Subscribes to `/deliver_order`. Uses QR code detection and Nav2 to navigate the TurtleBot to the correct table. Publishes to `/deliver_done` when complete. |

## ROS 2 Topics

| Topic | Type | Publisher | Subscriber | Description |
|-------|------|-----------|------------|-------------|
| `/new_order` | `std_msgs/String` | order_server | state_machine | New order string, e.g. `"1, 3, table 2"` |
| `/make_order` | `std_msgs/String` | state_machine | grab_part | Order to assemble |
| `/make_done` | `std_msgs/String` | grab_part | state_machine | Signal that arm is done |
| `/deliver_order` | `std_msgs/String` | state_machine | find_table | Order to deliver |
| `/deliver_done` | `std_msgs/String` | find_table | state_machine | Signal that delivery is done |
| `/robot_state` | `std_msgs/String` | state_machine | order_server | Current state: IDLE, MAKING, or DELIVERING |
| `/move_action` | `MoveGroup` | grab_part | MoveIt2 | Motion planning action |

## Hardware

- **UR3e robot arm** with hook end-effector for picking items
- **TurtleBot4** for table delivery via Nav2
- **Logitech BRIO camera** (`/dev/video0`) for QR code detection

## Dependencies

- ROS 2 Kilted Kaiju (Ubuntu 24.04)
- MoveIt2 (`ros-kilted-moveit`, `ros-kilted-ur-moveit-config`)
- UR Robot Driver (`ros-kilted-ur-robot-driver`)
- Nav2 (for TurtleBot navigation)
- OpenCV + pyzbar (for QR code detection)
- Flask (`pip install flask --break-system-packages`)

## How to Run

### Step 1 — Start the UR3e driver

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch ur_robot_driver ur_control.launch.py \
    ur_type:=ur3e \
    robot_ip:=<ROBOT_IP> \
    kinematics_params:=$HOME/my_robot_calibration.yaml \
    launch_rviz:=false
```

Then press Play on the teach pendant to start the External Control program.

### Step 2 — Start MoveIt2

```bash
ros2 launch ur_moveit_config ur_moveit.launch.py \
    ur_type:=ur3e \
    launch_rviz:=true
```

### Step 3 — Start the application nodes

```bash
python3 grab_part.py
python3 state_machine.py
python3 order_server.py
```

### Step 4 — Open the web UI

Open `order_ui.html` in a browser, or navigate to `http://<ROBOT_IP>:5000`.

Select items, choose a table, and click "Place Order".

### Quick test (without UI)

```bash
ros2 topic pub --once /new_order std_msgs/msg/String "{data: '1, 3, table 2'}"
```

## Hook Motion Sequence

For each item, the arm follows this path:

1. **Item position** — move level with the item
2. **Hook** — move the hook into the item
3. **Lift** — raise the item
4. **Drop-off** — carry to the TurtleBot
5. **Release** — lower to release the item

Joint positions for each step are defined in `grab_part.py` as `ITEM_POSITIONS`, `ITEM_HOOK`, `ITEM_LIFT`, and `ITEM_DROP` dictionaries.

## Known Issues

- The launch file for combining the UR driver and MoveIt2 has a URDF resolution conflict — run them in separate terminals for now
- Item 2 and Item 3 hook/lift/drop positions are placeholder values (copied from Item 1) — record real positions on the robot
- `roboChef` package name causes colcon warnings (should be `robo_chef` per ROS 2 conventions)

## Repository Structure

```
├── roboChef/
│   ├── __init__.py
│   ├── state_machine.py       # Central state machine
│   ├── grab_part.py           # Arm control node
│   ├── order_server.py        # Web UI bridge node
│   ├── order.py               # Order data class
│   ├── findTable.py           # TurtleBot navigation node
│   └── turtleBot/
│       └── Nav2.py            # Nav2 action client wrapper
├── launch/
│   └── robo_chef_bringup.launch.py
├── test/
├── setup.py
├── setup.cfg
├── package.xml
└── README.md
```
