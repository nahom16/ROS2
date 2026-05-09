# ROFR — Restaurant Order Fulfillment Robot

A ROS 2 system for autonomous restaurant order fulfillment using a UR3e robot arm and a Kobuiki TurtleBot. The system takes customer orders through a web UI, throws them into a basket using the robot arm with a rod end-effector, delivers them via the TurtleBot to the correct table using ARUCO pose estimation, and returns home after delivery.

## ROS Class Components
- Moveit! code falls within the robo_chef folder. [robo_chef](./robo_chef/robo_chef/grab_part_inital.py)
- Nav2 code falls within the aruco_detector and within the state machine file. In addition the launch files for nav2 exist within the robo_waiter folder. [nav2 code](./aruco_detector/aruco_detector/aruco_navigator_node.py)
- Perception code fall within the aruco_detector folder in the aruco_detector node. OpenCV must be above version 4.6! (Not true for turtle-one) [aruco_detector code](./aruco_detector/aruco_detector/aruco_detector_node.py)
- Advanced Custom Component is the aruco_navigator node using TF2 to take in the ARUCO poses captures from the turtlebot and transform them into global poses that are saved. In addition we have a ROS connected website node which can take orders from anyone on the local network. [aruco_navigator code](./aruco_detector/aruco_detector/aruco_navigator_node.py) [website code](./robo_chef/robo_chef/order_server.py)
- Handwritten Node is the state_machine within robo_chef [state machine](./robo_chef/robo_chef/state_machine.py)

## System Overview

The system operates as a pipelined state machine with three main stages:

1. **Ordering** — A customer selects items and a table number from a web UI. The order is sent to a Flask-based ROS 2 bridge node, which publishes it to the state machine.
2. **Making Order** — The robot arm moves to each item's position, hooks it, lifts it, and drops it into the basket on the TurtleBot. Uses MoveIt2 for motion planning via the MoveGroup action interface.
3. **Delivering Order** — The TurtleBot navigates to the correct table by detecting and storing the poses of any found ARUCO codes with OpenCV, delivers the order, waits for a finish signal, and returns to the arm station. When idle the turtlebot will roams through the space looking for ARUCO codes to store in its database.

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
                            grab_part.py      aruco_navigator.py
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
| **aruco_navigator** | `aruco_navigator.py` | Subscribes to `/aruco/navigate_to_id`. Uses ARUCO pose estimation and Nav2 to navigate the TurtleBot to the correct table. |

## ROS 2 Topics

| Topic | Type | Publisher | Subscriber | Description |
|-------|------|-----------|------------|-------------|
| `/aruco/ids` | 'std_msgs/Int32' | aruco_detector | aruco_navigation | detected ids associated with the pose topic |
| `/aruco/known_markers` | visualization_msgs/msg/MarkerArray | aruco_navigation | Debug | View all of the saved markers |
| `/aruco/navigate_to_id` | `std_msgs/Int32` | aruco_navigation | state_machine | Motion planning action |
| `/aruco/poses` | `aruco_detector` | aruco_detection | aruco_navigation | detected poses associated with the ids topic|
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
- **Depth Camera** for Nav2 map localization and searching for ARUCO ids

## How to build
All of the code used is self contained within this repository so you should be able to run. Note that aruco_detector must also be built within the turtlebot.
```bash
colcon build --packages-select robo_waiter robo_chef aruco_detector
```
## How to Run

### Step 1 — Start the UR3e

Turn on the UR3e and validate the IP address matches the current config. Then add the External Control program (found in Program->URCaps->External Control). After adding the program press play on the teach pendant and click External Control program.

### Step 2 — Start the Kobuki

ssh into the kobuki computer (currently only working on baymax). Then paste the following to start the turtlebot. Note that the turtlebot should make a sound once connected.
```bash
source ~/kobuki_ws/install/setup.bash
ros2 launch nahom_turtlebot_bringup.launch.py
```
Additionally, extra steps are needed to connect the Kobuki to the computer. On the computer the system is being launched from please run the following.
```bash
ssh -L 9090:localhost:9090 <kobuki_comp>@<kobuki_ipaddr>
```

### Step 3 — Start the application nodes

```bash
ros2 launch system.launch.py
```

### Step 4 — Open the web UI

Open `order_ui.html` in a browser, or navigate to `http://<host_computer_ip>:5000`.

Select items, choose a table, and click "Place Order".

### Quick test (without UI)

```bash
ros2 topic pub --once /new_order std_msgs/msg/String "{data: '1, 3, table 2'}"
```
