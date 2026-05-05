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

## Coordinate Frames and TF2 Setup

This project depends heavily on TF2 because the camera, QR code, and UR3e arm all use different coordinate frames.

The important frames are:

| Frame | Meaning |
|------|---------|
| `base_link` | The UR3e arm base frame. This is the main planning frame used by MoveIt. |
| `tool0` | The UR3e end-effector frame used by MoveIt. The hook may be physically offset from this frame. |
| `camera_optical_frame` | The camera coordinate frame used by the QR detector. |
| `turtlebot_qr` | The QR code frame published by the QR detector. This represents the TurtleBot drop-off target. |

The arm code in `grab_part.py` asks TF2 for:

```bash
base_link -> turtlebot_qr
```

This means the arm needs to know where the QR code is relative to the UR3e base. The camera only detects the QR code relative to the camera, so we must publish a static transform between the UR3e base and the camera.

The expected TF chain is:

```text
base_link
  └── camera_optical_frame
        └── turtlebot_qr
```

If this chain is missing or wrong, the arm will not move to the QR code correctly.

### Check the TF tree

Run:

```bash
ros2 run tf2_tools view_frames
```

This creates a PDF showing the TF tree. Make sure `base_link`, `camera_optical_frame`, and `turtlebot_qr` are all connected.

You can also check individual transforms:

```bash
ros2 run tf2_ros tf2_echo base_link tool0
ros2 run tf2_ros tf2_echo camera_optical_frame turtlebot_qr
ros2 run tf2_ros tf2_echo base_link turtlebot_qr
```

The most important one is:

```bash
ros2 run tf2_ros tf2_echo base_link turtlebot_qr
```

If this fails, the arm does not know where the QR code is.

If it works but the translation values are wrong, the static camera transform needs to be recalibrated.

### Static camera transform

For testing, publish the camera pose relative to the arm with:

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.184 \
  --y 0.302 \
  --z 0.706 \
  --roll 3.14159 \
  --pitch 0.0 \
  --yaw 0.0 \
  --frame-id base_link \
  --child-frame-id camera_optical_frame
```

These values came from manual calibration and should be updated if the camera or robot moves.

The values mean:

| Parameter | Meaning |
|----------|---------|
| `--x` | Camera position in meters along `base_link` X |
| `--y` | Camera position in meters along `base_link` Y |
| `--z` | Camera position in meters along `base_link` Z |
| `--roll` | Camera rotation about X, in radians |
| `--pitch` | Camera rotation about Y, in radians |
| `--yaw` | Camera rotation about Z, in radians |

For an overhead camera looking down, `roll = 3.14159` is a useful starting point, but the translation and yaw must be verified experimentally.

### Manual TF calibration process

1. Place the QR code at a known measured location relative to `base_link`.
2. Run:

```bash
ros2 run tf2_ros tf2_echo base_link turtlebot_qr
```

3. Compare the reported translation to the measured location.
4. Adjust the static transform values until the reported position is close to the real QR position.
5. Move the QR to a second known point and test again.
6. Move the QR forward by a known amount. The TF `x` value should change by the same amount.
7. Move the QR left by a known amount. The TF `y` value should change by the same amount.

Example calibration check:

```text
Measured QR position:
x = 0.20 m
y = 0.23 m
z = -0.20 m

TF output:
Translation: [0.200, 0.230, -0.197]
```

This is a good result because it is within a few millimeters at that point.

A second test point was:

```text
Measured QR position:
x = 0.37 m
y = 0.23 m
z = -0.20 m

TF output:
Translation: [0.333, 0.214, -0.192]
```

This shows the transform is close but still underestimates forward motion by a few centimeters. For precise placement, more calibration points or a homography-based calibration should be used.

### Important safety note

Do not command the real UR3e to move to the QR until this command gives reasonable values:

```bash
ros2 run tf2_ros tf2_echo base_link turtlebot_qr
```

Also, `grab_part.py` should not move directly to the QR plane. Use a positive Z offset so the arm approaches above the QR code:

```python
APPROACH_OFFSET_XYZ = (0.0, 0.0, 0.15)
```

This makes the arm target 15 cm above the QR instead of trying to move directly into the TurtleBot or table.


## Camera Calibration and QR Detection

The Logitech BRIO camera publishes images on `/image_raw` and camera intrinsics on `/camera_info`.

The QR detector needs valid camera intrinsics so OpenCV can estimate the QR code pose. If `/camera_info` contains all zeros, QR depth estimates will be wrong.

### Launch the USB camera with calibration

The camera was calibrated at `640x480`, so it should be launched at the same resolution:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -r __node:=usb_cam \
  -p video_device:=/dev/video0 \
  -p pixel_format:=mjpeg2rgb \
  -p image_width:=640 \
  -p image_height:=480 \
  -p camera_info_url:=file://$HOME/.ros/camera_info/usb_cam.yaml
```

Check that calibration loaded:

```bash
ros2 topic echo /camera_info --once
```

The `k` field should contain nonzero values, for example:

```text
k:
- 509.2
- 0.0
- 317.1
- 0.0
- 508.7
- 238.6
- 0.0
- 0.0
- 1.0
```

If `k` is all zeros, the calibration file did not load.

### Camera YAML notes

The camera calibration YAML should be located at:

```bash
$HOME/.ros/camera_info/usb_cam.yaml
```

Make sure the YAML has:

```yaml
camera_name: usb_cam
image_width: 640
image_height: 480
```

The `camera_name` must match the node name used when launching `usb_cam`.

### QR detector

The QR detector publishes the QR frame:

```text
camera_optical_frame -> turtlebot_qr
```

Make sure the physical QR size is correct in the detector parameters. For example, if the QR code is 8 cm wide:

```bash
ros2 run robo_chef qr_detector --ros-args -p qr_size:=0.08
```

The QR size should be measured in meters using the actual visible QR square, not the full sheet of paper.

Check QR detection with:

```bash
ros2 run tf2_ros tf2_echo camera_optical_frame turtlebot_qr
```

If this does not work, the QR detector is not publishing the QR frame.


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

## Safe QR Drop-off Test Procedure

Before running the full restaurant order pipeline, test the QR drop-off alone.

### 1. Start the UR3e driver

For mock hardware / RViz testing:

```bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur3e \
  robot_ip:=192.168.0.10 \
  use_mock_hardware:=true \
  launch_rviz:=false
```

For the real UR3e:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur3e \
  robot_ip:=<ROBOT_IP> \
  kinematics_params:=$HOME/my_robot_calibration.yaml \
  launch_rviz:=false
```

Then press Play on the teach pendant to start the External Control program.

### 2. Start MoveIt2

```bash
ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur3e \
  launch_rviz:=true
```

Check that MoveIt is running:

```bash
ros2 action list | grep move
```

You should see:

```text
/move_action
```

### 3. Start the camera

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -r __node:=usb_cam \
  -p video_device:=/dev/video0 \
  -p pixel_format:=mjpeg2rgb \
  -p image_width:=640 \
  -p image_height:=480 \
  -p camera_info_url:=file://$HOME/.ros/camera_info/usb_cam.yaml
```

### 4. Start the static transform

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.184 \
  --y 0.302 \
  --z 0.706 \
  --roll 3.14159 \
  --pitch 0.0 \
  --yaw 0.0 \
  --frame-id base_link \
  --child-frame-id camera_optical_frame
```

Leave this terminal running.

### 5. Start the QR detector

```bash
ros2 run robo_chef qr_detector --ros-args -p qr_size:=0.08
```

Adjust `qr_size` if your QR code is not 8 cm wide.

### 6. Verify TF before moving the arm

```bash
ros2 run tf2_ros tf2_echo base_link turtlebot_qr
```

Only continue if the translation values match the QR's real measured position.

### 7. Test the arm carefully

For the first real test:

- Use `APPROACH_OFFSET_XYZ = (0.0, 0.0, 0.15)`
- Use low speed and acceleration scaling, such as `0.03`
- Keep a hand near the emergency stop
- Test only the QR approach motion first
- Do not run the full order sequence until the QR approach works reliably

After the arm moves, check where MoveIt placed the end effector:

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```

Compare this to the target approach pose printed by `grab_part.py`.

If `tool0` reaches the commanded pose but the physical hook is not above the QR, then the hook is offset from `tool0`. In that case, define a `hook_tip` frame or add a manual offset.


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
- The camera-to-arm static transform is manually calibrated. If the camera, arm base, or table setup moves, recalibrate `base_link -> camera_optical_frame`
- The current QR calibration is close but not perfect across the full workspace. Test multiple QR positions before trusting the real arm
- `grab_part.py` currently moves `tool0`, not necessarily the physical hook tip. If the hook is offset from `tool0`, add a `hook_tip` frame or compensate with an offset
- The QR drop-off should use a positive Z approach offset, such as `APPROACH_OFFSET_XYZ = (0.0, 0.0, 0.15)`, before testing on real hardware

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