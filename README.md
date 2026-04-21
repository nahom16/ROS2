# Restaurant Order Fulfillment Robot

A ROS 2 system for autonomous restaurant order fulfillment using a TurtleBot4 and a robot arm. The system takes customer orders, assembles them using computer vision and a manipulator arm, delivers them via the TurtleBot to the correct table using QR code navigation, and returns home after delivery confirmation.

## System Overview

The system operates as a pipelined state machine with three main stages:

1. **Ordering** — A custom action server receives and queues customer orders while confirming them back to the user.
2. **Making Order** — The robot arm uses OpenCV to identify numbered parts, picks them with MoveIt2, and places them on the TurtleBot (positioned via Nav2).
3. **Delivering Order** — The TurtleBot navigates to the correct table by detecting QR codes with OpenCV, delivers the order, waits for a finish signal, and returns to the arm station.

## Repository Structure

```
├── robot_restaurant/          # Main demo package — state machine, order management
│   ├── robot_restaurant/
│   │   ├── state_machine.py
│   │   ├── order_action_server.py
│   │   └── order_action_client.py
│   ├── package.xml
│   └── setup.py
├── restaurant_perception/     # Reusable perception package — QR detection, part finding
│   ├── restaurant_perception/
│   │   ├── qr_detector.py
│   │   ├── part_finder.py
│   │   └── hand_gesture_detector.py
│   ├── package.xml
│   └── setup.py
├── restaurant_manipulation/   # Reusable manipulation package — grab and place behaviors
│   ├── restaurant_manipulation/
│   │   ├── grab_part.py
│   │   └── place_part.py
│   ├── package.xml
│   └── setup.py
├── restaurant_navigation/     # Reusable navigation package — table finding, positioning
│   ├── restaurant_navigation/
│   │   ├── find_correct_position.py
│   │   └── find_table.py
│   ├── package.xml
│   └── setup.py
└── README.md
```

## External Tools and Dependencies

| Tool | Purpose |
|------|---------|
| [Nav2](https://docs.nav2.org/) | Autonomous navigation for TurtleBot positioning and table delivery |
| [MoveIt2](https://moveit.picknik.ai/) | Motion planning and control for the robot arm |
| [OpenCV](https://opencv.org/) | Computer vision for QR code detection, part identification, and hand gesture recognition |
| [pyzbar](https://github.com/NaturalHistoryMuseum/pyzbar) | QR code decoding from camera images |
| [TF2](https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Tf2.html) | Coordinate frame transforms between camera, arm, and TurtleBot |
| [voice_bot](https://github.com/Secret-Ambush/voice_bot) | Voice-based delivery completion detection |

## Submissions 
### Nav2 (Nahom Tsegaye): 5b448639e7a1a7596987800deab6a6cb20e3f3c2
