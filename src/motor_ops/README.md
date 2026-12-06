# ⚙️ motor_ops — Unified Motor Driver Interface Package

ROS 2 package interfacing with physical STS smart servos over serial communication using **STServo SDK**. Reads encoder ticks and publishes them for wheel odometry while executing drive velocity commands.

---

## 📁 Package Structure & Flow

```text
motor_ops/
├── launch/
│   └── motor_controller_launch.py # 🚀 Unified launch file with configurable port, baudrate, drive mode
├── motor_ops/
│   ├── __init__.py
│   ├── motor_node.py              # 🧠 Unified Motor Driver Node (GroupSyncRead/Write, heartbeats, tick overflow)
│   └── STservo_sdk/               # 📦 ST Servo Serial Communication Protocol Library
│       ├── __init__.py
│       ├── group_sync_read.py     # Batch position/speed query handler
│       ├── group_sync_write.py    # Synchronous multi-motor velocity command writer
│       ├── port_handler.py        # Serial port abstraction layer (/dev/ttyACM0 or /dev/ttyUSB0)
│       ├── protocol_packet_handler.py # Low-level packet builder & checksum parser
│       ├── scscl.py               # Driver for SCS/SCL series smart servos
│       ├── sts.py                 # Driver for STS series smart servos
│       └── stservo_def.py         # Register address definitions & control tables
├── package.xml
├── setup.cfg
└── setup.py                       # Console scripts entry points
```

---

## 🔄 Node & Signal Flow Architecture

```
                       ┌─────────────────────────┐
                       │  /cmd_vel (Twist)       │
                       └───────────┬─────────────┘
                                   │
                                   ▼
                       ┌─────────────────────────┐
                       │   MotorDriverNode       │
                       │   (motor_node.py)       │
                       └─────┬─────────────┬─────┘
                             │             │
        GroupSyncWrite       │             │       GroupSyncRead
        Velocity Commands    │             │       Encoder Position Regs
                             ▼             ▼
                   ┌─────────────────────────────┐
                   │   STS Smart Servos (1,2,3,4)│
                   └─────────────┬───────────────┘
                                 │
                                 ▼
                   ┌─────────────────────────────┐
                   │  /left_ticks & /right_ticks │
                   └─────────────────────────────┘
```

---

## 🚀 How to Run

### 1. Launch via Launch File (Recommended):

```bash
# Default mode (Differential drive, /dev/ttyACM0, 1000000 baud)
ros2 launch motor_ops motor_controller_launch.py

# Mecanum drive mode
ros2 launch motor_ops motor_controller_launch.py drive_mode:=mecanum

# Custom serial port and baudrate
ros2 launch motor_ops motor_controller_launch.py port:=/dev/ttyUSB0 baudrate:=115200
```

### 2. Run Node Directly:

```bash
ros2 run motor_ops motor_node --ros-args -p drive_mode:=differential -p serial_port:=/dev/ttyACM0
```

---

## 📡 Topics & Interfaces

| Topic Name | Message Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Subscribed | Velocity commands from teleop or Nav2 |
| `/drive_mode` | `std_msgs/msg/String` | Subscribed | Dynamic drive mode switcher (`"differential"` or `"mecanum"`) |
| `/left_ticks` | `std_msgs/msg/Int64` | Published | Accumulated encoder ticks for left drive wheels |
| `/right_ticks` | `std_msgs/msg/Int64` | Published | Accumulated encoder ticks for right drive wheels |

---

## ⚙️ Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `serial_port` | `/dev/ttyACM0` | Serial port connected to STServo interface board |
| `baudrate` | `1000000` | Serial communication speed (1 Mbps) |
| `drive_mode` | `differential` | Kinematic drive model (`differential` or `mecanum`) |
| `wheel_radius` | `0.04` | Wheel radius in meters (80mm diameter wheels) |
| `wheel_base` | `0.30` | Distance between left and right wheels (track width in meters) |
