# 📏 odometry — High-Precision Wheel Odometry Package (C++)

ROS 2 C++ package computing 2D planar wheel odometry from motor encoder ticks. Publishes odometry data suitable for the `robot_localization` EKF node and RViz visualization.

---

## 📁 Package Structure & Flow

```text
odometry/
├── config/
│   ├── ekf.yaml                 # 🎛️ EKF Sensor Fusion parameters (Velocity-only wheel odom + BNO055 IMU)
│   └── odometry_params.yaml     # ⚙️ Physical robot dimensions & tick scaling configuration
├── launch/
│   └── odometry_launch.py       # 🚀 Launch file for odometry and robot_localization EKF
├── src/
│   ├── ekf_data_pub.cpp         # 🧠 Primary C++ Odometry Publisher (Thread-safe mutex, jump filter, parameter callbacks)
│   └── rviz_data_pub.cpp        # 👁️ RViz Coordinate Marker & Pose Converter
├── CMakeLists.txt
└── package.xml
```

---

## 🔄 Odometry Calculation Flow

```
┌─────────────────────────────────┐
│  /left_ticks & /right_ticks     │ (std_msgs/msg/Int64)
└────────────────┬────────────────┘
                 │
                 ▼
┌─────────────────────────────────┐
│     arjuna_ekf_odom_pub         │
│     (ekf_data_pub.cpp)          │
│ - Wraparound & Jump Filtering   │
│ - Mutex protection (30 Hz)      │
│ - Forward/Angular Velocity Calc │
└────────────────┬────────────────┘
                 │
                 ▼
┌─────────────────────────────────┐
│       /wheel/odom               │ (nav_msgs/msg/Odometry)
└────────────────┬────────────────┘
                 │
                 ▼
┌─────────────────────────────────┐
│   robot_localization (ekf_node) │ (Fuses Wheel Odom + BNO055 IMU)
└────────────────┬────────────────┘
                 │
                 ▼
┌─────────────────────────────────┐
│     /odometry/filtered          │ & TF: odom ──► base_footprint
└─────────────────────────────────┘
```

---

## 🚀 How to Run

### 1. Launch via Launch File (Recommended):

```bash
# Launch wheel odometry + EKF fusion node
ros2 launch odometry odometry_launch.py

# Launch wheel odometry ONLY (without EKF fusion)
ros2 launch odometry odometry_launch.py use_ekf:=false
```

### 2. Run Nodes Directly:

```bash
# Run wheel odometry node
ros2 run odometry ekf_data_pub --ros-args --params-file src/odometry/config/odometry_params.yaml

# Run RViz data publisher node
ros2 run odometry rviz_data_pub
```

---

## 📡 Topics & Interfaces

| Topic Name | Message Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/left_ticks` | `std_msgs/msg/Int64` | Subscribed | Encoder ticks for left wheels |
| `/right_ticks` | `std_msgs/msg/Int64` | Subscribed | Encoder ticks for right wheels |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Published | Unfiltered wheel odometry (Velocity & 2D Pose) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | Published | EKF fused odometry output |

---

## ⚙️ Configuration Parameters (`config/odometry_params.yaml`)

```yaml
arjuna_ekf_odom_pub:
  ros__parameters:
    wheel_radius: 0.04          # meters (80mm diameter wheels)
    wheel_base: 0.30            # meters (track width)
    ticks_per_revolution: 4096.0 # STS Smart Servo 12-bit encoder resolution
    tick_scaling: 2.5           # Divisor scaling factor
    odom_frame: "odom"
    base_frame: "base_footprint"
    publish_tf: false           # Set false when EKF node manages TF transform
    publish_rate: 30.0          # Publishing frequency (Hz)
```
