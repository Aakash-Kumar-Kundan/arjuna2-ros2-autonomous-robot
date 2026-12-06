# 🤖 arjuna — Core Robot Navigation & System Package

Central ROS 2 system package for the Arjuna autonomous robot platform. Contains full bringup launch files, Nav2 behavior trees, navigation CLI/RViz tools, SLAM mapping configurations, web dashboard GUI, camera vision pipelines, system resource monitoring, and AI/ML model directories.

---

## 📁 Package Structure & Subdirectories

```text
arjuna/
├── arjuna/
│   ├── behavior_trees/              # 🌳 Custom Nav2 Behavior Tree XML trees
│   │   ├── aurora_nav_bt.xml        # Single-goal navigation behavior tree
│   │   └── aurora_nav_through_poses_bt.xml # Multi-waypoint navigation behavior tree
│   ├── config/                      # 🎛️ Parameters & Yaml configs
│   │   ├── arjuna_params.yaml       # Hardware & geometry parameters
│   │   ├── arjuna_slam.yaml         # SLAM Toolbox configuration
│   │   ├── ekf.yaml                 # robot_localization EKF config
│   │   └── mapper_params_online_async.yaml # Online async mapping params
│   ├── database/                    # 💾 SQLite / JSON runtime database storage
│   ├── launch/                      # 🚀 Launch scripts
│   │   ├── arjuna.launch.py         # Full Navigation Bringup (Motors + Sensors + EKF + Map + AMCL + RViz)
│   │   ├── nav2_navigation.launch.py# Nav2 Action Stack Servers launcher
│   │   ├── save_map.launch.py       # Map saver launch file
│   │   ├── slam_mapping.launch.py   # Full SLAM Mapping session launcher
│   │   └── web_gui.launch.py       # Web Control Dashboard launcher
│   ├── maps/                        # 🗺️ Saved map files (.pgm + .yaml)
│   │   ├── final_map.pgm / final_map.yaml
│   │   ├── my_map.pgm / my_map.yaml
│   │   └── my_map1.pgm / my_map1.yaml
│   ├── models/                      # 🧠 AI / ML Model Artifacts
│   │   ├── dl_model/                # Deep Learning model weights (.pt, .onnx)
│   │   ├── ml_model/                # Machine Learning models (.joblib, .pkl)
│   │   └── rl_model/                # Reinforcement Learning policy weights
│   ├── rviz/                        # 👁️ Display configurations
│   │   └── arjuna.rviz              # Pre-configured RViz2 layout
│   ├── scripts/                     # 🐍 Python Nodes & Navigation Executables
│   │   ├── web_gui.py               # Flask + Rosbridge Web Dashboard server
│   │   ├── cpu_ram/                 # System Hardware Resource Monitoring
│   │   │   └── cpu_ram.py           # CPU/RAM stats publisher
│   │   ├── navigation/              # 🧭 Navigation Algorithms & Action Clients
│   │   │   ├── nav2/                # Nav2 Action Client Scripts
│   │   │   │   ├── arjuna_terminal_goal.py     # Interactive Relative/Absolute CLI Goal Client
│   │   │   │   ├── Arjuna_go_to_point_terminal.py # Single goal terminal client
│   │   │   │   ├── Arjuna_multi_point_terminal.py # Multi-waypoint route client
│   │   │   │   └── Arjuna_obstacle_avoidance.py   # Nav2 client with active LiDAR safety
│   │   │   ├── custom_nav/          # Standalone PID & Custom Algorithmic Nav Nodes (Terminal & RViz inputs)
│   │   │   │   ├── algorithm_selector_rviz.py # Interactive 8-Algorithm Picker GUI
│   │   │   │   ├── go_to_point_rviz.py        # RViz 2D goal click listener
│   │   │   │   ├── go_to_point_terminal.py    # Direct field coordinate PID follower
│   │   │   │   ├── multi_point_rviz.py        # RViz waypoint route collector
│   │   │   │   ├── multi_point_terminal.py    # Terminal waypoint sequence follower
│   │   │   │   └── obstacle_avoidance.py      # Direct velocity obstacle avoidance
│   │   │   ├── Algorithms/          # Custom Path Planners
│   │   │   │   ├── astar.py         # A* Grid Planner
│   │   │   │   ├── dijkstra.py      # Dijkstra Shortest Path Planner
│   │   │   │   ├── rrt_star.py      # RRT* Sampling Planner
│   │   │   │   ├── apf.py           # Artificial Potential Fields Planner
│   │   │   │   ├── bug0.py / bug1.py / bug2.py # Reactive Bug Wall-Followers
│   │   │   │   └── zigzag.py        # Zig-Zag Area Coverage Planner
│   │   │   └── Newrro_NavLib/       # Helper Libraries
│   │   │       ├── Newrro_Navigation.py
│   │   │       └── Newrro_obs_script.py
│   │   └── opencv/                  # 📷 Vision & QR Tracking
│   │       ├── camera_pub.py        # USB Camera image publisher
│   │       ├── camera_sub.py        # Image subscriber viewer
│   │       ├── qr_rec.py            # QR Code detector
│   │       ├── qr_tracking.py       # QR Code visual follower
│   │       └── qr_ct.py             # Continuous QR tracker
│   └── webpage/                     # 🌐 HTML/JS Web Dashboard Frontend
│       ├── Arjuna.html
│       ├── Arjuna.css
│       └── Arjuna.js
├── package.xml
├── setup.cfg
└── setup.py                         # Console scripts entry points registry
```

---

## 🚀 How to Run Command Shortcuts

```bash
source ~/arjuna2_ws/install/setup.bash

# ── 1. Full Navigation Bringup ─────────────────────────────────
ros2 launch arjuna arjuna.launch.py mode:=nav

# ── 2. SLAM Mapping ─────────────────────────────────────────────
ros2 launch arjuna slam_mapping.launch.py

# ── 3. Save Map ────────────────────────────────────────────────
ros2 launch arjuna save_map.launch.py

# ── 4. Nav2 Navigation Stack Servers ───────────────────────────
ros2 launch arjuna nav2_navigation.launch.py

# ── 5. Nav2 Terminal Action Clients ─────────────────────────────
ros2 run arjuna arjuna_terminal_goal        # Interactive Relative/Absolute Goal CLI
ros2 run arjuna Arjuna_go_to_point_terminal # Single Goal Client
ros2 run arjuna Arjuna_multi_point_terminal # Waypoint Route Client
ros2 run arjuna Arjuna_obstacle_avoidance   # Nav2 Client + Active LiDAR Safety

# ── 6. Custom Navigation Nodes ─────────────────────────────────
ros2 run arjuna algorithm_selector         # Interactive 8-Algorithm Picker
ros2 run arjuna go_to_point_rviz           # RViz 2D Goal Click Follower
ros2 run arjuna go_to_point_terminal       # Terminal Coordinate PID Node
ros2 run arjuna multi_point_rviz           # RViz Multi-Waypoint Collector
ros2 run arjuna multi_point_terminal       # Terminal Multi-Waypoint Node
ros2 run arjuna obstacle_avoidance         # Direct Velocity Obstacle Avoidance

# ── 7. Vision & Web GUI ─────────────────────────────────────────
ros2 launch arjuna web_gui.launch.py       # Launch Web Dashboard (http://localhost:8080)
ros2 run arjuna camera_pub                 # Camera Publisher
ros2 run arjuna qr_tracking               # QR Tracking
```
