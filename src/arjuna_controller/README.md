# 🎮 arjuna_controller — Stateful Keyboard Teleoperation

Terminal-based interactive keyboard control node for the Arjuna robot supporting both **Differential Drive** and **Mecanum Drive** kinematics with stateful velocity latching.

---

## 📁 Package Structure

```text
arjuna_controller/
├── arjuna_controller/
│   ├── __init__.py
│   └── controller_node.py    # 🧠 Stateful Teleop Controller Node
├── package.xml
├── setup.cfg
└── setup.py
```

---

## 🚀 How to Run

```bash
source ~/arjuna2_ws/install/setup.bash
ros2 run arjuna_controller arjuna_controller
```

---

## 🎮 Key Controls & Bindings

### Movement Controls (Stateful - robot holds last command until updated):

| Key | Differential Mode Action | Mecanum Mode Action |
| :--- | :--- | :--- |
| `^` / `v` | Forward / Backward | Forward / Backward |
| `<` / `>` | Turn Left / Turn Right | Strafe Left / Strafe Right |
| `↑` / `→` | Forward-Turn Left / Right | Diagonal Forward-Left / Right |
| `↓` / `←` | Backward-Turn Left / Right | Diagonal Backward-Left / Right |
| `w` / `s` | Move Forward / Backward | Move Forward / Backward |
| `a` / `d` | Turn Left / Right | Strafe Left / Right |
| `q` / `e` | N/A | Diagonal Forward Left / Right |
| `z` / `c` | N/A | Diagonal Backward Left / Right |
| `x` | N/A | Turn in place |
| **`Space`** | **STOP (Emergency Brake)** | **STOP (Emergency Brake)** |

### Drive Mode & Speed Controls:

| Key | Function |
| :--- | :--- |
| **`t`** | **Toggle Drive Mode** (`differential` ↔ `mecanum`) |
| `+` / `=` | Increase Speed (+10%) |
| `-` / `_` | Decrease Speed (-10%) |
| `Ctrl-C` | Exit Teleop Node cleanly |

---

## 📡 Published Topics

| Topic Name | Message Type | Description |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Target linear (X, Y) and angular (Z) velocities |
| `/drive_mode` | `std_msgs/msg/String` | Active drive mode string (`"differential"` or `"mecanum"`) |
