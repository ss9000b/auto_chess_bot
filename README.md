# Autonomous Chess-Playing Robot Arm (ROS 2)

An end-to-end autonomous physical chess robot built with **ROS 2**, **OpenCV**, **Stockfish**, and a custom **4-DOF Dynamixel AX-12A** manipulator. The system observes a physical chessboard via an overhead camera, detects human moves on each turn, computes optimal responses using the Stockfish engine, solves analytical inverse kinematics, and physically executes moves on the board—including captures, castling, and pawn promotions.

https://www.youtube.com/watch?v=ObDoO_6S4kY

---

## System Architecture

```mermaid
flowchart LR
    CAM[camera_node] -->|/raw_camera_image| BRIDGE[camera_bridge_node]
    TIMER[chess_timer] -->|/camera_timer| BRIDGE
    BRIDGE -->|/notation| BRAIN[chess_brain / chess_brain_test]
    BRAIN -->|/next_move| MAPPER[chess_mapper]
    MAPPER -->|/motor_torque| PUB[motor_publisher]
    PUB -->|/set_position_array| MOTOR[motor_node]
    MOTOR -->|/moving_array| PUB
    PUB -->|/set_position_array| RVIZ[rviz_bridge]
    RVIZ -->|/joint_states| VIZ[RViz2]
```

### Pipeline Overview

1. **Perception & Turn Control (`vision/`)**
   - `camera_node`: Captures overhead chessboard frames (`640x480 @ 30 FPS` via V4L2/OpenCV) and publishes `sensor_msgs/Image` on `/raw_camera_image`.
   - `chess_timer`: Interactive OpenCV chess clock (mouse click or spacebar) that manages turn state and publishes turn transitions (`std_msgs/Int32`) on `/camera_timer`.
   - `camera_bridge_node`: Uses `Calibration` (Canny edge/contour detection or interactive 4-corner selection + perspective homography) to warp the board, detect the human player's move between turns, and publish UCI move strings on `/notation`.
2. **Chess Engine & Move Classification (`main/chess_brain*.py`)**
   - Validates human UCI moves via `python-chess`, queries **Stockfish** (`Skill Level 20`), classifies the AI response (`move`, `capture`, `king_castling`, `queen_castling`, `promotion`), and publishes `<uci>:<move_type>` on `/next_move`.
3. **Coordinate Mapping & Inverse Kinematics (`main/chess_mapper.py`)**
   - Maps algebraic squares (`a1`–`h8`) to physical `(x, y)` board coordinates.
   - Solves analytical 2-link planar inverse kinematics (Law of Cosines) for link lengths `L1 = 25.0 cm` and `L2 = 23.4 cm` with workspace reachability validation.
   - Converts joint angles to Dynamixel AX-12A position ticks (`0–1023`, center `512`, `0.293°/unit`) and publishes joint targets on `/motor_torque`.
4. **Motion Sequencing & Hardware Control (`main/motor_publisher.py`, `main/motor_node.py`, `utils/ax12_driver.py`)**
   - `motor_publisher`: Multi-threaded node (`MultiThreadedExecutor` + `ReentrantCallbackGroup`) executing multi-step pick-and-place trajectories for standard moves, captures (relocating captured pieces to a discard zone), castling (moving both king and rook), and promotions while synchronizing each waypoint with `/moving_array` feedback.
   - `motor_node` & `AX12Driver`: Controls 4 Dynamixel AX-12A actuators over serial (`/dev/ttyUSB0`, Protocol 1.0, `1 Mbps`) with automatic torque-off on shutdown and a built-in dummy/simulation mode when hardware is disconnected.
5. **Visualization (`urdf/`, `utils/rviz_bridge.py`)**
   - Xacro/URDF robot descriptions and a bridge node publishing `/joint_states` at 30 Hz for RViz2 visualization.

---

## Hardware Configuration

| Motor ID | Actuator | Role | Control Range |
| :--- | :--- | :--- | :--- |
| `1` | Dynamixel AX-12A | Vertical Z-axis lift (Up / Down) | `300` (down) – `1006` (up) |
| `5` | Dynamixel AX-12A | Shoulder joint (`L1 ≈ 25.0 cm`) | `0–1023` (`0.293°/unit`) |
| `3` | Dynamixel AX-12A | Elbow joint (`L2 ≈ 23.4 cm`) | `0–1023` (`0.293°/unit`) |
| `16` | Dynamixel AX-12A | End-effector gripper (Open / Close) | `416` (open) – `512` (close) |

---

## Tech Stack

- **Middleware**: ROS 2 (`rclpy`, `ament_python`, custom action definition `ChessTimer.action`)
- **Language**: Python 3
- **Computer Vision**: OpenCV, `cv_bridge`, NumPy
- **Chess Engine**: `python-chess`, Stockfish (UCI)
- **Hardware Interface**: `dynamixel_sdk` (Protocol 1.0, AX-12A)
- **Robot Modeling**: URDF / Xacro, RViz2

---

## Repository Structure

```text
auto_chess_bot/
├── README.md
└── src/
    ├── ARCHITECTURE.md
    └── dynamixel_control/
        ├── action/
        │   └── ChessTimer.action
        ├── dynamixel_control/
        │   ├── main/
        │   │   ├── chess_brain.py
        │   │   ├── chess_brain_test.py
        │   │   ├── chess_mapper.py
        │   │   ├── mapper_test.py
        │   │   ├── motor_node.py
        │   │   ├── motor_publisher.py
        │   │   └── test_code.py
        │   ├── vision/
        │   │   ├── camera_node.py
        │   │   ├── camera_bridge_node.py
        │   │   ├── chess_timer.py
        │   │   ├── detection_node.py
        │   │   └── vision_control_node.py
        │   ├── utils/
        │   │   ├── ax12_driver.py
        │   │   ├── calibration.py
        │   │   └── rviz_bridge.py
        │   └── urdf/
        │       ├── chess_robot.urdf.xacro
        │       ├── chess_robot_visual.urdf.xacro
        │       └── urdf.xacro
        ├── launch/
        │   ├── chessrobot.launch.py
        │   └── rviz_chessrobot.launch.py
        ├── scripts/
        ├── package.xml
        ├── setup.py
        └── CMakeLists.txt
```

---

## Getting Started

### Prerequisites

- Ubuntu 22.04 with ROS 2 (Humble recommended)
- Stockfish installed at `/usr/games/stockfish`:
  ```bash
  sudo apt install stockfish
  ```
- Python dependencies:
  ```bash
  pip install python-chess opencv-python numpy pyyaml dynamixel-sdk
  ```

### Build

```bash
colcon build --packages-select dynamixel_control
source install/setup.bash
```

### Run

1. **Launch robot arm control pipeline** (`chess_mapper`, `motor_node`, `motor_publisher`):
   ```bash
   ros2 launch dynamixel_control chessrobot.launch.py
   ```
2. **Start the chess engine node**:
   ```bash
   ros2 run dynamixel_control chess_brain_test
   ```
3. **Start the vision & turn-timer pipeline** (in separate terminals):
   ```bash
   ros2 run dynamixel_control camera_node
   ros2 run dynamixel_control camera_bridge_node
   ros2 run dynamixel_control chess_timer
   ```
4. **(Optional) Launch RViz2 visualization**:
   ```bash
   ros2 launch dynamixel_control rviz_chessrobot.launch.py
   ```

---

## Project Context & Contributions

This repository is a standalone archive of a collaborative university robotics project ([ALRIGHT0116/ROBOT-ARM](https://github.com/ALRIGHT0116/ROBOT-ARM)). Key personal contributions include:
- Designing and implementing the 2-link analytical inverse kinematics and chessboard-to-motor coordinate mapper (`chess_mapper.py`)
- Developing the multi-threaded pick-and-place motion sequencer supporting captures, castling, and promotions (`motor_publisher.py`)
- Building the Dynamixel AX-12A serial driver, hardware feedback loop, and simulation fallback (`ax12_driver.py`, `motor_node.py`)
- Modeling the robot arm in URDF/Xacro and integrating RViz2 visualization (`urdf/`, `rviz_bridge.py`)
- Integrating the end-to-end ROS 2 system with the interactive chess timer and camera pipeline (`chess_timer.py`)

### Collaborators

- **Bryan Lee** ([@bryanlee6722](https://github.com/bryanlee6722)) — Computer vision & move detection pipeline (`camera_bridge_node.py`, `camera_node.py`, `detection_node.py`, `vision_control_node.py`, `calibration.py`), Stockfish/ROS 2 integration (`chess_brain_test.py`), and mapper/URDF debugging
- **ALRIGHT0116** ([@ALRIGHT0116](https://github.com/ALRIGHT0116)) — Original repository setup and maintenance, Dynamixel motor speed/driver tuning (`ax12_driver.py`), motion angle-transition handling (`motor_publisher.py`), mapping test utilities (`mapper_test.py`), and vision/calibration integration
