# Eurobot 2026 Behavior Tree

ROS2 package implementing a behavior tree based state machine for Eurobot 2026, featuring ArUco marker detection and navigation.

## Features

- Behavior Tree based navigation
- ArUco marker detection with distance estimation
- Real-time navigation replanning
- Calibrated camera support

## Package Structure

```
eurobot2026_bt/
├── eurobot2026_bt/       # Python package
│   ├── __init__.py
│   ├── simple_aruco_bt.py         # Main behavior tree implementation
│   ├── aruco_test_publisher.py    # ArUco detection and distance publishing
│   └── mock_navigator.py          # Navigation testing utilities
├── aruco_tools/                   # ArUco detection utilities
│   ├── __init__.py
│   ├── marker_detector.py         # ArUco detection implementation
│   ├── camera_calibration.py      # Camera parameter loader
│   └── camera_calibration.json    # Calibration parameters
├── launch/                        # Launch files
│   └── simple_aruco_bt_test.launch.py
├── resource/                      # Package resources
├── test/                         # Unit tests
├── package.xml                   # Package manifest
├── setup.py                     # Package setup
└── setup.cfg                    # Setup configuration
```

## Dependencies

### ROS2 Dependencies
- rclpy
- py_trees
- geometry_msgs
- std_msgs
- ros_custom_messages

### Python Dependencies
- opencv-python
- numpy

## Installation

1. Install ROS2 dependencies:
```bash
sudo apt install ros-humble-py-trees python3-opencv
```

2. Clone into your ROS2 workspace:
```bash
cd ~/ros2_ws/src
git clone [repository-url]
```

3. Build the package:
```bash
cd ~/ros2_ws
colcon build --packages-select eurobot2026_bt
```

## Usage

1. Launch the behavior tree:
```bash
ros2 launch eurobot2026_bt simple_aruco_bt_test.launch.py
```

2. Camera Calibration
- The package includes a pre-calibrated camera configuration
- To recalibrate, use the provided calibration script:
```bash
python3 scripts/calibrate_camera.py
```

## Nodes

### simple_aruco_bt
- Main behavior tree node
- Subscribes to:
  - `/vision/aruco_distance` (Float32)
  - `/vision/aruco_positions` (Point)
  - `/ros_can_interface/navigator_nav` (NavigatorNavigationMessage)
  - `/jack_signal` (Bool)
- Publishes to:
  - `/ros_can_interface/master_nav` (MasterNavigationMessage)
  - `/ros_can_interface/master_acknowledge` (MasterAcknowledgeSignal)
  - `/ros_can_interface/master_reset` (MasterResetSignal)
  - `/ros_can_interface/stop_signal` (MasterStopSignal)

### aruco_test_publisher
- ArUco detection node
- Publishes to:
  - `/vision/aruco_distance` (Float32)
- Features:
  - Real-time marker detection
  - Calibrated distance measurement
  - Visual debugging output

## Testing

Run the tests with:
```bash
colcon test --packages-select eurobot2026_bt
```