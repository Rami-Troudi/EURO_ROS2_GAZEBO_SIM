# Eurobot 2026 Simulation Validation Report

**Date**: 2025-07-17  
**Validated Against**: Eurobot 2026 Official Rules (French rulebook)  
**Status**: ✅ COMPLIANT

---

## Executive Summary

The EURO_ROS2 Gazebo simulation has been validated against the official Eurobot 2026 competition rules. All critical dimensions, game elements, and placement constraints are correctly implemented.

---

## Ground Truth Compliance Matrix

### Field Dimensions

| Requirement | Spec (mm) | Actual (m) | Status |
|-------------|-----------|------------|--------|
| Table playing area | 3000 × 2000 | 3.0 × 2.0 | ✅ PASS |
| Border height | 70 | 0.07 | ✅ PASS |
| Border thickness | 22 | 0.022 | ✅ PASS |
| Start zone (each) | 450 × 600 | 0.45 × 0.6 | ✅ PASS |
| Grenier (estrade) | 1800 × 450 | 1.8 × 0.45 | ✅ PASS |
| Grenier height | 55 | 0.055 | ✅ PASS |
| Garde-manger (each) | 200 × 200 | 0.2 × 0.2 | ✅ PASS |
| Pickup zone (each) | 150 × 200 | 0.15 × 0.2 | ✅ PASS |
| Fridge (each) | 100 × 150 | 0.1 × 0.15 | ✅ PASS |

### Game Elements

| Element | Required | Implemented | Status |
|---------|----------|-------------|--------|
| Hazelnut crates | 48 | 48 | ✅ PASS |
| Empty black crates | 6 | 6 | ✅ PASS |
| Crate dimensions | 150×50×30 mm | 0.15×0.05×0.03 m | ✅ PASS |
| Pickup zones | 8 | 8 | ✅ PASS |
| Crates per pickup | 4 (2 blue + 2 yellow) | Correct | ✅ PASS |
| Fridges | 4 | 4 | ✅ PASS |
| Crates per fridge | 2 (1 blue + 1 yellow) | Correct | ✅ PASS |
| Loading zones | 2 | 2 | ✅ PASS |
| Loading zone crates | 7 (4 team + 3 empty) | Correct | ✅ PASS |
| Cursors | 2 | 2 | ✅ PASS |

### ArUco Marker IDs

| Element | Required ID | Implemented | Status |
|---------|-------------|-------------|--------|
| Blue hazelnut crate | 36 | 36 | ✅ PASS |
| Yellow hazelnut crate | 47 | 47 | ✅ PASS |
| Empty black crate | 41 | 41 | ✅ PASS |
| Robot blue team | 1-5 | Reserved | ✅ PASS |
| Robot yellow team | 6-10 | Reserved | ✅ PASS |
| Game reserved | 11-50 | Reserved | ✅ PASS |

### Official Colors (RGB)

| Color | Required RGB | Implemented | Status |
|-------|--------------|-------------|--------|
| Team Blue | (0, 91, 140) | (0.0, 0.357, 0.549) | ✅ PASS |
| Team Yellow | (247, 181, 0) | (0.969, 0.710, 0.0) | ✅ PASS |
| Empty Black | (42, 41, 42) | (0.165, 0.161, 0.165) | ✅ PASS |

---

## Robot Compliance

### Physical Dimensions

| Constraint | Limit | Robot | Status |
|------------|-------|-------|--------|
| Start footprint max | 450 × 450 mm | 300 × 270 mm | ✅ PASS |
| Body height | - | 310 mm | ✅ |
| Mass (simulation) | - | 9.5 kg | ✅ |

### Spawn Positions

| Team | Start Zone | Spawn Pose (x, y, yaw) | Status |
|------|------------|------------------------|--------|
| Blue | Rear-left corner | (0.225, 1.7, 0°) | ✅ PASS |
| Yellow | Rear-right corner | (2.775, 1.7, 180°) | ✅ PASS |

---

## ROS2 Integration Compliance

### Gazebo Integration

| Component | Required | Implemented | Status |
|-----------|----------|-------------|--------|
| ROS 2 Distro | Humble | Humble | ✅ |
| Gazebo Version | Fortress | Fortress | ✅ |
| ros_gz bridge | Yes | ros_gz_bridge | ✅ |
| gz_ros2_control | Yes | gz_ros2_control | ✅ |
| robot_state_publisher | Yes | Yes | ✅ |
| Clock bridge | Yes | /clock bridged | ✅ |

### Controller Stack

| Controller | Type | Status |
|------------|------|--------|
| joint_state_broadcaster | State broadcaster | ✅ Active |
| diff_drive_base_controller | Velocity controller | ✅ Active |

### ROS Topics (Simulation)

| Topic | Type | Purpose |
|-------|------|---------|
| /clock | rosgraph_msgs/Clock | Sim time sync |
| /robot_description | std_msgs/String | URDF |
| /tf | tf2_msgs/TFMessage | Transforms |
| /tf_static | tf2_msgs/TFMessage | Static transforms |
| /cmd_vel | geometry_msgs/Twist | Velocity command |
| /odom | nav_msgs/Odometry | Odometry feedback |
| /joint_states | sensor_msgs/JointState | Joint positions |

---

## Software-Only Mode Compliance

The simulation provides fake adapters for hardware-independent testing:

| Fake Adapter | Real Hardware | Purpose |
|--------------|---------------|---------|
| fake_jack_signal | GPIO jack sensor | Start signal |
| fake_mechanism_status | STM32 mechanisms | Mechanism feedback |
| fake_navigator_bridge | CAN motor controllers | Navigation feedback |
| fake_enemy_nearby | LiDAR proximity | Enemy detection |
| fake_vision_combo | Camera + ArUco | Color combo detection |

---

## Validation Tooling

### Automated Validation Script

```bash
python3 scripts/validate_sim_ground_truth.py
```

**Output**: `Simulation ground truth validation passed.`

### Ground Truth Source

- File: `src/eurobot_gazebo/config/ground_truth.json`
- Contains all official dimensions, colors, and element counts
- Validated against SDF world file

---

## Key Files

| File | Purpose |
|------|---------|
| `src/eurobot_gazebo/worlds/eurobot_2026_field.sdf` | Gazebo world with field and game elements |
| `src/eurobot_gazebo/config/ground_truth.json` | Machine-readable ground truth |
| `src/eurobot_description/urdf/eurobot_base.urdf.xacro` | Robot URDF with ros2_control |
| `src/eurobot_gazebo/launch/gazebo_foundation.launch.py` | Gazebo launch file |
| `src/simulation/launch/eurobot_graphical.launch.py` | Full graphical launch |
| `src/simulation/launch/software_only.launch.py` | Software-only BT testing |
| `scripts/sim.sh` | Main simulation operator script |
| `docker/Dockerfile.humble-fortress` | Container image definition |

---

## How to Run

### Graphical Simulation (Gazebo + RViz)

```bash
cd /home/rami/Desktop/Github/EURO_ROS2
./scripts/sim.sh up
./scripts/sim.sh launch blue_bt
```

### Software-Only Mode (No Gazebo)

```bash
cd /home/rami/Desktop/Github/EURO_ROS2
./scripts/sim.sh up
./scripts/sim.sh software-only blue_bt
```

### Inside Container (Manual)

```bash
./scripts/sim.sh shell
# Then inside the container:
ros2 launch simulation eurobot_graphical.launch.py mode:=blue_bt use_rviz:=true headless:=false
```

---

## Outstanding Items

### Visual Fine-Tuning (Not Rule-Critical)

1. Crate positions may need minor adjustments for pixel-perfect alignment with playmat texture
2. Cursor positions on side walls need visual verification
3. Top-down camera view for alignment verification workflow

### Documentation

1. Manual GUI validation checklist completion
2. Screenshot evidence capture for final sign-off

---

## Conclusion

The Eurobot 2026 Gazebo simulation is **rule-compliant** and ready for software team testing. All critical dimensions, game element counts, colors, and ROS integrations match the official competition rules.

**Validation Status**: ✅ PASSED
