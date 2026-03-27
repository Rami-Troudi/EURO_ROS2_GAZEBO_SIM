# Eurobot 2026 Simulation Ground Truth

This file records the non-negotiable constraints for the tracked simulation work in this repository.

The machine-readable source for these constraints lives in
`src/eurobot_gazebo/config/ground_truth.json`.
The operator-facing graphical launcher validates that file against the tracked
world and launch stack before it starts.

## Purpose

- Primary objective: let the software team test the ROS 2 stack while the hardware team continues the real robot.
- Priority order:
  1. ROS interface fidelity
  2. logic / BT / navigation / feedback fidelity
  3. mechanical / visual fidelity

## Platform

- ROS 2: `Humble`
- Gazebo: `Fortress`
- Expected integration path: `ros_gz + gz_ros2_control`
- Delivery order: `software-only` first, Gazebo second

## Current Baseline

- Current tracked baseline branch for this worktree: `ros2_vision_endgame`
- Current baseline commit when this file was written: `46fab03`

## Field Constraints

- Table: `3000 x 2000 mm`
- Borders: `70 mm` high, `22 mm` thick
- Start zone: `450 x 600 mm`
- Grenier: `450 x 1800 mm`, height `55 mm`
- Fridge: `100 x 150 mm`
- Pickup zone: `150 x 200 mm`
- Garde-manger: `200 x 200 mm`

## Game Elements

- Hazelnut crate: `150 x 50 x 30 mm`
- Hazelnut crates total: `48`
- Empty black crates total: `6`
- Fridges: `4`, each with `2` crates, one blue and one yellow
- Loading zones: `2`, each with `4` team-colored crates on bottom and `3` empty black crates on top
- Pickup zones: `8`, each with exactly `2` blue and `2` yellow crates
- Cursor maximum size: `100 x 100 x 45 mm`

## Colors

- Team blue: `RGB(0, 91, 140)`
- Team yellow: `RGB(247, 181, 0)`
- Empty crate black: `RGB(42, 41, 42)`

## ArUco Constraints

- Hazelnut crate IDs:
  - blue: `36`
  - yellow: `47`
- Empty crate ID: `41`
- Official robot marker IDs:
  - blue: `1-5`
  - yellow: `6-10`
- IDs `11-50` are reserved by the game
- Do not introduce custom `4x4` tags in the `0-50` range

## Simulation Requirements

- Preserve existing ROS contracts where they are already stable
- Do not assume perception / planner contracts are unified across branches
- Provide a usable software-only mode with fake hardware and fake feedback
- Gazebo V1 must provide:
  - spawnable robot
  - coherent TF
  - `robot_state_publisher`
  - `ros2_control`
  - `gz_ros2_control`
  - a controllable mobile base
  - simulation of useful feedback paths

## Explicit Non-Goals For V1

- photorealistic camera rendering
- exhaustive contest simulation
- detailed mechanism physics
- raw SolidWorks import as the primary collision model
