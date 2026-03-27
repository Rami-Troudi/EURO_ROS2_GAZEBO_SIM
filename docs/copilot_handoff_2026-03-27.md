# Eurobot 2026 Gazebo Handoff

This file is the current handoff for continuing the Gazebo / ROS2 simulation work in `EURO_ROS2`.

## Mission

Build a usable Eurobot 2026 simulation so the software team can test the ROS2 stack while hardware is still in progress.

Priority order:

1. ROS interface fidelity
2. BT / logic / navigation / feedback fidelity
3. Mechanical / visual fidelity after that

The simulation target is:

- ROS 2 Humble
- Gazebo Fortress
- `ros_gz`
- `gz_ros2_control`

The project must stay in-place at:

- `/home/rami/Desktop/Github/EURO_ROS2`

Do not move the repo.

## Non-Negotiable Ground Truth

Use this as binding project truth for the Gazebo implementation.

- ROS 2 Humble
- Gazebo Fortress
- `ros_gz + gz_ros2_control`
- software-only bring-up first, Gazebo second
- table = `3000 x 2000 mm`
- borders = `70 mm` high, `22 mm` thick
- start zone = `450 x 600 mm`
- crate = `150 x 50 x 30 mm`
- `48` hazelnut crates
- `6` empty black crates
- pickup zone = `150 x 200 mm`, 4 crates, exactly 2 blue + 2 yellow
- fridge = `100 x 150 mm`, 2 crates, one of each color
- grenier = `450 x 1800 mm`, height `55 mm`
- garde-manger = `200 x 200 mm`
- loading zones = 7 crates each, 4 team-colored on bottom + 3 empty on top
- hazelnut crate ArUco IDs = blue `36`, yellow `47`
- empty crate ArUco ID = `41`
- official robot marker IDs = blue `1-5`, yellow `6-10`
- IDs `11-50` reserved by game
- do not invent missing Gazebo assets; create them
- preserve existing ROS contracts where stable
- baseline branch currently frozen to `ros2_vision_endgame`
- first deliverable = usable software-team simulation, not final realism

## Current Repo State

Main tracked simulation files:

- [eurobot_2026_field.sdf](/home/rami/Desktop/Github/EURO_ROS2/src/eurobot_gazebo/worlds/eurobot_2026_field.sdf)
- [ground_truth.json](/home/rami/Desktop/Github/EURO_ROS2/src/eurobot_gazebo/config/ground_truth.json)
- [gazebo_foundation.launch.py](/home/rami/Desktop/Github/EURO_ROS2/src/eurobot_gazebo/launch/gazebo_foundation.launch.py)
- [eurobot_base.urdf.xacro](/home/rami/Desktop/Github/EURO_ROS2/src/eurobot_description/urdf/eurobot_base.urdf.xacro)
- [eurobot_graphical.launch.py](/home/rami/Desktop/Github/EURO_ROS2/src/simulation/launch/eurobot_graphical.launch.py)
- [software_only.launch.py](/home/rami/Desktop/Github/EURO_ROS2/src/simulation/launch/software_only.launch.py)
- [validate_sim_ground_truth.py](/home/rami/Desktop/Github/EURO_ROS2/scripts/validate_sim_ground_truth.py)
- [sim.sh](/home/rami/Desktop/Github/EURO_ROS2/scripts/sim.sh)
- [sim_common.sh](/home/rami/Desktop/Github/EURO_ROS2/scripts/sim_common.sh)
- [Dockerfile.humble-fortress](/home/rami/Desktop/Github/EURO_ROS2/docker/Dockerfile.humble-fortress)

Official playmat assets in repo:

- [table_FINALE_1.0.pdf](/home/rami/Desktop/Github/EURO_ROS2/docs/playmat/table_FINALE_1.0.pdf)
- [table_finale_1_0_gs.png](/home/rami/Desktop/Github/EURO_ROS2/src/eurobot_gazebo/materials/textures/table_finale_1_0_gs.png)

## What Was Implemented

### Simulation foundation

- Added tracked Gazebo world package `eurobot_gazebo`
- Added tracked robot description package `eurobot_description`
- Added tracked simulation bring-up in `simulation`
- Added software-only bring-up with fake adapters
- Added graphical top-level launch
- Added validation against a machine-readable ground truth file

### Graphical flow

The graphical launch works through the containerized runtime because the host does not have native ROS 2 Humble / Gazebo Fortress installed.

The effective normal ROS command inside the runtime is:

```bash
ros2 launch simulation eurobot_graphical.launch.py mode:=blue_bt use_rviz:=true headless:=false
```

Modes already wired:

- `blue_bt`
- `yellow_bt`
- `static_nav`

### Software-only flow

Fake adapters exist for:

- jack / start signal
- mechanism status
- fake enemy / nearby input
- fake vision combo
- fake navigator bridge

The software-only path exists specifically so strategy / BT / transitions can be exercised without full Gazebo dependence.

## What Was Fixed

### 1. GUI path

- Gazebo GUI launches
- RViz launches
- robot spawns
- `gz_ros2_control` loads
- controllers activate

### 2. Broken runtime dependency

- `py_trees` is installed in the simulation image

### 3. Gazebo plugin path

- `gazebo_foundation.launch.py` exports Gazebo system plugin paths correctly so `gz_ros2_control` loads in the containerized GUI run

### 4. Field/playmat asset loading

- official playmat texture resolves correctly in Gazebo

### 5. Performance

This was a major problem. At one point Gazebo was running around `3%` RTF and was unusable.

The world was optimized as follows in `eurobot_2026_field.sdf`:

- physics engine changed from `dart` to `ode`
- `max_step_size` changed to `0.005`
- `real_time_update_rate` changed to `200`
- scene shadows disabled
- directional light shadow casting disabled
- wooden game pieces made static

Important note:

- Earlier bad RTF readings were also polluted by multiple Gazebo instances left alive in the same container
- After a clean container restart and a clean Gazebo-only run, `/world/eurobot_2026_world/stats` reported around `0.99` real-time factor

### 6. Crate counts and categories

The world now contains the full required wooden inventory:

- `48` hazelnut crates
- `6` empty black crates
- fridges populated
- loading zones populated
- pickup zones populated
- cursors present as models

## What Was Changed In Field Layout

### Estrade / grenier

- corrected to rear-center
- uses `1800 x 450 mm`
- top height `55 mm`

### Cursors

Cursor placement has been adjusted previously, but this is still not considered final.

User requirement:

- cursors should be on the side wall in front of the estrade
- not treated as ordinary loose blocks on the field

This still needs another precise visual pass.

### Loading-zone crate rows

The loading-zone rows were recentered to better match the printed guide boxes on the playmat instead of the earlier compressed/right-shifted layout.

### Pickup-zone crates

The pickup-zone groups were explicitly moved away from the earlier rough guesses.

The latest patched groups in `ground_truth.json` and `eurobot_2026_field.sdf` include:

- `pickup_01`
- `pickup_02`
- `pickup_03`
- `pickup_04`
- `pickup_05`
- `pickup_06`
- `pickup_07`
- `pickup_08`

These were moved based on the actual playmat texture and the printed slot guides, not only the red annotations.

## What Is Still Not Good Enough

This is the main unfinished part.

### Visual alignment is still not fully signed off

The user explicitly said crate positions are still not correct enough.

Current status:

- performance is fixed
- counts are fixed
- general category placement is much better
- loading rows and pickup groups have been moved
- but the user is still not satisfied with exact visual placement

What remains:

- exact slot-center alignment for every pickup group
- exact orientation confirmation for each row / side stack
- exact cursor placement on side walls in front of the estrade
- visual verification in Gazebo with a useful top-down camera, not the default oblique view

### Important practical blocker

Gazebo GUI screenshots taken during this session were not good enough for precise placement review because:

- default camera was too oblique
- the GUI did not cleanly switch to a strict top-down view when camera pose was published
- screenshots proved world state but were not sufficient to certify pixel-tight alignment

So the next Copilot pass should not claim visual correctness until it gets a proper top-down verification workflow.

## Commands That Work

### Validate the world against ground truth

```bash
python3 /home/rami/Desktop/Github/EURO_ROS2/scripts/validate_sim_ground_truth.py
```

### Build the relevant packages in the containerized runtime

```bash
cd /home/rami/Desktop/Github/EURO_ROS2
./scripts/sim.sh build eurobot_gazebo simulation eurobot_description
```

### Clean restart the simulation container

```bash
cd /home/rami/Desktop/Github/EURO_ROS2
./scripts/sim.sh down
./scripts/sim.sh up
```

### Launch graphical Gazebo without RViz

Use this when measuring Gazebo performance or checking the field visually.

```bash
cd /home/rami/Desktop/Github/EURO_ROS2
./scripts/sim.sh exec -- ros2 launch simulation eurobot_graphical.launch.py mode:=blue_bt use_rviz:=false headless:=false
```

### Launch graphical Gazebo with RViz

```bash
cd /home/rami/Desktop/Github/EURO_ROS2
./scripts/sim.sh exec -- ros2 launch simulation eurobot_graphical.launch.py mode:=blue_bt use_rviz:=true headless:=false
```

### Measure RTF from Gazebo stats

```bash
podman exec euro_ros2_sim bash -lc 'ign topic -e -n 5 -t /world/eurobot_2026_world/stats'
```

Expected on a clean Gazebo-only run after the performance fix:

- roughly `0.99` real-time factor

## Host / Runtime Constraints

This host is not a native Humble / Fortress machine.

Observed on host:

- no `ros2`
- no `ign` or `gz`
- no `/opt/ros/humble`

So native local launch on the host is not currently possible.

The container exists only because the host runtime is incompatible, not because Gazebo should normally be used through a custom workflow.

## User Expectations That Must Be Respected

- do not move the repo
- do not “invent” field/game dimensions
- do not focus on prettiness over software usability
- do not treat the current visual field as signed off
- the user wants real visual correctness for crate positions and cursor positions
- the user strongly expects verification in Gazebo itself, not only by reading SDF

## Immediate Next Steps For Copilot

Do these next, in this order:

1. Get a reliable top-down Gazebo inspection workflow
   - either control the GUI camera successfully
   - or add a temporary overhead camera sensor for field verification
   - or use another deterministic screenshot method from Gazebo

2. Re-check all crate groups against the playmat guides
   - loading left
   - loading right
   - pickup_01 through pickup_08
   - fridge placement if needed

3. Re-check cursor placement
   - make them truly correspond to side-wall position in front of estrade

4. Only after visual verification, claim that the field is aligned

## Summary Of Current Truth

The simulation is now:

- tracked in the repo
- buildable
- graphically launchable
- usable for ROS / BT / software-team work
- near real time on a clean Gazebo-only run

But the field is still not visually final:

- crate counts are right
- crate categories are right
- crate placement was improved
- crate placement is still the main unfinished quality issue
- cursor placement still needs stricter final alignment
