# Graphical Eurobot Simulation

The supported operator workflow is graphical only. The simulation is expected to run with:

- Gazebo GUI
- RViz
- the Eurobot 2026 field
- the selected ROS flow (`blue_bt`, `yellow_bt`, or `static_nav`)

## Recommended workflow

Start the persistent simulation container once:

```bash
./scripts/sim.sh up
```

Open an interactive ROS shell inside it:

```bash
./scripts/sim.sh shell
```

Inside that shell you can work directly with ROS, rebuild only what changed,
and rerun the sim without going back through the bootstrap script:

```bash
sim_build
sim_build_select simulation eurobot_gazebo
sim_blue
sim_yellow
sim_static
sim_sw_blue
sim_topics
sim_nodes
sim_controllers
```

The shell already sources:

- `/opt/ros/humble/setup.bash`
- `/work/repo/install/setup.bash` when present

That means you can also run raw ROS commands directly:

```bash
ros2 launch simulation eurobot_graphical.launch.py mode:=blue_bt use_rviz:=true headless:=false
ros2 launch simulation software_only.launch.py mode:=blue_bt
ros2 topic list
ros2 node list
```

## Quick commands

Host-side commands without opening the shell:

```bash
./scripts/sim.sh status
./scripts/sim.sh build
./scripts/sim.sh build simulation eurobot_gazebo
./scripts/sim.sh launch blue_bt
./scripts/sim.sh launch yellow_bt
./scripts/sim.sh launch static_nav
./scripts/sim.sh software-only blue_bt
./scripts/sim.sh exec -- ros2 topic list
./scripts/sim.sh down
```

## Compatibility launcher

From the repo root:

```bash
chmod +x scripts/run_graphical_sim.sh
./scripts/run_graphical_sim.sh --mode blue_bt
```

Other modes:

```bash
./scripts/run_graphical_sim.sh --mode yellow_bt
./scripts/run_graphical_sim.sh --mode static_nav
```

To force a fresh image rebuild:

```bash
./scripts/run_graphical_sim.sh --mode blue_bt --rebuild-image
```

## How to add or tweak ROS code

- Put packages under `src/` in this repo, or symlink them there.
- Rebuild only the packages you changed:

```bash
./scripts/sim.sh build my_package
```

or from the sim shell:

```bash
sim_build_select my_package
```

- Then rerun the launch directly from the shell:

```bash
sim_blue
```

You do not need to recreate the container for normal code changes.

## Notes

- The launcher uses `podman`.
- It binds the desktop X11 socket and Xauthority file into the container so Gazebo GUI and RViz can open on the host desktop.
- The container image installs `py_trees`, so the BT nodes do not rely on manual package installation.
- The launch entrypoint is [eurobot_graphical.launch.py](/home/rami/Desktop/Github/EURO_ROS2/src/simulation/launch/eurobot_graphical.launch.py).
