# Eurobot 2026: simulation

The table, the crates and our main robot in Gazebo, with the real strategy running on top. The software team could test a match while the robot was still being built.

It was made for the IEEE RAS INSAT team, which played the finals in La Roche-sur-Yon. The ROS 2 packages of the robot are the work of the whole team.

## Two ways to run a match

| Mode | What runs | When |
|---|---|---|
| Graphical | Gazebo, RViz and the strategy | to see the robot move on the table |
| Software only | the strategy, with fake sensors and motors | fast checks, without a graphics card |

Fake nodes replace the hardware: the start cord, the wheels, the arms, the camera and the other robot. They can also go wrong on purpose. For example, an opponent can appear after ten seconds, or the arms can fail on a given action.

## How the robot decides

The strategy is a behaviour tree written with `py_trees`:

```mermaid
flowchart LR
  camera[Camera] -- colours of the crates --> bt[Behaviour tree]
  lidar[Lidar] -- opponent nearby --> bt
  bt -- next point --> can[CAN bus]
  bt -- arm sequence --> can
  can --> stm[STM32: wheels]
  can --> esp[ESP32: arms]
```

It waits for the wheels and the start cord, then goes from point to point. At each one it asks the arms for a sequence: pick up, turn over or drop crates. It stops when the lidar sees the opponent in the way.

## Run it

You need Linux with a desktop, and [Podman](https://podman.io). ROS 2 Humble and Gazebo Fortress are inside the container.

```bash
./scripts/sim.sh up               # builds the image the first time
./scripts/sim.sh launch blue_bt   # or yellow_bt, or static_nav
./scripts/sim.sh down
```

Without graphics:

```bash
./scripts/sim.sh software-only blue_bt
```

`./scripts/sim.sh help` lists the rest. Working inside the container is explained in [docs/graphical_simulation.md](docs/graphical_simulation.md).

## The table

Sizes, colours, number of crates and marker numbers come from the rules. They are written once, in `src/eurobot_gazebo/config/ground_truth.json`, and the launcher refuses to start if the Gazebo world does not match them. The list is in [docs/simulation_ground_truth.md](docs/simulation_ground_truth.md).

## The packages

| Package | Content |
|---|---|
| `eurobot2026_bt` | the behaviour trees, blue and yellow, and simpler versions kept as a backup |
| `simulation` | the fake nodes and the launch files |
| `eurobot_gazebo`, `eurobot_description` | the world and the robot |
| `ros_can_interface`, `ros_custom_messages` | messages to and from the STM32 and the ESP32 |
| `mecanisme` | the arm sequences |
| `vision_color_mapper`, `lidar_scripts` | the camera and the lidar |
| `jack_signal`, `subscriber_pkg` | the start cord, and a small test node |

`esp32.ino` is the firmware of the arms.

The robot's motion is simplified: the arms do not really touch the crates.

## Licence

MIT, see [LICENSE](LICENSE). Some packages declare Apache 2.0 in their `package.xml`.
