# Mechanism Command Flow — Static Backup Approach

## Overview

This workspace implements a **static navigation backup** for the Eurobot 2026 competition. Instead of dynamic decision-making, the robot follows a predefined list of waypoints and executes ESP32 mechanism sequences at specific locations.

The behavior tree (BT) runs in two variants:
- **Blue side**: `simple_aruco_bt_blue.py`
- **Yellow side**: `simple_aruco_bt_yellow.py`

---

## Architecture

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        BEHAVIOR TREE (ROS2)                            │
│  simple_aruco_bt_blue.py / simple_aruco_bt_yellow.py                   │
│                                                                         │
│  1. Navigates through static waypoint list (point_list)                │
│  2. At each waypoint, looks up action_map for an ESP32 sequence name   │
│  3. Publishes action name (String) to /mechanism/action_command        │
└────────────────────────────┬────────────────────────────────────────────┘
                             │  std_msgs/String
                             │  e.g. "seq_pickup1_fwd_pickup2"
                             ▼
┌─────────────────────────────────────────────────────────────────────────┐
│               MECHANISM ACTION CONTROLLER (ROS2)                       │
│  mecanisme/mechanism_action_controller.py                              │
│                                                                         │
│  Subscribes: /mechanism/action_command (String)                        │
│  Publishes:  /ros_can_interface/mechanism_command (UInt8)              │
│                                                                         │
│  Maps action names to CAN command IDs:                                 │
│    "seq_pickup1_fwd_pickup2"     → 0x20                                │
│    "seq_fwd_pickup1_bwd_pickup2" → 0x21                                │
│    "seq_3_both_normal"           → 0x22                                │
│    "seq_3_both_inverse"          → 0x23                                │
│    "seq_3_mixed_n1_i2"           → 0x24                                │
│    "seq_3_mixed_i1_n2"           → 0x25                                │
│    "init_pos"                    → 0xFF                                │
└────────────────────────────┬────────────────────────────────────────────┘
                             │  std_msgs/UInt8
                             │  e.g. 0x20
                             ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    CAN SEND MESSAGE (ROS2)                             │
│  ros_can_interface/can_sendMessage.py                                  │
│                                                                         │
│  Subscribes: /ros_can_interface/mechanism_command (UInt8)              │
│  Sends CAN frame: ID=0x100, data=[command_id, 0, 0, 0, 0, 0, 0, 0]   │
│                                                                         │
│  Also handles STM32 navigation messages on a separate subscription.    │
└────────────────────────────┬────────────────────────────────────────────┘
                             │  CAN Bus (500 kbps)
                             │  Arbitration ID: 0x100
                             ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                         ESP32 (Firmware)                               │
│  esp32.ino                                                             │
│                                                                         │
│  Receives CAN ID 0x100 in loop(), dispatches to sequence:             │
│    0x20 → seq_pickup1_fwd_pickup2()                                    │
│    0x21 → seq_fwd_pickup1_bwd_pickup2()                                │
│    0x22 → seq_3_both_normal()                                          │
│    0x23 → seq_3_both_inverse()                                         │
│    0x24 → seq_3_mixed_n1_i2()                                          │
│    0x25 → seq_3_mixed_i1_n2()                                          │
│    0xFF → init_pos()                                                   │
│                                                                         │
│  On completion, sends status on CAN ID 0x103, data[0] = same code     │
└────────────────────────────┬────────────────────────────────────────────┘
                             │  CAN Bus (500 kbps)
                             │  Arbitration ID: 0x103
                             ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                   CAN RECEIVE MESSAGE (ROS2)                           │
│  ros_can_interface/can_receiveMessage.py                               │
│                                                                         │
│  Listens for CAN ID 0x103 → Mechanism_callback()                      │
│  Publishes: /mechanism/action_completed (Bool)                         │
│    True  = valid completion code (0x20-0x25, 0xFF)                     │
│    False = unknown status code                                         │
└────────────────────────────┬────────────────────────────────────────────┘
                             │  std_msgs/Bool
                             ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                        BEHAVIOR TREE (ROS2)                            │
│  mechanism_completion_callback() sets                                   │
│  blackboard.mechanism_action_completed = True/False                    │
│  → ExecuteWaypointAction proceeds to next waypoint                     │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## ESP32 Command Reference

All commands are sent over CAN bus at 500 kbps. The ESP32 receives on arbitration ID `0x100` and responds on `0x103`.

| Command Name | CAN data[0] | Description |
|---|---|---|
| `seq_pickup1_fwd_pickup2` | `0x20` | **Pickup Seq 1**: Rail backward → Pickup 1 (store internally) → Rail forward → Pickup 2 (active hold) |
| `seq_fwd_pickup1_bwd_pickup2` | `0x21` | **Pickup Seq 2**: Rail forward → Pickup 1 (store internally) → Rail backward → Pickup 2 (active hold) |
| `seq_3_both_normal` | `0x22` | **Drop Seq (Both Flat)**: Rail backward → Drop 1 (from arms) → Rail forward → Drop 2 (from storage, flat orientation) |
| `seq_3_both_inverse` | `0x23` | **Drop Seq (Both Dump)**: Rail backward → Drop 1 (from arms) → Rail forward → Drop 2 (from storage, dump orientation) |
| `seq_3_mixed_n1_i2` | `0x24` | **Drop Seq (Mixed)**: Same as above but Internal 1: Flat, Internal 2: Dump |
| `seq_3_mixed_i1_n2` | `0x25` | **Drop Seq (Mixed)**: Same as above but Internal 1: Dump, Internal 2: Flat |
| `init_pos` | `0xFF` | **Initialize**: All servos to home position, pump off, valves closed |

### ESP32 Response Codes (CAN ID 0x103)

The ESP32 echoes back the command code on completion:
- `0xFF` → Init complete
- `0x20` → Sequence 1 complete
- `0x21` → Sequence 2 complete
- `0x22` → Sequence 3 (Normal) complete
- `0x23` → Sequence 3 (Inverse) complete
- `0x24` → Sequence 3 (Mixed N1/I2) complete
- `0x25` → Sequence 3 (Mixed I1/N2) complete

---

## ROS2 Topic Map

| Topic | Type | Publisher | Subscriber | Purpose |
|---|---|---|---|---|
| `/mechanism/action_command` | `String` | BT nodes | `mechanism_action_controller` | BT sends ESP32 sequence name |
| `/ros_can_interface/mechanism_command` | `UInt8` | `mechanism_action_controller` | `can_sendMessage` | Controller sends CAN command ID |
| `/mechanism/action_completed` | `Bool` | `can_receiveMessage` | BT nodes | ESP32 completion feedback |
| `/ros_can_interface/master_nav` | `MasterNavigationMessage` | BT nodes | `can_sendMessage` | Navigation commands to STM32 |
| `ros_can_interface/navigator_nav` | `NavigatorNavigationMessage` | `can_receiveMessage` | BT nodes | STM32 position/state feedback |

---

## Behavior Tree Structure

```
Root (Sequence, memory=True)
├── Initialization (Sequence, memory=True)
│   ├── WaitForNavigatorInit    — Wait for STM32 state == 8
│   ├── CheckNavigatorReady     — Send initial nav, wait for state == 1
│   └── WaitForSignal           — Wait for jack signal (start trigger)
│
└── NavigationOrFinish (Selector, memory=False)
    ├── CheckAllPointsDone      — If all done → STOP → SUCCESS
    └── PointLoop (FailureIsRunning decorator)
        └── ExecuteNavigationLoop (Sequence, memory=True)
            ├── SendNavigationOrder    — Send next waypoint to STM32
            ├── WaitForDestination     — Wait for arrival (state 1 after 2/3)
            └── ExecuteWaypointAction  — Send ESP32 command, wait for completion
                                        → Increment point_index
                                        → Return FAILURE to loop back
```

### Waypoint Execution Flow

For each waypoint in `point_list`:
1. **SendNavigationOrder**: Reads `point_list[current_point_index]`, converts m→mm, sends to STM32
2. **WaitForDestination**: Monitors STM32 state until arrival (state transitions: 1→2/3→1)
3. **ExecuteWaypointAction**: Looks up `action_map[current_point_index]`, sends the ESP32 sequence name via `/mechanism/action_command`, waits for `/mechanism/action_completed` = True, then increments `current_point_index`

---

## How to Add/Modify Waypoints

Edit the `Blackboard` class in the relevant BT script:

```python
# In simple_aruco_bt_blue.py or simple_aruco_bt_yellow.py
self.point_list = [
    (x_meters, y_meters, angle_degrees, is_forward),
    # ...
]

self.action_map = {
    0: 'seq_pickup1_fwd_pickup2',   # ESP32 command at waypoint 0
    1: 'seq_3_both_normal',         # ESP32 command at waypoint 1
    # Omit index to skip mechanism action at that waypoint
}
```

**Valid action names** for `action_map` values:
- `'seq_pickup1_fwd_pickup2'`
- `'seq_fwd_pickup1_bwd_pickup2'`
- `'seq_3_both_normal'`
- `'seq_3_both_inverse'`
- `'seq_3_mixed_n1_i2'`
- `'seq_3_mixed_i1_n2'`
- `'init_pos'`

---

## Nodes to Launch

For the static backup approach, launch these nodes:

```bash
# Terminal 1: CAN interface (both send & receive)
ros2 run ros_can_interface can_sendMessage
ros2 run ros_can_interface can_receiveMessage

# Terminal 2: Mechanism action controller
ros2 run mecanisme mechanism_action_controller

# Terminal 3: Behavior tree (choose one)
ros2 run eurobot2026_bt simple_aruco_bt_blue    # Blue side
ros2 run eurobot2026_bt simple_aruco_bt_yellow  # Yellow side
```

---

## Bugs Fixed

1. **Topic mismatch (CRITICAL)**: `mechanism_action_controller` published to `ros_can_interface/mechanism_command` but `can_sendMessage` subscribed to `/ros_can_interface/esp32_mechanism_cmd`. Unified to `/ros_can_interface/mechanism_command`.

2. **Command ID mismatch (CRITICAL)**: `mechanism_action_controller` mapped actions to IDs (0x01, 0x02, 0x11-0x14, 0x21-0x22) that don't exist on the ESP32. Updated to use the actual ESP32 command IDs (0x20-0x25, 0xFF).

3. **Blue BT crash (ValueError)**: `SendNavigationOrder` unpacked 4 values `(x, y, theta, isforward)` from 3-tuple `point_list` entries. Added `isforward` to all `point_list` tuples in both BTs.

4. **Invalid action names**: BT `action_map` referenced non-existent actions (`'pickup'`, `'drop'`, `'flip1'`-`'flip4'`, `'deploy_cursor'`, `'retract_cursor'`). Updated to use actual ESP32 sequence names.

5. **Flipper commands in WaitForDestination**: Removed references to `'flip1'`-`'flip4'` which don't exist on the ESP32. All mechanism actions are now handled through `ExecuteWaypointAction` using valid ESP32 sequences.
