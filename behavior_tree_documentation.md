# Behavior Tree Structure - Yellow Robot

## Visual Tree Structure

```
Root [Sequence, memory=True]
│
├── Initialization [Sequence, memory=True]
│   ├── WaitForNavigatorInit
│   ├── CheckNavigatorReady
│   └── WaitForSignal
│
└── NavigationOrFinish [Selector, memory=False]
    ├── CheckAllPointsDone
    └── PointLoop [FailureIsRunning Decorator]
        └── ExecuteNavigationLoop [Sequence, memory=True]
            ├── SendNavigationOrder
            ├── WaitForDestination
            └── ExecuteWaypointAction
```

---

## Node Types Legend

- **Sequence** (→): Executes children left-to-right. SUCCESS only if ALL children succeed. Stops at first FAILURE.
- **Selector** (?): Tries children left-to-right. SUCCESS if ANY child succeeds. Stops at first SUCCESS.
- **FailureIsRunning** (↻): Converts FAILURE → RUNNING (creates a loop). SUCCESS passes through.
- **memory=True**: Remembers which child was running; doesn't restart from beginning.
- **memory=False**: Restarts from first child every tick.

---

## Detailed Behavior Explanations

### 🎯 **Root [Sequence]**
- **Type**: Sequence with memory
- **Purpose**: Top-level orchestrator - runs initialization once, then navigation loop
- **Flow**: Init → Navigation → Done

---

### 📋 **1. Initialization Phase**

#### **Initialization [Sequence]**
- **Type**: Sequence with memory
- **Purpose**: Ensures robot is fully ready before starting mission
- **Runs**: Once at startup (memory prevents re-execution)

---

#### 1.1 **WaitForNavigatorInit**
```python
Status: RUNNING → SUCCESS
Condition: navigator_state == 8
```
**What it does:**
- Continuously sends ACK signals to STM32
- Waits for STM32 navigator to initialize (state 8)
- **Returns SUCCESS** when STM32 reaches init state
- **Blocks** until condition is met

**Why it matters:** Ensures STM32 is powered up and ready to receive commands

---

#### 1.2 **CheckNavigatorReady**
```python
Status: RUNNING → SUCCESS
Condition: navigator_state == 1 or 3
```
**What it does:**
- Sends initial navigation command to (300mm, 1800mm, θ=270°) - **ONLY ONCE**
- Sends ACK signals to STM32
- Waits for navigator to acknowledge (state 1 or 3)
- **Returns SUCCESS** when STM32 is ready

**Why it matters:** Verifies STM32 can process navigation commands and is in ready state

---

#### 1.3 **WaitForSignal**
```python
Status: RUNNING → SUCCESS
Condition: True (currently bypassed)
```
**What it does:**
- **Currently**: Immediately returns SUCCESS (jack signal check disabled)
- **When enabled**: Waits for physical jack to be removed (start signal)
- Sets `init_done = True` on blackboard

**Why it matters:** Prevents robot from moving until match starts (Eurobot rules)

---

### 🚀 **2. Navigation Phase**

#### **NavigationOrFinish [Selector]**
- **Type**: Selector (no memory)
- **Purpose**: Choose between "mission complete" or "keep navigating"
- **Logic**: Try CheckAllPointsDone first → if fails, run PointLoop

---

#### 2.1 **CheckAllPointsDone**
```python
Status: FAILURE or SUCCESS
Condition: all_points_done == True
```
**What it does:**
- Checks if all 10 waypoints completed
- If yes: Sends STOP signal to STM32, returns **SUCCESS**
- If no: Returns **FAILURE** (Selector tries next child)

**Why it matters:** Gracefully ends mission and stops robot when done

---

#### 2.2 **PointLoop [FailureIsRunning]**
- **Type**: Decorator (converts FAILURE → RUNNING)
- **Purpose**: Creates infinite loop for waypoint execution
- **How it works**:
  - Child returns **FAILURE** → Decorator returns **RUNNING** (loop continues)
  - Child returns **SUCCESS** → Decorator returns **SUCCESS** (loop exits)

**Why it matters:** Keeps executing waypoints until all complete

---

### 🔄 **3. Navigation Loop (ExecuteNavigationLoop)**

#### **ExecuteNavigationLoop [Sequence]**
- **Type**: Sequence with memory
- **Purpose**: Navigate to ONE waypoint, perform action, advance counter
- **Flow**: Send Nav → Wait Arrival → Do Action → (repeat)

---

#### 3.1 **SendNavigationOrder**
```python
Status: RUNNING → SUCCESS
Triggers on: First tick per waypoint
```
**What it does:**
1. Checks if `current_point_index >= 10` → Sets `all_points_done=True`, returns SUCCESS
2. Gets waypoint from `point_list[current_point_index]`
3. Converts (x, y, θ) from meters to millimeters
4. Sends navigation command to STM32 **ONCE**
5. Waits for STM32 to acknowledge (state 2 or 3)
6. Sets `navigation_started = True`
7. Returns **SUCCESS** when STM32 busy

**Example:**
```
Point 0: (1.15m, 1.07m, 270°) → STM32 receives (1150mm, 1070mm, 270°)
```

**Why it matters:** Tells STM32 where to go next

---

#### 3.2 **WaitForDestination**
```python
Status: RUNNING → SUCCESS or FAILURE
Monitors: navigator_state
```
**What it does:**
1. Sends ACK if STM32 in state 3 (busy, needs ACK)
2. Returns **RUNNING** while state 2/3 (robot moving)
3. When state == 1 AND navigation_started:
   - Logs arrival
   - Sends ACK to STM32
   - **Activates flipper commands** (if mechanism connected):
     - Point 1: flip1 + flip2 (first pantry)
     - Point 3: flip1 + flip3 (before cursor)
     - Point 5: flip2 + flip4 (second pantry)
     - Point 7: flip3 + flip4 (third pantry)
   - Returns **SUCCESS**
4. Returns **FAILURE** if blockage detected (state 9/10)

**Why it matters:** Waits for navigation to complete and triggers flipper pre-positioning

---

#### 3.3 **ExecuteWaypointAction**
```python
Status: RUNNING → SUCCESS or FAILURE
Action map: {0:'pickup', 1:'drop', 2:'pickup', ...}
```
**What it does:**
1. Checks `action_map[current_point_index]` for action
2. **If no action**: Logs "No mechanism action" → skip to step 4
3. **If mechanism_connected == False**: Logs "Skipping action" → skip to step 4
4. **If mechanism_connected == True**:
   - Sends action command to ESP32 (e.g., 'pickup', 'drop', 'deploy_cursor')
   - Waits for `/mechanism/action_completed` message
   - Returns **RUNNING** while waiting
5. **When done**: Increments `current_point_index++`
6. If `current_point_index >= 10`: Sets `all_points_done=True`, returns **SUCCESS**
7. Otherwise: Returns **FAILURE** (triggers loop to next waypoint)

**Action Examples:**
- Point 0: `'pickup'` → Arms down, activate EV, collect crates
- Point 1: `'drop'` → Release crates into pantry
- Point 3: `'deploy_cursor'` → Extend cursor mechanism

**Why it matters:** Executes mechanism tasks at each waypoint and advances to next point

---

## Execution Flow Example

### Scenario: Robot navigating to Point 0 (first pickup)

```
Tick 1-N: [Initialization]
  WaitForNavigatorInit → RUNNING (waiting for state 8)
  
Tick M: [Init Complete]
  WaitForNavigatorInit → SUCCESS ✓
  CheckNavigatorReady → RUNNING (sends nav command, waits state 1)
  
Tick M+K:
  CheckNavigatorReady → SUCCESS ✓
  WaitForSignal → SUCCESS ✓ (bypassed)
  
Tick M+K+1: [Navigation Starts]
  CheckAllPointsDone → FAILURE (0/10 complete)
  PointLoop → ExecuteNavigationLoop:
    SendNavigationOrder → Sends (1150, 1070, 270°), waits ACK
    
Tick M+K+2:
    SendNavigationOrder → SUCCESS ✓ (STM32 state 2)
    WaitForDestination → RUNNING (robot moving)
    
Tick M+K+3...M+K+100:
    WaitForDestination → RUNNING (state still 2/3)
    
Tick M+K+101: [Arrival]
    WaitForDestination → SUCCESS ✓ (state 1)
    ExecuteWaypointAction → Checks action_map[0] = 'pickup'
    
If mechanism_connected == False:
    ExecuteWaypointAction → Logs "Skipping pickup"
    ExecuteWaypointAction → current_point_index = 1
    ExecuteWaypointAction → FAILURE (loop to next point)
    
Tick M+K+102: [Next Point]
    SendNavigationOrder → Sends Point 1: (1050, 800, 180°)
    ...
```

---

## Key Design Features

### ✅ **Memory Management**
- **Initialization** has memory → Runs only once, never repeats
- **ExecuteNavigationLoop** has memory → Doesn't restart mid-waypoint
- **NavigationOrFinish** has NO memory → Re-checks completion every tick

### ✅ **Mechanism Bypass**
```python
if not self.blackboard.mechanism_connected:
    # Skip all mechanism actions
    # Robot navigates through all 10 points without blocking
```

### ✅ **State Machine Integration**
STM32 Navigator States:
- **State 1**: Ready/Idle
- **State 2**: Busy (navigating)
- **State 3**: Busy (needs ACK)
- **State 8**: Initializing
- **State 9/10**: Blockage detected

### ✅ **Non-blocking Flippers**
- Flipper commands sent during navigation (WaitForDestination)
- Main mechanism actions (pickup/drop) sent after arrival (ExecuteWaypointAction)

---

## Waypoint Mission Plan

| Point | Location (m) | Angle | Action | Flippers |
|-------|-------------|-------|--------|----------|
| 0 | (1.15, 1.07) | 270° | pickup | - |
| 1 | (1.05, 0.80) | 180° | drop | flip1+2 |
| 2 | (1.10, 0.42) | 270° | pickup | - |
| 3 | (1.50, 0.16) | 180° | deploy_cursor | flip1+3 |
| 4 | (0.70, 0.16) | 180° | retract_cursor | - |
| 5 | (0.70, 0.37) | 270° | drop | flip2+4 |
| 6 | (0.42, 0.40) | 180° | pickup | - |
| 7 | (0.35, 0.80) | 180° | drop | flip3+4 |
| 8 | (0.42, 1.20) | 180° | pickup | - |
| 9 | (0.30, 0.60) | 90° | drop | - |

**Total**: 10 waypoints with 10 actions (all currently bypassed if mechanism_connected=False)

---

## Current Configuration

```python
mechanism_connected = False  # ⚠️ All mechanism actions bypassed
jack_state = True            # ⚠️ Jack check bypassed (always True)
```

**Behavior**: Robot will navigate through all 10 points without waiting for mechanism
