# Maze Solving Robot
## Project Overview

This project is an autonomous differential-drive line-maze solving robot built on an **Arduino Mega 2560 Rev3**. The system is designed to perform a two-pass solve:
1. **Pass 1 (Mapping Run):** Explore an unknown line maze using **Depth-First Search (DFS)**, build a graph representation of intersections, corners, and dead ends with estimated coordinates and edge travel times, and return to the starting node.
2. **Pass 2 (Speed Run):** Compute the optimal route using **Dijkstra's algorithm** based on recorded edge travel times and traverse the maze along the shortest calculated path. *(Note: Pass 2 hardware execution could not be completed before the deadline.)*

- **Demo Video:** [Watch Project Video (Google Drive)](https://drive.google.com/file/d/1WzJ6tl9LU-Pd2nh69GHy-QqaJhvotLUE/view?usp=drive_link)
---

## System Architecture

### 1. Algorithm Software Implementation
The navigation and mapping logic is divided into modular **C** modules so it can be developed and tested independently of the physical sensors and motor drivers.

- **Direction Module:** Converts between relative robot movements and absolute compass directions.
- **Map Module:** Represents intersections, corners, and dead ends as nodes in a graph. Each node stores:
  - Estimated `(X, Y)` coordinates
  - Exit bitmask (bits `0–3` representing straight, right, back, and left)
  - Neighboring node IDs
  - Edge travel times in milliseconds
  - Bidirectional connections, tracking unexplored exits separately from walls
- **Exploration Module (DFS):** Uses depth-first search and a stack to track the active exploration path. Position is estimated from travel time and a calibrated movement speed. Nearby nodes are compared using position and exit information to detect loops, and known connections correct the position estimate during backtracking. The intended mapping run finishes at the starting node.
- **Speed-Run Module (Dijkstra):** Computes the shortest route using recorded edge travel times (without separate turning penalties) and converts absolute compass directions into relative movement commands while checking observed intersections against the map.

#### Key Software Interface
| Function | Description |
| :--- | :--- |
| `explore_start()` | Begins the mapping run (Pass 1). |
| `explore_at_intersection(exits, timeMS, isGoal)` | Processes an intersection during mapping. `exits` is a 4-bit mask (`0`: straight, `1`: right, `2`: back, `3`: left). |
| `run_start(startHeading)` | Calculates the shortest route using the in-memory map after mapping finishes. |
| `run_at_intersection(exits, isGoal)` | Advances the robot along the calculated route during the speed run (Pass 2). |

**Return Codes (both modes):**
- `0` — Straight
- `1` — Right
- `2` — Back
- `3` — Left
- `-1` — Completion
- `-2` — Error

> The map must remain in memory between the mapping run and the speed run.

---

### 2. Sensors
- Uses **3 IR reflectance sensors** (Pins `14`, `16`, `15`) to distinguish black tape from the white floor.
- Outputs an integer value between **`0–7`**, indicating the type of path or intersection currently detected so the navigation modules can respond accordingly.

---

### 3. Actuators & Motor Control
- Two DC gearmotors are controlled over **I²C** via the **Adafruit 16-Channel PWM / Servo Driver (PCA9685 / Motor HAT)** to execute forward driving, smooth line-tracking corrections, and timed `90°` and `180°` turns.
- Movement helper functions:
  - `setWheels()`
  - `halt()`
  - `straighten()`
  - `pivot()`
- Uses calibrated PWM values and a left/right wheel speed multiplier to keep the robot centered on the line and aligned with intersections based on sensor feedback.

---

### 4. Integration & State Machine
- The main program uses a state machine to transition between phases of the solve:
  - **`button_a` (Pin D8):** Initiates Pass 1 (maze exploration/solving) when starting inside the start zone, continuously cycling through sensor polling, algorithm evaluation, and motor commands.
  - **`button_b` (Pin D11):** Intended to initiate Pass 2 (fastest calculated path traversal) after mapping is complete *(not fully completed before deadline)*.
- Service routines were designed to track elapsed time accurately for recording edge weights between graph nodes.

---

## Hardware & Bill of Materials (BOM)

| Component | Manufacturer | Part Number | Qty | Function |
| :--- | :--- | :--- | :---: | :--- |
| Microcontroller Board | Arduino | A000067 (Mega 2560 Rev3) | 1 | Runs the main state machine, sensor polling, and decision logic |
| 16-Channel PWM / Servo Driver | Adafruit | 815 (PCA9685) | 1 | Controls speed and direction of both wheel motors over I²C |
| DC Gearmotors (Dual-Shaft / Micro) | Generic / Pololu | TT-DC-3V-6V / 1573 | 2 | Left and right differential-drive wheel motors |
| IR Reflectance Sensors | Pololu / TCRT5000 | QTR-1RC / TCRT5000 | 3 | Detects black tape vs. white floor (Pins 14, 16, 15) |
| Tactile Pushbuttons (6mm) | Omron | B3F-1000 | 2 | Starts Pass 1 (D8) and Pass 2 (D11) |
| Custom 3D-Printed Chassis | Custom (Lab PLA) | Custom CAD/STL | 1 | Holds electronics, wheels, caster, and 10–15 mm sensor bracket |
| Wheels & Ball Caster | FEETECH / Pololu | FS90R-W / 951 | 1 | 60 mm drive wheels and rear balance caster |
| Battery Pack & Jumper Wires | Generic | 4×AA (6V) + Dupont Wires | 1 | Dedicated servo power rail (V+) with common ground to Arduino |

---

## Evaluation: What Went Right & What Went Wrong

### Algorithm
- **What Went Right:** The direction, map, and exploration modules passed digital tests covering mapping, backtracking, and loop handling. A preliminary Arduino Mega compilation used **2,792 bytes out of 8,192 bytes** of global memory. The modular interface made preparing for hardware integration straightforward.
- **What Went Wrong:** The physical robot did not run reliably enough to validate the algorithms on the real maze before the deadline. As a result, time-based position estimation accuracy and the full mapping-to-speed-run sequence remain unverified on hardware.

### Sensors
- **What Went Right:** Switching from the originally planned 5 sensors down to 3 sensors was sufficient for basic line detection and navigation.
- **What Went Wrong:**
  - Three sensors lacked wider lateral coverage during sharp `90°` turns and fast line recovery, making consistent intersection classification harder.
  - Because the sensors were polled simultaneously while crossing the tape at staggered intervals, detection order caused misreads when moving straight along a path, leading to incorrect intersection evaluations. Temporary patches addressed a few cases but did not permanently resolve the issue.

### Servos & Chassis
- **What Went Right:** The motors communicated reliably with the sensor logic to navigate simple paths and turns up to `90°`.
- **What Went Wrong:**
  - **Battery Drain & Overheating:** Extended testing caused the 4×AA batteries to overheat and lose voltage consistency. Because predefined timed movements depended on consistent motor strength, turns frequently undershot and required constant retuning.
  - **Chassis Misalignment:** Broken mounting points forced the team to glue/tape the motors onto the chassis, introducing directional drift. A software speed multiplier was applied to partially compensate for the bias.

### Integration
- **What Went Right:** The state machine successfully transitioned into exploration mode on `button_a` and continuously executed the loop: *collect sensor data → evaluate path with algorithm → command servos/sensors → repeat*.
