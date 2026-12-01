# REIDBOTS: Mission K-391 — Round 01 (The Virtual Expedition)

Autonomous navigation controller for **eLLo** in **Webots R2025a**, developed to explore an unknown branching maze, avoid rock obstacles, and confirm the floor checkpoints in the required order (**GREEN → RED → BLUE → YELLOW**).

---

## 1. Environment, Dependencies & Entry Point

- **Simulator:** Webots R2025a
- **Programming Language:** Python 3 (bundled Webots R2025a Python runtime)
- **Controller Entry Point:** `controllers/ello_starter/ello_starter.py` (`main()`)
- **Dependencies:** Webots `controller` API (`Robot`, `Camera`) and Python standard library modules (`collections`, `heapq`, `math`, `sys`). No external packages or internet access are required during execution.

---

## 2. How to Build and Run

1. Open Webots **R2025a** and load the mission world (`worlds/mission_k391_round01.wbt` or any valid K-391 evaluation world).
2. Place `ello_starter.py` inside `controllers/ello_starter/` and verify that the eLLo robot's `controller` field is set to `ello_starter`.
3. Reset the simulation to the starting pose (`START` zone) and start playback.
4. The controller initializes `rgb_status_led` to **GREEN**, navigates autonomously, updates the LED after each confirmed checkpoint, and halts both drive wheels inside **YELLOW** upon completion.

---

## 3. Navigation Architecture & Algorithms

Additional practice: [four hackathon stress-test worlds and run checklist](docs/TEST_WORLDS.md).

### A. Line Tracking & Line Re-Acquisition
- **Weighted PD Line Follower:** Uses the 7 downward IR sensors (`ir_line_0` to `ir_line_6`) with symmetric weights `[-3, -2, -1, 0, 1, 2, 3]`. Reflectance values are inverted (`220.0 - v`) so the black line produces a stronger signal than the brown ground, and a Proportional-Derivative controller (`Kp = 2.5`, `Kd = 1.0`) adjusts left and right wheel speeds smoothly.
- **Line-Loss Sweep Recovery:** If all 7 IR sensors lose the black line (`active == 0`), the robot performs a bounded left-right-left in-place sweep until one of the center IR sensors (`ir_line_2`, `ir_line_3`, `ir_line_4`) reacquires the track.

### B. Junction Detection, Odometry & Live Graph Mapping
- **Junction Alignment:** Side branches are detected when the outer IR pairs (`ir_line_0` & `ir_line_1` for left, `ir_line_5` & `ir_line_6` for right) drop below `BLACK_THRESH` (`140.0`). Because the IR array sits `0.13 m` ahead of the wheel axle, eLLo drives forward `0.13 m` to center its turning axis on the junction and checks `ir_line_2..4` to confirm whether a straight path exists.
- **Odometry & Grid-Snapped Node Recording:** Wheel encoder deltas (`left_wheel_encoder`, `right_wheel_encoder`) and logical cardinal headings (`0°` East, `90°` North, `180°` West, `270°` South) are integrated to track `(x, y)` position. Coordinates are quantized onto a `0.60 m` grid (`round(x / 0.60), round(y / 0.60)`) to prevent odometry drift from creating duplicate nodes for the same physical intersection.
- **Bidirectional Graph Construction (`MazeNavigator`):** Each junction stores available cardinal exits as `None` (unexplored), `"VISITED"`, `"BLOCKED"`, or a connected neighbor tuple `(nx, ny)`. Whenever eLLo reaches a new node via `last_move = (prev_node, prev_dir)`, both the forward edge and the reverse edge `(prev_dir + 180) % 360` are linked in the adjacency map.

### C. Branch Selection & Penalty Strategy
At every junction, candidate exits are ranked using a lowest-score-first priority function (`branch_score(d)`):

$$\text{Score}(d) = \text{BaseStateCost} + (\text{EdgeVisits} \times 25) + \text{DirectionalBias}$$

- **Unexplored Priority (`BaseStateCost`):** Unexplored branches (`None`) receive `0`, while already-visited branches receive `25`. This forces breadth-first exploration of new paths before backtracking.
- **Loop-Prevention Visit Penalty (`EdgeVisits * 25`):** Every traversal of a directed edge increments its visit counter and adds `+25` per visit. Without this penalty, the robot could oscillate repeatedly between two adjacent junctions when dead ends occur; the cumulative penalty guarantees the robot progressively backs out of explored subgraphs toward unvisited branches.
- **Blocked-Edge Exclusion:** Any branch marked `"BLOCKED"` (or within `0.55 m` of a recorded rock spot in that direction) receives a score of $10^9$ so it is never re-selected.
- **Quadrant Search Bias (`DirectionalBias`):** Once **GREEN** and **RED** are cleared (`target_idx >= 2`), a mild bias (`+15` for West `180°`, `+5` for South `270°`) gently favors North/East exploration while still allowing West/South detours whenever an area is blocked or exhausted.

### D. Rock Obstacle Detection & Path Re-Centering
- **Safe Stop & Graph Blocking:** When `front_obstacle_sensor` exceeds `55.0` (outside the post-recovery cooldown window), eLLo stops immediately before contacting the rock and marks `last_move` as `"BLOCKED"` in both the adjacency graph and `blocked_spots`.
- **Reverse & 90° Step Search (`recover_from_rock`):** eLLo reverses `0.08 m` to give its chassis clearance, then rotates in `90°` increments (`turn_angle` using encoder feedback). After each `90°` turn, `has_clear_path()` checks that a black line is visible under `ir_line_1..5` and the front sensor is clear (`<= 55.0`).
- **Centering on the Middle IR Sensor (`center_line_on_middle_ir`):** Because a `90°` turn after reversing can leave the guide line slightly off-center under the outer/inner sensors (which could cause the next junction to be missed), eLLo executes a fine low-speed sweep (`±1.5 rad/s`) until `ir_line_3` (the exact center sensor) locks onto the black line before resuming PD line tracking.

### E. Checkpoint Recognition & Mission Completion
- **Lighting-Invariant Color Classification:** Both downward floor cameras (`checkpoint_color_left` and `checkpoint_color_right`) sample their center `4 × 4` pixels and normalize RGB channels (`r / total`, `g / total`, `b / total`) to distinguish **GREEN**, **RED**, **BLUE**, and **YELLOW** from dark shadows and brown terrain.
- **Dual-Camera Agreement & Debouncing:** A color is accepted only when both cameras agree for `5` consecutive frames and matches the current target in `["GREEN", "RED", "BLUE", "YELLOW"]`. Out-of-order pads are ignored without advancing progress.
- **Final Stop:** Upon confirming **YELLOW**, eLLo drives forward `0.30 m` so its entire ground footprint rests inside the pad, sets both wheel velocities to `0.0 rad/s`, and logs `MISSION COMPLETE`.
