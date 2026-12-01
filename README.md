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
- **Dead-End / Line-Loss Recovery:** When `active == 0`, the robot stops and checks four fresh sensor frames. If the line remains absent, it reverses 0.10 m, then uses encoder feedback to search the backward semicircle (90–270 degrees from its actual starting orientation). It stops turning when the center IR sees valid black readings for three stationary samples. This accommodates heading error and lateral offset rather than assuming an exact 180-degree turn will align the sensors. Reverse and turn searches have time limits (2 and 8 seconds); exhausted recovery stops navigation until reset and reports diagnostic readings. A successful return lowers the branch's priority as `DEAD_END` without recording a rock or creating a false junction link. Sustained lateral line loss is conservatively handled the same way; the sensors alone cannot prove a topological dead end.

### B. Junction Detection, Odometry & Live Graph Mapping
- **Junction Alignment:** Side branches are detected when the outer IR pairs (`ir_line_0` & `ir_line_1` for left, `ir_line_5` & `ir_line_6` for right) drop below `BLACK_THRESH` (`140.0`). Because the IR array sits `0.13 m` ahead of the wheel axle, eLLo drives forward `0.13 m` to center its turning axis on the junction and checks `ir_line_2..4` to confirm whether a straight path exists.
- **Odometry & Junction Identity:** Encoder distance and logical cardinal headings estimate `(x, y)`. A known incoming connection, compatible observed exits, and segment length can identify its expected destination despite up to 0.80 m of position drift. Otherwise a unique, compatible junction within 0.30 m may match; ambiguous candidates are kept separate. Matches re-anchor odometry. The 0.60 m grid is only an initial ID label: conflicting junctions receive distinct IDs. Stable checkpoint entries also re-anchor odometry when revisited from the same direction; opposite entry sides are stored separately. These are conservative heuristics, not a guarantee against all drift or perceptual ambiguity.
- **Bidirectional Graph Construction (`MazeNavigator`):** Each junction stores available cardinal exits as `None` (unexplored), `"VISITED"`, `"BLOCKED"`, or a connected neighbor tuple `(nx, ny)`. Whenever eLLo reaches a new node via `last_move = (prev_node, prev_dir)`, both the forward edge and the reverse edge `(prev_dir + 180) % 360` are linked in the adjacency map.

### C. Branch Selection & Penalty Strategy
When the next target has been seen and is reachable through mapped roads,
`route_to_checkpoint()` reads a cached `(next_direction, remaining_metres)` entry.
One reverse Dijkstra per known color computes entries for every reachable node,
using encoder-measured segment lengths. `route_tables[color][node]` exposes them;
the target has `(None, 0)` and unreachable nodes have no entry. Graph/target changes
invalidate the tables and the next route decision rebuilds them once for all
known colors. Repeated unchanged queries do not search the graph. If sensors
cannot see the cached first exit, a constrained search looks for a usable alternate
without assuming a route through that exit; `CACHED EXIT UNAVAILABLE` identifies
this condition in the console.
This selects the shortest **estimated distance in the known map**, not a
guaranteed fastest-time route through undiscovered roads. An incoming road is
available as a U-turn. If no known target route exists, exploration uses the
following score:

Exploration first takes a local untried exit. If all local exits are known,
it routes through the measured graph to the nearest waypoint with an untried
exit. If none is reachable, it favors a usable onward road over an immediate
U-turn; a zero reverse-direction visit counter alone no longer makes the robot
undo its last move. U-turns remain available for known targets, reachable
unexplored exits, and necessary backtracking. Decision logs distinguish
`NEW EXIT`, `ROUTE TO UNEXPLORED EXIT`, `EXPLORE ONWARD`, `BACKTRACK`, and
`KNOWN TARGET ROUTE`. These searches run at junction decisions, not per frame.
At every junction, candidate exits are ranked using a lowest-score-first priority function (`branch_score(d)`):

$$\text{Score}(d) = \text{BaseStateCost} + (\text{EdgeVisits} \times 25) + \text{DirectionalBias}$$

- **Unexplored Priority (`BaseStateCost`):** Unexplored branches (`None`) receive `0`, already-visited branches receive `25`, and known dead ends receive `75`. This favors local unexplored exits; it is not breadth-first search.
- **Visit Penalty (`EdgeVisits * 25`):** Each departure increments its directed-edge counter. This discourages repeated exploration of the same branch without guaranteeing complete exploration. Known-target shortest routes do not use this penalty.
- **Blocked-Edge Exclusion:** Explicitly blocked exits are removed from route and junction choices. A known blocked connection is marked at both ends. If all available exits are blocked, navigation stops. The nearby-rock directional filter remains an additional exploration heuristic.
- **Quadrant Search Bias (`DirectionalBias`):** Once **GREEN** and **RED** are cleared (`target_idx >= 2`), a mild bias (`+15` for West `180°`, `+5` for South `270°`) gently favors North/East exploration while still allowing West/South detours whenever an area is blocked or exhausted.

### D. Rock Obstacle Detection & Path Re-Centering
- **Recovery Arrival Memory:** After finding a clear recovery direction, the controller retains the incoming road direction until the next junction or checkpoint. That arrival marks an unknown incoming exit as `VISITED`, preserves existing connections and `BLOCKED` states, and consumes the marker once. It deliberately does not invent a graph connection from the pre-rock departure, since recovery may pass an undetected junction. `RECOVERY ARRIVAL` logs show the node and incoming direction. If no clear recovery road is found, navigation stops rather than recording a fictitious traversal.
- **Safe Stop & Graph Blocking:** When `front_obstacle_sensor` exceeds `55.0` (outside the post-recovery cooldown window), eLLo stops immediately before contacting the rock and marks `last_move` as `"BLOCKED"` in both the adjacency graph and `blocked_spots`.
- **Reverse & 90° Step Search (`recover_from_rock`):** eLLo reverses `0.08 m` to give its chassis clearance, then rotates in `90°` increments (`turn_angle` using encoder feedback). After each `90°` turn, `has_clear_path()` checks that a black line is visible under `ir_line_1..5` and the front sensor is clear (`<= 55.0`).
- **Centering on the Middle IR Sensor (`center_line_on_middle_ir`):** Because a `90°` turn after reversing can leave the guide line slightly off-center under the outer/inner sensors (which could cause the next junction to be missed), eLLo executes a fine low-speed sweep (`±1.5 rad/s`) until `ir_line_3` (the exact center sensor) locks onto the black line before resuming PD line tracking.

### E. Checkpoint Recognition & Mission Completion
- **Checkpoint Memory:** Every color confirmed for five consecutive frames is recorded, even out of order. Named checkpoint waypoints split roads between junctions, retain the first observed odometry position and connect traversed segments in both directions. Mission progress still requires GREEN → RED → BLUE → YELLOW. At a newly completed checkpoint, a known next target can trigger an immediate U-turn rather than waiting for another junction. Memory is kept in RAM during the run and resets with the controller.
- **Planner Cost:** Color tables rebuild only after mapped connections, distances, blocked/dead-end states or known colors change, at the next decision. Storage is at most four entries per mapped node. Exploration searches and the unavailable-exit fallback also run only at decisions. The regular sensor loop adds only constant-time distance accounting, without graph searches or disk writes. Motor speed and PD gains are unchanged. A 0.20 m travel guard prevents the same junction triggering again immediately after a turn.
- **Lighting-Invariant Color Classification:** Both downward floor cameras (`checkpoint_color_left` and `checkpoint_color_right`) sample their center `4 × 4` pixels and normalize RGB channels (`r / total`, `g / total`, `b / total`) to distinguish **GREEN**, **RED**, **BLUE**, and **YELLOW** from dark shadows and brown terrain.
- **Dual-Camera Agreement & Debouncing:** A color is accepted only when both cameras agree for `5` consecutive frames and matches the current target in `["GREEN", "RED", "BLUE", "YELLOW"]`. Out-of-order pads are ignored without advancing progress.
- **Final Stop:** Upon confirming **YELLOW**, eLLo drives forward `0.30 m` so its entire ground footprint rests inside the pad, sets both wheel velocities to `0.0 rad/s`, and logs `MISSION COMPLETE`.
