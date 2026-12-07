# REIDBOTS: Mission K-391 — Round 01

**Team:** Trinity  
**Controller entry point:** `controllers/ello_starter/ello_starter.py` — `main()`

## Requirements

- Webots R2025a with Python 3 configured.
- Webots `controller` API and Python standard library only. No additional Python packages are required.
- No compilation is needed.

## Run instructions

1. Extract the project while preserving its folder structure and relative paths.
2. Open `worlds/mission_k391_round01.wbt` in Webots R2025a.
3. Set the eLLo robot's `controller` field to `ello_starter`. Leave `controllerArgs` empty; no command-line arguments or additional configuration are required for the supplied world.
4. Reset the simulation to the START pose and press Play or Fast.

The controller runs autonomously. Its map and checkpoint progress are stored in memory and cleared when the controller restarts.

## Controller behavior

- **Line following:** Seven IR sensors provide a weighted line-position error. A PD controller adjusts the two wheel speeds to follow the black line.
- **Junction decisions:** The controller records junctions, available exits, and encoder-measured road lengths. It remembers discovered checkpoint locations and uses cached Dijkstra routes to reach the current target along the shortest estimated path in the known map. When no target route is available, it explores unvisited exits. Blocked roads are excluded from routing.
- **Obstacle recovery:** On detecting a rock, the robot marks the road as blocked and reverses along the line to a junction before choosing another exit. At a dead end or after persistent line loss, it backs up and searches for the return line. Unsuccessful recovery stops the robot.
- **Checkpoint recognition:** Both downward cameras must consistently identify the same color. The robot advances onto the checkpoint using a calibrated entry distance, stops, and rechecks the color before confirmation. Out-of-order colors are mapped for later navigation. Checkpoints count only in **GREEN → RED → BLUE → YELLOW** order. The status LED indicates the current target, and both wheels remain stopped after YELLOW is confirmed.

## Mapping strategy

The controller builds a graph as it explores: junctions and color checkpoints are nodes, and travelled roads are connections weighted by encoder-measured distance. Junctions receive stable IDs. To recognize a return visit, it compares the incoming road, travelled distance, observed exits, and estimated position. Uncertain matches remain separate, and conflicting observations do not overwrite confirmed connections.

Every discovered color is remembered, even when it is not the current target. Reverse Dijkstra search builds a route table for each known color, storing the next exit and remaining distance from every reachable mapped node. Tables are reused and rebuilt only after the map changes, avoiding repeated full searches during line following. These routes minimize estimated distance within the discovered map.

When the target is unknown or unreachable, the robot tries local unexplored exits, then routes to the nearest reachable unexplored exit. Blocked roads are recorded and excluded from route planning.

## Problems encountered and design responses

| Problem encountered | Response in the controller |
| --- | --- |
| Unnecessary repeated travel after encountering a rock. | Record blocked branches, track departures, and prefer unexplored exits or purposeful routes over unnecessary U-turns. |
| Recovery failed when turning near a rock, or when no return line was found at a dead end. | Reverse along the line toward a junction for rock recovery; use a bounded backup and return-line search for dead ends. Stop if recovery fails. |
| Previously seen out-of-order colors were not used efficiently later. | Store each color as a graph waypoint and reuse its shortest-path table when it becomes the target. |
| Odometry drift and similar junction shapes made revisits difficult to identify. | Use stable node IDs and incoming-road, distance, and exit checks rather than position alone. |
| Color detection occurred before the entire vehicle entered the checkpoint. | Use a calibrated forward-entry distance, then stop and recheck before confirming; keep the wheels stopped after YELLOW. |

