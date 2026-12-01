# Hackathon stress-test worlds

Four deterministic **practice scenarios**, not official or predicted evaluation layouts.
All use the supplied eLLo body, physics, motors, sensors and `ello_starter`
controller. The original mission world is untouched. The neutral brown START
box is deliberately distinct from GREEN.

## Open and run

Open one of the following `.wbt` files in Webots R2025a, reset the simulation,
and press Play/Fast. Reset between trials so the controller's map and target
state start empty. No extra Python packages are needed.

| World | What it tests | Watch for |
| --- | --- | --- |
| [01: Loops and dead ends](../worlds/test_01_loops_dead_ends.wbt) | Several cycles, cross junctions and four bare-ended spurs | Repeated laps, edge-visit bookkeeping, recovery/U-turns when the line ends |
| [02: Rock detours](../worlds/test_02_rock_detours.wbt) | Three shortcuts blocked by solid rocks; alternate routes remain connected; one off-track rock | Contact, repeated attempts at blocked branches, safe return to the junction, falsely blocking a usable route |
| [03: Checkpoint order](../worlds/test_03_checkpoint_order.wbt) | Eastbound first pass encounters YELLOW, BLUE and RED before GREEN; later targets lie west/south of GREEN | Premature completion, ignored checkpoints never revisited, north/east bias wasting time |
| [04: Irregular junctions](../worlds/test_04_irregular_junctions.wbt) | Unequal spacing not aligned to the controller's 0.60 m grid, repeated T/cross junctions, one blocked link and a dead end | Odometry drift, duplicate/misidentified nodes, wrong turns after successive junctions |

All tracks are continuous, axis-aligned and 0.04 m wide. Checkpoints retain
the original colors and 0.72 m square size. Pads lie on straight sections away
from junction centers. Lighting, arena size and simulation time step match
the supplied world so these tests concentrate on navigation. World 04 changes
spacing, not the robot's initial heading or the track's cardinal directions.

## Overview maps

These are generated geometry diagrams, **not simulator screenshots**. The
upper side is world +y; the robot starts facing +x (right). Circles mark rocks.

![Loops and dead ends](test_worlds/test_01_loops_dead_ends.svg)

![Rock detours](test_worlds/test_02_rock_detours.svg)

![Checkpoint order](test_worlds/test_03_checkpoint_order.svg)

![Irregular junctions](test_worlds/test_04_irregular_junctions.svg)

## Suggested observations

For each run record simulation time, checkpoint confirmation order, rock
contacts, repeated junction visits and whether the whole robot stops inside
YELLOW. A controller log is supporting evidence: inspect the actual final
position and stopped wheels in Webots. Use the same self-chosen time budget
for comparisons (for example 300 simulated seconds); this is not an official
competition limit. Repeat trials if sensor noise changes the outcome.

| World | Simulation time | Confirmed colors in order | Rock contacts | Full stop inside YELLOW | Notes |
| --- | --- | --- | --- | --- | --- |
| 01 | | | | | |
| 02 | | | | | |
| 03 | | | | | |
| 04 | | | | | |

## Generation and validation

Run `python tools/generate_test_worlds.py` from the repository root to regenerate
the four worlds and SVG diagrams. It reads the original world as the robot and
environment template. Scenario geometry lives in `SCENARIOS` in that script.
Regeneration overwrites only the generated test worlds and their diagrams.

The generator splits paths at intersections and checkpoint centers, removes
links obstructed by rocks with robot clearance, and checks that all four
checkpoints remain reachable from START. Because the remaining graph is
undirected, each successive checkpoint is reachable too. It also checks arena
clearance, pad placement, rock placement, unique DEF names, balanced delimiters,
and the robot/controller presence.

These static checks establish geometric feasibility, not controller success.
Webots was not available in the generation environment, so simulator loading,
sensor behavior, collisions and mission completion still need Webots trials.
The current controller may fail these intentionally difficult scenarios;
bare dead ends in particular require recovery beyond ordinary line following.
