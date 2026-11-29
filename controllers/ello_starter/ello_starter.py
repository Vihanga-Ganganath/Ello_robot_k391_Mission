from collections import deque
from controller import Robot, Camera
import heapq
import math
import sys

# Physical dimensions and safe speed limits of eLLo from ROBOT_SPEC.md
WHEEL_RADIUS = 0.10       # Drive wheel radius in meters
AXLE_LENGTH = 0.34        # Distance between left and right wheel centers in meters
MAX_SPEED = 6.0           # Maximum allowed wheel angular velocity in rad/s

# Weights from left (ir_line_0) to right (ir_line_6) to compute line offset error
IR_WEIGHTS = [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0]
BLACK_THRESH = 140.0      # IR sensor reading below this threshold indicates the black line

# Required checkpoint order and LED RGB hex colors for each target
TARGET_SEQUENCE = ["GREEN", "RED", "BLUE", "YELLOW"]
LED_COLORS = {
    "GREEN": 0x00FF00,
    "RED": 0xFF0000,
    "BLUE": 0x0000FF,
    "YELLOW": 0xFFFF00,
}


class MazeNavigator:
    """Builds a live junction graph during exploration and uses BFS to reach unexplored branches."""

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.heading_deg = 0.0          # Logical heading in degrees: 0=East, 90=North, 180=West, 270=South
        self.prev_l = 0.0
        self.prev_r = 0.0

        # Adjacency map: adj[(nx, ny)][dir_deg] -> (next_nx, next_ny), None, "VISITED", or "BLOCKED"
        self.adj = {}
        self.blocked_edges = set()      # Tracks ((nx, ny), dir_deg) branches blocked by rocks
        self.blocked_spots = []         # Stores (x, y, blocked_dir) where rocks were detected
        self.visited_nodes = set()      # Tracks junction grid cells already visited
        self.current_node = (0, 0)
        self.last_move = None           # Stores (from_node, dir_deg) of the branch currently traversed
        self.edge_visits = {}           # Tracks how many times ((nx, ny), dir_deg) was traversed

    def reset_encoders(self, l_val, r_val):
        """Syncs previous encoder readings so the first odometry update starts cleanly."""
        self.prev_l = l_val
        self.prev_r = r_val

    def update_odometry(self, l_val, r_val):
        """Updates estimated (x, y) position from left and right wheel encoder deltas."""
        dl = (l_val - self.prev_l) * WHEEL_RADIUS
        dr = (r_val - self.prev_r) * WHEEL_RADIUS
        self.prev_l = l_val
        self.prev_r = r_val

        # Integrate average linear displacement using current heading angle
        dc = (dl + dr) / 2.0
        rad = math.radians(self.heading_deg)
        self.x += dc * math.cos(rad)
        self.y += dc * math.sin(rad)

    def snap_node(self):
        """Quantizes (x, y) onto a 0.60 m grid to reduce duplicate nodes from odometry drift."""
        return (round(self.x / 0.60), round(self.y / 0.60))

    def snap_dir(self, angle_deg):
        """Rounds any angle to the nearest cardinal direction (0, 90, 180, or 270 degrees)."""
        return (round((angle_deg % 360.0) / 90.0) * 90) % 360

    def register_junction(self, available_dirs):
        """Adds the current junction to the graph and links the previous branch to this node."""
        node = self.snap_node()
        self.visited_nodes.add(node)

        if node not in self.adj:
            self.adj[node] = {}

        # Initialize newly detected exits as unexplored (None) unless already blocked
        for d in available_dirs:
            d = d % 360
            if (node, d) not in self.blocked_edges and d not in self.adj[node]:
                self.adj[node][d] = None

        # Link the prior junction's exit direction to this node without overwriting blocked edges
        if self.last_move is not None:
            prev_node, prev_dir = self.last_move
            if prev_node in self.adj and (prev_node, prev_dir) not in self.blocked_edges:
                if self.adj[prev_node].get(prev_dir) != "BLOCKED":
                    self.adj[prev_node][prev_dir] = node
            rev_dir = (prev_dir + 180) % 360
            if rev_dir in available_dirs and (node, rev_dir) not in self.blocked_edges:
                if self.adj[node].get(rev_dir) != "BLOCKED":
                    self.adj[node][rev_dir] = prev_node

        self.current_node = node
        return node

    def mark_last_branch_blocked(self):
        """Marks the most recently taken junction branch and spatial spot as blocked."""
        blocked_dir = self.snap_dir(self.heading_deg)
        if self.last_move is not None:
            from_node, move_dir = self.last_move
            blocked_dir = move_dir
            self.blocked_edges.add((from_node, move_dir))
            if from_node in self.adj:
                self.adj[from_node][move_dir] = "BLOCKED"
            print(f"GRAPH: Blocked edge from {from_node} in dir {move_dir}")
        self.blocked_spots.append((self.x, self.y, blocked_dir))

    def _bfs_next_dir_to_unexplored(self, start_node):
        """Finds the first step direction toward an unexplored (None) branch using visit-weighted cost."""
        # Priority queue entries: (cumulative_cost, tie_breaker, current_node, first_dir)
        heap = []
        counter = 0
        best_cost = {start_node: 0}

        for d, v in self.adj.get(start_node, {}).items():
            if v == "BLOCKED" or (start_node, d) in self.blocked_edges:
                continue
            step_cost = 1 + (self.edge_visits.get((start_node, d), 0) * 15)
            if v is None:
                # Favor low-visit unexplored exits immediately while still respecting path cost
                heapq.heappush(heap, (step_cost - 50, counter, None, d))
                counter += 1
            elif isinstance(v, tuple):
                heapq.heappush(heap, (step_cost, counter, v, d))
                counter += 1

        while heap:
            cost, _, u, first_dir = heapq.heappop(heap)
            if u is None:
                return first_dir
            if cost > best_cost.get(u, float("inf")):
                continue
            best_cost[u] = cost

            for d, v in self.adj.get(u, {}).items():
                if v == "BLOCKED" or (u, d) in self.blocked_edges:
                    continue
                next_cost = cost + 1 + (self.edge_visits.get((u, d), 0) * 15)
                if v is None:
                    heapq.heappush(heap, (next_cost - 50, counter, None, first_dir))
                    counter += 1
                elif isinstance(v, tuple) and next_cost < best_cost.get(v, float("inf")):
                    best_cost[v] = next_cost
                    heapq.heappush(heap, (next_cost, counter, v, first_dir))

        return None

    def choose_turn(self, can_left, can_straight, can_right, hunting_blue_or_yellow=False):
        """Chooses a turn (+90 left, 0 straight, -90 right) prioritizing unexplored and least-visited exits."""
        base_dir = self.snap_dir(self.heading_deg)

        dir_to_turn = {}
        available_dirs = []
        if can_left:
            d = (base_dir + 90) % 360
            available_dirs.append(d)
            dir_to_turn[d] = (90, "LEFT")
        if can_straight:
            d = base_dir
            available_dirs.append(d)
            dir_to_turn[d] = (0, "STRAIGHT")
        if can_right:
            d = (base_dir - 90) % 360
            available_dirs.append(d)
            dir_to_turn[d] = (-90, "RIGHT")

        # Skip directions known to have blocked rocks within 0.55 m if safe alternatives exist
        near_blocked_dirs = {
            b_dir for (bx, by, b_dir) in self.blocked_spots
            if math.hypot(self.x - bx, self.y - by) < 0.55
        }
        safe_dirs = [d for d in available_dirs if d not in near_blocked_dirs]
        if safe_dirs:
            available_dirs = safe_dirs
            dir_to_turn = {d: dir_to_turn[d] for d in safe_dirs}

        node = self.register_junction(available_dirs)

        def branch_score(d):
            if (node, d) in self.blocked_edges or self.adj[node].get(d) == "BLOCKED":
                return 10**9
            state = self.adj[node].get(d)
            visits = self.edge_visits.get((node, d), 0)
            # Lower score = higher priority: unexplored (None) first, then least-visited branches
            base = 0 if state is None else 25
            # When hunting BLUE/YELLOW (upper-right quadrant), prefer North (90) & East (0) over South (270) & West (180)
            dir_bias = 0
            if hunting_blue_or_yellow:
                if d == 180:
                    dir_bias = 15
                elif d == 270:
                    dir_bias = 5
            return base + (visits * 25) + dir_bias

        candidates_info = {
            d: {
                "label": dir_to_turn[d][1],
                "turn_deg": dir_to_turn[d][0],
                "score": branch_score(d),
                "state": self.adj[node].get(d),
                "visits": self.edge_visits.get((node, d), 0),
            }
            for d in available_dirs
        }
        print(
            f"JUNCTION DETAIL node={node} pos=({self.x:.2f}, {self.y:.2f}) "
            f"heading={self.heading_deg:.1f} (base={base_dir}) hunt_by={hunting_blue_or_yellow} "
            f"candidates={candidates_info}"
        )

        if available_dirs:
            chosen_dir = min(available_dirs, key=branch_score)
        else:
            chosen_dir = base_dir

        # Mark a newly taken None branch as VISITED so it is not re-selected as unexplored
        if self.adj[node].get(chosen_dir) is None:
            self.adj[node][chosen_dir] = "VISITED"

        self.last_move = (node, chosen_dir)
        self.edge_visits[(node, chosen_dir)] = self.edge_visits.get((node, chosen_dir), 0) + 1
        turn_deg, label = dir_to_turn.get(chosen_dir, (0, "STRAIGHT"))
        print(f"BFS NODE {node} heading={base_dir} -> {chosen_dir} ({label}, turn={turn_deg})")
        return turn_deg, label


def get_line_error(ir_values):
    """Computes weighted line-position error from the 7 IR sensors and counts active line sensors."""
    # Invert reflectance so dark line readings (~100) have higher weight than floor (~290)
    strengths = [max(0.0, 220.0 - v) for v in ir_values if v > 10.0]
    if len(strengths) != 7:
        return 0.0, 0

    total_strength = sum(strengths)
    if total_strength < 40.0:
        return 0.0, 0

    weighted_sum = sum(w * s for w, s in zip(IR_WEIGHTS, strengths))
    active_count = sum(1 for v in ir_values if v < BLACK_THRESH)
    return weighted_sum / total_strength, active_count


def get_camera_rgb(camera):
    """Averages (R, G, B) values across the center 4x4 pixels of a downward camera."""
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    height = camera.getHeight()
    r_tot = g_tot = b_tot = 0.0
    count = 0

    for y in range(height // 2 - 2, height // 2 + 2):
        for x in range(width // 2 - 2, width // 2 + 2):
            r_tot += Camera.imageGetRed(image, width, x, y)
            g_tot += Camera.imageGetGreen(image, width, x, y)
            b_tot += Camera.imageGetBlue(image, width, x, y)
            count += 1

    return (r_tot / count, g_tot / count, b_tot / count)


def classify_rgb(rgb):
    """Classifies floor color using lighting-invariant normalized RGB chromaticity ratios."""
    if rgb is None:
        return "UNKNOWN"
    r, g, b = rgb
    total = r + g + b

    # Reject dark shadows, black guide lines, and dim START border edges
    if total < 150.0:
        return "GROUND"

    r_ratio = r / total
    g_ratio = g / total
    b_ratio = b / total

    # Yellow: high Red and Green ratios with very low Blue share
    if r_ratio > 0.38 and g_ratio > 0.38 and b_ratio < 0.22:
        return "YELLOW"

    # Green: Green share clearly dominates both Red and Blue shares
    if g_ratio > 0.42 and g_ratio > r_ratio + 0.12 and g_ratio > b_ratio + 0.12:
        return "GREEN"

    # Red: Red share strongly dominates (brown ground has ~0.48 R, ~0.28 G, so require >0.55 R and gap >0.22)
    if r_ratio > 0.55 and r_ratio > g_ratio + 0.22 and r_ratio > b_ratio + 0.22:
        return "RED"

    # Blue: Blue share clearly dominates both Red and Green shares
    if b_ratio > 0.40 and b_ratio > r_ratio + 0.10 and b_ratio > g_ratio + 0.10:
        return "BLUE"

    return "GROUND"


def detect_floor_color(color_left, color_right):
    """Confirms a checkpoint color only when both left and right floor cameras agree."""
    left_label = classify_rgb(get_camera_rgb(color_left))
    right_label = classify_rgb(get_camera_rgb(color_right))
    if left_label == right_label and left_label not in ("GROUND", "UNKNOWN"):
        return left_label
    return "GROUND"


def turn_angle(robot, step, left, right, left_enc, right_enc, nav, angle_deg):
    """Turns the robot in place by angle_deg (+left, -right) using encoders and updates logical heading."""
    if angle_deg == 0:
        return
    start_dir = nav.snap_dir(nav.heading_deg)
    angle_rad = math.radians(angle_deg)
    target_wheel_rad = abs(angle_rad) * (AXLE_LENGTH / 2.0) / WHEEL_RADIUS

    start_l = left_enc.getValue()
    start_r = right_enc.getValue()

    turn_speed = 3.0
    l_dir = -1.0 if angle_deg > 0 else 1.0
    r_dir = 1.0 if angle_deg > 0 else -1.0

    while robot.step(step) != -1:
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())
        moved_l = abs(left_enc.getValue() - start_l)
        moved_r = abs(right_enc.getValue() - start_r)
        if (moved_l + moved_r) / 2.0 >= target_wheel_rad:
            break
        left.setVelocity(l_dir * turn_speed)
        right.setVelocity(r_dir * turn_speed)

    left.setVelocity(0.0)
    right.setVelocity(0.0)
    # Apply exact logical turn angle to avoid wheel-slip drift in cardinal heading
    nav.heading_deg = (start_dir + angle_deg) % 360


def has_clear_path(ir_vals, front_val):
    """Checks whether a black line is visible under inner IR sensors and no rock is directly ahead."""
    line_detected = any(v < BLACK_THRESH for v in ir_vals[1:6])
    front_clear = front_val <= 55.0
    return line_detected and front_clear


def center_line_on_middle_ir(robot, step, left, right, left_enc, right_enc, ir, nav):
    """Makes a short fine adjustment so the black line sits near the center IR sensor (ir[3])."""
    for sweep_dir, max_steps in [(1.0, 12), (-1.0, 24), (1.0, 12)]:
        for _ in range(max_steps):
            if robot.step(step) == -1:
                return
            nav.update_odometry(left_enc.getValue(), right_enc.getValue())
            cur_ir = [s.getValue() for s in ir]
            if cur_ir[3] < BLACK_THRESH:
                left.setVelocity(0.0)
                right.setVelocity(0.0)
                return
            left.setVelocity(-1.5 * sweep_dir)
            right.setVelocity(1.5 * sweep_dir)
    left.setVelocity(0.0)
    right.setVelocity(0.0)


def recover_from_rock(robot, step, left, right, left_enc, right_enc, ir, nav, front):
    """Backs up from a rock and turns 90 degrees at a time until a valid path is detected."""
    start_dir = nav.snap_dir(nav.heading_deg)

    # Reverse 0.08 m so the chassis clears the rock before rotating in place
    back_rad = 0.08 / WHEEL_RADIUS
    start_l = left_enc.getValue()
    while robot.step(step) != -1:
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())
        if abs(left_enc.getValue() - start_l) >= back_rad:
            break
        left.setVelocity(-3.0)
        right.setVelocity(-3.0)

    left.setVelocity(0.0)
    right.setVelocity(0.0)

    # Rotate 90 degrees at a time; if no valid path is detected in that direction, rotate another 90 degrees
    current_dir = start_dir
    for step_idx in range(1, 5):
        turn_angle(robot, step, left, right, left_enc, right_enc, nav, 90)
        current_dir = (start_dir + step_idx * 90) % 360
        nav.heading_deg = current_dir

        # Step once so IR and front obstacle sensor readings reflect the new orientation
        if robot.step(step) == -1:
            return
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())

        ir_vals = [s.getValue() for s in ir]
        front_val = front.getValue()
        print(f"ROCK 90-STEP {step_idx}: dir={current_dir} front={front_val:.1f} ir={ir_vals}")

        if has_clear_path(ir_vals, front_val):
            print(f"PATH DETECTED at dir={current_dir} after {step_idx * 90} deg")
            center_line_on_middle_ir(robot, step, left, right, left_enc, right_enc, ir, nav)
            break

    # Reset last_move after rock recovery so stale branch links do not distort the next junction
    nav.last_move = None


def move_forward(robot, step, left, right, left_enc, right_enc, nav, distance_m):
    """Drives straight forward by distance_m while keeping odometry updated."""
    target_rad = distance_m / WHEEL_RADIUS
    start_l = left_enc.getValue()

    while robot.step(step) != -1:
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())
        if abs(left_enc.getValue() - start_l) >= target_rad:
            break
        left.setVelocity(3.5)
        right.setVelocity(3.5)

    left.setVelocity(0.0)
    right.setVelocity(0.0)


def main():
    """Initializes eLLo devices and executes the main autonomous maze exploration loop."""
    robot = Robot()
    step = int(robot.getBasicTimeStep())

    left = robot.getDevice("left_wheel_motor")
    right = robot.getDevice("right_wheel_motor")
    left_enc = robot.getDevice("left_wheel_encoder")
    right_enc = robot.getDevice("right_wheel_encoder")
    front = robot.getDevice("front_obstacle_sensor")
    led = robot.getDevice("rgb_status_led")
    color_left = robot.getDevice("checkpoint_color_left")
    color_right = robot.getDevice("checkpoint_color_right")
    ir = [robot.getDevice(f"ir_line_{i}") for i in range(7)]

    # Put motors into continuous velocity mode with zero initial speed
    for dev in [left, right]:
        dev.setPosition(float("inf"))
        dev.setVelocity(0.0)

    # Enable all sensors so readings update every simulation step
    for dev in [left_enc, right_enc, front, color_left, color_right] + ir:
        dev.enable(step)

    # Step once before reading encoder baseline values for odometry
    robot.step(step)
    nav = MazeNavigator()
    nav.reset_encoders(left_enc.getValue(), right_enc.getValue())

    target_idx = 0
    stable_color_frames = 0
    last_seen_color = "GROUND"
    mission_complete = False
    led.set(LED_COLORS[TARGET_SEQUENCE[target_idx]])

    # Proportional-Derivative controller parameters for line following
    Kp = 2.5
    Kd = 1.0
    base_speed = 4.2
    last_error = 0.0
    rock_cooldown = 0

    while robot.step(step) != -1:
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())

        # Hold both drive wheels stationary once YELLOW checkpoint is reached
        if mission_complete:
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            continue

        ir_vals = [s.getValue() for s in ir]
        front_val = front.getValue()

        # Decrement post-recovery cooldown so a recently cleared rock does not re-trigger immediately
        if rock_cooldown > 0:
            rock_cooldown -= 1

        # Check floor color cameras to confirm checkpoints in order and update LED
        floor_color = detect_floor_color(color_left, color_right)
        if floor_color != "GROUND":
            if floor_color == last_seen_color:
                stable_color_frames += 1
            else:
                last_seen_color = floor_color
                stable_color_frames = 1

            current_target = TARGET_SEQUENCE[target_idx]
            if stable_color_frames == 5 and floor_color == current_target:
                print(f"CHECKPOINT CONFIRMED: {floor_color} ({target_idx + 1}/4)")
                if current_target == "YELLOW":
                    # Advance 0.30 m so the full robot footprint enters the YELLOW pad before stopping
                    move_forward(robot, step, left, right, left_enc, right_enc, nav, 0.30)
                    left.setVelocity(0.0)
                    right.setVelocity(0.0)
                    mission_complete = True
                    print("MISSION COMPLETE: Stopped inside YELLOW checkpoint.")
                    continue
                else:
                    target_idx += 1
                    next_target = TARGET_SEQUENCE[target_idx]
                    led.set(LED_COLORS[next_target])
                    print(f"NEXT TARGET: {next_target}")
        else:
            last_seen_color = "GROUND"
            stable_color_frames = 0

        # Stop before rock contact, block the branch in graph memory, and turn 90 deg until a path appears
        if front_val > 55.0 and rock_cooldown == 0:
            print(f"ROCK DETECTED! front={front_val:.1f} -> Recovering")
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            nav.mark_last_branch_blocked()
            recover_from_rock(robot, step, left, right, left_enc, right_enc, ir, nav, front)
            rock_cooldown = 100
            last_error = 0.0
            continue

        # Check junctions even over non-YELLOW checkpoints so nearby branches are still mapped
        if floor_color != "YELLOW":
            can_left = ir_vals[0] < BLACK_THRESH and ir_vals[1] < BLACK_THRESH
            can_right = ir_vals[5] < BLACK_THRESH and ir_vals[6] < BLACK_THRESH

            if can_left or can_right:
                print(
                    f"JUNCTION DETECTED: pos=({nav.x:.2f}, {nav.y:.2f}) "
                    f"heading={nav.heading_deg:.1f} ir={[round(v, 1) for v in ir_vals]} "
                    f"can_left={can_left} can_right={can_right}"
                )
                # Advance 0.13 m so the wheel axle aligns with the junction center (IR offset = +0.13 m)
                move_forward(robot, step, left, right, left_enc, right_enc, nav, 0.13)
                after_ir = [s.getValue() for s in ir]
                can_straight = any(after_ir[i] < BLACK_THRESH for i in (2, 3, 4))
                print(
                    f"AFTER 0.13m ADVANCE: after_ir={[round(v, 1) for v in after_ir]} "
                    f"can_straight={can_straight}"
                )

                hunting_blue_or_yellow = target_idx >= 2
                turn_deg, label = nav.choose_turn(
                    can_left, can_straight, can_right, hunting_blue_or_yellow=hunting_blue_or_yellow
                )
                turn_angle(robot, step, left, right, left_enc, right_enc, nav, turn_deg)
                last_error = 0.0
                continue

        # Sweep in place to reacquire the black line if all IR sensors briefly lose it
        error, active = get_line_error(ir_vals)
        if active == 0:
            found = False
            for sweep_dir, max_steps in [(1.0, 25), (-1.0, 50), (1.0, 25)]:
                for _ in range(max_steps):
                    if robot.step(step) == -1:
                        return 0
                    nav.update_odometry(left_enc.getValue(), right_enc.getValue())
                    check_ir = [s.getValue() for s in ir]
                    if min(check_ir[2], check_ir[3], check_ir[4]) < BLACK_THRESH:
                        found = True
                        break
                    left.setVelocity(-2.0 * sweep_dir)
                    right.setVelocity(2.0 * sweep_dir)
                if found:
                    break
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            last_error = 0.0
            continue

        # Apply PD steering correction to keep eLLo centered on the black guide line
        derivative = error - last_error
        correction = (Kp * error) + (Kd * derivative)
        last_error = error

        left_speed = max(-MAX_SPEED, min(MAX_SPEED, base_speed + correction))
        right_speed = max(-MAX_SPEED, min(MAX_SPEED, base_speed - correction))

        left.setVelocity(left_speed)
        right.setVelocity(right_speed)

    return 0


if __name__ == "__main__":
    sys.exit(main())