from collections import deque
from controller import Robot, Camera
import heapq
import math
import sys

# ROBOT_SPEC.md හි eLLo රොබෝවේ භෞතික ප්‍රමාණ සහ ආරක්ෂිත වේග සීමා
WHEEL_RADIUS = 0.10       # රෝදයේ අරය (මීටර්)
AXLE_LENGTH = 0.34        # වම් සහ දකුණු රෝද මධ්‍ය අතර දුර (මීටර්)
MAX_SPEED = 6.0           # රෝදයක උපරිම කෝණික වේගය (rad/s)

# රේඛාවෙන් ඇති පැත්තක අපගමනය ගණනය කිරීමට වමේ සිට දකුණට IR සංවේදකවල බර
IR_WEIGHTS = [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0]
BLACK_THRESH = 140.0      # IR අගය මෙම සීමාවට අඩු නම් කළු මාර්ග රේඛාව හඳුනාගනී

# යා යුතු checkpoint අනුපිළිවෙළ සහ එක් එක් ඉලක්කයට LED එකේ RGB වර්ණ අගය
TARGET_SEQUENCE = ["GREEN", "RED", "BLUE", "YELLOW"]
LED_COLORS = {
    "GREEN": 0x00FF00,
    "RED": 0xFF0000,
    "BLUE": 0x0000FF,
    "YELLOW": 0xFFFF00,
}


class MazeNavigator:
    """ගවේෂණයේදී හමුවන හන්දියේ සිතියමක් තනා, නොගිය මාර්ග වෙත යාම තීරණය කරයි."""

    def __init__(self):
        # රෝද encoder දත්තවලින් ඇස්තමේන්තු කරන රොබෝ ස්ථානය සහ දිශාව
        self.x = 0.0
        self.y = 0.0
        self.heading_deg = 0.0          # දිශාව අංශකවලින්: 0=නැගෙනහිර, 90=උතුර, 180=බටහිර, 270=දකුණ
        self.prev_l = 0.0
        self.prev_r = 0.0

        # හන්දියක එක් එක් දිශාවේ තත්ත්වය: ඊළඟ හන්දිය, නොගිය None, "VISITED", හෝ "BLOCKED"
        self.adj = {}
        self.blocked_edges = set()      # ගල්/බාධක නිසා යා නොහැකි හන්දි-දිශා සටහන් කරයි
        self.blocked_spots = []         # බාධක හමු වූ (x, y, දිශාව) ස්ථාන සටහන් කරයි
        self.visited_nodes = set()      # දැනටමත් ගිය හන්දි ස්ථාන සටහන් කරයි
        self.current_node = (0, 0)
        self.last_move = None           # දැනට ගමන් කරන මාර්ගයට පෙර හන්දිය සහ දිශාව මෙහි තබාගනී
        self.edge_visits = {}           # එක් එක් මාර්ගයේ ගමන් කළ වාර ගණන ගණනය කරයි

    def reset_encoders(self, l_val, r_val):
        """පළමු ස්ථාන ගණනය නිවැරදිව ඇරඹීමට encoder වල ආරම්භක අගයන් සකසයි."""
        self.prev_l = l_val
        self.prev_r = r_val

    def update_odometry(self, l_val, r_val):
        """වම් සහ දකුණු රෝද encoder වෙනස්කම් භාවිතයෙන් ඇස්තමේන්තුගත (x, y) ස්ථානය යාවත්කාලීන කරයි."""
        dl = (l_val - self.prev_l) * WHEEL_RADIUS
        dr = (r_val - self.prev_r) * WHEEL_RADIUS
        self.prev_l = l_val
        self.prev_r = r_val

        # රෝද දෙකේ සාමාන්‍ය ගමන් දුර සහ දැනට ඇති දිශාවෙන් නව ස්ථානය ගණනය කරයි
        dc = (dl + dr) / 2.0
        rad = math.radians(self.heading_deg)
        self.x += dc * math.cos(rad)
        self.y += dc * math.sin(rad)

    def snap_node(self):
        """Odometry දෝෂයෙන් එකම හන්දිය කිහිපයක් වීම වැළැක්වීමට ස්ථානය මීටර් 0.60 ජාලයට වට කරයි."""
        return (round(self.x / 0.60), round(self.y / 0.60))

    def snap_dir(self, angle_deg):
        """ඕනෑම කෝණයක් ආසන්නතම ප්‍රධාන දිශාවට (0, 90, 180, 270) වට කරයි."""
        return (round((angle_deg % 360.0) / 90.0) * 90) % 360

    def register_junction(self, available_dirs):
        """දැනට ඇති හන්දිය සිතියමට එක්කර, කලින් ගිය මාර්ගය එයට සම්බන්ධ කරයි."""
        node = self.snap_node()
        self.visited_nodes.add(node)

        if node not in self.adj:
            self.adj[node] = {}

        # අලුතින් හඳුනාගත් සහ අවහිර නොවූ පිටවීම් නොගිය මාර්ග ලෙස සලකුණු කරයි
        for d in available_dirs:
            d = d % 360
            if (node, d) not in self.blocked_edges and d not in self.adj[node]:
                self.adj[node][d] = None

        # අවහිර මාර්ග තත්ත්වය වෙනස් නොකර, පෙර හන්දිය සහ මෙය දෙපසට සම්බන්ධ කරයි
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
        """අවසන් වරට ගිය මාර්ගය සහ බාධකය හමු වූ ස්ථානය අවහිර ලෙස සටහන් කරයි."""
        blocked_dir = self.snap_dir(self.heading_deg)
        if self.last_move is not None:
            from_node, move_dir = self.last_move
            blocked_dir = move_dir
            self.blocked_edges.add((from_node, move_dir))
            if from_node in self.adj:
                self.adj[from_node][move_dir] = "BLOCKED"
        self.blocked_spots.append((self.x, self.y, blocked_dir))

    def _bfs_next_dir_to_unexplored(self, start_node):
        """ගමන් වාර ගණන අනුව පිරිවැය සලකා නොගිය මාර්ගයකට යා යුතු පළමු දිශාව සොයයි."""
        # ප්‍රමුඛතා පෝලිමේ අගයන්: (මුළු පිරිවැය, අනුපිළිවෙළ, වත්මන් හන්දිය, පළමු දිශාව)
        heap = []
        counter = 0
        best_cost = {start_node: 0}

        for d, v in self.adj.get(start_node, {}).items():
            if v == "BLOCKED" or (start_node, d) in self.blocked_edges:
                continue
            step_cost = 1 + (self.edge_visits.get((start_node, d), 0) * 15)
            if v is None:
                # අඩුවෙන් ගිය නොගිය මාර්ගයට ප්‍රමුඛත්වය දෙමින් මුළු දුර පිරිවැයද සලකයි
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
        """නොගිය හෝ අඩුවෙන් ගිය පිටවීමක් තෝරා හැරිය යුතු කෝණය සහ දිශාව ලබා දෙයි."""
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

        # මීටර් 0.55 ඇතුළත බාධක ඇති දිශාවන් මඟහැරීමට ආරක්ෂිත වෙනත් මාර්ග තිබේදැයි බලයි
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
            # අඩු ලකුණට වැඩි ප්‍රමුඛත්වයක්: පළමුව නොගිය මාර්ග, ඉන්පසු අඩුවෙන් ගිය මාර්ග
            base = 0 if state is None else 25
            # නිල්/කහ ඉලක්ක සොයන විට උතුරට සහ නැගෙනහිරට වැඩි කැමැත්තක් දක්වයි
            dir_bias = 0
            if hunting_blue_or_yellow:
                if d == 180:
                    dir_bias = 15
                elif d == 270:
                    dir_bias = 5
            return base + (visits * 25) + dir_bias

        if available_dirs:
            chosen_dir = min(available_dirs, key=branch_score)
        else:
            chosen_dir = base_dir

        # තෝරාගත් නව මාර්ගය නැවත නොගිය මාර්ගයක් ලෙස නොපෙනීමට "VISITED" ලෙස සලකුණු කරයි
        if self.adj[node].get(chosen_dir) is None:
            self.adj[node][chosen_dir] = "VISITED"

        self.last_move = (node, chosen_dir)
        self.edge_visits[(node, chosen_dir)] = self.edge_visits.get((node, chosen_dir), 0) + 1
        turn_deg, label = dir_to_turn.get(chosen_dir, (0, "STRAIGHT"))
        return turn_deg, label


def get_line_error(ir_values):
    """IR සංවේදක හතේ අගයන්ගෙන් රේඛාවේ පිහිටීමේ දෝෂය සහ සක්‍රිය සංවේදක ගණන ලබා ගනී."""
    # අඳුරු රේඛාවේ අඩු අගය වැඩි ශක්තියක් ලෙස සලකා බිම් අගයෙන් වෙනස ගණනය කරයි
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
    """පහළ දෙස බලන කැමරාවේ මධ්‍ය 4x4 පික්සලවල සාමාන්‍ය (R, G, B) අගය ගණනය කරයි."""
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
    """RGB අනුපාත භාවිතයෙන් බිමේ වර්ණය හඳුනාගනී; ආලෝකයේ දීප්තියේ වෙනස අඩු බලපෑමක් කරයි."""
    if rgb is None:
        return "UNKNOWN"
    r, g, b = rgb
    total = r + g + b

    # අඳුරු සෙවණැලි, කළු මාර්ග රේඛා සහ දුර්වල START මායිම් වර්ණ ලෙස වැරදියට හඳුනාගැනීම වළක්වයි
    if total < 150.0:
        return "GROUND"

    r_ratio = r / total
    g_ratio = g / total
    b_ratio = b / total

    # කහ: රතු සහ කොළ අනුපාත ඉහළ වන අතර නිල් අනුපාතය ඉතා අඩුය
    if r_ratio > 0.38 and g_ratio > 0.38 and b_ratio < 0.22:
        return "YELLOW"

    # කොළ: කොළ අනුපාතය රතු සහ නිල් අනුපාත දෙකටම වඩා පැහැදිලිව ඉහළය
    if g_ratio > 0.42 and g_ratio > r_ratio + 0.12 and g_ratio > b_ratio + 0.12:
        return "GREEN"

    # රතු: රතු අනුපාතය තදින් ඉහළ විය යුතුය; දුඹුරු බිමෙන් වෙනස් කිරීමට අමතර සීමාවක් යොදයි
    if r_ratio > 0.55 and r_ratio > g_ratio + 0.22 and r_ratio > b_ratio + 0.22:
        return "RED"

    # නිල්: නිල් අනුපාතය රතු සහ කොළ අනුපාත දෙකටම වඩා පැහැදිලිව ඉහළය
    if b_ratio > 0.40 and b_ratio > r_ratio + 0.10 and b_ratio > g_ratio + 0.10:
        return "BLUE"

    return "GROUND"


def detect_floor_color(color_left, color_right):
    """වම් සහ දකුණු බිම් කැමරා දෙකම එකම වර්ණය පෙන්වූ විට පමණක් checkpoint එක තහවුරු කරයි."""
    left_label = classify_rgb(get_camera_rgb(color_left))
    right_label = classify_rgb(get_camera_rgb(color_right))
    if left_label == right_label and left_label not in ("GROUND", "UNKNOWN"):
        return left_label
    return "GROUND"


def turn_angle(robot, step, left, right, left_enc, right_enc, nav, angle_deg):
    """Encoder අගයන් අනුව රොබෝව ස්ථානයේම හැරවා, ගණනය කරන දිශාව යාවත්කාලීන කරයි."""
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
    # රෝද ලිස්සා යාමෙන් දිශා ගණනය වෙනස් නොවීමට නියමිත හැරවුම් කෝණය යොදයි
    nav.heading_deg = (start_dir + angle_deg) % 360


def has_clear_path(ir_vals, front_val):
    """මැද IR සංවේදකවලින් කළු රේඛාවක් සහ ඉදිරි සංවේදකයෙන් බාධාවක් නැති බව පරීක්ෂා කරයි."""
    line_detected = any(v < BLACK_THRESH for v in ir_vals[1:6])
    front_clear = front_val <= 55.0
    return line_detected and front_clear


def center_line_on_middle_ir(robot, step, left, right, left_enc, right_enc, ir, nav):
    """රොබෝව දෙපසට සුළු වශයෙන් හරවා කළු රේඛාව මැද IR සංවේදකය (ir[3]) යටට ගෙන එයි."""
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
    """බාධකයෙන් පසුපසට ගොස්, යා හැකි මාර්ගයක් හමුවන තෙක් අංශක 90 බැගින් හරවයි."""
    start_dir = nav.snap_dir(nav.heading_deg)

    # ස්ථානයේම හැරවීමට පෙර රොබෝව බාධකයෙන් ඉවත් කිරීමට මීටර් 0.08ක් පසුපසට යයි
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

    # එක් දිශාවක මාර්ගයක් නොපෙනේ නම් තවත් අංශක 90ක් හරවා නැවත පරීක්ෂා කරයි
    current_dir = start_dir
    for step_idx in range(1, 5):
        turn_angle(robot, step, left, right, left_enc, right_enc, nav, 90)
        current_dir = (start_dir + step_idx * 90) % 360
        nav.heading_deg = current_dir

        # නව දිශාවේ IR සහ ඉදිරි බාධක සංවේදක අගයන් ලබා ගැනීමට simulation පියවරක් ගනී
        if robot.step(step) == -1:
            return
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())

        ir_vals = [s.getValue() for s in ir]
        front_val = front.getValue()

        if has_clear_path(ir_vals, front_val):
            # ඉදිරි හන්දි නිවැරදිව හඳුනාගැනීමට කළු රේඛාව මැද IR සංවේදකය යටට ගෙන එයි
            center_line_on_middle_ir(robot, step, left, right, left_enc, right_enc, ir, nav)
            break

    # බාධකයෙන් පසු පැරණි මාර්ග සම්බන්ධතාවක් ඊළඟ හන්දියට බල නොපාන ලෙස එය මකා දමයි
    nav.last_move = None


def move_forward(robot, step, left, right, left_enc, right_enc, nav, distance_m):
    """ස්ථාන ගණනය යාවත්කාලීන කරමින් නියමිත දුරක් ඉදිරියට ධාවනය කරයි."""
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
    """eLLo හි උපාංග සකසා ස්වයංක්‍රීය ගවේෂණයේ ප්‍රධාන ලූපය ක්‍රියාත්මක කරයි."""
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

    # මෝටර අඛණ්ඩ වේග පාලන මාදිලියට දමා ආරම්භයේදී නවතා තබයි
    for dev in [left, right]:
        dev.setPosition(float("inf"))
        dev.setVelocity(0.0)

    # සෑම simulation පියවරකදීම අගයන් ලැබීමට සියලු සංවේදක සක්‍රිය කරයි
    for dev in [left_enc, right_enc, front, color_left, color_right] + ir:
        dev.enable(step)

    # Odometry සඳහා ආරම්භක encoder අගයන් කියවීමට simulation පියවරක් ගනී
    robot.step(step)
    nav = MazeNavigator()
    nav.reset_encoders(left_enc.getValue(), right_enc.getValue())

    target_idx = 0
    stable_color_frames = 0
    last_seen_color = "GROUND"
    mission_complete = False
    led.set(LED_COLORS[TARGET_SEQUENCE[target_idx]])

    # රේඛාව අනුගමනය කිරීමේ PD (අනුපාතික-ව්‍යුත්පන්න) පාලකයේ සැකසුම්
    Kp = 2.5
    Kd = 1.0
    base_speed = 4.2
    last_error = 0.0
    rock_cooldown = 0

    while robot.step(step) != -1:
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())

        # කහ checkpoint එකට ළඟා වූ පසු රෝද දෙකම නවතා තබයි
        if mission_complete:
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            continue

        ir_vals = [s.getValue() for s in ir]
        front_val = front.getValue()

        # බාධකයෙන් ගැලවුණු වහාම එය නැවත හඳුනාගැනීම වැළැක්වීමට cooldown අගය අඩු කරයි
        if rock_cooldown > 0:
            rock_cooldown -= 1

        # බිමේ වර්ණය කැමරා මඟින් පරීක්ෂා කර checkpoint අනුපිළිවෙළ සහ LED යාවත්කාලීන කරයි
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
                    # සම්පූර්ණ රොබෝව කහ පුවරුව මතට ගෙන නවත්වීමට මීටර් 0.30ක් ඉදිරියට යයි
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

        # බාධකයට ගැටීමට පෙර නවතා, එම මාර්ගය අවහිර ලෙස සටහන් කර, පිටවීමක් සොයයි
        if front_val > 55.0 and rock_cooldown == 0:
            print(f"ROCK DETECTED! front={front_val:.1f} -> Recovering")
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            nav.mark_last_branch_blocked()
            recover_from_rock(robot, step, left, right, left_enc, right_enc, ir, nav, front)
            rock_cooldown = 100
            last_error = 0.0
            continue

        # කහ නොවන checkpoint එකක් මත වුවද අසල හන්දි සහ මාර්ග සිතියම්ගත කරයි
        if floor_color != "YELLOW":
            can_left = ir_vals[0] < BLACK_THRESH and ir_vals[1] < BLACK_THRESH
            can_right = ir_vals[5] < BLACK_THRESH and ir_vals[6] < BLACK_THRESH

            if can_left or can_right:
                # රෝද අක්ෂය හන්දියේ මධ්‍යයට ගෙන ඒමට මීටර් 0.13ක් ඉදිරියට යයි (IR සංවේදකය මීටර් 0.13ක් ඉදිරියෙන් ඇත)
                move_forward(robot, step, left, right, left_enc, right_enc, nav, 0.13)
                after_ir = [s.getValue() for s in ir]
                can_straight = any(after_ir[i] < BLACK_THRESH for i in (2, 3, 4))

                hunting_blue_or_yellow = target_idx >= 2
                turn_deg, label = nav.choose_turn(
                    can_left, can_straight, can_right, hunting_blue_or_yellow=hunting_blue_or_yellow
                )
                turn_angle(robot, step, left, right, left_enc, right_enc, nav, turn_deg)
                last_error = 0.0
                continue

        # සියලු IR සංවේදකවලට රේඛාව නොපෙනේ නම්, ස්ථානයේම හරවා නැවත සොයයි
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

        # PD පාලනයෙන් සුක්කානම නිවැරදි කර රොබෝව කළු මාර්ග රේඛාව මත තබාගනී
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