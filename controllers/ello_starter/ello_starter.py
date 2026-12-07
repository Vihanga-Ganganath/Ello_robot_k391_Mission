from collections import deque
from controller import Robot, Camera
import heapq
import math
import sys
import json
import os

# Event-only diagnostics. Set False or pass --no-dev for normal runs.
DEV_MODE = True


class DevLogger:
    """Read sensors only at decision events; never advance the simulation."""
    def __init__(self, nav, readers, enabled=False, sink=None):
        self.nav, self.readers, self.enabled = nav, readers, enabled
        self.sink = sink if sink is not None else print
        self.sequence = 0

    @staticmethod
    def clean(value):
        if isinstance(value, float):
            return round(value, 5) if math.isfinite(value) else None
        if isinstance(value, dict):
            return {str(k): DevLogger.clean(v) for k, v in value.items()}
        if isinstance(value, (list, tuple, set)):
            return [DevLogger.clean(v) for v in value]
        return value

    def emit(self, event, **decision):
        if not self.enabled:
            return
        values, errors = {}, {}
        for name, reader in self.readers.items():
            try:
                values[name] = reader()
            except Exception as exc:
                values[name] = None
                errors[name] = type(exc).__name__
        ir = values.get("ir")
        if ir is not None:
            values["line_error"], values["active_count"] = get_line_error(ir)
            values["black_mask"] = [v < BLACK_THRESH for v in ir]
            values["invalid_ir"] = [i for i, v in enumerate(ir) if not math.isfinite(v) or v <= 10]
        self.sequence += 1
        nav = self.nav
        record = dict(event=event, seq=self.sequence, target=nav.debug_target,
                      pose_estimate=dict(x_m=nav.x, y_m=nav.y, heading_deg=nav.heading_deg),
                      node=nav.current_node, last_move=nav.last_move,
                      travel_m=nav.travel_distance, map_revision=nav.map_revision,
                      routes_revision=nav.routes_revision, readings=values, decision=decision)
        if errors:
            record["read_errors"] = errors
        self.sink("[DEV] " + json.dumps(self.clean(record), separators=(",", ":"), allow_nan=False))


def dev_mode_enabled(args=None):
    args = sys.argv[1:] if args is None else args
    if "--no-dev" in args:
        return False
    if "--dev" in args:
        return True
    return os.environ.get("ELLO_DEV_MODE", str(int(DEV_MODE))).lower() in ("1", "true", "yes", "on")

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
        self.edge_lengths = {}
        self.checkpoints = {}           # color -> stable graph waypoint (including out-of-order colors)
        self.checkpoint_positions = {}
        self.travel_distance = 0.0
        self.departure_distance = 0.0
        self.recovery_incoming_dir = None
        self.next_junction_id = 0
        self.last_junction_departure = None
        self.recovery_origin = None
        self.junction_positions = {}
        self.junction_exits = {}
        self.checkpoint_entries = {}
        self.route_tables = {}          # color -> node -> (next direction, remaining metres)
        self.map_revision = 0
        self.routes_revision = -1
        self.dev = None
        self.debug_target = TARGET_SEQUENCE[0]

    def debug(self, event, **details):
        if self.dev is not None:
            self.dev.emit(event, **details)

    def _map_changed(self):
        self.map_revision += 1

    def _identify_junction(self, available_dirs):
        """Resolve an arrival using its known road before approximate position."""
        observed = set(available_dirs) | {(self.snap_dir(self.heading_deg) + 180) % 360}
        previous = self.last_move[0] if self.last_move else None
        travelled = self.travel_distance - self.departure_distance
        match = None
        if self.last_move is not None:
            expected = self.adj.get(previous, {}).get(self.last_move[1])
            length = self.edge_lengths.get(self.last_move)
            if expected in self.junction_positions and length is not None:
                tolerance = max(.25, .15 * length)
                if previous in self.checkpoints.values():
                    tolerance += .72
                # Missing exits are not proof of a different place. A newly seen
                # exit is allowed when the traversed road strongly identifies it.
                overlap = observed & self.junction_exits.get(expected, set())
                if (len(overlap) >= 2 and abs(travelled - length) <= tolerance
                        and math.dist((self.x, self.y), self.junction_positions[expected]) <= .8):
                    match = expected
        if match is None and previous is None and self.recovery_origin is not None:
            origin = self.recovery_origin
            if (origin in self.junction_positions
                    and len(observed & self.junction_exits.get(origin, set())) >= 2
                    and math.dist((self.x, self.y), self.junction_positions[origin]) <= .35):
                match = origin
        self.recovery_origin = None
        if match is None:
            # Position-only matching is deliberately stricter than a known road.
            candidates = sorted((math.dist((self.x, self.y), pos), repr(node), node)
                                for node, pos in self.junction_positions.items()
                                if observed <= self.junction_exits.get(node, set())
                                and len(observed & self.junction_exits.get(node, set())) >= 2
                                and not (node == previous and travelled > .2)
                                and math.dist((self.x, self.y), pos) <= .30)
            if candidates and (len(candidates) == 1 or candidates[1][0] - candidates[0][0] > .12):
                match = candidates[0][2]
        if match is not None:
            drift = math.dist((self.x, self.y), self.junction_positions[match])
            self.x, self.y = self.junction_positions[match]
            if drift > .15:
                print(f"JUNCTION RELOCALIZED: node={match}, correction={drift:.2f}m")
            return match, observed
        self.next_junction_id += 1
        node = ("junction", self.next_junction_id)
        self.junction_positions[node] = (self.x, self.y)
        print(f"JUNCTION CREATED: node={node}, exits={sorted(observed)}")
        return node, observed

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
        self.travel_distance += abs(dc)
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
        node, observed = self._identify_junction(available_dirs)
        self.junction_exits.setdefault(node, set()).update(observed)
        self.visited_nodes.add(node)

        if node not in self.adj:
            self.adj[node] = {}
            self._map_changed()

        # අලුතින් හඳුනාගත් සහ අවහිර නොවූ පිටවීම් නොගිය මාර්ග ලෙස සලකුණු කරයි
        for d in available_dirs:
            d = d % 360
            if (node, d) not in self.blocked_edges and d not in self.adj[node]:
                self.adj[node][d] = None

        # අවහිර මාර්ග තත්ත්වය වෙනස් නොකර, පෙර හන්දිය සහ මෙය දෙපසට සම්බන්ධ කරයි
        self._connect_arrival(node)

        self.current_node = node
        return node

    def _connect_arrival(self, node):
        """Connect a traversed segment both ways, including the incoming exit."""
        if self.recovery_incoming_dir is not None:
            # Recovery can pass a junction without detecting it. We know which
            # road we arrived on, but cannot safely invent its other endpoint.
            incoming = self.recovery_incoming_dir
            self.recovery_incoming_dir = None
            exits = self.adj.setdefault(node, {})
            if (node, incoming) not in self.blocked_edges and exits.get(incoming) != "BLOCKED":
                if exits.get(incoming) is None:
                    exits[incoming] = "VISITED"
                self.edge_visits[(node, incoming)] = max(
                    1, self.edge_visits.get((node, incoming), 0))
            print(f"RECOVERY ARRIVAL: node={node}, incoming={incoming}")
        if self.last_move is None:
            return
        previous, direction = self.last_move
        if previous == node or (previous, direction) in self.blocked_edges:
            return
        reverse = (direction + 180) % 360
        if (node, reverse) in self.blocked_edges:
            return
        length = max(0.01, self.travel_distance - self.departure_distance)
        # Retain the first measurement: opposite pad entry edges differ in position.
        old = self.adj.get(previous, {}).get(direction)
        if old == node:
            length = self.edge_lengths.get((previous, direction), length)
        # A contradictory observation must not erase a confirmed road.
        # A new checkpoint may legitimately split an already known segment.
        checkpoint_split = (node in self.checkpoints.values()
                            and old not in self.checkpoints.values()
                            and length < self.edge_lengths.get((previous, direction), 0))
        conflicts = [(origin, d, self.adj.get(origin, {}).get(d))
                     for origin, d, destination in ((previous, direction, node), (node, reverse, previous))
                     if isinstance(self.adj.get(origin, {}).get(d), tuple)
                     and self.adj[origin][d] != destination]
        checkpoint_split = checkpoint_split and all(
            origin == previous and d == direction for origin, d, _ in conflicts)
        if conflicts and not checkpoint_split:
            print(f"MAP CONNECTION DEFERRED: from={previous}, to={node}, conflicts={conflicts}")
            return
        # Remove stale reciprocal links if a newly observed waypoint splits a road.
        for origin, d, destination in ((previous, direction, node), (node, reverse, previous)):
            old_neighbor = self.adj.get(origin, {}).get(d)
            back = (d + 180) % 360
            if isinstance(old_neighbor, tuple) and old_neighbor != destination:
                if self.adj.get(old_neighbor, {}).get(back) == origin:
                    self.adj[old_neighbor][back] = "VISITED"
                    self.edge_lengths.pop((old_neighbor, back), None)
        if (old != node or self.adj.get(node, {}).get(reverse) != previous
                or self.edge_lengths.get((previous, direction)) != length
                or self.edge_lengths.get((node, reverse)) != length):
            self._map_changed()
        self.adj.setdefault(previous, {})[direction] = node
        self.adj.setdefault(node, {})[reverse] = previous
        self.edge_lengths[(previous, direction)] = length
        self.edge_lengths[(node, reverse)] = length

    def finish_rock_recovery(self):
        """Remember the return road without linking it through the blocked edge."""
        self.last_move = None
        self.recovery_incoming_dir = (self.snap_dir(self.heading_deg) + 180) % 360

    def _depart(self, node, direction):
        if node in self.junction_positions:
            self.last_junction_departure = node
        self.last_move = (node, direction)
        self.departure_distance = self.travel_distance
        self.edge_visits[(node, direction)] = self.edge_visits.get((node, direction), 0) + 1

    def remember_checkpoint(self, color):
        """Called once per stable pad entry, never for each line-following frame."""
        if color not in self.checkpoints:
            self._map_changed()
        node = self.checkpoints.setdefault(color, ("checkpoint", color))
        self.checkpoint_positions.setdefault(color, (self.x, self.y))
        direction = self.snap_dir(self.heading_deg)
        entry = (color, direction)
        if entry in self.checkpoint_entries:
            position = self.checkpoint_entries[entry]
            if math.dist((self.x, self.y), position) <= .8:
                self.x, self.y = position
        else:
            self.checkpoint_entries[entry] = (self.x, self.y)
        self.adj.setdefault(node, {}).setdefault(direction, None)
        self._connect_arrival(node)
        self.current_node = node
        return node

    def refresh_route_tables(self):
        """One reversed Dijkstra per known color, only after graph changes."""
        if self.routes_revision == self.map_revision:
            return
        if not self.checkpoints:
            self.route_tables = {}
            self.routes_revision = self.map_revision
            return
        incoming = {}
        for node, exits in self.adj.items():
            for direction, neighbor in exits.items():
                length = self.edge_lengths.get((node, direction))
                if (isinstance(neighbor, tuple) and (node, direction) not in self.blocked_edges
                        and length is not None and math.isfinite(length) and length > 0):
                    incoming.setdefault(neighbor, []).append((node, direction, length))
        tables = {}
        for color, target in self.checkpoints.items():
            table = {target: (None, 0.0)}
            heap = [(0.0, 0, target)]
            counter = 0
            while heap:
                cost, _, node = heapq.heappop(heap)
                if cost != table[node][1]:
                    continue
                for previous, direction, length in incoming.get(node, []):
                    candidate = cost + length
                    if candidate < table.get(previous, (None, float("inf")))[1]:
                        table[previous] = (direction, candidate)
                        counter += 1
                        heapq.heappush(heap, (candidate, counter, previous))
            tables[color] = table
        self.route_tables = tables
        self.routes_revision = self.map_revision
        self.debug("route_tables_rebuilt", entries={color: len(table) for color, table in tables.items()})

    def route_to_checkpoint(self, start, color, allowed_dirs=None):
        self.refresh_route_tables()
        entry = self.route_tables.get(color, {}).get(start)
        if entry is None or entry[0] is None:
            return None
        if allowed_dirs is None or entry[0] in allowed_dirs:
            return entry[0]
        # If sensors cannot see the cached first exit, do a constrained search.
        # Merely choosing another neighbor from the table could route back here.
        print(f"CACHED EXIT UNAVAILABLE: node={start}, target={color}, direction={entry[0]}")
        return self._search_checkpoint_route(start, color, allowed_dirs)

    def _search_checkpoint_route(self, start, color, allowed_dirs=None):
        """Dijkstra on measured, nonnegative distances; only called at decisions."""
        target = self.checkpoints.get(color)
        if target is None or target == start:
            return None
        queue = [(0.0, 0, start, None)]
        best = {start: 0.0}
        counter = 0
        while queue:
            cost, _, node, first = heapq.heappop(queue)
            if cost != best.get(node):
                continue
            if node == target:
                return first
            for direction, neighbor in self.adj.get(node, {}).items():
                if (node, direction) in self.blocked_edges or not isinstance(neighbor, tuple):
                    continue
                if node == start and allowed_dirs is not None and direction not in allowed_dirs:
                    continue
                length = self.edge_lengths.get((node, direction))
                if length is None:
                    continue
                candidate = cost + length
                if candidate < best.get(neighbor, float("inf")):
                    best[neighbor] = candidate
                    counter += 1
                    heapq.heappush(queue, (candidate, counter, neighbor,
                                          direction if first is None else first))
        return None

    def checkpoint_departure(self, target):
        forward = self.snap_dir(self.heading_deg)
        direction = self.route_to_checkpoint(self.current_node, target,
                                             {forward, (forward + 180) % 360})
        if direction is None:
            direction = forward
        self.debug("checkpoint_departure", target=target, direction=direction,
                   turn_deg=0 if direction == forward else 180,
                   cached_route=self.route_tables.get(target, {}).get(self.current_node))
        self._depart(self.current_node, direction)
        return 0 if direction == forward else 180

    def mark_last_branch_blocked(self):
        """අවසන් වරට ගිය මාර්ගය සහ බාධකය හමු වූ ස්ථානය අවහිර ලෙස සටහන් කරයි."""
        self.recovery_origin = self.last_junction_departure
        self._map_changed()
        blocked_dir = self.snap_dir(self.heading_deg)
        if self.last_move is not None:
            from_node, move_dir = self.last_move
            blocked_dir = move_dir
            neighbor = self.adj.get(from_node, {}).get(move_dir)
            if isinstance(neighbor, tuple):
                reverse = (move_dir + 180) % 360
                self.blocked_edges.add((neighbor, reverse))
                self.adj[neighbor][reverse] = "BLOCKED"
            self.blocked_edges.add((from_node, move_dir))
            if from_node in self.adj:
                self.adj[from_node][move_dir] = "BLOCKED"
        self.blocked_spots.append((self.x, self.y, blocked_dir))
        self.debug("branch_blocked", direction=blocked_dir, blocked_edges=list(self.blocked_edges))

    def mark_last_branch_dead_end(self):
        """ගල් බාධකයක් ලෙස නොසලකා අවසන් වූ මාර්ගයට අඩු ප්‍රමුඛතාවක් දෙයි."""
        self._map_changed()
        if self.last_move is not None:
            node, direction = self.last_move
            if self.adj.get(node, {}).get(direction) != "BLOCKED":
                self.adj.setdefault(node, {})[direction] = "DEAD_END"
        # Returning along the same branch must not create a junction self-link.
        self.last_move = None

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

    def choose_turn(self, can_left, can_straight, can_right, hunting_blue_or_yellow=False,
                    target_color=None):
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
        # The incoming road is a valid U-turn option even though IR looks forward.
        reverse = (base_dir + 180) % 360
        self.adj[node].setdefault(reverse, "VISITED")
        available_dirs.append(reverse)
        dir_to_turn[reverse] = (180, "BACK")
        available_dirs = [d for d in available_dirs
                          if (node, d) not in self.blocked_edges
                          and self.adj[node].get(d) != "BLOCKED"]

        def branch_score(d):
            if (node, d) in self.blocked_edges or self.adj[node].get(d) == "BLOCKED":
                return 10**9
            state = self.adj[node].get(d)
            visits = self.edge_visits.get((node, d), 0)
            # අඩු ලකුණට වැඩි ප්‍රමුඛත්වයක්: පළමුව නොගිය මාර්ග, ඉන්පසු අඩුවෙන් ගිය මාර්ග
            base = 0 if state is None else 25
            if state == "DEAD_END":
                base = 75
            # නිල්/කහ ඉලක්ක සොයන විට උතුරට සහ නැගෙනහිරට වැඩි කැමැත්තක් දක්වයි
            dir_bias = 0
            if hunting_blue_or_yellow:
                if d == 180:
                    dir_bias = 15
                elif d == 270:
                    dir_bias = 5
            return base + (visits * 25) + dir_bias

        chosen_dir = self.route_to_checkpoint(node, target_color, available_dirs)
        if chosen_dir is not None:
            reason = "KNOWN_TARGET_ROUTE"
            print(f"KNOWN TARGET ROUTE: {target_color} via {chosen_dir} degrees")
        elif available_dirs:
            # Returning to a known target/frontier can require a U-turn. A low
            # reverse visit counter alone is not a reason to undo our last move.
            unexplored = [d for d in available_dirs if self.adj[node].get(d) is None]
            if unexplored:
                chosen_dir = min(unexplored, key=branch_score)
                reason = "NEW EXIT"
            else:
                chosen_dir = self.route_to_unexplored(node, available_dirs)
                reason = "ROUTE TO UNEXPLORED EXIT"
                if chosen_dir is None:
                    onward = [d for d in available_dirs
                              if d != reverse and self.adj[node].get(d) != "DEAD_END"]
                    chosen_dir = min(onward or available_dirs, key=branch_score)
                    reason = "EXPLORE ONWARD" if onward else "BACKTRACK"
            print(f"{reason}: node={node}, direction={chosen_dir}, target={target_color}")
        else:
            self.debug("junction_decision", reason="NO_SAFE_EXIT", available_dirs=available_dirs)
            return None, "NO_SAFE_EXIT"

        if self.dev is not None and self.dev.enabled:
            self.debug("junction_decision", reason=reason, chosen_dir=chosen_dir,
                       turn_deg=dir_to_turn[chosen_dir][0], available_dirs=available_dirs,
                       near_blocked_dirs=sorted(near_blocked_dirs),
                       candidates=[dict(direction=d, state=self.adj[node].get(d),
                                        visits=self.edge_visits.get((node, d), 0), score=branch_score(d))
                                   for d in dir_to_turn],
                       cached_route=self.route_tables.get(target_color, {}).get(node))

        # තෝරාගත් නව මාර්ගය නැවත නොගිය මාර්ගයක් ලෙස නොපෙනීමට "VISITED" ලෙස සලකුණු කරයි
        if self.adj[node].get(chosen_dir) is None:
            self.adj[node][chosen_dir] = "VISITED"

        self._depart(node, chosen_dir)
        turn_deg, label = dir_to_turn.get(chosen_dir, (0, "STRAIGHT"))
        return turn_deg, label

    def route_to_unexplored(self, start, allowed_dirs):
        """Find the nearest mapped junction with a genuinely untried exit."""
        heap = [(0.0, 0, start, None)]
        best = {start: 0.0}
        counter = 0
        while heap:
            cost, _, node, first = heapq.heappop(heap)
            if cost != best.get(node):
                continue
            exits = self.adj.get(node, {})
            if node != start and any(value is None and (node, d) not in self.blocked_edges
                                     for d, value in exits.items()):
                return first
            for direction, neighbor in exits.items():
                if not isinstance(neighbor, tuple) or (node, direction) in self.blocked_edges:
                    continue
                if node == start and direction not in allowed_dirs:
                    continue
                length = self.edge_lengths.get((node, direction))
                if length is None:
                    continue
                candidate = cost + length
                if candidate < best.get(neighbor, float("inf")):
                    best[neighbor] = candidate
                    counter += 1
                    heapq.heappush(heap, (candidate, counter, neighbor,
                                         direction if first is None else first))
        return None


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


def recover_from_rock(robot, step, left, right, left_enc, right_enc, ir, nav, front,
                      target_color=None):
    """Reverse along the line to a junction; turn only after axle alignment."""
    nav.recovery_incoming_dir = None
    # No invented connection from the blocked departure to the returned junction.
    nav.last_move = None
    initial_l, initial_r = left_enc.getValue(), right_enc.getValue()
    start_distance = nav.travel_distance
    progress_distance = start_distance
    stalled_ms = lost_ms = stable_frames = 0
    can_left = can_right = False
    reverse_line_seen = False
    print("ROCK RECOVERY: Reversing to the previous junction.")
    try:
        # 30 seconds / 5 metres bounds this manoeuvre if junction detection fails.
        for _ in range(max(1, math.ceil(30000 / step))):
            values = [sensor.getValue() for sensor in ir]
            black = [10.0 < value < BLACK_THRESH for value in values]
            side_left = black[0] and black[1]
            side_right = black[5] and black[6]
            reversed_distance = nav.travel_distance - start_distance
            if any(black[2:5]) and not (side_left or side_right):
                reverse_line_seen = True
            # Do not mistake the IR pattern already under the robot at the rock
            # (or a wide colored pad) for a newly reached junction. First back
            # away on the narrow line, then accept a fresh side-branch pattern.
            if (reversed_distance >= .18 and reverse_line_seen
                    and (side_left or side_right) and any(black[2:5])):
                if stable_frames == 0:
                    detected_distance = nav.travel_distance
                stable_frames += 1
                can_left |= side_left
                can_right |= side_right
                if stable_frames >= 3:
                    break
            else:
                stable_frames = 0
                can_left = can_right = False
            if nav.travel_distance - start_distance > 5.0:
                return False
            lost_ms = 0 if any(black) else lost_ms + step
            if lost_ms >= 400:
                print("ROCK RECOVERY STOP: Reverse line lost.")
                return False
            error, _ = get_line_error(values)
            yaw_error = math.degrees(((right_enc.getValue() - initial_r) - (left_enc.getValue() - initial_l)) * WHEEL_RADIUS / AXLE_LENGTH)
            # Reverse steering has the opposite lateral-error sign. Heading
            # damping stabilizes the front-mounted (now trailing) IR array.
            correction = max(-0.8, min(0.8, 0.4 * error - 0.08 * yaw_error))
            left.setVelocity(-1.8 - correction)
            right.setVelocity(-1.8 + correction)
            if robot.step(step) == -1:
                return False
            nav.update_odometry(left_enc.getValue(), right_enc.getValue())
            if nav.travel_distance - progress_distance >= .002:
                stalled_ms = 0
                progress_distance = nav.travel_distance
            else:
                stalled_ms += step
            if stalled_ms >= 1500:
                print("ROCK RECOVERY STOP: Reverse motion stalled.")
                return False
        else:
            return False

        left.setVelocity(0.0)
        right.setVelocity(0.0)
        # When reversing, the axle crosses first, then the IR array 0.13 m ahead.
        alignment = .13 + nav.travel_distance - detected_distance
        alignment_start = nav.travel_distance
        for _ in range(max(1, math.ceil(2000 / step))):
            if front.getValue() > 55.0:
                print(f"ROCK RECOVERY STOP: Alignment obstructed after reversing "
                      f"{reversed_distance:.2f}m; front={front.getValue():.1f}.")
                return False
            left.setVelocity(1.5)
            right.setVelocity(1.5)
            if robot.step(step) == -1:
                return False
            nav.update_odometry(left_enc.getValue(), right_enc.getValue())
            if nav.travel_distance - alignment_start >= alignment:
                break
        else:
            return False
        left.setVelocity(0.0)
        right.setVelocity(0.0)
        print("ROCK RECOVERY: Junction reached; selecting another exit.")
        # Facing still points toward the rock. Only side exits or the road behind
        # are candidates, even if the black line toward the rock remains visible.
        angle, label = nav.choose_turn(can_left, False, can_right,
                                      hunting_blue_or_yellow=target_color in ("BLUE", "YELLOW"),
                                      target_color=target_color)
        if angle is None:
            return False
        turn_angle(robot, step, left, right, left_enc, right_enc, nav, angle)
        return True
    finally:
        left.setVelocity(0.0)
        right.setVelocity(0.0)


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


def recover_from_dead_end(robot, step, left, right, left_enc, right_enc, ir, nav):
    """Confirm line loss, back up onto the track, then return along it."""
    left.setVelocity(0.0)
    right.setVelocity(0.0)
    # A single noisy frame must not cause a U-turn. Stay still while checking.
    for _ in range(4):
        if robot.step(step) == -1:
            return False
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())
        _, active = get_line_error([sensor.getValue() for sensor in ir])
        if active:
            return True

    print("DEAD END / LINE LOST: Backing up and searching for the return line.")
    start_l, start_r = left_enc.getValue(), right_enc.getValue()
    backed_up = False
    # Bounded reverse: a stalled wheel must not leave the robot reversing forever.
    for _ in range(max(1, math.ceil(2000 / step))):
        left.setVelocity(-2.0)
        right.setVelocity(-2.0)
        if robot.step(step) == -1:
            break
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())
        distance = (abs(left_enc.getValue() - start_l)
                    + abs(right_enc.getValue() - start_r)) * WHEEL_RADIUS / 2
        if distance >= 0.10:
            backed_up = True
            break
    left.setVelocity(0.0)
    right.setVelocity(0.0)
    if not backed_up:
        return False

    # Physical heading can differ from the cardinal map heading after PD steering.
    # Search the whole backward semicircle instead of assuming an exact half-turn
    # followed by a time-based ~10-degree correction will put the IR over the line.
    start_l, start_r = left_enc.getValue(), right_enc.getValue()
    return_heading = (nav.snap_dir(nav.heading_deg) + 180) % 360
    stable_frames = 0
    try:
        for _ in range(max(1, math.ceil(8000 / step))):
            angle = math.degrees(((right_enc.getValue() - start_r)
                                  - (left_enc.getValue() - start_l))
                                 * WHEEL_RADIUS / AXLE_LENGTH)
            if angle > 270:
                break
            values = [sensor.getValue() for sensor in ir]
            # Stop and confirm the center sensor for three frames. Ignore zero /
            # invalid readings and do not accept the outbound line before 90 deg.
            if angle >= 90 and 10.0 < values[3] < BLACK_THRESH:
                left.setVelocity(0.0)
                right.setVelocity(0.0)
                stable_frames += 1
                if stable_frames >= 3:
                    nav.heading_deg = return_heading
                    nav.mark_last_branch_dead_end()
                    print(f"RETURN LINE FOUND: recovery turn={angle:.1f} degrees")
                    return True
            else:
                stable_frames = 0
                left.setVelocity(-1.5)
                right.setVelocity(1.5)
            if robot.step(step) == -1:
                return False
            nav.update_odometry(left_enc.getValue(), right_enc.getValue())
        print(f"RETURN SEARCH EXHAUSTED: turn={angle:.1f}, IR={values}")
        return False
    finally:
        left.setVelocity(0.0)
        right.setVelocity(0.0)


def enter_checkpoint_fully(robot, step, left, right, left_enc, right_enc,
                           ir, nav, front, color_left, color_right, color, entry_distance):
    """Follow the line into the supplied 0.72 m pad before confirming arrival.

    Cameras sit 0.13 m ahead of the axle. Moving 0.45 m from first color sighting
    places the axle near the pad center (about 0.04 m before it for straight entry),
    giving clearance for the 0.35 x 0.38 m footprint. This is an encoder/geometry
    estimate, not Supervisor ground truth. Recheck color and line after stopping.
    """
    goal_distance = entry_distance + 0.45
    progress = nav.travel_distance
    stalled_ms = 0
    previous_error = 0.0
    print(f"CHECKPOINT ENTERING: {color}; moving fully onto pad.")
    try:
        for _ in range(max(1, math.ceil(4000 / step))):
            values = [sensor.getValue() for sensor in ir]
            error, active = get_line_error(values)
            if (front.getValue() > 55.0 or not active
                    or detect_floor_color(color_left, color_right) != color):
                print(f"CHECKPOINT ENTRY STOP: {color}; obstacle, line or color lost.")
                return False
            if nav.travel_distance >= goal_distance:
                break
            correction = max(-1.0, min(1.0, 2.0 * error + .5 * (error - previous_error)))
            previous_error = error
            left.setVelocity(2.5 + correction)
            right.setVelocity(2.5 - correction)
            if robot.step(step) == -1:
                return False
            nav.update_odometry(left_enc.getValue(), right_enc.getValue())
            if nav.travel_distance - progress >= .002:
                progress = nav.travel_distance
                stalled_ms = 0
            else:
                stalled_ms += step
            if stalled_ms >= 1000:
                return False
        else:
            return False
        left.setVelocity(0.0)
        right.setVelocity(0.0)
        for _ in range(3):
            if robot.step(step) == -1:
                return False
            nav.update_odometry(left_enc.getValue(), right_enc.getValue())
            error, active = get_line_error([sensor.getValue() for sensor in ir])
            if (detect_floor_color(color_left, color_right) != color
                    or not active or abs(error) > 1.0):
                return False
        return True
    finally:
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
    color_entry_distance = 0.0
    last_seen_color = "GROUND"
    mission_complete = False
    recovery_failed = False
    led.set(LED_COLORS[TARGET_SEQUENCE[target_idx]])

    # රේඛාව අනුගමනය කිරීමේ PD (අනුපාතික-ව්‍යුත්පන්න) පාලකයේ සැකසුම්
    Kp = 2.5
    Kd = 1.0
    base_speed = 4.2
    last_error = 0.0
    rock_cooldown = 0
    last_junction_distance = -float("inf")

    while robot.step(step) != -1:
        nav.update_odometry(left_enc.getValue(), right_enc.getValue())

        # කහ checkpoint එකට ළඟා වූ පසු රෝද දෙකම නවතා තබයි
        if mission_complete or recovery_failed:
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
        checkpoint_event = False
        if floor_color != "GROUND":
            if floor_color == last_seen_color:
                stable_color_frames += 1
            else:
                last_seen_color = floor_color
                stable_color_frames = 1
                color_entry_distance = nav.travel_distance

            current_target = TARGET_SEQUENCE[target_idx]
            if stable_color_frames == 5:
                if not enter_checkpoint_fully(
                        robot, step, left, right, left_enc, right_enc, ir, nav,
                        front, color_left, color_right, floor_color, color_entry_distance):
                    recovery_failed = True
                    print("CHECKPOINT NOT CONFIRMED: Could not enter fully; stopped.")
                    continue
                last_error = 0.0
                ir_vals = [sensor.getValue() for sensor in ir]
                front_val = front.getValue()
                nav.remember_checkpoint(floor_color)
                checkpoint_event = True
                print(f"CHECKPOINT MAPPED: {floor_color}")
            if stable_color_frames == 5 and floor_color == current_target:
                print(f"CHECKPOINT CONFIRMED: {floor_color} ({target_idx + 1}/4)")
                if current_target == "YELLOW":
                    # Already fully inside: no second forward movement.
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
            recovery_failed = not recover_from_rock(
                robot, step, left, right, left_enc, right_enc, ir, nav, front,
                target_color=TARGET_SEQUENCE[target_idx]
            )
            if recovery_failed:
                print("ROCK RECOVERY FAILED: No clear return line; stopped. Reset to retry.")
            last_junction_distance = nav.travel_distance
            rock_cooldown = 0
            last_error = 0.0
            continue

        if checkpoint_event:
            angle = nav.checkpoint_departure(TARGET_SEQUENCE[target_idx])
            if angle:
                print(f"KNOWN TARGET ROUTE: returning to {TARGET_SEQUENCE[target_idx]}")
                turn_angle(robot, step, left, right, left_enc, right_enc, nav, angle)
                last_error = 0.0
                continue

        # කහ නොවන checkpoint එකක් මත වුවද අසල හන්දි සහ මාර්ග සිතියම්ගත කරයි
        if nav.travel_distance - last_junction_distance >= 0.20:
            can_left = ir_vals[0] < BLACK_THRESH and ir_vals[1] < BLACK_THRESH
            can_right = ir_vals[5] < BLACK_THRESH and ir_vals[6] < BLACK_THRESH

            if can_left or can_right:
                # රෝද අක්ෂය හන්දියේ මධ්‍යයට ගෙන ඒමට මීටර් 0.13ක් ඉදිරියට යයි (IR සංවේදකය මීටර් 0.13ක් ඉදිරියෙන් ඇත)
                move_forward(robot, step, left, right, left_enc, right_enc, nav, 0.13)
                after_ir = [s.getValue() for s in ir]
                can_straight = any(after_ir[i] < BLACK_THRESH for i in (2, 3, 4))

                hunting_blue_or_yellow = target_idx >= 2
                turn_deg, label = nav.choose_turn(
                    can_left, can_straight, can_right, hunting_blue_or_yellow=hunting_blue_or_yellow,
                    target_color=TARGET_SEQUENCE[target_idx]
                )
                last_junction_distance = nav.travel_distance
                if turn_deg is None:
                    left.setVelocity(0.0)
                    right.setVelocity(0.0)
                    recovery_failed = True
                    print("NAVIGATION STOPPED: No safe junction exit.")
                    continue
                turn_angle(robot, step, left, right, left_enc, right_enc, nav, turn_deg)
                last_error = 0.0
                continue

        # රේඛාව අවසන් වූ විට ගලක් අවශ්‍ය නැතිව ආපසු හැරෙයි.
        error, active = get_line_error(ir_vals)
        if active == 0:
            recovery_failed = not recover_from_dead_end(
                robot, step, left, right, left_enc, right_enc, ir, nav
            )
            if recovery_failed:
                print("RECOVERY FAILED: No return line found; stopped. Reset to retry.")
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
