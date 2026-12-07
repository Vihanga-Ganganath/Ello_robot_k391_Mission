import unittest
import contextlib
import io
import types
from unittest.mock import patch
from test_dead_end_recovery import ello


class CheckpointRoutes(unittest.TestCase):
    def test_low_reverse_visit_count_does_not_cause_pointless_u_turn(self):
        nav = ello.MazeNavigator()
        nav.adj[(0, 0)] = {0: "VISITED", 180: "VISITED"}
        nav.edge_visits[((0, 0), 0)] = 4
        self.assertEqual(nav.choose_turn(False, True, False, target_color="BLUE"),
                         (0, "STRAIGHT"))

    def test_backtracking_is_allowed_to_reach_unexplored_exit(self):
        nav = ello.MazeNavigator()
        self.link(nav, (0, 0), 180, (-1, 0), 1)
        nav.adj[(-1, 0)][90] = None
        nav.adj[(0, 0)][0] = "VISITED"
        self.assertEqual(nav.choose_turn(False, True, False, target_color="BLUE"),
                         (180, "BACK"))

    def test_blocked_frontier_does_not_cause_backtracking(self):
        nav = ello.MazeNavigator()
        self.link(nav, (0, 0), 180, (-1, 0), 1)
        nav.adj[(-1, 0)][90] = None
        nav.blocked_edges.add(((-1, 0), 90))
        nav.adj[(0, 0)][0] = "VISITED"
        self.assertEqual(nav.choose_turn(False, True, False, target_color="BLUE"),
                         (0, "STRAIGHT"))

    def test_main_remembers_early_red_and_preserves_mission_order(self):
        colors = [c for c in ("RED", "GROUND", "GREEN", "GROUND", "RED",
                               "GROUND", "BLUE", "GROUND", "YELLOW") for _ in range(5)]
        nav = ello.MazeNavigator()
        ticks = iter([0] * (len(colors) + 1) + [-1])

        def device(name):
            value = 100 if name == "ir_line_3" else 285 if name.startswith("ir_line_") else 0
            return types.SimpleNamespace(getValue=lambda: value,
                                         setPosition=lambda _: None, setVelocity=lambda _: None,
                                         enable=lambda _: None, set=lambda _: None)

        robot = types.SimpleNamespace(getBasicTimeStep=lambda: 16,
                                      getDevice=device, step=lambda _: next(ticks))
        output = io.StringIO()
        with patch.object(ello, "Robot", return_value=robot), \
             patch.object(ello, "MazeNavigator", return_value=nav), \
             patch.object(ello, "detect_floor_color", side_effect=colors), \
             patch.object(ello, "turn_angle") as turn, \
             patch.object(ello, "move_forward"), \
             patch.object(nav, "route_to_checkpoint", wraps=nav.route_to_checkpoint) as route, \
             contextlib.redirect_stdout(output):
            ello.main()
        confirmed = [line.split(": ")[1].split()[0] for line in output.getvalue().splitlines()
                     if line.startswith("CHECKPOINT CONFIRMED")]
        self.assertEqual(confirmed, ["GREEN", "RED", "BLUE", "YELLOW"])
        self.assertEqual(set(nav.checkpoints), {"GREEN", "RED", "BLUE", "YELLOW"})
        self.assertTrue(any(call.args[-1] == 180 for call in turn.call_args_list))
        self.assertEqual(route.call_count, 4)  # Events only, not the 45 sensor frames.

    def link(self, nav, a, direction, b, length):
        nav.adj.setdefault(a, {})[direction] = b
        nav.adj.setdefault(b, {})[(direction + 180) % 360] = a
        nav.edge_lengths[(a, direction)] = length
        nav.edge_lengths[(b, (direction + 180) % 360)] = length

    def test_out_of_order_pad_splits_road_and_is_reachable_from_both_ends(self):
        nav = ello.MazeNavigator()
        nav.choose_turn(False, True, False)
        nav.x = nav.travel_distance = 1.0
        red = nav.remember_checkpoint("RED")
        nav.checkpoint_departure("GREEN")  # Still seeking GREEN, keep exploring.
        nav.x = nav.travel_distance = 3.0
        nav.choose_turn(True, True, False, target_color="GREEN")
        self.assertEqual(nav.route_to_checkpoint((0, 0), "RED"), 0)
        self.assertEqual(nav.route_to_checkpoint(nav.current_node, "RED"), 180)
        self.assertEqual(nav.edge_lengths[((0, 0), 0)], 1.0)
        self.assertEqual(nav.edge_lengths[(red, 0)], 2.0)
        self.assertEqual(nav.checkpoint_positions["RED"], (1.0, 0.0))

    def test_distance_wins_over_hops_or_visit_penalty(self):
        nav = ello.MazeNavigator()
        start, a, b, target = (0, 0), (1, 0), (2, 0), ("checkpoint", "BLUE")
        nav.checkpoints["BLUE"] = target
        self.link(nav, start, 0, target, 10)
        self.link(nav, start, 90, a, 1)
        self.link(nav, a, 0, b, 1)
        self.link(nav, b, 270, target, 1)
        nav.edge_visits[(start, 90)] = 100
        self.assertEqual(nav.route_to_checkpoint(start, "BLUE"), 90)
        self.assertEqual(nav.route_to_checkpoint(start, "BLUE", {0}), 0)

    def test_new_target_can_require_immediate_checkpoint_u_turn(self):
        nav = ello.MazeNavigator()
        nav.x = 1
        red = nav.remember_checkpoint("RED")
        nav.checkpoint_departure("GREEN")
        nav.x = nav.travel_distance = 2
        green = nav.remember_checkpoint("GREEN")
        self.assertEqual(nav.checkpoint_departure("RED"), 180)
        self.assertEqual(nav.last_move, (green, 180))
        self.assertEqual(nav.adj[green][180], red)

    def test_junction_routes_back_to_known_target(self):
        nav = ello.MazeNavigator()
        target = ("checkpoint", "RED")
        nav.checkpoints["RED"] = target
        self.link(nav, (0, 0), 180, target, 1)
        self.assertEqual(nav.choose_turn(True, True, True, target_color="RED"), (180, "BACK"))

    def test_blocked_link_removed_both_ways_and_detour_used(self):
        nav = ello.MazeNavigator()
        start, via, target = (0, 0), (1, 1), ("checkpoint", "BLUE")
        nav.checkpoints["BLUE"] = target
        self.link(nav, start, 0, target, 1)
        self.link(nav, start, 90, via, 2)
        self.link(nav, via, 0, target, 2)
        nav._depart(start, 0)
        nav.mark_last_branch_blocked()
        self.assertEqual(nav.adj[target][180], "BLOCKED")
        self.assertEqual(nav.route_to_checkpoint(start, "BLUE"), 90)

    def test_unreachable_or_unknown_target_falls_back_to_exploration(self):
        nav = ello.MazeNavigator()
        nav.checkpoints["RED"] = ("checkpoint", "RED")
        self.assertIsNone(nav.route_to_checkpoint((0, 0), "RED"))
        self.assertIsNone(nav.route_to_checkpoint((0, 0), "GREEN"))
        self.assertEqual(nav.choose_turn(True, True, False, target_color="RED"), (90, "LEFT"))

    def test_blocked_exits_are_never_selected(self):
        nav = ello.MazeNavigator()
        nav.adj[(0, 0)] = {0: "BLOCKED", 180: "BLOCKED"}
        nav.blocked_edges = {((0, 0), 0), ((0, 0), 180)}
        self.assertEqual(nav.choose_turn(False, True, False), (None, "NO_SAFE_EXIT"))

    def test_pad_revisit_reuses_waypoint_without_self_link(self):
        nav = ello.MazeNavigator()
        first = nav.remember_checkpoint("BLUE")
        nav.checkpoint_departure("GREEN")
        nav.x = .5
        nav.heading_deg = 180
        second = nav.remember_checkpoint("BLUE")
        self.assertEqual(first, second)
        self.assertNotIn(first, nav.adj[first].values())


if __name__ == "__main__":
    unittest.main()
