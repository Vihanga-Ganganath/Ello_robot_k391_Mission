import types
import unittest
from test_dead_end_recovery import ello, Rig


class RockRecoveryMapTests(unittest.TestCase):
    def returned_nav(self):
        nav = ello.MazeNavigator()
        nav.adj[(11, 9)] = {0: "BLOCKED"}
        nav.blocked_edges.add(((11, 9), 0))
        nav.last_move = ((11, 9), 0)
        nav.heading_deg = 180
        nav.finish_rock_recovery()
        nav.x, nav.y = 9 * .6, 9 * .6
        return nav

    def test_logged_detour_chooses_new_south_exit_not_just_traversed_east(self):
        nav = self.returned_nav()
        nav.adj[(9, 9)] = {0: None, 90: "VISITED", 180: "VISITED", 270: None}
        self.assertEqual(nav.choose_turn(True, True, True, target_color="BLUE"), (90, "LEFT"))
        self.assertEqual(nav.adj[(9, 9)][0], "VISITED")
        self.assertEqual(nav.adj[(11, 9)][0], "BLOCKED")
        self.assertNotIn((9, 9), nav.adj[(11, 9)].values())
        self.assertIsNone(nav.recovery_incoming_dir)

    def test_return_to_origin_does_not_reopen_blocked_exit(self):
        nav = self.returned_nav()
        nav.x = 11 * .6
        nav.register_junction([0, 90])
        self.assertEqual(nav.adj[(11, 9)][0], "BLOCKED")
        self.assertNotIn((11, 9), nav.adj[(11, 9)].values())

    def test_existing_connection_and_length_are_preserved(self):
        nav = self.returned_nav()
        nav.adj[(9, 9)] = {0: (11, 9)}
        nav.edge_lengths[((9, 9), 0)] = 1.2
        nav.register_junction([90, 180, 270])
        self.assertEqual(nav.adj[(9, 9)][0], (11, 9))
        self.assertEqual(nav.edge_lengths[((9, 9), 0)], 1.2)

    def test_checkpoint_can_consume_recovery_arrival(self):
        nav = self.returned_nav()
        node = nav.remember_checkpoint("BLUE")
        self.assertEqual(nav.adj[node][0], "VISITED")
        self.assertIsNone(nav.recovery_incoming_dir)
        self.assertIsNone(nav.last_move)

    def test_actual_recovery_sets_return_direction(self):
        nav, rig = ello.MazeNavigator(), Rig()
        nav.last_move = ((0, 0), 0)
        front = types.SimpleNamespace(getValue=lambda: 0)
        self.assertTrue(ello.recover_from_rock(rig, 16, rig.left, rig.right,
                                             rig.left, rig.right, rig.ir, nav, front))
        self.assertEqual(nav.heading_deg, 180)
        self.assertEqual(nav.recovery_incoming_dir, 0)
        self.assertIsNone(nav.last_move)

    def test_failed_recovery_does_not_invent_traversed_road(self):
        nav, rig = ello.MazeNavigator(), Rig(track=False)
        front = types.SimpleNamespace(getValue=lambda: 0)
        self.assertFalse(ello.recover_from_rock(rig, 16, rig.left, rig.right,
                                              rig.left, rig.right, rig.ir, nav, front))
        self.assertIsNone(nav.recovery_incoming_dir)


if __name__ == "__main__":
    unittest.main()
