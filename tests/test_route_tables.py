import unittest
from test_dead_end_recovery import ello


class RouteTableTests(unittest.TestCase):
    def connect(self, nav, a, direction, b, length):
        nav._depart(a, direction)
        nav.travel_distance += length
        nav._connect_arrival(b)

    def fixture(self):
        nav = ello.MazeNavigator()
        red = nav.remember_checkpoint("RED")
        self.connect(nav, (0, 0), 0, (1, 0), 2)
        self.connect(nav, (1, 0), 90, red, 3)
        nav.x, nav.y = 5, 5
        nav.last_move = None
        yellow = nav.remember_checkpoint("YELLOW")
        self.connect(nav, (1, 0), 0, yellow, 4)
        return nav, red, yellow

    def test_tables_cover_all_connected_nodes_and_colors(self):
        nav, red, yellow = self.fixture()
        nav.refresh_route_tables()
        self.assertEqual(nav.route_tables["RED"][(0, 0)], (0, 5))
        self.assertEqual(nav.route_tables["YELLOW"][(0, 0)], (0, 6))
        self.assertEqual(nav.route_tables["YELLOW"][red], (270, 7))
        self.assertEqual(nav.route_tables["RED"][red], (None, 0))

    def test_no_map_change_reuses_same_tables(self):
        nav, _, _ = self.fixture()
        nav.refresh_route_tables()
        tables = nav.route_tables
        for _ in range(20):
            nav.route_to_checkpoint((0, 0), "RED")
            nav.route_to_checkpoint((1, 0), "YELLOW")
        self.assertIs(tables, nav.route_tables)
        # Re-traversing an unchanged edge also retains the cached tables.
        self.connect(nav, (0, 0), 0, (1, 0), 2)
        nav.refresh_route_tables()
        self.assertIs(tables, nav.route_tables)

    def test_shortcut_then_blockage_updates_all_start_nodes(self):
        nav, red, _ = self.fixture()
        nav.refresh_route_tables()
        self.connect(nav, (0, 0), 270, red, 1)
        self.assertEqual(nav.route_to_checkpoint((0, 0), "RED"), 270)
        self.assertEqual(nav.route_tables["RED"][(0, 0)][1], 1)
        nav._depart((0, 0), 270)
        nav.mark_last_branch_blocked()
        self.assertEqual(nav.route_to_checkpoint((0, 0), "RED"), 0)
        self.assertEqual(nav.route_tables["RED"][(0, 0)][1], 5)

    def test_disconnected_color_has_no_invented_route(self):
        nav, _, _ = self.fixture()
        nav.last_move = None
        blue = nav.remember_checkpoint("BLUE")
        self.assertIsNone(nav.route_to_checkpoint((0, 0), "BLUE"))
        self.assertEqual(nav.route_tables["BLUE"], {blue: (None, 0)})

    def test_one_way_connections_are_not_invented_in_reverse(self):
        nav = ello.MazeNavigator()
        red = nav.remember_checkpoint("RED")
        nav.adj[(0, 0)] = {0: red}
        nav.edge_lengths[((0, 0), 0)] = 2
        nav._map_changed()
        self.assertEqual(nav.route_to_checkpoint((0, 0), "RED"), 0)
        self.assertEqual(nav.route_tables["RED"][(0, 0)][1], 2)

    def test_split_road_removes_stale_reverse_shortcut(self):
        nav = ello.MazeNavigator()
        self.connect(nav, (0, 0), 0, (2, 0), 2)
        self.connect(nav, (0, 0), 0, (1, 0), 1)
        self.assertEqual(nav.adj[(2, 0)][180], "VISITED")
        self.assertNotIn(((2, 0), 180), nav.edge_lengths)


class JunctionIdentityTests(unittest.TestCase):
    def test_crossing_old_rounding_boundary_keeps_identity(self):
        nav = ello.MazeNavigator()
        nav.x = .29
        first = nav.register_junction([0, 90])
        nav.x = .34
        second = nav.register_junction([0, 90])
        self.assertEqual(first, second)
        self.assertEqual(nav.x, .29)

    def test_known_connection_resolves_one_grid_cell_drift(self):
        nav = ello.MazeNavigator()
        origin = nav.register_junction([0, 90])
        nav._depart(origin, 0)
        nav.x, nav.travel_distance = 2, 2
        destination = nav.register_junction([0, 90])
        nav._depart(origin, 0)
        nav.travel_distance += 2.05
        nav.x = 2.6
        self.assertEqual(nav.register_junction([0, 90]), destination)
        self.assertEqual(nav.x, 2)

    def test_same_grid_cell_different_exits_get_distinct_ids(self):
        nav = ello.MazeNavigator()
        nav.x = .02
        a = nav.register_junction([0, 90])
        nav.x = .20
        b = nav.register_junction([0, 270])
        self.assertNotEqual(a, b)

    def test_ambiguous_neighbors_are_not_force_merged(self):
        nav = ello.MazeNavigator()
        nav.junction_positions = {(0, 0): (0, 0), (1, 0): (.4, 0)}
        nav.junction_exits = {node: {0, 90, 180} for node in nav.junction_positions}
        nav.x = .2
        result = nav.register_junction([0, 90])
        self.assertNotIn(result, {(0, 0), (1, 0)})

    def test_checkpoint_does_not_snap_opposite_entries_together(self):
        nav = ello.MazeNavigator()
        nav.x = 1
        nav.remember_checkpoint("RED")
        nav.heading_deg, nav.x = 180, 1.7
        nav.remember_checkpoint("RED")
        self.assertEqual(nav.x, 1.7)
        nav.heading_deg, nav.x = 0, 1.5
        nav.remember_checkpoint("RED")
        self.assertEqual(nav.x, 1)


if __name__ == "__main__":
    unittest.main()
