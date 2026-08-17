import unittest

from ideal_robotic_system.workspace_qualification import qualify


class WorkspaceQualificationTests(unittest.TestCase):
    def test_qualifies_only_cells_with_enough_reliable_trials(self):
        experiments = [
            {"initial_cube_xy": [0.3331, -0.1882], "passed": passed}
            for passed in (True, True, True, True, True)
        ]
        experiments += [
            {"initial_cube_xy": [0.3341, -0.1882], "passed": passed}
            for passed in (True, True, False)
        ]
        result = qualify(experiments, cell_size_m=0.001, minimum_trials_per_cell=5, minimum_success_rate=0.95)
        self.assertEqual(len(result.cells), 2)
        self.assertTrue(result.cells[0].qualified)
        self.assertFalse(result.cells[1].qualified)

    def test_rejects_invalid_cell_size(self):
        with self.assertRaisesRegex(ValueError, "positive"):
            qualify([], cell_size_m=0.0)


if __name__ == "__main__":
    unittest.main()
