import math
import queue
import unittest
from unittest.mock import patch

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.backend_bases import KeyEvent, MouseEvent

from esp32_point_cloud import DEPTH_SIZE, MAP_SURFACE_IDS, LiveDepthView, camera_basis, render_depth


class DepthViewTest(unittest.TestCase):
    def test_commands_send_only_on_enter_while_editing(self):
        view = LiveDepthView(plt, "Test")
        self.addCleanup(plt.close, view.figure)
        commands = queue.Queue()
        view.enable_commands(commands)
        canvas = view.figure.canvas
        x, y = view.command_box.ax.transAxes.transform((0.5, 0.5))

        def click(px, py):
            for event in ("button_press_event", "button_release_event"):
                canvas.callbacks.process(event, MouseEvent(event, canvas, px, py, button=1))

        def key(value):
            event = KeyEvent("key_press_event", canvas, value, x, y)
            canvas.callbacks.process(event.name, event)

        click(x, y)
        for character in "home":
            key(character)
        click(1, 1)
        self.assertTrue(commands.empty())

        click(x, y)
        key("enter")
        self.assertEqual(commands.get_nowait(), b"home\n")
        self.assertEqual(view.command_box.text, "")
        key("enter")
        self.assertTrue(commands.empty())

        view.command_box.set_val("café")
        key("enter")
        self.assertTrue(commands.empty())
        self.assertIn("ASCII", view.command_status.get_text())

    def test_audio_target_uses_the_planned_location_in_both_views(self):
        view = LiveDepthView(plt, "Test")
        self.addCleanup(plt.close, view.figure)
        pose = "P,100,1,2,1.5,90,0,0,0,0.6,{},-,1.5,0,-,r,0,{}"

        view.ingest(pose.format("urgent", "1,3,1.5").split(","))
        view.refresh(view.pose_received)
        width, height = DEPTH_SIZE
        np.testing.assert_allclose(view.depth_cue.get_data(), [[width / 2 - .5], [height / 2 - .5]])
        np.testing.assert_allclose(view.map_cue.get_data(), [[-3], [1]])

        view.ingest(pose.format("urgent", "1,3,1.5,2,3,1,0.16").split(","))
        view.refresh(view.pose_received)
        np.testing.assert_allclose(view.map_cue.get_data(), [[-3], [1]])

        view.ingest(pose.format("urgent", "2,3,1,0.16").split(","))
        view.refresh(view.pose_received)
        self.assertIn("Target coordinates unavailable", view.cue_status.get_text())

        view.ingest(pose.format("drop", "1,1,0").split(","))
        view.refresh(view.pose_received)
        self.assertFalse(len(view.depth_cue.get_xdata()))
        self.assertIn("Outside depth view", view.cue_status.get_text())
        np.testing.assert_allclose(view.map_cue.get_data(), [[-1], [1]])

        view.ingest(pose.format("warning", "1,3,nan").split(","))
        view.refresh(view.pose_received)
        self.assertFalse(len(view.depth_cue.get_xdata()))
        self.assertIn("Height unavailable", view.cue_status.get_text())
        np.testing.assert_allclose(view.map_cue.get_data(), [[-3], [1]])

        view.ingest(pose.format("stale", "1,3,1.5").split(","))
        view.refresh(view.pose_received)
        self.assertFalse(len(view.map_cue.get_xdata()))
        view.ingest(pose.format("warning", "1,3,1.5").split(",")[:17])
        view.refresh(view.pose_received)
        self.assertFalse(len(view.map_cue.get_xdata()))
        self.assertIn("Target coordinates unavailable", view.cue_status.get_text())

    def test_looking_back_reuses_old_points_and_colors_the_overhead_map(self):
        view = LiveDepthView(plt, "Test")
        self.addCleanup(plt.close, view.figure)
        view.ingest("M,100,1.01,0,1.5,w".split(","))
        for _ in range(1300):
            view.ingest("M,200,4.01,0,0,g".split(","))
        self.assertEqual(len(view.points), 2)
        view.ingest("P,250,3,0,1.5,0,0,0".split(","))
        view.refresh(view.pose_received)
        self.assertEqual(view.image.get_array().count(), 0)
        view.ingest("P,300,3,0,1.5,180,0,0".split(","))
        view.refresh(view.pose_received)
        self.assertAlmostEqual(view.image.get_array().min(), 1.99)
        expected = view.surface_palette[[MAP_SURFACE_IDS[code] for code in "wg"]]
        np.testing.assert_allclose(view.map_points.get_facecolors()[:, :3], expected)

    def test_voxel_limit_evicts_the_least_recently_updated_cell(self):
        view = LiveDepthView(plt, "Test")
        self.addCleanup(plt.close, view.figure)
        with patch("esp32_point_cloud.MAP_MAX_VOXELS", 2):
            for sample in ("1.01,w", "2.01,w", "1.02,b", "3.01,g"):
                x, label = sample.split(",")
                view.ingest(f"M,100,{x},0,1.5,{label}".split(","))
        self.assertEqual(list(view.points.values()), [
            (1.02, 0, 1.5, MAP_SURFACE_IDS["b"]), (3.01, 0, 1.5, MAP_SURFACE_IDS["g"]),
        ])

    def test_pose_rotates_and_translates_camera(self):
        origin = np.array([2, 3, 1.5])
        basis = np.array(camera_basis(90, 20, 25))
        self.assertTrue(np.allclose(basis.T @ basis, np.eye(3)))
        self.assertTrue(np.allclose(basis[:, 0], (0, math.cos(math.radians(20)),
                                                 math.sin(math.radians(20)))))
        self.assertGreater(basis[2, 1], 0)
        points = origin + np.array([[2, 0, 0], [4, 0, 0], [-2, 0, 0]]) @ basis.T
        ground, wall, obstacle = (MAP_SURFACE_IDS[code] for code in "gwb")
        depth, surfaces = render_depth(np, points, origin, basis, [ground, wall, obstacle])
        width, height = DEPTH_SIZE
        self.assertAlmostEqual(depth[height // 2, width // 2], 2)
        self.assertEqual(surfaces[height // 2, width // 2], ground)
        self.assertEqual(depth.count(), 5)
        self.assertTrue(depth.mask[0, 0])

    def test_stream_updates_pose_and_blanks_after_timeout(self):
        view = LiveDepthView(plt, "Test")
        self.addCleanup(plt.close, view.figure)
        view.ingest("M,100,4,0,1.5,w".split(","))
        view.ingest("P,100,1,0,1.5,0,0,0".split(","))
        view.refresh(view.pose_received)
        first = view.image.get_array().min()
        overlay = view.overlay.get_array()
        wall_pixels = overlay[overlay[..., 3] > 0]
        self.assertEqual(len(wall_pixels), 5)
        self.assertTrue(np.all(wall_pixels[:, 2] > wall_pixels[:, 0]))
        view.ingest("P,150,2,0,1.5,0,0,0".split(","))
        view.refresh(view.pose_received)
        self.assertAlmostEqual(view.image.get_array().min(), first - 1)
        view.ingest("P,200,2,0,1.5,90,0,0".split(","))
        view.refresh(view.pose_received)
        self.assertEqual(view.image.get_array().count(), 0)
        view.ingest("P,250,2,0,1.5,0,0,0".split(","))
        view.next_refresh = 0
        view.pose_received -= 1
        view.pump()
        self.assertTrue(view.pose_stale)
        self.assertEqual(view.image.get_array().count(), 0)
        self.assertFalse(view.overlay.get_array().any())
        view.ingest(["ZERO"])
        self.assertFalse(view.points or view.trail)


if __name__ == "__main__":
    unittest.main()
