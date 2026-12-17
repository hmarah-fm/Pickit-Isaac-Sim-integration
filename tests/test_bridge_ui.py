import sys
import unittest
from pathlib import Path

UI_DIR = Path(__file__).resolve().parent.parent / "ui"
sys.path.insert(0, str(UI_DIR))

import pickit_bridge_ui as ui  # noqa: E402


class BridgeUiDiagnosticsTests(unittest.TestCase):
    def test_classify_zenoh_session_states(self):
        state, _ = ui.classify_zenoh_session(False, "")
        self.assertEqual(state, "unreachable")

        announce_log = (
            "2026-12-17T11:00:00Z INFO zenoh_plugin_ros2dds: "
            "Remote bridge abc announces Subscriber simulated_camera/depth_registered/points_3d_rectified - Allowed\n"
        )
        state, _ = ui.classify_zenoh_session(True, announce_log)
        self.assertEqual(state, "session_active")

        retired_log = (
            announce_log
            + "2026-12-17T11:00:25Z INFO zenoh_plugin_ros2dds: "
            "Remote bridge abc retires Subscriber simulated_camera/depth_registered/points_3d_rectified - Allowed\n"
        )
        state, _ = ui.classify_zenoh_session(True, retired_log)
        self.assertEqual(state, "waiting_for_pickit")

        failed_log = (
            "2026-12-17T11:00:05Z WARN zenoh::net::runtime: "
            "Unable to connect tcp/10.31.0.208:5001: deadline has elapsed\n"
        )
        state, detail = ui.classify_zenoh_session(True, failed_log)
        self.assertEqual(state, "handshake_failed")
        self.assertIn("PICKIT_ZENOH_PORT", detail)

    def test_diagnose_bridge_partial_input_stall(self):
        containers = {
            "publisher": {"name": "ros2_pcd_publisher", "state": "running"},
            "zenoh": {"name": "zenoh_bridge_connector", "state": "running"},
        }
        topics = {
            "input_pointcloud": {"topic": "/ZividCamera/pointcloud", "state": "healthy"},
            "input_rgb": {"topic": "/ZividCamera/rgb", "state": "stale"},
            "input_camera_info": {"topic": "/ZividCamera/camera_info", "state": "stale"},
            "output_pointcloud": {"topic": "/simulated_camera/depth_registered/points_3d_rectified", "state": "stale"},
            "output_camera_info": {"topic": "/simulated_camera/depth_registered/camera_info", "state": "stale"},
            "camera_registration": {"topic": "/pickit/camera_registrations", "state": "healthy"},
        }
        endpoint = {"host": "10.31.0.208", "port": 7447, "state": "session_active", "detail": ""}
        diag = ui.diagnose_bridge(containers, topics, endpoint)
        self.assertIsNotNone(diag)
        self.assertIn("Partial Isaac Sim camera stream", diag)
        self.assertIn("/ZividCamera/rgb", diag)
        self.assertIn("/ZividCamera/camera_info", diag)

    def test_diagnose_bridge_handshake_failure_takes_priority(self):
        containers = {
            "publisher": {"name": "ros2_pcd_publisher", "state": "running"},
            "zenoh": {"name": "zenoh_bridge_connector", "state": "running"},
        }
        topics = {
            k: {"topic": f"/{k}", "state": "healthy"}
            for k in (
                "input_pointcloud",
                "input_rgb",
                "input_camera_info",
                "output_pointcloud",
                "output_camera_info",
                "camera_registration",
            )
        }
        endpoint = {
            "host": "10.31.0.208",
            "port": 5001,
            "state": "handshake_failed",
            "detail": "TCP port is open, but the Zenoh handshake failed",
        }
        diag = ui.diagnose_bridge(containers, topics, endpoint)
        self.assertIn("Zenoh handshake failed", diag)


if __name__ == "__main__":
    unittest.main()
