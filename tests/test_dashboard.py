import unittest
from unittest.mock import patch

from Dashboard.server import Telemetry


DETECTOR = "30:76:f5:90:5c:30"
MOTOR = "8c:94:df:46:68:dc"


class DashboardPresenceTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        clock = patch("Dashboard.server.time.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.telemetry = Telemetry({})

    def send(self, *frames):
        for frame in frames:
            self.telemetry.receive(frame)

    def snapshot(self):
        return self.telemetry.snapshot("COM8")

    def test_late_start_reports_existing_alarm_and_motor_stop(self):
        self.assertFalse(self.snapshot()["hub"]["connected"])
        self.assertEqual(self.snapshot()["devices"], [])
        self.send("GAS_HUB 1", f"GAS_CHANNEL {DETECTOR} 1 3 1450 {MOTOR} 0 2",
                  f"GAS_ROUTE {MOTOR} 0 {DETECTOR} 1 0 0", f"GAS_MOTOR {MOTOR} 0 7 544 4",
                  f"GAS_DEVICE S {DETECTOR} 1", f"GAS_DEVICE M {MOTOR} 1")
        state = self.snapshot()
        self.assertTrue(all(device["online"] for device in state["devices"]))
        self.assertEqual(state["sensors"][0]["state"], "Gas alarm")
        self.assertEqual(state["motors"][0]["state"], "Stopped")
        self.assertEqual(state["motors"][0]["detail"], "Stopped by sensor")
        self.assertEqual(state["motors"][0]["sensor"], (DETECTOR, 1))

    def test_devices_expire_and_rejoin_independently(self):
        self.send("GAS_HUB 1", f"GAS_CHANNEL {DETECTOR} 1 1 275 {MOTOR} 0 2",
                  f"GAS_MOTOR {MOTOR} 0 5 1620 2", f"GAS_DEVICE S {DETECTOR} 1", f"GAS_DEVICE M {MOTOR} 1")
        self.now += 5
        self.send("GAS_HUB 1", f"GAS_DEVICE S {DETECTOR} 0", f"GAS_DEVICE M {MOTOR} 1",
                  f"GAS_MOTOR {MOTOR} 0 3 544 6")
        state = self.snapshot()
        self.assertEqual([device["online"] for device in state["devices"]], [False, True])
        self.assertEqual(state["motors"][0]["detail"], "Waiting for detector")
        self.assertIsNone(state["sensors"][0]["readout"])

        self.now += 5
        self.send("GAS_HUB 1", f"GAS_DEVICE S {DETECTOR} 1", f"GAS_DEVICE M {MOTOR} 0",
                  f"GAS_CHANNEL {DETECTOR} 1 1 280 {MOTOR} 0 3")
        state = self.snapshot()
        self.assertEqual([device["online"] for device in state["devices"]], [True, False])
        self.assertEqual(state["motors"][0]["state"], "Offline")
        self.assertIsNone(state["motors"][0]["pulse_us"])

        self.send(f"GAS_DEVICE M {MOTOR} 1", f"GAS_MOTOR {MOTOR} 0 1 544 7")
        self.assertTrue(self.snapshot()["devices"][1]["online"])
        self.assertEqual(self.snapshot()["motors"][0]["detail"], "Monitor only")

    def test_older_motor_frame_and_disconnected_hub(self):
        self.send("GAS_HUB 1", f"GAS_MOTOR {MOTOR} 0 1 544")
        self.assertTrue(self.snapshot()["devices"][0]["online"])
        self.assertEqual(self.snapshot()["motors"][0]["state"], "Ready")
        self.now += 4
        state = self.snapshot()
        self.assertFalse(state["hub"]["connected"])
        self.assertFalse(state["devices"][0]["online"])
        self.assertEqual(state["motors"][0]["state"], "Offline")

    def test_detector_control_requires_matching_confirmation_and_fresh_status(self):
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            self.telemetry.queue_detector({"mac": DETECTOR, "enabled": False})
        self.send("GAS_HUB 1", f"GAS_DETECTOR {DETECTOR} 1 0 0")
        request = self.telemetry.queue_detector({"mac": DETECTOR, "enabled": False})
        target = DETECTOR.replace(":", "")
        self.assertEqual(self.telemetry.next_command(), f"DETECTOR {target} 0 {request}\n".encode())
        self.send(f"GAS_DETECTOR {DETECTOR} 1 0 {request}", f"GAS_DETECTOR {DETECTOR} 0 0 0")
        self.assertTrue(self.snapshot()["devices"][0]["detection"]["pending"])
        self.send(f"GAS_DETECTOR {DETECTOR} 0 0 {request}")
        self.assertEqual(self.snapshot()["devices"][0]["detection"],
                         {"enabled": False, "pending": False, "error": None})
        self.telemetry.queue_detector({"mac": DETECTOR, "enabled": True})
        self.now += 8
        self.send("GAS_HUB 1")
        self.assertEqual(self.snapshot()["devices"][0]["detection"],
                         {"enabled": None, "pending": False, "error": "No confirmation from the detector."})
        self.assertIsNone(self.telemetry.next_command())


if __name__ == "__main__":
    unittest.main()
