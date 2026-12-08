"""Drive the real Dashboard HTTP server through the simulated ESP32 hub's serial pipe."""

import json
import os
from pathlib import Path
import queue
import select
import subprocess
import sys
import threading
import time
from types import ModuleType
import urllib.request
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from Dashboard import server


DETECTOR = "02:00:00:00:00:01"
MOTOR = "02:00:00:00:00:02"


class SerialException(OSError):
    pass


def serial_adapter(process):
    """Expose the simulator's UART stdin/stdout over pyserial's small interface."""
    module = ModuleType("serial")
    module.SerialException = SerialException

    class Serial:
        def __init__(self, *, port, baudrate, timeout, write_timeout):
            assert port is None and baudrate == 115200
            self.timeout = timeout
            self.buffer = bytearray()

        def __enter__(self):
            assert self.port == "SIM_HUB" and not self.dtr and not self.rts
            return self

        def __exit__(self, *_):
            return False

        def read_until(self, size):
            deadline = time.monotonic() + self.timeout
            while len(self.buffer) < size and b"\n" not in self.buffer:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not select.select([process.stdout], [], [], remaining)[0]:
                    break
                chunk = os.read(process.stdout.fileno(), 4096)
                if not chunk:
                    raise SerialException("Simulator UART closed")
                self.buffer.extend(chunk)
            newline = self.buffer.find(b"\n", 0, size)
            length = newline + 1 if newline >= 0 else min(size, len(self.buffer))
            chunk = bytes(self.buffer[:length])
            del self.buffer[:length]
            return chunk

        def write(self, command):
            try:
                process.stdin.write(command)
                process.stdin.flush()
            except BrokenPipeError as error:
                raise SerialException("Simulator UART closed") from error
            return len(command)

    module.Serial = Serial
    return module


def run(binary):
    controls_read, controls_write = os.pipe()
    process = subprocess.Popen([binary, str(controls_read)], stdin=subprocess.PIPE,
                               stdout=subprocess.PIPE, pass_fds=(controls_read,))
    os.close(controls_read)
    endpoints = queue.Queue()
    base_server = server.ThreadingHTTPServer

    class BoundServer(base_server):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            endpoints.put(self)

    def action(command):
        os.write(controls_write, command.encode("ascii"))

    def get(path):
        with urllib.request.urlopen(base_url + path, timeout=2) as response:
            return response.read()

    def status():
        return json.loads(get("/api/status"))

    def wait_for(description, check):
        end = time.monotonic() + 7
        snapshot = status()
        while not check(snapshot):
            if process.poll() is not None or time.monotonic() >= end:
                raise AssertionError(f"{description} did not occur: {snapshot}")
            time.sleep(0.04)
            snapshot = status()
        print(f"Passed: {description}", flush=True)

    def post(path, payload):
        request = urllib.request.Request(base_url + path, data=json.dumps(payload).encode(),
                                         headers={"Content-Type": "application/json", "Origin": base_url})
        with urllib.request.urlopen(request, timeout=2) as response:
            assert response.status == 202 and json.load(response)["request"]

    def assign(sensor):
        post("/api/routes", {"mac": MOTOR, "output": 0, "sensor": sensor})

    with patch.dict(sys.modules, {"serial": serial_adapter(process)}), \
         patch.object(server, "ThreadingHTTPServer", BoundServer), \
         patch.object(sys, "argv", ["dashboard", "--port", "SIM_HUB", "--http-port", "0"]):
        thread = threading.Thread(target=server.main, daemon=True)
        thread.start()
        endpoint = None
        try:
            endpoint = endpoints.get(timeout=5)
            base_url = f"http://127.0.0.1:{endpoint.server_port}"
            assert not status()["hub"]["connected"]
            assert b"Valve routing" in get("/")
            action("H")
            wait_for("late hub sees detector and both running valve outputs", lambda state:
                     state["hub"]["connected"] and len(state["devices"]) == 2
                     and all(device["online"] for device in state["devices"])
                     and len(state["motors"]) == 2 and all(motor["route_known"] for motor in state["motors"])
                     and all(sensor["assignable"] for sensor in state["sensors"]))

            assign(None)
            wait_for("dashboard Monitor only command crosses hub radio and is acknowledged", lambda state:
                     state["motors"][0]["sensor"] is None and not state["motors"][0]["route_pending"])
            action("G")
            wait_for("1200-count alarm leaves the unassigned valve in manual control", lambda state:
                     state["sensors"][0]["state"] == "Gas alarm"
                     and state["sensors"][0]["readout"] == 1200
                     and state["motors"][0]["detail"] == "Monitor only"
                     and state["motors"][0]["state"] == "Ready")

            assign({"mac": DETECTOR, "channel": 1})
            wait_for("assigning the active detector stops only its selected valve", lambda state:
                     state["motors"][0]["sensor"] == [DETECTOR, 1]
                     and not state["motors"][0]["route_pending"]
                     and state["motors"][0]["detail"] == "Stopped by sensor"
                     and state["motors"][0]["pulse_us"] < state["motors"][1]["pulse_us"]
                     and state["motors"][1]["state"] == "Ready")
            assign(None)
            wait_for("latched stop rejects a dashboard disconnection", lambda state:
                     not state["motors"][0]["route_pending"]
                     and state["motors"][0]["sensor"] == [DETECTOR, 1]
                     and bool((state["motors"][0]["route_feedback"] or {}).get("error")))

            action("gA")
            wait_for("detector permits reset after the 900-count clear window", lambda state:
                     state["sensors"][0]["state"] == "Reset ready" and state["motors"][0]["state"] == "Stopped")
            action("A")
            wait_for("detector reset releases the valve", lambda state:
                     state["sensors"][0]["state"] == "Ready" and state["motors"][0]["state"] == "Ready")

            action("S")
            wait_for("detector timeout is reported and the assigned valve waits safely", lambda state:
                     not state["sensors"][0]["online"] and state["motors"][0]["detail"] == "Waiting for detector")
            action("sM")
            wait_for("detector reconnect and independent valve timeout", lambda state:
                     state["sensors"][0]["online"] and not state["motors"][0]["online"])
            action("m")
            wait_for("valve rejoins with its saved assignment", lambda state:
                     all(device["online"] for device in state["devices"])
                     and state["motors"][0]["sensor"] == [DETECTOR, 1] and state["motors"][0]["state"] == "Ready")

            action("G")
            wait_for("gas alarm is active before pausing", lambda state:
                     state["sensors"][0]["triggered"] and state["motors"][0]["state"] == "Stopped"
                     and state["motors"][1]["state"] == "Ready")
            post("/api/detectors", {"mac": DETECTOR, "enabled": False})
            wait_for("pause confirms, retains the alarm, hides both readings, and stops both assigned outputs",
                     lambda state: state["devices"][0]["detection"] == {"enabled": False, "pending": False, "error": None}
                     and state["sensors"][0]["triggered"]
                     and all(sensor["state"] == "Paused" and sensor["readout"] is None for sensor in state["sensors"])
                     and all(motor["state"] == "Stopped" for motor in state["motors"]))
            action("xg")
            post("/api/detectors", {"mac": DETECTOR, "enabled": True})
            wait_for("resume warms up with both outgoing stops still active", lambda state:
                     state["devices"][0]["detection"] == {"enabled": True, "pending": False, "error": None}
                     and all(sensor["state"] == "Warming up" and sensor["readout"] is None for sensor in state["sensors"])
                     and all(motor["state"] == "Stopped" for motor in state["motors"]))
            action("y")
            wait_for("fresh samples release only the valve without a latched alarm", lambda state:
                     state["sensors"][0]["state"] == "Gas alarm" and state["motors"][0]["state"] == "Stopped"
                     and state["sensors"][1]["state"] == "Ready" and state["motors"][1]["state"] == "Ready")
        finally:
            if endpoint is not None:
                endpoint.shutdown()
                thread.join(timeout=3)
            os.close(controls_write)
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=3)
            process.stdin.close()
            process.stdout.close()


if __name__ == "__main__":
    run(sys.argv[1])
