"""Serve the local sensor dashboard and read telemetry from a USB ESP32 hub."""

from __future__ import annotations

import argparse
import json
import re
import secrets
import threading
import time
import webbrowser
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SENSOR_TIMEOUT = 5
MOTOR_TIMEOUT = 5
HUB_TIMEOUT = 4
MOTOR_DETAILS = (None, "PWM driver unavailable", "Accepting encoder input", "Returning to zero",
                 "Stopped by sensor", "Local stop active", "Waiting for detector", "Monitor only",
                 "Routing storage fault")
DEVICE_KINDS = {"S": "Detector", "M": "Valve controller"}
MAC = re.compile(r"(?:[0-9a-f]{2}:){5}[0-9a-f]{2}", re.IGNORECASE)
PHASES = ("Warming up", "Ready", "Test alarm", "Gas alarm",
          "Acknowledged", "Reset ready", "Fault")
MODELS = ("MQ-2", "MQ-5")
SERVO_STATES = ("Unassigned", "Waiting for receipt", "Online", "Offline")
NO_MAC = "00:00:00:00:00:00"
ROUTE_TIMEOUT = 7
ROUTE_RESULTS = ("", "Assignment saved", "Valve has an active stop. Clear it at the detector first.",
                 "The controller could not save the assignment.", "The controller does not own this output.")


@dataclass(frozen=True)
class SensorReport:
    phase: int
    reading: int
    triggered: bool
    seen: float
    board_phase: int
    servo_mac: str | None = None
    servo_output: int | None = None
    servo_state: int | None = None


@dataclass(frozen=True)
class MotorReport:
    driver_ready: bool
    stopped: bool
    detector_online: bool
    pulse_us: int
    seen: float
    detail: int = 0


@dataclass(frozen=True)
class DeviceReport:
    online: bool
    seen: float


@dataclass
class RouteRequest:
    sensor: tuple[str, int] | None
    request_id: int
    expires: float
    retry_at: float


@dataclass(frozen=True)
class DetectorReport:
    enabled: bool
    alarm_channels: int
    seen: float


@dataclass
class DetectorRequest:
    enabled: bool
    request_id: int
    expires: float
    retry_at: float


class Telemetry:
    def __init__(self, labels):
        self.labels = labels
        self.lock = threading.Lock()
        self.hub_seen = None
        self.boards = {}
        self.motors = {}
        self.devices = {}
        self.routes = {}
        self.routing_sensors = {}
        self.pending = {}
        self.route_feedback = {}
        self.detectors = {}
        self.detector_pending = {}
        self.detector_feedback = {}
        self.serial_error = None

    def receive(self, line):
        fields = line.split()
        if fields == ["GAS_HUB", "1"]:
            with self.lock:
                self.hub_seen = time.monotonic()
                self.serial_error = None
            return
        if len(fields) == 8 and fields[0] == "GAS_CHANNEL":
            self.receive_channel(fields)
            return
        if len(fields) in (5, 6) and fields[0] == "GAS_MOTOR":
            self.receive_motor(fields)
            return
        if (len(fields) == 4 and fields[0] == "GAS_DEVICE" and fields[1] in DEVICE_KINDS
                and MAC.fullmatch(fields[2]) and fields[3] in ("0", "1")):
            with self.lock:
                self.devices[fields[1], fields[2].lower()] = DeviceReport(fields[3] == "1", time.monotonic())
            return
        if len(fields) == 7 and fields[0] == "GAS_ROUTE":
            self.receive_route(fields)
            return
        if len(fields) == 5 and fields[0] == "GAS_DETECTOR":
            self.receive_detector(fields)
            return
        if (len(fields) == 3 and fields[0] == "GAS_ROUTE_SENSOR" and MAC.fullmatch(fields[1])
                and fields[2] in ("1", "2")):
            with self.lock:
                self.routing_sensors[fields[1].lower(), int(fields[2])] = time.monotonic()
            return
        if len(fields) != 6 or fields[0] != "GAS_SENSOR" or not MAC.fullmatch(fields[1]):
            return
        try:
            phase, triggers, mq2, mq5 = map(int, fields[2:])
        except ValueError:
            return
        if not (0 <= phase < len(PHASES) and 0 <= triggers <= 3
                and -1 <= mq2 <= 4095 and -1 <= mq5 <= 4095):
            return
        seen = time.monotonic()
        reports = {}
        for channel, reading in enumerate((mq2, mq5)):
            triggered = bool(triggers & (1 << channel))
            channel_phase = phase if phase in (0, 1, 2, 6) or triggered else 1
            reports[channel] = SensorReport(channel_phase, reading, triggered, seen, phase)
        with self.lock:
            self.boards[fields[1].lower()] = reports

    def receive_channel(self, fields):
        _, mac, channel, phase, reading, servo_mac, output, servo_state = fields
        if not MAC.fullmatch(mac) or not MAC.fullmatch(servo_mac):
            return
        try:
            channel, phase, reading, output, servo_state = map(
                int, (channel, phase, reading, output, servo_state)
            )
        except ValueError:
            return
        if not (1 <= channel <= len(MODELS) and 0 <= phase < len(PHASES)
                and -1 <= reading <= 4095 and 0 <= output < 16
                and 0 <= servo_state < len(SERVO_STATES)):
            return
        assigned = servo_mac != "00:00:00:00:00:00"
        if assigned != (servo_state != 0):
            return
        report = SensorReport(
            phase, reading, phase in (3, 4, 5), time.monotonic(), phase,
            servo_mac.lower() if assigned else None, output if assigned else None, servo_state
        )
        with self.lock:
            self.boards.setdefault(mac.lower(), {})[channel - 1] = report

    def receive_motor(self, fields):
        _, mac, output, flags, pulse, *state = fields
        if not MAC.fullmatch(mac):
            return
        try:
            output, flags, pulse, detail = map(int, (output, flags, pulse, state[0] if state else 0))
        except ValueError:
            return
        if not (0 <= output < 16 and 0 <= flags <= 7 and 0 <= pulse < 20000
                and 0 <= detail < len(MOTOR_DETAILS)):
            return
        driver_ready = bool(flags & 1)
        if driver_ready != bool(pulse):
            return
        report = MotorReport(driver_ready, bool(flags & 2), bool(flags & 4), pulse, time.monotonic(), detail)
        with self.lock:
            self.motors[mac.lower(), output] = report

    def receive_route(self, fields):
        _, mac, output, sensor, channel, result, request_id = fields
        if not MAC.fullmatch(mac) or not MAC.fullmatch(sensor):
            return
        try:
            output, channel, result, request_id = map(int, (output, channel, result, request_id))
        except ValueError:
            return
        if not (0 <= output < 16 and 0 <= channel <= 2 and 0 <= result < len(ROUTE_RESULTS)
                and 0 <= request_id <= 0xffffffff and ((result == 0) == (request_id == 0))):
            return
        if sensor == NO_MAC and channel:
            return
        key = mac.lower(), output
        selected = None if sensor == NO_MAC else (sensor.lower(), channel)
        with self.lock:
            self.routes[key] = selected
            pending = self.pending.get(key)
            if pending and request_id == pending.request_id:
                del self.pending[key]
                self.route_feedback[key] = {"message": ROUTE_RESULTS[result], "error": result != 1}

    def expire_requests(self, now):
        for key, request in list(self.pending.items()):
            if now >= request.expires:
                del self.pending[key]
                self.route_feedback[key] = {"message": "No confirmation from the valve.", "error": True}
        for mac, request in list(self.detector_pending.items()):
            if now >= request.expires:
                del self.detector_pending[mac]
                self.detector_feedback[mac] = "No confirmation from the detector."

    def receive_detector(self, fields):
        _, mac, enabled, alarms, request_id = fields
        if not MAC.fullmatch(mac) or enabled not in ("0", "1") or alarms not in ("0", "1", "2", "3"):
            return
        try:
            request_id = int(request_id)
        except ValueError:
            return
        if not 0 <= request_id <= 0xffffffff:
            return
        mac = mac.lower()
        enabled = enabled == "1"
        with self.lock:
            self.detectors[mac] = DetectorReport(enabled, int(alarms), time.monotonic())
            pending = self.detector_pending.get(mac)
            if pending and request_id == pending.request_id and enabled == pending.enabled:
                del self.detector_pending[mac]

    def queue_detector(self, payload):
        if not isinstance(payload, dict):
            raise ValueError("Expected a detector and a detection setting.")
        mac, enabled = payload.get("mac"), payload.get("enabled")
        if not isinstance(mac, str) or not MAC.fullmatch(mac) or type(enabled) is not bool:
            raise ValueError("Invalid detector or detection setting.")
        mac = mac.lower()
        with self.lock:
            now = time.monotonic()
            self.expire_requests(now)
            report = self.detectors.get(mac)
            if (not report or now - report.seen >= SENSOR_TIMEOUT
                    or not self.device_online(now, "S", mac, True)
                    or self.hub_seen is None or now - self.hub_seen >= HUB_TIMEOUT):
                raise RuntimeError("Detector control is unavailable.")
            if mac in self.detector_pending:
                raise RuntimeError("A change is already waiting for confirmation.")
            request_id = secrets.randbelow(0xffffffff) + 1
            self.detector_pending[mac] = DetectorRequest(enabled, request_id, now + ROUTE_TIMEOUT, now)
            self.detector_feedback.pop(mac, None)
            return request_id

    def queue_route(self, payload):
        if not isinstance(payload, dict) or "sensor" not in payload:
            raise ValueError("Expected a valve and a sensor selection.")
        mac, output = payload.get("mac"), payload.get("output")
        selected = payload.get("sensor")
        if not isinstance(mac, str) or not MAC.fullmatch(mac) or type(output) is not int or not 0 <= output < 16:
            raise ValueError("Invalid valve output.")
        if selected is not None:
            if not isinstance(selected, dict):
                raise ValueError("Invalid sensor selection.")
            sensor, channel = selected.get("mac"), selected.get("channel")
            if (not isinstance(sensor, str) or not MAC.fullmatch(sensor) or sensor == NO_MAC
                    or type(channel) is not int or channel not in (1, 2)):
                raise ValueError("Invalid sensor selection.")
            selected = sensor.lower(), channel
        key = mac.lower(), output
        with self.lock:
            now = time.monotonic()
            self.expire_requests(now)
            motor = self.motors.get(key)
            if (not motor or not motor.driver_ready or now - motor.seen >= MOTOR_TIMEOUT
                    or not self.device_online(now, "M", key[0], True)
                    or self.hub_seen is None or now - self.hub_seen >= HUB_TIMEOUT or key not in self.routes):
                raise RuntimeError("The valve controller is unavailable.")
            if selected is not None:
                report = self.boards.get(selected[0], {}).get(selected[1] - 1)
                capability_seen = self.routing_sensors.get(selected, float("-inf"))
                if (not report or now - report.seen >= SENSOR_TIMEOUT
                        or not self.device_online(now, "S", selected[0], True)
                        or now - capability_seen >= SENSOR_TIMEOUT):
                    raise RuntimeError("The selected sensor is unavailable.")
            if key in self.pending:
                raise RuntimeError("A change is already waiting for confirmation.")
            request_id = secrets.randbelow(0xffffffff) + 1
            self.pending[key] = RouteRequest(selected, request_id, now + ROUTE_TIMEOUT, now)
            self.route_feedback.pop(key, None)
            return request_id

    def next_command(self):
        with self.lock:
            now = time.monotonic()
            self.expire_requests(now)
            if self.hub_seen is None or now - self.hub_seen >= HUB_TIMEOUT:
                return None
            for mac, request in self.detector_pending.items():
                if now >= request.retry_at:
                    request.retry_at = now + 1
                    return f"DETECTOR {mac.replace(':', '')} {int(request.enabled)} {request.request_id}\n".encode("ascii")
            for (mac, output), request in self.pending.items():
                if now >= request.retry_at:
                    request.retry_at = now + 1
                    sensor, channel = request.sensor or (NO_MAC, 0)
                    return (f"ASSIGN {mac.replace(':', '')} {output} {sensor.replace(':', '')} "
                            f"{channel} {request.request_id}\n").encode("ascii")
        return None

    def device_online(self, now, kind, mac, fallback=False):
        report = self.devices.get((kind, mac))
        return report.online if report and now - report.seen < HUB_TIMEOUT else fallback

    def snapshot(self, port):
        with self.lock:
            now = time.monotonic()
            self.expire_requests(now)
            connected = self.hub_seen is not None and now - self.hub_seen < HUB_TIMEOUT
            device_keys = self.devices.keys() | {("S", mac) for mac in self.boards.keys() | self.detectors.keys()} | {
                ("M", mac) for mac, _ in self.motors
            }
            device_activity = {("S", mac): any(now - report.seen < SENSOR_TIMEOUT for report in rows.values())
                               for mac, rows in self.boards.items()}
            for (mac, _), report in self.motors.items():
                key = "M", mac
                device_activity[key] = device_activity.get(key, False) or now - report.seen < MOTOR_TIMEOUT
            devices = []
            for kind, mac in sorted(device_keys, key=lambda key: (key[0] != "S", key[1])):
                detector = self.detectors.get(mac) if kind == "S" else None
                current = detector is not None and now - detector.seen < SENSOR_TIMEOUT
                online = connected and self.device_online(now, kind, mac, current or device_activity.get((kind, mac), False))
                devices.append({"mac": mac, "kind": DEVICE_KINDS[kind], "label": self.labels.get(mac, mac),
                                "online": online, "detection": None if detector is None else {
                                    "enabled": detector.enabled if current and online else None,
                                    "pending": mac in self.detector_pending,
                                    "error": self.detector_feedback.get(mac),
                                }})
            sensors = []
            for mac in sorted(self.boards.keys() | self.labels.keys()):
                reports = self.boards.get(mac, {})
                detector = self.detectors.get(mac)
                if detector and now - detector.seen >= SENSOR_TIMEOUT:
                    detector = None
                for channel, model in enumerate(MODELS):
                    report = reports.get(channel)
                    board_state = PHASES[report.board_phase] if report else "Awaiting report"
                    state = "Awaiting report"
                    reading = age = None
                    online = False
                    servo = None
                    if report:
                        age = int(now - report.seen)
                        online = connected and now - report.seen < SENSOR_TIMEOUT and self.device_online(now, "S", mac, True)
                        state = PHASES[report.phase] if online else "Offline"
                        if online and report.reading >= 0 and report.phase != 6:
                            reading = report.reading
                        if report.servo_state is not None:
                            servo_state = SERVO_STATES[report.servo_state]
                            if report.servo_mac and not online:
                                servo_state = "Status unavailable"
                            elif report.servo_state == 2 and report.phase >= 2:
                                servo_state = "Stop applied"
                            servo = {"mac": report.servo_mac, "output": report.servo_output,
                                     "state": servo_state}
                    if online and detector and not detector.enabled:
                        board_state = state = "Paused"
                        reading = None
                    triggered = bool(report and report.triggered)
                    if detector:
                        triggered |= bool(detector.alarm_channels & (1 << channel))
                    sensors.append({
                        "id": f"{mac}/{model}", "board": self.labels.get(mac, mac),
                        "mac": mac, "model": model, "channel": channel + 1,
                        "assignable": online and now - self.routing_sensors.get((mac, channel + 1), float("-inf"))
                                      < SENSOR_TIMEOUT,
                        "state": state, "board_state": board_state,
                        "readout": reading, "age": age, "online": online,
                        "triggered": online and triggered,
                        "servo": servo,
                    })
            motors = []
            for (mac, output), report in sorted(self.motors.items()):
                key = mac, output
                elapsed = now - report.seen
                online = connected and elapsed < MOTOR_TIMEOUT and self.device_online(now, "M", mac, True)
                if not online:
                    state = "Offline"
                elif not report.driver_ready:
                    state = "Driver unavailable"
                elif report.detail == 3:
                    state = MOTOR_DETAILS[report.detail]
                else:
                    state = "Stopped" if report.stopped else "Ready"
                motors.append({
                    "mac": mac, "output": output, "state": state, "online": online,
                    "pulse_us": report.pulse_us if online and report.driver_ready else None,
                    "detector_online": report.detector_online if online and report.driver_ready else None,
                    "age": int(elapsed),
                    "detail": MOTOR_DETAILS[report.detail] if online else None,
                    "route_known": key in self.routes,
                    "sensor": self.routes.get(key),
                    "route_pending": key in self.pending,
                    "route_feedback": self.route_feedback.get(key),
                })
            return {"hub": {"connected": connected, "port": port, "error": self.serial_error},
                    "devices": devices, "sensors": sensors, "motors": motors}


def read_hub(telemetry, port):
    import serial

    while True:
        try:
            connection = serial.Serial(port=None, baudrate=115200, timeout=0.15, write_timeout=1)
            connection.port = port
            connection.dtr = connection.rts = False
            with connection:
                with telemetry.lock:
                    telemetry.serial_error = None
                buffer = bytearray()
                overflow = False
                while True:
                    command = telemetry.next_command()
                    if command:
                        connection.write(command)
                    chunk = connection.read_until(size=128)
                    buffer.extend(chunk)
                    overflow |= len(buffer) >= 256
                    if chunk.endswith(b"\n"):
                        if not overflow:
                            telemetry.receive(buffer.decode("ascii", errors="replace").strip())
                        buffer.clear()
                        overflow = False
                    elif overflow:
                        buffer.clear()
        except serial.SerialException as error:
            with telemetry.lock:
                telemetry.serial_error = str(error)
                telemetry.hub_seen = None
            time.sleep(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB serial port of the hub, such as COM8")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--open-browser", action="store_true", help="Open the dashboard in your browser")
    parser.add_argument("--labels", type=Path, help="JSON object mapping board MACs to display names")
    args = parser.parse_args()
    labels = {}
    if args.labels:
        supplied = json.loads(args.labels.read_text(encoding="utf-8"))
        if not isinstance(supplied, dict) or any(
            not MAC.fullmatch(mac) or not isinstance(name, str) or not name.strip()
            for mac, name in supplied.items()
        ):
            parser.error("--labels must contain MAC addresses mapped to nonempty names")
        labels = {mac.lower(): name.strip() for mac, name in supplied.items()}
    telemetry = Telemetry(labels)
    if args.port:
        try:
            import serial
        except ImportError:
            parser.error("USB mode needs pyserial. See Dashboard/README.md.")

    class DashboardHandler(BaseHTTPRequestHandler):
        def send_json(self, code, data):
            content = json.dumps(data).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def do_POST(self):
            handlers = {"/api/routes": telemetry.queue_route, "/api/detectors": telemetry.queue_detector}
            handler = handlers.get(self.path)
            if handler is None:
                self.send_error(404)
                return
            port = self.server.server_port
            origins = {f"http://localhost:{port}", f"http://127.0.0.1:{port}"}
            if self.headers.get("Origin") not in origins or self.headers.get_content_type() != "application/json":
                self.send_json(403, {"error": "Submit changes from the local dashboard."})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 2048:
                    raise ValueError("Invalid request size.")
                payload = json.loads(self.rfile.read(length))
                request_id = handler(payload)
            except (ValueError, UnicodeError) as error:
                self.send_json(400, {"error": str(error)})
                return
            except RuntimeError as error:
                self.send_json(409, {"error": str(error)})
                return
            self.send_json(202, {"request": request_id})

        def do_GET(self):
            if self.path == "/api/status":
                content = json.dumps(telemetry.snapshot(args.port)).encode("utf-8")
                content_type = "application/json"
            elif self.path == "/":
                content = (ROOT / "index.html").read_bytes()
                content_type = "text/html; charset=utf-8"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def log_message(self, *_):
            pass

    with ThreadingHTTPServer(("127.0.0.1", args.http_port), DashboardHandler) as server:
        if args.port:
            threading.Thread(target=read_hub, args=(telemetry, args.port), daemon=True).start()
        url = f"http://localhost:{server.server_port}"
        print(f"Dashboard listening at {url}", flush=True)
        if args.open_browser:
            threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
