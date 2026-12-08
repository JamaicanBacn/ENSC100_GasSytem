# Local gas sensor dashboard

Detector ESP32s use ESP-NOW channel 1 to send stop commands to assigned servo
controllers. The detector and motor controller broadcast separate telemetry.
You can plug the servo ESP32 into the computer as the USB bridge, or use a
dedicated ESP32 hub. The bridge forwards reports to Python at 115200 baud and
the browser reads the local server about once per second.

## Start the dashboard

Once the boards are flashed and powered, run this from the repository root
in Git Bash or WSL. The hub firmware starts automatically when it has power.
The command opens its USB serial port and starts the website together.

```bash
bash ./start-dashboard.sh
```

The Windows default is COM8. On Linux the default is `/dev/ttyUSB0`.
Set `--port` for a different port or `--no-browser` to skip opening the browser.
You can also start it from PowerShell or double-click `Start-Dashboard.cmd`.

To build and flash the dedicated hub and then launch the dashboard in one
command, pass its station MAC. The launcher checks the MAC before writing.

```bash
bash ./start-dashboard.sh --flash-hub 48:af:f3:71:8e:00
```

```powershell
.\Start-Dashboard.cmd
```

In PowerShell, `bash` may be missing from PATH even when Git Bash is installed.
From the repository root, call the executable directly to start the website or
run the simulation:

```powershell
& 'C:\Program Files\Git\bin\bash.exe' './start-dashboard.sh'
& 'C:\Program Files\Git\bin\bash.exe' './start-dashboard.sh' --test
```

From another directory, replace `./start-dashboard.sh` with the full path to
the launcher in the repository.

The launcher reads COM8 and opens [localhost:8081](http://localhost:8081)
in your default browser. Keep its terminal open for live updates. Press
Ctrl+C to stop the server. Close any serial monitor using the hub's COM port
before launching.

If your hub uses a different COM port, pass it explicitly:

```powershell
.\Start-Dashboard.cmd --port COM12 --http-port 8081 --open-browser
```

To preview without opening a COM port, run
`.\Start-Dashboard.cmd --http-port 8081 --open-browser`.

The launcher prefers PlatformIO's local Python installation and falls back to
system Python. The selected installation needs `pyserial` for live USB data.
PlatformIO Python on this PC already includes it.

## Set up the boards

Use [the detector and servo pairing instructions](../GasSensor/README.md#build-and-pair)
to configure and upload `GasSensor` and `Code`. If the servo controller is
connected to USB, point the dashboard at its COM port. For a separate USB hub,
flash `SensorHub` to that board:

```text
pio run -d SensorHub -t upload --upload-port COM8
```

Use each board's actual port when uploading. The hub receives broadcasts, so
it needs no peer configuration. With the firmware and tools installed, the
boards and dashboard work offline.

## Read the dashboard

The **Device connections** section shows which detector and valve ESP32s the
hub is hearing. They become online on their next wireless report, even if
they were powered before the hub. They become offline after about five
seconds without a report. This measures the radio link to the hub.

Each **Sensors** row belongs to one detector station MAC and one MQ channel.

The ADC column shows raw bench counts. A row goes offline after five seconds
without a report. A missing USB hub heartbeat also marks previous readings
offline. The servo link has its own status, so a sensor can report live
readings while its servo link is offline.

The **Motors** table shows each output's own heartbeat, PWM driver availability,
stop reason, detector link, and commanded PWM pulse. The PWM command is a
setpoint. Physical travel requires separate position feedback.

## Pause or resume a bench detector

Update `GasSensor` and the firmware on the USB bridge. The detector uses
`ROUTING_HUB_MAC` from the local pairing header to accept commands from its
configured bridge. In **Device connections**, select **Pause detection** for
the detector board. A confirmed pause drives both MQ heater controls low,
stops ADC sampling, and sends a stop command to valves assigned to that
detector. The detector ESP32 stays powered to report status and receive commands.
An existing gas alarm stays latched. The dashboard reports any lack of confirmation.

Select **Resume detection** to restart the heaters and the 20-second firmware
warm-up. Assigned valves remain stopped until the detector has fresh readings
and any latched alarm has been cleared. A detector reboot starts detection
in warm-up mode. Use this control on the bench prototype with an unloaded servo.

Press the servo encoder's GPIO27 push button to acknowledge alarms on
firmware-default routes. This can silence the buzzer for up to 30 seconds while
the valve remains stopped. For routes saved through the dashboard, use GPIO27
on the detector itself.

## Assign sensors to valves

Update the detector, controller, and USB hub firmware before changing routes.
The USB bridge needs a USB data cable. Remote boards can be independently
powered and use ESP-NOW on channel 1. When using a dedicated hub or a remote
motor controller, set `ROUTING_HUB_MAC` in that motor controller's
`Code/components/wireless_stop/network_peers.local.h` to the USB hub's station
MAC. The default uses `SERVO_MAC` for a servo acting as the USB bridge.

Under **Valve routing**, choose a reporting sensor channel or **Monitor only**
for each valve, then select **Apply assignment**. The dashboard shows the
controller's confirmation before treating the selection as active. The
controller stores its assignment and listens directly to the selected
detector. The hub can be unplugged after the assignment is confirmed.

Monitor only keeps sensor readings and audible alarms active, with manual valve
control. A routing change cannot clear a latched stop. For a dashboard-assigned
sensor, acknowledge and reset an alarm at its detector using GPIO27. A valve
with a dashboard assignment commands its stop position while it waits for the
selected detector or if that detector stops reporting. Use this dashboard with
the bench prototype and an unloaded valve or servo.

To label detector boards, save a JSON object like this as
`Dashboard/labels.json` and start the launcher with `--labels Dashboard/labels.json`:

```json
{
  "02:00:00:00:00:01": "Detector A",
  "02:00:00:00:00:02": "Detector B"
}
```

## Test without hardware

Run the full hub integration simulation from the launcher. On Windows it uses
WSL, with a C compiler and Python 3 in the Linux distribution.

```bash
bash ./start-dashboard.sh --test
```

This runs the detector, valve controller, and hub firmware with simulated
hardware and connects the dashboard server to the hub’s simulated serial
port. It checks late startup, website assignments, the 1,200-count trip and
900-count reset window, latched stops, device reconnects, and detector pause and resume.

Run these from the repository root in a Bash environment with a C compiler
and Python 3. The firmware simulator exercises the direct detector-to-valve
stop, late hub startup, lost reports, and rejoining devices. The Python tests
check how the dashboard displays those reports and each motor's state.

```bash
bash tests/run_network_sim.sh
python3 -m unittest discover -s tests -p test_dashboard.py
```
