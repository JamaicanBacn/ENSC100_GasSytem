# MQ-2 and MQ-5 detector bench firmware

This ESP32 project works with the [servo controller](../Code/README.md).
Bench-test with simulated readings or the test button and an unloaded servo.
The MQ thresholds are uncalibrated ADC counts and the servo setpoint is a
command. Use rated equipment for gas detection and shutoff.

## Detector wiring

| Signal | ESP32 pin |
|---|---|
| MQ-2 heater switch control, active high | GPIO16 |
| MQ-5 heater switch control, active high | GPIO17 |
| MQ-2 analog output, through the divider | GPIO34 |
| MQ-5 analog output, through the divider | GPIO35 |
| Alert LED | GPIO2 |
| Alert buzzer | GPIO4 |
| **Test and acknowledge button** | **GPIO27 (D27) to GND** |

Use a normally open momentary switch. The firmware enables the GPIO27
internal pull-up and debounces presses. Power the heaters from their rated
supply through the existing switches, with common ground to the ESP32.
Keep the divided analog outputs within the ESP32's ADC input range.

## Build and pair

In VS Code, check out `esp32-networking-test` and open the repository's
`GasSensor` folder with **File → Open Folder**. PlatformIO uses the
`esp32dev` environment in `GasSensor/platformio.ini`. In the PlatformIO
sidebar, choose **Project Tasks → esp32dev → General → Build** or **Upload**.
Keep the sibling `Code` folder in the checkout for the shared radio and
button components.

1. Build and upload `GasSensor` to the detector and `Code` to the servo board.
   Choose the connected board's port for each upload. For example, from the repository root:

   ```text
   pio run -d GasSensor -t upload --upload-port COM9
   pio run -d Code -t upload --upload-port COM8
   ```

2. Open each board's serial monitor at **115200** and reset with **EN**.
   Record the `Station MAC:` printed by each board.
3. Create or update `Code/components/wireless_stop/network_peers.local.h`.
   Enter the actual addresses recorded above. This example puts both servos on
   the same controller. MQ-2 is assigned to output 0 (GPIO5), and MQ-5
   is assigned to output 1 (GPIO19).

   ```c
   #pragma once
   #define DETECTOR_MAC   {0x24, 0x6F, 0x28, 0x12, 0x34, 0x56}
   #define MQ2_SERVO_MAC  {0x24, 0x6F, 0x28, 0xAB, 0xCD, 0xEF}
   #define MQ5_SERVO_MAC  MQ2_SERVO_MAC
   #define MQ2_SERVO_OUTPUT 0
   #define MQ5_SERVO_OUTPUT 1
   ```

   For separate controllers, set each servo MAC and output to match its board.
   Use `MQ2_DETECTOR_MAC` or `MQ5_DETECTOR_MAC` to override the detector
   address for an individual route. Omit a servo MAC to leave that channel
   reporting without a servo. Existing configurations that define only
   `DETECTOR_MAC` and `SERVO_MAC` still use one servo on output 1.
4. Rebuild and upload both projects with the same local header. If a build
   does not pick up a new local header, run PlatformIO **Clean** and build
   again. Use the servo controller's USB connection for the dashboard, or
   flash a separate USB board with [SensorHub](../Dashboard/README.md#set-up-the-boards).

The radio uses ESP-NOW unicast on channel 1 for servo control. The detector
and servo controller broadcast their own telemetry on the same channel.

At 115200 baud, check `Station MAC:` and `Route ... peer ... on channel 1`.
The controller logs `Detector link up` on receipt of a matching sensor status.
The detector logs `Servo link up` after the controller acknowledges it.

The detector's [standalone Arduino threshold sketch](thresholdtest/thresholdtest.ino)
prints raw sensor readings. Open that sketch by itself to use it for calibration.

## Alarm operation

- Both heaters start together. The detector waits 20 seconds
  before sampling either sensor. After the first averaged readings the
  detector can report ready or raise a new alarm. Each boot starts with the
  buzzer off and a fresh alarm state. Check the sensors' actual preheating and
  calibration requirements before interpreting their readings.
  The buzzer output is active high. If it sounds during the firmware warm-up,
  check the buzzer module polarity and the level on GPIO4 during reset.
- With the detector ready, press **D27** to start a bench test. Press again
  to clear it. In the two-route setup, consecutive test cycles alternate
  between MQ-2 and MQ-5.
- Each channel trips at 1200 raw counts or higher. Each measured alarm
  stops its assigned output and takes priority over that sensor's test.
  A momentary press on D27 acknowledges an active alarm and silences its
  buzzer. The buzzer sounds again if readings remain above the trip threshold
  after 30 seconds, if a channel trips again after reaching reset-ready, or if
  a new channel trips. Affected outputs stay stopped until reset.
- A channel offers reset after its own reading stays at 900 raw counts or lower
  for five seconds. Press again to clear that
  channel, then release D27. The next measured alarm triggers the buzzer again.
  The detector button services all active alarms on that detector.
  The servo encoder button services active alarms on firmware-default routes.
  Use the detector button for routes assigned through the dashboard.
- A stopped servo stays latched through radio link loss. The controller
  refreshes its link status on a matching packet. Each detector boot starts
  with fresh readings and a new packet session.

## Simulate the two-board link

From the repository root on Linux or WSL with Bash and a C compiler:

```sh
bash tests/run_network_sim.sh
```

The simulator runs legacy pairing and two separate routes through the actual
firmware loops with simulated Wi-Fi, GPIO, ADC, and NVS. It checks packet
filtering and retries, separate servo movement and acknowledgments,
independent reset, and lost links. Use an unloaded servo on each output to
verify the physical setup.
