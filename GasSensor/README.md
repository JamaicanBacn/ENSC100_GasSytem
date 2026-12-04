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
3. Create `Code/components/wireless_stop/network_peers.local.h`. Put the
   detector's address in `DETECTOR_MAC` and the servo's in `SERVO_MAC`.
   The following addresses are examples:

   ```c
   #define DETECTOR_MAC {0x24, 0x6F, 0x28, 0x12, 0x34, 0x56}
   #define SERVO_MAC    {0x24, 0x6F, 0x28, 0xAB, 0xCD, 0xEF}
   ```

4. Rebuild and upload both projects with the local header in place.
   Run PlatformIO **Clean** for each project after creating the header.
   The controller displays `MANUAL - NO LINK` until the configured detector
   connects, unless a stop is already latched. This bench link uses unencrypted
   ESP-NOW unicast on channel 1.

Both projects use the ESP-IDF components supplied by PlatformIO's
`espressif32` platform. The initial platform and toolchain download may
require internet access. Once flashed, the boards exchange ESP-NOW packets
directly over their built-in Wi-Fi radios. They require no router, hotspot,
SSID, or internet connection.

At 115200 baud, check `Station MAC:` and `Peer ... on channel 1` on both
boards. The peer on each board must match the other board's station MAC.
The servo logs `Detector link up` when it receives detector status. The
detector logs `Servo link up` when it receives a matching receipt.

The detector's [standalone Arduino threshold sketch](thresholdtest/thresholdtest.ino)
prints raw sensor readings. Open that sketch by itself to use it for calibration.

## Alarm operation

- Both heaters start together and remain powered. The detector waits 20 seconds
  before sampling either sensor. After the first averaged readings the
  detector can report ready or raise a new alarm. Each boot starts with the
  buzzer off and a fresh alarm state. Check the sensors' actual preheating and
  calibration requirements before interpreting their readings.
- With the detector ready, press **D27** to run a simulated alarm. The LED
  and buzzer turn on and the servo displays `TEST STOP`. Press the same button
  again or press the servo encoder to clear the test and return control at zero.
- A measured alarm starts if MQ-2 exceeds 1000 counts or MQ-5 exceeds 400
  counts. A measured alarm takes priority over a simulated test. Either button
  acknowledges it and silences the buzzer. The LED and servo stop remain active.
- A reset is offered once readings stay below 900 (MQ-2) and 350 (MQ-5)
  for five seconds. At `GAS RESET READY`, press either button again to clear
  the remote latch. An independent local stop on the servo remains latched.
- The detector retains a boot counter for packet ordering. Alarms begin from
  fresh readings each run. Unplugging the detector leaves the servo in manual
  control if that run has no stop. An active stop displays `STOP - NO LINK`
  after 3.5 seconds and stays latched until a ready message or a servo reboot.

## Simulate the two-board link

From the repository root on Linux or WSL with Bash and a C compiler:

```sh
bash tests/run_network_sim.sh
```

The simulator runs both firmware loops and their shared ESP-NOW transport
with simulated Wi-Fi, GPIO, ADC, and NVS. It checks MAC filtering, dropped and
duplicate packets, alarm acknowledgment and reset, detector reboot, and lost
heartbeats. Use the test button on the actual boards to verify RF and wiring.
