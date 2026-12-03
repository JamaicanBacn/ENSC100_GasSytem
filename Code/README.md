# Encoder / servo / LCD bench test

ESP32 ESP-IDF, PlatformIO. For an unloaded servo or disconnected dummy
mechanism only. Not a safety-rated appliance controller.

## Wiring

| Device | Terminal | ESP32 connection |
|---|---|---|
| Encoder | A / CLK | GPIO32 |
| Encoder | B / DT | GPIO33 |
| Encoder | SW | GPIO27 |
| Encoder | GND | GND |
| Encoder module | + | 3.3V |

Connect the Adafruit PCA9685 servo board as follows. With all six address
jumpers open, its 7-bit I²C address is `0x40`.

| PCA9685 terminal | Connection |
|---|---|
| SDA | ESP32 GPIO18 |
| SCL | ESP32 GPIO5 |
| OE (output enable) | GND to enable outputs |
| VCC | ESP32 3.3 V logic supply |
| GND | ESP32 and servo supply common ground |
| V+ | Separate regulated supply rated for the servo |
| Output labeled 1 | Servo plug, aligned with signal, V+, and GND |

The servo board labels its outputs 0–15. Plug the servo into the header
labeled **1**.

LCD assumes a standard HD44780-compatible 16x2 display with 16-pin header.
Check labels/datasheet before wiring; the header alone does not identify voltage.

| LCD pin | Name | Connection |
|---|---|---|
| 1 | VSS | GND |
| 2 | VDD | Rated LCD supply (typically 5V) |
| 3 | VO | Contrast potentiometer wiper |
| 4 | RS | GPIO19 |
| 5 | RW | GND (write-only) |
| 6 | E | GPIO21 |
| 7–10 | D0–D3 | Unconnected |
| 11 | D4 | GPIO22 |
| 12 | D5 | GPIO23 |
| 13 | D6 | GPIO25 |
| 14 | D7 | GPIO26 |
| 15 | A | Backlight supply through resistor if required |
| 16 | K | GND |

A contrast potentiometer connects across LCD supply and GND. A spare 1k pot
can be used for a bench test. Verify the backlight current rating and onboard
resistor before powering it. For 5V LCD logic, verify 3.3V input-high compatibility;
if not specified, use a 74HCT/74AHCT level shifter powered at 5V. RW must remain
grounded. Never connect 5V logic outputs to ESP32 GPIO. Common ground required.

## Behaviour

- Boot commands minimum PWM (544us). NVS remembers the last commanded detent and emergency latch.
  By default, the previous command is shown on the LCD, but is not automatically reapplied.
  Rotate the encoder to choose a new setting from zero. A stored stop remains latched.
- The BENCH_RESTORE_ON_BOOT flag in controller.c is disabled by default. Only for a physically
  disconnected, unloaded test servo, setting it to 1 restores the saved command at boot.
  Never enable this on an operating heating appliance.
- Default 20 detents per revolution, 4 edges per detent; adjust to match encoder.
- Encoder command is clamped to one logical revolution (0–360 degrees), not wrapped.
- LCD shows nominal servo command angle (0–180 degrees by default). This is not measured feedback. Serial logs report both angles.
- The PCA9685 starts at the minimum pulse after its oscillator initializes.
  The reported PWM pulse width is nominal and is rounded to a PCA9685 tick.
- First debounced button press latches emergency stop and commands 0.
- Rotation is discarded while stopped, even if the button is released.
- A separate button press clears the stop at zero, without restoring old heat.
- LCD displays nominal commanded servo angle, not temperature or verified shaft angle.
- If the encoder switch is held during initialization, start stopped.
- No independent shaft feedback, verified homing or hardware emergency stop.
  NVS saves the software latch across normal power cycles, but an interrupted or failed
  write may leave an earlier record. Loss of power may leave the physical shaft in place.
  The PCA9685 can keep generating the last PWM command while it is powered
  during an ESP32 reset or loss of I²C communication.
  Never rely on this as a real burner shutdown mechanism.
- The SG90 test pulse range is 544–2400us (Arduino Servo library defaults).
  These are not guaranteed safe endpoints for every clone. Test unloaded; if
  buzzing or binding occurs, disconnect power and narrow the pulse range.
  Start with the previously working 1000–2000us if uncertain, then widen
  endpoints in small increments. A standard SG90/MG996R cannot
  physically rotate 360 degrees without an appropriate transmission. Verify
  endpoints unloaded; do not force the servo against its mechanical stops.

## Position memory

NVS stores the commanded detent and stop state in one integer key, servo_state/command.
A changed command is committed to flash immediately; unchanged values are not rewritten.
If a commit fails, the firmware logs the error and retries once per second while NVS is
available. The most recent command can be lost if power is cut before the commit finishes.
A flash erase removes saved data. NVS initialization/read failures start in stop mode;
the firmware never automatically erases the partition. NVS includes wear leveling, but
flash endurance is finite. This is command memory, not actual shaft feedback.

## ESP-NOW receiver module

The receiver in `components/wireless_stop/esp_now_stop.c` is idle. The
controller uses the local button and the stop latch stored in NVS. This
firmware leaves the Wi-Fi radio off and requires only the controller board.

The receiver's current bench protocol uses Wi-Fi station mode on channel 1
and the broadcast address `FF:FF:FF:FF:FF:FF`. It expects four raw bytes.

| Switch state | Payload (hex) |
|---|---|
| Stop asserted | `45 53 01 01` |
| Switch released | `45 53 01 00` |

The module retains the last reported switch state and records any stop
assertion until it is polled. The controller currently has no packet-driven
stop or reset path.

This bench protocol uses unencrypted broadcasts and does not verify sender
identity or detect a missing sender. Keep the servo unloaded and disconnected
from any appliance or mechanism.

## Firmware layout

| Directory | Responsibility |
|---|---|
| `src/` | ESP32 entry point and controller loop |
| `components/servo_control/` | Encoder, stop button, PCA9685 servo PWM, and shared detent range |
| `components/display/` | Display updates and LCD driver |
| `components/position_storage/` | NVS storage for the commanded position and stop latch |
| `components/wireless_stop/` | ESP-NOW receiver reserved for the second board |

Each component declares its sources and dependencies in its own `CMakeLists.txt`.

## Build

From repository root:
```
pio run -d Code
pio run -d Code -t upload
pio device monitor -d Code
```
COM8 is retained; change upload_port if necessary.

## Diagnostics

The controller prints boot stages and one status line per second at 115200 baud.
The LCD runs in a separate task using a one-element FreeRTOS queue; no LCD
operation blocks the control loop. The LCD initialization message only means
that the write sequence was sent, since RW is tied to GND.

- SW should read 1 released, 0 pressed. A LOW at boot latches the stop.
  Release it, then press again to clear. If the button stays LOW, temporarily
  disconnect SW for an unloaded bench test; GPIO27's pull-up should read 1.
- Turn encoder: edges should increase; angle changes after valid quadrature
  detents. If edges are flat, inspect CLK/DT wiring and common ground.
- If PCA9685 writes fail, check SDA, SCL, VCC, ground, and the address jumpers.
- If PWM changes but the servo does not move, check V+ and the plug on output 1.
- Boot logs include the reset reason and ESP-IDF uptime timestamps. If the boot
  banner repeats or a brownout appears, use a separate servo supply. If upload
  completes but boot is delayed, press EN once (not BOOT) and compare timestamps.
- For more travel, consult the exact positional servo specifications and calibrate
  safe pulse endpoints on an unloaded servo. Update SERVO_MIN_US, SERVO_MAX_US
  and SERVO_TRAVEL_DEG together. Do not force a mechanical stop or assume a
  continuous-rotation servo supports position commands.
- If LCD is blank, check pin 1 GND, pin 2 rated supply, pin 3 contrast, pin 5
  grounded RW, and the pin 11–14 data order. Backlight alone is not proof
  the controller is powered. With typical 5V LCDs, start with VO near GND
  and adjust. Verify LCD logic voltage compatibility before wiring.
- LCD updates once per second while idle as well as on state changes.
- Display shows commands only; it cannot verify physical shutdown.
