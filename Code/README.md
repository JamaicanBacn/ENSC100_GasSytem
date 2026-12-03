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

- On every boot, the controller commands the calibrated minimum pulse again
  after the PCA9685 wakes. The LCD shows `RETURNING TO 0` during a one-second
  hold. Encoder movement starts at zero afterward, including while offline or
  during detector warm-up, if both stop latches are clear.
  NVS remembers the previous command and both stop latches.
- Default 20 detents per revolution, 4 edges per detent; adjust to match encoder.
- Encoder command is clamped to one logical revolution (0–360 degrees), not wrapped.
- LCD estimates servo travel from the measured endpoint span, about 160 degrees
  on the current bench servo. The tilde marks an estimate. Serial logs include
  the pulse command for calibration.
- The PCA9685 starts at the minimum pulse after its oscillator initializes.
  The reported PWM pulse width is nominal and is rounded to a PCA9685 tick.
- The encoder button toggles the local stop latch when no remote stop is active. Rotation
  is discarded while stopped. Clearing a stop returns control at zero.
- During a detector alarm, the encoder button sends a press to the detector.
  The detector owns its remote latch and the controller preserves the local latch separately.
- If the encoder switch is held during initialization, start stopped.
- No independent shaft feedback, verified homing or hardware emergency stop.
  NVS saves the software latch across normal power cycles, but an interrupted or failed
  write may leave an earlier record. Loss of power may leave the physical shaft in place.
  The PCA9685 can keep generating the last PWM command while it is powered
  during an ESP32 reset or loss of I²C communication.
  Never rely on this as a real burner shutdown mechanism.
- The bench pulse range is 544–2400us by default.
  These are not guaranteed safe endpoints for every clone. Test unloaded; if
  buzzing or binding occurs, disconnect power and narrow the pulse range.
  Start with the previously working 1000–2000us if uncertain, then widen
  endpoints in small increments. A standard SG90/MG996R cannot
  physically rotate 360 degrees without an appropriate transmission. Verify
  endpoints unloaded; do not force the servo against its mechanical stops.

## Servo angle calibration

Measure shaft travel from zero to full command with the servo unloaded. The
LCD interpolates between those endpoints. The current bench measurement was
about 160 degrees at 544–2400us. This measurement sets the display scale.
To adjust physical travel, consult the servo's specified pulse range and
test new endpoints in small steps. The minimum pulse also defines the
controller's stop position.

For a different measurement or pulse range, create the local file
`components/servo_control/servo_calibration.local.h`, for example:

```c
#define SERVO_MIN_US 544
#define SERVO_MAX_US 2400
#define SERVO_MEASURED_TRAVEL_DEG 160
```

While measuring a new pulse range, use `SERVO_MEASURED_TRAVEL_DEG 0` to display
command percentage. Rebuild the servo firmware after changing calibration.

## Position memory

NVS stores the commanded detent and both stop latches in one integer key, servo_state/command.
A changed command is committed to flash immediately; unchanged values are not rewritten.
If a commit fails, the firmware logs the error and retries once per second while NVS is
available. The most recent command can be lost if power is cut before the commit finishes.
A flash erase removes saved data. NVS initialization/read failures start in stop mode;
the firmware never automatically erases the partition. NVS includes wear leveling, but
flash endurance is finite. This is command memory, not actual shaft feedback.

## ESP-NOW link

The controller listens to the paired gas detector on channel 1. With no
detector link, the LCD displays `MANUAL - NO LINK` and the encoder works
for bench testing. A received test, gas alarm, or detector fault commands
the servo to zero. The remote stop stays latched through link loss, warm-up,
and servo reboot until a ready message from the detector clears it. See
[detector setup and pairing](../GasSensor/README.md).

A detector update applies its stop state before the controller sends a receipt.
Retries are limited to four attempts. A one-second status heartbeat lets either
board recover from dropped packets. Heartbeats and receipts do not trigger
responses. Encoder presses during a detector stop target its current event
and revision, so a delayed test-clear cannot act on a newer gas alarm.

## Firmware layout

| Directory | Responsibility |
|---|---|
| `src/` | ESP32 entry point, controller loop, and remote stop handling |
| `components/servo_control/` | Encoder, PCA9685 servo PWM, and shared detent range |
| `components/local_button/` | Debounced active-low GPIO27 button |
| `components/display/` | Display updates and LCD driver |
| `components/position_storage/` | NVS storage for the commanded position and stop latch |
| `components/wireless_stop/` | ESP-NOW transport, peer configuration, and shared wire protocol |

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

- SW should read 1 released, 0 pressed. A LOW at boot latches the local stop.
  Once the detector is ready, release SW and then press again to clear the
  local stop. If the button stays LOW, temporarily
  disconnect SW for an unloaded bench test; GPIO27's pull-up should read 1.
- Turn encoder: edges should increase; angle changes after valid quadrature
  detents. If edges are flat, inspect CLK/DT wiring and common ground.
- If PCA9685 writes fail, check SDA, SCL, VCC, ground, and the address jumpers.
- If PWM changes but the servo does not move, check V+ and the plug on output 1.
- Boot logs include the reset reason and ESP-IDF uptime timestamps. If the boot
  banner repeats or a brownout appears, use a separate servo supply. If upload
  completes but boot is delayed, press EN once (not BOOT) and compare timestamps.
- For more travel, use the unloaded bench procedure in
  [Servo angle calibration](#servo-angle-calibration).
- If LCD is blank, check pin 1 GND, pin 2 rated supply, pin 3 contrast, pin 5
  grounded RW, and the pin 11–14 data order. Backlight alone is not proof
  the controller is powered. With typical 5V LCDs, start with VO near GND
  and adjust. Verify LCD logic voltage compatibility before wiring.
- LCD updates once per second while idle as well as on state changes.
- Display shows commands only; it cannot verify physical shutdown.
