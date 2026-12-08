# Encoder and servo bench test

ESP32 ESP-IDF, PlatformIO. For an unloaded servo or disconnected dummy
mechanism only. Not a safety-rated appliance controller.

## Wiring

| Device | Terminal | ESP32 connection |
|---|---|---|
| Encoder | A / CLK | GPIO32 |
| Encoder | B / DT | GPIO35 |
| Encoder | SW | GPIO27 |
| Encoder | GND | GND |
| Encoder module | + | 3.3V |

GPIO35 has no internal pull-up. If the encoder has a bare switch contact or
an open-drain DT output without a pull-up on the module, connect a 10 kΩ
resistor between DT and 3.3 V.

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

The servo board labels its outputs 0–15. In the single-servo setup, plug the servo into the header
labeled **1**.

For two routed outputs, use the headers specified in the
[detector pairing configuration](../GasSensor/README.md#build-and-pair).
One encoder adjusts the enabled outputs on a shared controller. A remote
stop forces only its assigned output to zero. The USB serial log and dashboard
report each output independently.

## Behaviour

- On every boot, the controller commands the calibrated minimum pulse again
  after the PCA9685 wakes. The controller holds this command for one second
  before accepting encoder input, including while offline or
  during detector warm-up. Each boot clears old stop latches. Holding the
  encoder button during boot still initiates a local stop.
- Default 20 detents per revolution, 4 edges per detent; adjust to match encoder.
- Encoder command is clamped to one logical revolution (0–360 degrees), not wrapped.
- The USB serial log reports the estimated servo angle and pulse command for
  each output. The estimate uses the measured endpoint span, about 160 degrees
  on the current bench servo.
- The PCA9685 starts at the minimum pulse after its oscillator initializes.
  The reported PWM pulse width is nominal and is rounded to a PCA9685 tick.
- The encoder button toggles the local stop latch when no remote stop is active. Rotation
  is discarded while stopped. Clearing a stop returns control at zero.
- During a detector alarm, the encoder button sends a press to the detector.
  The detector owns its remote latch and the controller preserves the local latch separately.
- If the encoder switch is held during initialization, start stopped.
- No independent shaft feedback, verified homing or hardware emergency stop.
  Loss of power may leave the physical shaft in place.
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
serial angle estimate interpolates between those endpoints. The current bench
measurement was about 160 degrees at 544–2400us.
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

Set `SERVO_MEASURED_TRAVEL_DEG` to zero while measuring a new pulse range.
The serial log still reports the command pulse width. Rebuild after changing calibration.

## Position memory

The primary output's last commanded detent is recorded in
`servo_state/command`. The firmware logs save failures and retries once a
second. The controller commands zero on startup.

## ESP-NOW link

The controller listens to the paired gas detector on channel 1. With no
detector link, the controller logs `MANUAL - NO LINK` and the encoder works
for bench testing. A received test, gas alarm, or detector fault commands
the servo to zero. During that run, the stop stays latched through link loss
and detector warm-up until a ready message clears it. A servo reboot starts
a fresh run at zero. See
[detector setup and pairing](../GasSensor/README.md).

A detector update applies its stop state before the controller sends a receipt.
Retries are limited to four attempts. A one-second status heartbeat lets either
board recover from dropped packets. The servo also sends a receipt for each
valid heartbeat. The detector uses these receipts to track the link. Encoder
presses during a detector stop target its current event
and revision, so a delayed test-clear cannot act on a newer gas alarm.

## Firmware layout

| Directory | Responsibility |
|---|---|
| `src/` | ESP32 entry point, controller loop, and remote stop handling |
| `components/servo_control/` | Encoder, PCA9685 servo PWM, and shared detent range |
| `components/local_button/` | Debounced active-low GPIO27 button |
| `components/position_storage/` | NVS storage for the last commanded position |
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

At 115200 baud, the controller logs boot stages, output state changes, and
the PWM command for each assigned output once per second.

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
- The serial log reports commanded PWM. Verify physical movement on an unloaded servo.
