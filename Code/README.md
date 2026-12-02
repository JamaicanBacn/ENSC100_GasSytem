# Rotary encoder / servo bench test

ESP32 ESP-IDF PlatformIO project. The encoder replaces the potentiometer.
Use only an unloaded positional servo or disconnected dummy mechanism, never
a live stove. This is not an appliance safety controller.

## Wiring

| Device | Terminal | Connection |
|---|---|---|
| Mechanical quadrature encoder (EC11/KY-040 type) | A / CLK | GPIO32 |
| Encoder | B / DT | GPIO33 |
| Encoder | Common / GND | GND |
| Encoder module (if powered) | + | 3.3V |
| Servo | Signal (orange/yellow) | GPIO18 |
| Servo | Red | Separate regulated supply rated for the servo |
| Servo | Brown/black | Common GND |

Use 3.3V encoder logic only. SW is unused. Join the servo supply ground to ESP32
ground. Do not power the servo from the ESP32 3.3V pin.

## Behaviour

On boot the servo is commanded to its calibrated minimum (1000us by default)
and the software position is reset to zero. A 750ms settling delay precedes
encoder initialization. The servo's actual position is not measured.

Clockwise encoder detents increase the requested position and counterclockwise
detents decrease it, within 0 to 360 logical degrees. Extra turns at a limit
are discarded, not accumulated or wrapped. Turning back immediately reduces the
position after one decoded detent. The encoder remains active while the servo
moves. The physical encoder itself is not mechanically limited.

Default: 20 detents/revolution, four quadrature edges/detent. Change
ENCODER_DETENTS_PER_REV and EDGES_PER_DETENT to match your hardware.
Change ENCODER_DIRECTION to -1 if the direction is reversed.

The 360-degree range is a logical command range, mapped onto the servo's
calibrated pulse range (1000–2000us initially). An ordinary SG90/MG996R cannot
physically turn 360 degrees by PWM alone. Do not widen pulse limits blindly.
A continuous rotation servo is not a positional servo and is unsupported.
Test unloaded and calibrate safe mechanical travel. No independent feedback
or verified home switch is present. Startup movement is intentional on this
bench rig and is not a safe automatic appliance reset.

## Build and upload

Open Code in PlatformIO or run from the repository root:
```
pio run -d Code
pio run -d Code -t upload
pio device monitor -d Code
```
COM8 is retained; change upload_port if necessary.
