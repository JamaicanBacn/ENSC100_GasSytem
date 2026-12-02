# Potentiometer / servo bench test

Standalone ESP32 ESP-IDF PlatformIO project. Existing Code project is unchanged.
Use a loose servo or disconnected dummy mechanism only, never a live stove.

## Wiring

- 1k linear potentiometer: one outer terminal to 3.3V, other to GND, centre wiper to GPIO34.
- MG996R: signal to GPIO18, red to a suitable separate regulated 5–6V supply, brown/black to its ground.
- Join supply ground and ESP32 ground. Do not connect the servo supply positive to the ESP32 3.3V pin or power the servo from the board.
- A 470-ohm resistor between 3.3V and the top of the potentiometer is optional but recommended to reduce the maximum wiper voltage to about 2.24V and reduce ESP32 ADC saturation. The ADC is nonlinear near the ends; calibrate raw readings accordingly.

## Build and upload

Open ServoPotTest as its own PlatformIO project or run:
```
pio run -d ServoPotTest
pio run -d ServoPotTest -t upload
pio device monitor -d ServoPotTest
```
COM8 follows the existing project; change upload_port if necessary.

## Calibration

With the servo unloaded, read both potentiometer endpoints in the serial monitor.
Change POT_MIN_RAW and POT_MAX_RAW accordingly (minimum must be smaller than maximum).
The initial 1000–2000us pulse limits are deliberately conservative; expand gradually
only if verified safe for your particular servo. Never force the servo into a
mechanical stop. The code maps the full calibrated input range to the configured
pulse range. Actual mechanical travel is not measured or guaranteed to be 180 degrees.
Power-up commands the angle corresponding to the current dial position, so keep
the mechanism unloaded. No independent position feedback or appliance safety
features are implemented.
