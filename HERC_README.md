# HERC 2026 Rover Control Firmware

Embedded control firmware for Team Orion's remote-controlled rover, built for the **NASA Human Exploration Rover Challenge (HERC) 2026** and run at the U.S. Space & Rocket Center in Huntsville, Alabama, April 2026.

**Result:** 2nd Place, High School Remote-Controlled Division, plus the Project Review Award. Team Orion was 1 of 9 teams selected internationally for the division and the only team from New Jersey.

---

## What this does

A single Teensy 4.1 runs the entire rover: drivetrain, steering, three science task mechanisms, four sensors, and two independent data paths. The pilot drives it over a simulated lunar course, then switches modes at three task sites to collect soil, water, and air samples.

Everything is manually commanded over an 8-channel RC link. There is no autonomy. The firmware's job is to translate stick inputs into safe actuator commands, capture sensor data on demand, and fail predictably when the radio link drops.

---

## Hardware

| Subsystem | Part | Notes |
|---|---|---|
| MCU | Teensy 4.1 | NXP i.MXRT1062, 600 MHz ARM Cortex-M7, 3.3 V logic |
| Drive motor | 6-24 V planetary gear motor | 90 kg-cm, 8 mm D-shaft, 25 A stall |
| Motor driver | BTS7960 / IBT-2 | 43 A rated, dual PWM (RPWM / LPWM) |
| Battery | 4S LiPo, 14.8 V, 4200 mAh, 60C | 20 A inline fuse to the drive path |
| Power distribution | Multi-rail PDB | Separate motor, 5 V, and 3.3 V rails |
| Radio | 8-channel RC receiver | Standard PWM, one pin per channel |
| Soil moisture | EK1940 capacitive probe | Analog |
| pH | Analog pH probe | Analog, quadratic calibration curve |
| CO2 / temp / RH | Sensirion SCD41 | I2C, address 0x62, on `Wire1` |
| Accelerometer | ADXL335 | Analog, 3-axis |
| Storage | Teensy 4.1 built-in SD slot | `log.csv` |
| Telemetry | ESP8266 ESP-01 | Serial bridge to an HTML page |

The 5 V and 3.3 V rails are deliberately separated from the motor rail so that drive-motor current draw cannot pull down the supply feeding the I2C sensor lines. Getting this wrong was the source of a real defect; see Known Issues.

---

## Pin map

**RC receiver inputs** (interrupt-driven, `CHANGE` edge)

| Channel | Pin | Drive mode | Soil mode | pH mode |
|---|---|---|---|---|
| CH1 | 7 | Steering | - | Positional servo angle |
| CH2 | 6 | - | Aux actuator | - |
| CH3 | 5 | Throttle | Lift actuator | - |
| CH4 | 4 | - | - | - |
| CH5 | 3 | **Mode select** | **Mode select** | **Mode select** |
| CH6 | 2 | - | Claw toggle | Preset position |
| CH7 | 1 | **SD save** | **SD save** | **SD save** |
| CH8 | 0 | - | - | Continuous servo direction |

**Outputs and sensors**

| Function | Pin |
|---|---|
| Motor RPWM / LPWM | 36 / 37 |
| Steering servo | 33 |
| Soil lift (continuous) | 28 |
| Soil claw (positional) | 10 |
| Soil aux (continuous) | 11 |
| pH rotate (positional) | 19 |
| pH continuous | 18 |
| Soil moisture (analog) | 27 |
| pH probe (analog) | 23 |
| SCD41 SDA / SCL (`Wire1`) | 17 / 16 |

---

## Architecture

### Mode state machine

CH5 selects one of three modes. Transitions use **separate enter and exit thresholds** so a stick parked near a boundary cannot chatter between modes.

| Transition | Threshold |
|---|---|
| Enter DRIVE | CH5 >= 1750 |
| Exit DRIVE | CH5 < 1650 |
| Enter PH | CH5 <= 1250 |
| Exit PH | CH5 > 1350 |
| SOIL | everything in between |

On boot the mode is `MODE_UNKNOWN`, which parks every actuator until a valid CH5 reading arrives.

**Every mode explicitly parks the actuators it does not own.** Entering DRIVE stops both soil servos and both pH servos; entering SOIL coasts the drive motor and re-centers steering. Nothing is left in an undefined state during a transition.

### RC input capture

Each channel has a `CHANGE` interrupt. On a rising edge the ISR timestamps with `micros()`; on a falling edge it computes the pulse width and accepts it only if it falls between 800 and 2200 us, which rejects glitches and partial pulses.

The main loop reads these values through `readRcChannelStable()`, which:

1. Copies the volatile values inside a `noInterrupts()` / `interrupts()` critical section. Without this, a multi-byte read can tear mid-update if an ISR fires partway through, returning a value that was never actually on the wire.
2. Treats a channel as fresh if it updated within 120 ms.
3. Holds the last good value for up to 250 ms if the channel goes stale, riding out brief dropouts.
4. Returns `-1` past that, which every consumer treats as loss of signal.

Unsigned arithmetic (`now - riseTime`) is used throughout so the 32-bit `micros()` rollover at roughly 71 minutes wraps correctly rather than producing a huge bogus width.

### Motor control

Throttle path, in order:

1. **Deadband.** Plus or minus 40 us around 1500 us maps to zero, so a slightly off-center stick does not creep.
2. **Scaling.** Remaining travel maps linearly to plus or minus 100 percent.
3. **Minimum start.** Any nonzero command is raised to at least 12 percent. Below that the geared motor draws current without turning, so this breaks stiction instead of stalling.
4. **Slew limiting.** The applied percentage moves toward the target by at most 10 percent per loop iteration, which softens the current spike on aggressive stick movement.
5. **Direction change with dead time.** When reversing, both PWM pins are driven to 0, then a 50 us pause, then the new direction is applied. Commanding both halves of the H-bridge simultaneously shoot-throughs the driver and destroys it.

PWM runs at 12-bit resolution and 20 kHz, above audible range.

One ordering constraint matters: **all servos must be attached before the motor PWM frequency is set.** The Teensy shares timer hardware between `Servo` and `analogWriteFrequency()`, and reversing the order silently breaks servo output.

### Steering

CH1 maps to 30-110 degrees with the direction reversed to match the linkage. Travel is then scaled to 70 percent around center, trading top-end lock for finer control on rough terrain.

### Data logging

Two independent paths, because losing mission data means losing points:

- **ESP-01** streams live readings to an HTML page over the wireless link.
- **SD card** writes `log.csv` on demand.

A CH7 press triggers a save, edge-detected so a held button writes exactly one row. The row logged depends on the current mode: CO2 in DRIVE, soil moisture in SOIL, pH in PH.

```
millis,mode,sensor_type,soil_raw,soil_percent,ph_raw,ph_voltage,ph_value,co2_ppm,temp_c,humidity_rh
```

The file is opened, written, flushed, and closed on every save. That costs time but means an unexpected power loss cannot corrupt data already captured.

### Sensor calibration

| Sensor | Calibration |
|---|---|
| Soil moisture | Linear between dry = 1944 and wet = 1021 raw counts, clamped 0-100 percent |
| pH | `pH = -9.42634*V^2 + 36.19669*V - 23.74706`, fitted against pH 4/7/10 buffers |
| SCD41 | Forced recalibration to 420 ppm after 3+ minutes in fresh outdoor air |

---

## Verification

Measured during the operational readiness test campaign, February 2026:

| Test | Result |
|---|---|
| DM-04 | Drivetrain stops **0.42 s** after RC signal loss |
| DM-05 | 16 ft in 10.51 s = **1.03 mph** measured |
| DM-06 | Braking distance **3.6 ft**, repeatable to +/-0.4 ft |
| DM-07 | Turning radius 3.8 ft left, 3.6 ft right |
| DM-09 / DM-10 | 27 degrees max traversable angle, 41 degrees static tip angle |
| ST-03 | Steering deviation **+/-1.2 cm over 2 m**, 5 trials |
| EP-11 | Rails held at 13.7-14.5 V, 4.82-5.10 V, 3.22-3.40 V under load, **no brownouts** |
| TA-04 | Soil probe: 312 dry, 514 damp, 768 wet |
| TB-03 / TB-04 | pH stable within 6 s, +0.05 calibration offset |

---

## Known issues

Reported honestly. These were open at the end of the competition.

**Single 1,000-line file.** This is the code as it ran. Splitting it into modules is worthwhile future work, but the repo reflects what was actually flown.

---

## Post-competition changes

The initial commit is the firmware exactly as run at HERC 2026. Later commits are fixes made afterward:

1. **CO2 status converted from `String` to an enum.** The original rebuilt an Arduino `String` on every error, which heap-allocates. In an error path that can fire every 6 seconds for the length of a run, that risks heap fragmentation. It also removes string comparison from the logging path.
2. **Moving-average filter on both analog sensors.** A 10-sample circular buffer, non-blocking, one new sample per loop. This is the mitigation for the noise coupling described above.

---

## Building

Requires the Arduino IDE with Teensyduino, or PlatformIO.

Libraries: `Servo`, `SD`, `SPI`, `Wire` (bundled with Teensyduino), plus `SensirionI2cScd4x` from the Library Manager.

Board: **Teensy 4.1**. Open `HERC_System_Code/HERC_System_Code.ino`, select the board, upload. Serial monitor at 115200 baud prints mode, throttle target and applied value, steering angle, raw channel values, channel freshness, and CO2 status every 250 ms.

---

## Attribution

Team Orion, HERC 2026. Ten-student team.

Firmware, electronics integration, and sensor bring-up by **Rohan Kulkarni** (Team Lead), with programming contributions from Shreya Sivakumar, Shruthi Srinivasan, and Vismay Patel. Drivetrain, task mechanism, and safety work by the wider team.

Portions of this code were drafted with AI assistance and then debugged, tuned, and validated on hardware. The calibration constants, threshold values, and timing parameters were determined empirically during bench and field testing.

## License

MIT. See `LICENSE`.
