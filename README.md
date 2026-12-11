# ParaSim

**A collection of lightweight RC flight simulators for EdgeTX radios — built for the RadioMaster Pocket.**

ParaSim started as an FPV drone flight mini-simulator. The project is now expanding into fixed-wing flight with **ParaWing OS**.

> These are on-radio practice and entertainment projects. They are not flight controllers, do not connect to or control real aircraft, and do not replace real-world flight training.

## Projects

### ParaSim — FPV Drone Simulator

Practice flying through a 3D-style construction-site obstacle course on the radio's monochrome display.

- **Flight modes:** ANGLE (self-levelling) and ACRO (rate-based).
- **Game modes:** CHALLENGE and FREESTYLE.
- **Camera views:** FPV and chase.
- **Tuning:** adjustable roll, pitch and yaw rates, expo, and maximum ANGLE tilt.
- **Camera settings:** adjustable chase-camera distance, height and look-down angle.
- **Environment:** building framework, floor slabs, ground grid, trees and parked cars.
- **Persistent rates:** custom rates are saved to the radio's SD card.

### ParaWing OS — Fixed-Wing Flight Simulator

A fixed-wing RC flight experience designed for the RadioMaster Pocket and EdgeTX, with a simplified flight-dynamics model and mission-based gameplay.

- **Flight model:** simulated airspeed, lift, drag, thrust, gravity, pitch, roll, yaw, wind and stall behaviour.
- **Flight controls:** throttle, elevator, aileron and rudder.
- **Missions:** takeoff, navigation, stall recovery, landing and ring challenges.
- **Views:** chase, cockpit and top-down.
- **On-screen instruments:** airspeed, heading, altitude, throttle, vertical speed and flight status.
- **Difficulty:** easy, normal and hard settings with different wind and handling parameters.
- **Radio controls:** Mode 2 stick mapping, SA gear switch and SB camera switch (see the script header for details).

ParaWing is a simplified game simulation, not a certified aerodynamic model or a substitute for a desktop flight simulator or supervised RC flight training.

## Target and compatibility

- **Target radio:** RadioMaster Pocket.
- **Firmware environment:** EdgeTX.
- **Display target:** 128 × 64 monochrome LCD.
- **Script type:** EdgeTX Tools / one-time Lua script.

Other EdgeTX radios may have different screen dimensions, controls or firmware behaviour. Compatibility with other radios, including the TX16S, has not been verified.

## Installation

### ParaSim

1. Download [PARASIM.lua](./PARASIM.lua).
2. Power off the radio and remove its SD card, or connect the radio to a computer in USB storage mode.
3. On the SD card, open `SCRIPTS`. Create `TOOLS` inside it if it does not already exist.
4. Copy `PARASIM.lua` into `/SCRIPTS/TOOLS/`.
5. Safely eject the SD card and start the radio.
6. Press **SYS**, open **Tools**, and select **PARASIM**.

### ParaWing OS

1. Download [ParaWing.lua](./ParaWing.lua) once the source file is published in this repository.
2. Copy it to `/SCRIPTS/TOOLS/ParaWing.lua` on the radio's SD card.
3. Safely eject the SD card and start the radio.
4. Press **SYS**, open **Tools**, and select **ParaWing**.

## ParaWing controls

Designed around **Mode 2**.

| Control | Action |
| --- | --- |
| Left stick up / down | Throttle |
| Left stick left / right | Rudder |
| Right stick up / down | Elevator |
| Right stick left / right | Aileron |
| SA switch | Landing gear up / down |
| SB switch | Camera view: chase / cockpit / map |
| ENTER | Start / retry; cycle camera while flying |
| EXIT | Return to menu; quit from the menu |
| Menu: right stick up / down | Select menu row |
| Menu: right stick left / right | Change selected option / start |

Input channel names can be changed in the source configuration. Check your model's channel mapping before flying the simulator.

## ParaSim controls

Designed around **Mode 2**.

| Control | Action |
| --- | --- |
| Left stick up / down | Throttle / climb |
| Left stick left / right | Yaw |
| Right stick up / down | Pitch |
| Right stick left / right | Roll |
| ENTER | Start / retry; switch FPV / chase camera while flying |
| EXIT | Return to menu; quit from the title menu |

### ParaSim menu navigation

- Move the **right stick up/down** to select a menu row.
- Move the **right stick left/right** to change the selected option or open its settings.
- Select **MODE** to switch between ANGLE and ACRO.
- Select **GAME** to switch between CHALLENGE and FREESTYLE.
- Select **RATES** to adjust rates and expo.
- Select **CAMERA** to adjust chase-camera distance, height and look-down angle.

### ParaSim rates screen

- Right stick up/down selects a setting.
- Right stick left/right changes its value.
- Hold a direction to repeat; adjustment speeds up after a short hold.
- ENTER or EXIT saves settings and returns to the title menu.
- **RESET ALL** restores default rate values.

## Notes and safety

- This repository contains Lua source code. The scripts have not been independently validated on every EdgeTX version or radio model.
- Test on your own radio with the model safely disarmed and props removed / aircraft secured.
- Confirm stick and switch channel mappings before starting.
- ParaSim and ParaWing OS are practice/entertainment tools only. They do not control a real drone or aircraft and do not replace real-world FPV or fixed-wing training, a flight controller, or safe flight procedures.
- Flight behaviour is simplified for gameplay and should not be treated as a real aircraft performance prediction.

## Contributing and feedback

Issues and pull requests are welcome. Please include your radio model, EdgeTX version, the script version, and clear steps to reproduce any bug.

---

Created by **Parth Pandit / ParaFPV**.
