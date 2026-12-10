# ParaSim

**An FPV flight mini-simulator for EdgeTX radios — built for the RadioMaster Pocket.**

ParaSim lets you practise flying through a 3D-style construction-site obstacle course directly on your radio's monochrome display. It is an on-radio game/simulator, not a flight controller and it does not connect to or control a real drone.

## Features

- **Flight modes:** ANGLE (self-levelling) and ACRO (rate-based).
- **Game modes:** CHALLENGE (collect the marker before time runs out) and FREESTYLE (no timer; collisions bounce you back).
- **Camera views:** FPV and CHASE.
- **Adjustable rates:** roll, pitch and yaw rates, expo, and maximum ANGLE tilt.
- **Camera settings:** adjust chase-camera distance, height and look-down angle.
- **3D-style environment:** building framework, floor slabs, ground grid, trees and parked cars.
- **Persistent rates:** custom rates are saved to the radio's SD card.

## Target and compatibility

- Target radio: **RadioMaster Pocket**
- Firmware environment: **EdgeTX**
- Display: 128 × 64 monochrome LCD
- Script type: EdgeTX Tools script (init / run entry points)

Other EdgeTX radios may have different screen dimensions, controls or firmware behaviour. Compatibility with other radios (including the TX16S) has not been verified.

## Installation

1. Download [PARASIM.lua](./PARASIM.lua) from this repository.
2. Power off your radio and remove its SD card (or connect the radio to your computer in USB storage mode).
3. On the SD card, open the SCRIPTS folder. Create TOOLS inside it if it does not already exist.
4. Copy PARASIM.lua into /SCRIPTS/TOOLS/.
5. Safely eject the SD card and start the radio.
6. Press **SYS**, open **Tools**, and select **PARASIM**.

The script saves adjustable rates in /SCRIPTS/PARASIM.cfg. The configuration file is created by the script when rates are saved.

## Controls

Designed around **Mode 2**.

| Control | Action |
| --- | --- |
| Left stick up / down | Throttle / climb |
| Left stick left / right | Yaw |
| Right stick up / down | Pitch |
| Right stick left / right | Roll |
| ENTER | Start / retry; switch FPV / CHASE camera while flying |
| EXIT | Return to menu; quit from the title menu |

### Menu navigation

- Move the **right stick up/down** to select a menu row.
- Move the **right stick left/right** to change the selected option or open its settings.
- Select **MODE** to switch between ANGLE and ACRO.
- Select **GAME** to switch between CHALLENGE and FREESTYLE.
- Select **RATES** to adjust rates and expo.
- Select **CAMERA** to adjust chase-camera distance, height and look-down angle.

### Rates screen

- Right stick up/down selects a setting.
- Right stick left/right changes its value.
- Hold a direction to repeat; the adjustment speeds up after a short hold.
- ENTER or EXIT saves the settings and returns to the title menu.
- **RESET ALL** restores the default rate values.

## Notes

- This repository contains the Lua source. It has not been independently validated on every EdgeTX version or radio model.
- Always test the script on your own radio while safely on the ground.
- ParaSim is a practice/entertainment tool only. It does not replace real-world FPV training, a simulator connected to a flight controller, or safe flight procedures.

## Contributing and feedback

Issues and pull requests are welcome. Please include your radio model, EdgeTX version, and steps to reproduce any bug.

---

Created by **Parth Pandit / ParaFPV**.
