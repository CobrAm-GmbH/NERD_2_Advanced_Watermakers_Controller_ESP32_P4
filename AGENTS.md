# AGENTS.md — N.E.R.D. 2 Advanced Watermakers Controller

## Project overview

N.E.R.D. 2 is an embedded controller for marine reverse-osmosis
watermakers, developed by CobrAm GmbH / BlueGold Watermakers.

Target hardware:
- Waveshare ESP32-P4-WIFI6-POE-ETH
- Waveshare 4-DSI-TOUCH-A, 800x480 landscape display
- ST7701 LCD controller
- ESP-IDF 5.5.4
- LVGL 9.x

This repository is based on firmware already deployed to ten
assembled ESP32-P4 controller units.

## Production baseline

The imported source is the production baseline.

Do not modify functioning code unless explicitly requested.
Prefer minimal, isolated, reversible changes.

Do not perform unrelated refactoring, dependency upgrades,
or automatic code formatting across the project.

## ESP32-P4 silicon revisions

Two hardware revisions are supported:

- LEGACY: ESP32-P4 v1.x
- REV3: ESP32-P4 v3.x

Reference configurations:
- configs/LEGACY/sdkconfig
- configs/REV3/sdkconfig

The root sdkconfig currently targets REV3.

Never flash firmware built for an incompatible chip revision.
Never bypass revision checks using --force.

Configuration files must not be overwritten without explicit approval.

## Safety-critical functionality

This firmware controls electromechanical equipment associated
with high-pressure watermaker systems.

Do not modify without explicit authorization:
- Pressure regulation and pressure limits
- Automatic shutdown and alarm logic
- Valve position commands and homing behavior
- Stepper motor control
- Pump and relay control
- Modbus TCP communication with M31
- Communication with ESP32-S3 sensor and valve nodes
- Safety interlocks and fail-safe behavior

Do not disable safety checks to make builds or tests pass.

## Hardware and communications

Preserve existing:
- GPIO assignments
- Ethernet configuration and static IP addresses
- Node communication protocols
- Modbus register mappings
- Display orientation and resolution
- Touch controller configuration

Never assume that connected physical hardware is safe to
operate during debugging.

## Development workflow

Before making changes:
1. Inspect the relevant source files.
2. Explain the proposed modification and its impact.
3. Identify affected components.
4. Preserve compatibility with existing hardware.
5. Apply only the requested changes.

After making changes:
1. Review the diff.
2. Build using the project's ESP-IDF version.
3. Report build results and warnings.
4. Do not claim hardware validation without physical testing.

Do not flash devices, operate pumps, or actuate valves
without explicit user authorization.

## Git and releases

- Keep the production baseline identifiable.
- Use clear, descriptive commit messages.
- Do not rewrite production history.
- Do not publish the repository without explicit approval.
- Do not archive or delete other repositories automatically.
- Treat firmware releases as requiring physical validation.

## Documentation

Keep README.md and relevant documentation consistent with
verified firmware behavior.

Do not invent hardware specifications, test results,
performance figures, or compatibility claims.
