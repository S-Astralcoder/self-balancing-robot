# Project Notes & Connections

## Context
Circuit description for properly connecting the 12V battery to the stepper motor driver and connecting the stepper motor to the stepper motor driver.

## 1. 12V Battery to Stepper Motor Driver
- **Pigtail Polarity Reversal:** The pigtail connecting to the 12V battery has reversed wire colors due to its manufacturing design. The original battery wire colors (**Red** and **Black**) are swapped when connected to the pigtail.

## 2. Stepper Motor to Stepper Motor Driver
The stepper motor has two coil groups: **Red & Blue** (Group 2) and **Yellow & White** (Group 1).

| Stepper Motor Wire | Coil Group | Stepper Motor Driver Pin |
| --- | --- | --- |
| Red | Group 2 | `2B` |
| Blue | Group 2 | `2A` |
| Yellow | Group 1 | `1A` |
| White | Group 1 | `1B` |

## 3. Stepper Motor Operating Limits
- **Maximum RPM:** `210 RPM` (optimal upper limit).
- **Behavior Above Limit:** Exceeding 210 RPM causes the stepper motor to vibrate and buzz.
