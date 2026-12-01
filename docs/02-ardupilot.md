# 02. ArduPilot setup

Previous: [01. Build and upload](01-build-and-upload.md) · Next: [03. First run and calibration](03-first-run-and-calibration.md).

## Configure ArduPilot

The Pico expects three standard **50 Hz PWM** signals with 1000–2000 µs range and a 1500 µs neutral point. In Mission Planner (Config → Full Parameter List), on Rover firmware:

| Parameter | Value | Meaning |
|---|---|---|
| `SERVO1_FUNCTION` | `70` | Throttle → S1 → GP2 |
| `SERVO2_FUNCTION` | `26` | GroundSteering → S2 → GP3 |
| `SERVO3_FUNCTION` | `50 + N` | `RCPassThruN`: copies RC input channel N → S3 → GP4 (e.g. `55` = RCPassThru5) |
| `SERVO_RC_FS_MSK` | `4` (bit for output 3) | **Required.** On RC loss, output 3 goes to neutral instead of holding its last value |
| `SERVO1..2_MIN / TRIM / MAX` | `1000 / 1500 / 2000` | Matches the Pico's mapping |

Notes:
- Put the **enable** function on a two-position switch on your transmitter, then use that channel number for `SERVO3_FUNCTION`. Switch high (> 1600 µs) = drive allowed; switch low = stop and centre. This acts as a deadman, independent of ArduPilot's arming state.
- **Why `SERVO_RC_FS_MSK` matters:** a passthrough output normally keeps its last valid value when the RC link is lost. Without the mask, switching the transmitter off while the enable switch is high would leave the car armed. Test it: with enable high, turn the transmitter off and check that `en` in the `[DBG]` line drops below 1600 µs and `armed` goes to 0.
- Passthrough outputs copy the input pulse exactly; their `SERVO3_MIN/TRIM/MAX` have no effect.
- The outputs must be plain PWM, not DShot or OneShot.
- If outputs stay silent, check that the vehicle is armed and that the board safety switch is not blocking outputs (`BRD_SAFETY_DEFLT`).
- Verify the parameter values against the parameter list of your ArduPilot version.
