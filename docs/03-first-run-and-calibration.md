# 03. First run, safety test and steering calibration

Previous: [02. ArduPilot setup](02-ardupilot.md) · Reference: [04. Configuration](04-configuration.md).

## First run and safety test

**Put the car on a stand with the wheels off the ground** for the first run after any firmware change.

1. **Centre the front wheels by hand**, then turn on the Technic Hub (see [Steering calibration](#steering-calibration) for why). The hub LED blinks.
2. Power the flight controller and the Pico W. Open the serial log.
3. Wait for `[BLE] READY`. The hub LED changes from blinking to steady once the Pico connects.
4. Check that the `[DBG]` line shows sensible pulse widths for all three channels.
5. Arm ArduPilot (Manual mode) and flip the enable switch high → `armed=1`.
6. Test steering with small stick movements first, then throttle.

Then run these checks once:

| Test | Expected result |
|---|---|
| Flip the enable switch low while driving | Motors stop, steering returns to centre |
| Turn the RC transmitter off with enable high | `armed=0`: motors stop, steering centres (needs `SERVO_RC_FS_MSK`, [02](02-ardupilot.md)) |
| Unplug the S1 throttle wire | Within 250 ms: motors stop, steering centres |
| **Hold throttle, then unplug the Pico's power** | **Verify the hub stops the motors by itself.** The Pico cannot send a stop once the BLE link is gone. If the car keeps driving, treat this as a known hazard |
| Turn the hub off and on again | Log shows a disconnect, then `scanning`, then `READY` again without touching the Pico |

## Steering calibration

**Centre position.** `GotoAbsolutePosition` measures angles from wherever the steering motor was **when the hub was switched on**. If the wheels were turned at power-on, "centre" will be off. Always centre the wheels by hand before switching the hub on. (An automatic calibration routine is on the [roadmap](06-roadmap.md).)

**End-stop limit.** Driving the steering motor into the mechanical stop at high power draws a lot of current, which can make the hub's voltage dip and reset it. To find a safe limit:

1. Set `STEER_MOTOR_DEG_LIMIT` to a low value, for example `120`. Build and upload.
2. Push the steering stick fully to one side and watch whether the wheels reach full lock.
3. Raise the limit in steps of about 20° until they just reach full lock without the motor straining or buzzing.
4. Set the final value about 10% below that point.

`STEER_GEAR_RATIO` (6) converts wheel degrees to motor degrees; `STEER_TARGET_DEG_MAX` (40) is the wheel angle requested at full stick before the limit is applied.

## Safety behaviour

The gateway commands **throttle 0 and steering centre** whenever any of these is true:
- the enable PWM is below threshold or stale,
- the throttle or steering PWM is stale (> 250 ms),
- a pulse is outside 800–2200 µs (rejected as noise).

When the BLE link is down, the gateway cannot send anything. Behaviour then depends on the hub firmware (see the safety test in [First run and safety test](#first-run-and-safety-test)).

A 1 s hardware watchdog reboots the Pico if its run loop stalls; the boot log reports watchdog resets.
