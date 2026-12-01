# 04. Configuration reference

All settings live in `src/lego_dbw_system.c`.

## Configuration reference

All tunables are at the top of `src/lego_dbw_system.c`. Rebuild and re-upload after changing any of them.

| Setting | Default | Meaning |
|---|---|---|
| `HUB_ADDR` | `90:84:2B:7F:D4:40` | MAC of **your** Technic Hub |
| `GPIO_PWM_THROTTLE / STEERING / ENABLE` | 2 / 3 / 4 | Input pins |
| `ENABLE_THRESHOLD_US` | 1600 | Enable channel must be above this to arm |
| `PWM_TIMEOUT_MS` | 250 | Signal age before a channel counts as lost |
| `PWM_DEADBAND_US` | 30 | Dead zone around 1500 µs |
| `THROTTLE_MAX_POWER` | 100 | Maximum drive power (0–100) |
| `STEER_TARGET_DEG_MAX` | 40 | Wheel-side angle at full stick |
| `STEER_GEAR_RATIO` | 6 | Motor degrees per wheel degree (measured ~6:1) |
| `STEER_MOTOR_DEG_LIMIT` | 240 | **Measure your end-stop, see [03. Steering calibration](03-first-run-and-calibration.md#steering-calibration)** |
| `STEER_GOTO_SPEED` | 80 | Steering speed (1–100) |
| `STEER_GOTO_MAXPOWER` | 80 | Lower = less stall current at the end-stop |
| `CONN_SUPERVISION_TO` | 200 (2 s) | BLE link supervision timeout |
| `DEBUG_PRINT_ADV_REPORTS` | 0 | Set to 1 to list every BLE device seen while scanning |
