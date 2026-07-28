# Investigation

## Evidence

- `SguanFOC.c` startup state flow moves from `MOTOR_STATUS_START` to `MOTOR_STATUS_IDLE`; therefore `status = 4` is normal after startup.
- `Offset_Rad_Encoder()` applies a D-axis alignment voltage before reading encoder offset.
- `Sguan_Calculate_main_Loop()` also applies a startup D-axis alignment voltage before entering `MOTOR_STATUS_INITIALIZING`.
- Editing only `Sguan.status` does not disable TIM1 PWM outputs, so it is not a reliable stop method.

## Hypothesis tested

The startup shake is dominated by excessive D-axis alignment voltage/time, not by `status = 4` itself.

## Result

The startup alignment voltage/time were reduced and centralized into user parameters. Board-level confirmation is still required.

