# Compare Coarse and Fine Positioning

This test was done to compare the position response of the CS021-RLS Y axis (cpscExample:m2)
with coarse positioning alone and with fine scanner correction enabled after coarse motion.

## Procedure

A `calcout` record commanded the motor setpoint to alternate between +200 µm and −200 µm every 5 seconds. Each step was 400 µm.
Position readback and motor done status were recorded with the setpoint.

Two runs were recorded:

| Run | Positioning |
| --- | --- |
| Coarse | Coarse only |
| Both | Coarse and fine scanner correction |

All parameters were unchanged between runs except `CNEN` to enable/disable fine positioning (scanner) mode.
The driver uses the coarse threshold to end coarse motion. When fine positioning is enabled,
it can then use the scanner to correct the remaining error toward the fine threshold.

## Settings

The following settings were used in both runs.

| PV suffix | Value |
| --- | ---: |
| `$(P)$(M):MovingDeadband` | 50 |
| `$(P)$(M):Frequency` | 600 |
| `$(P)$(M):StepSize` | 100 |
| `$(P)$(M):DriveFactor` | 1.0 |
| `$(P)$(M):Kp` | 0.0002 |
| `$(P)$(M):Ki` | 0.0 |
| `$(P)$(M):Kd` | 0.0 |
| `$(P)$(M):CoarseThreshold` | 1000 |
| `$(P)$(M):FineThreshold` | 200 |
| `$(P)$(M):ScannerScale` | −6.61974 |

## Results

Each recording contains 301 samples over approximately 29.8 seconds. For this summary:

- **Error** is `VAL − RBV` in µm. The steady-state error for a move is the mean error over its subsequent region where motor record reports "done"(`DMOV=1`).
- **Move duration** is the time from the first sampled `DMOV=0` to the next sampled `DMOV=1`.
- Only moves with both transitions present in the recording are included.

| Measure | Coarse | Coarse + fine |
| --- | ---: | ---: |
| Complete moves | 6 | 5 |
| Mean absolute value of per-move mean error | 0.530 µm | 0.116 µm |
| Largest absolute per-move mean error | 0.910 µm | 0.194 µm |
| Mean move duration | 0.896 s | 0.975 s |
| Move duration range | 0.597–1.791 s | 0.597–1.494 s |

## Plots

The lower panel in each plot shows instantaneous error while `DMOV=1`.

![Coarse positioning response and error](test1_coarse_error.png)

![Coarse and fine positioning response and error](test1_both_error.png)
