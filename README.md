# EPICS Support for JPE CPSC
EPICS motor record driver for the [JPE Cryo Positiong Systems Controller](https://www.jpe-innovations.com/cryo-uhv-products/cryo-positioning-systems-controller/).

*Note the following:*
- Your CPSC cabinet must have at least one Resistive Sensor Module (RSM)
- Any drive axis you wish to use with this support it must be connected to a channel on an RSM
    - In the future, support may be added to read the axis positions from the analog voltage outputs
    of the drive modules instead of the RSM.

## Motion

The CPSC's internal closed-loop mode ("ServoDrive") was unreliable in initial testing, so this driver
disables controller feedback (`FBXT`) on startup and runs closed-loop positioning in software using
RSM position feedback. Positioning is split into two stages:

- **Coarse positioning**: For moves with `|error| >= CoarseThreshold`, a software PID loop issues
  open-loop `MOV` commands until the axis is within `CoarseThreshold`, then stops the drive. Likely
  only proportional control is needed for good performance (leave Ki and Kd at 0.0).
- **Fine positioning (scanner mode)**: Enabled when the motor record's `CNEN` field is set, a
  scanner slot is configured, and `ScannerScale` is non-zero. Fine mode runs automatically after
  coarse positioning finishes (or directly for small moves) whenever `|error| > FineThreshold`. It
  iteratively adjusts the CADM2 DC scan output (`SDC`, `0-1023`) until the axis is within
  `FineThreshold`, the iteration limit is reached, or the scanner saturates.
- **Scanner calibration**: Writing to `$(P)$(M):CalibrateSDC` while the axis is idle sweeps the
  scanner across its full range (`0` to `1023`), measures the travel via the RSM, stops the
  scanner, and updates `$(P)$(M):ScannerScale`. Re-run calibration when operating temperature or
  stage hardware changes.

## Configuration

The included `cpsc_axis.db` and `cpsc_controller.db` databases provide EPICS records for additional
parameters for the CPSC beyond the motor record.

| Record | Description |
| --- | --- |
| `$(P)CPSC:Temperature` | Operating temperature (K) passed to `MOV` |
| `$(P)$(M):Frequency` | Step frequency (Hz, `1-600`) |
| `$(P)$(M):StepSize` | Relative step size (`%`, `1-100`) |
| `$(P)$(M):DriveFactor` | Drive factor (`0.1-3.0`) |
| `$(P)$(M):MovingDeadband` | Idle motion detection threshold (nm) |
| `$(P)$(M):CoarseThreshold` | Coarse move completion threshold (nm) |
| `$(P)$(M):FineThreshold` | Fine move completion threshold (nm) |
| `$(P)$(M):MaxSteps` | Max steps per `MOV` (`1-50000`) |
| `$(P)$(M):MoveTimeout` | Move timeout before `STP` (s, `0` disables) |
| `$(P)$(M):Kp` | PID proportional gain |
| `$(P)$(M):Ki` | PID integral gain |
| `$(P)$(M):Kd` | PID derivative gain |
| `$(P)$(M):CalibrateSDC` | Triggers two-point piezo scanner calibration |
| `$(P)$(M):ScannerScale` | Calibrated piezo scanner sensitivity (`nm/count`) |


### Performance 

*See [tests](tests/README.md) for more in-depth testing results.*

Step response test on the X axis of a JPE CS021 positioner (`Kp = 0.00025`, `Ki = 0`, `Kd = 0`):

![CS021 X-axis step response](docs/cs021_x_step_response.png)
