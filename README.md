# EPICS Support for JPE CPSC
EPICS motor record driver for the [JPE Cryo Positiong Systems Controller](https://www.jpe-innovations.com/cryo-uhv-products/cryo-positioning-systems-controller/).

*Note the following:*
- Your CPSC cabinet must have at least one Resistive Sensor Module (RSM)
- Any drive axis you wish to use with this support it must be connected to a channel on an RSM
    - In the future, support may be added to read the axis positions from the analog voltage outputs
    of the drive modules instead of the RSM.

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
| `$(P)$(M):CourseThreshold` | Coarse move completion threshold (nm) |
| `$(P)$(M):FineThreshold` | Fine move threshold (nm, reserved) |
| `$(P)$(M):MaxSteps` | Max steps per `MOV` (`1-50000`) |
| `$(P)$(M):MoveTimeout` | Move timeout before `STP` (s, `0` disables) |

## Control Loop

The CPSC's closed loop control feature (dubbed "ServoDrive") did not prove to be very reliable in our
intial testing so it was decided to circumvent this and instead use a software PID controller (just P works well)
in the asynMotorAxis poller with the open loop `MOV` command. Therefore, this EPICS motor driver disables internal controller
feedback (by sending `FBXT`) on startup.

PID gains (`Kp`, `Ki`, `Kd`) are tuned through the motor record's `PCOF`, `ICOF`, and `DCOF` fields (`steps/nm`, `steps/(nm*s)`, `steps*s/nm`).


### Performance 

Step response test on the X axis of a JPE CS021 positioner (`Kp = 0.00025`, `Ki = 0`, `Kd = 0`):

![CS021 X-axis step response](docs/cs021_x_step_response.png)
