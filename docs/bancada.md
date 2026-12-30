# Simulation bench

## Setup

The base is the Sharks MK4i drivetrain from [mainCodeWithSimulation](https://github.com/sharks9199/Swerve-MK4i/tree/c1da5c401e84b5696d14db17f907ef9e798d6e6e). Four simulated modules, odometry, velocity control, PathPlanner and AdvantageKit remain in the project. The entry point prevents running this experiment on a roboRIO.

| Item | Configuration |
| --- | --- |
| Toolchain | WPILib 2026, GradleRIO 2026.2.1, Java 17 |
| Linux | `bash gradlew simulateJava` |
| Windows | `.\gradlew.bat simulateJava` |
| Controller | DualSense, simulation Joystick[0] |
| Teleop | DS Attached, blue alliance, Teleoperated |
| Dashboard | Elastic or Glass, localhost |
| Logs | AdvantageScope, live NT4 at localhost or .wpilog files in logs |

I use the blue field reference because the simulated gamepieces occupy fixed field coordinates.

## DualSense mapping

The controller is a single `CommandPS5Controller(0)`. Buttons use the named WPILib methods. Stick inputs intentionally use raw indices so the simulator matches the requested native mapping rather than the standard WPILib axis enumeration.

| Raw axis | Input | Robot command |
| --- | --- | --- |
| 0 | Left stick horizontal | `-getRawAxis(0)`, positive toward field +Y |
| 1 | Left stick vertical | `-getRawAxis(1)`, positive toward field +X |
| 3 | Right stick horizontal | `-getRawAxis(3)`, positive counterclockwise |
| 2 | Unused | No rotation command |

In Robot Simulation, drag the correct DualSense device from System Joysticks into Joystick[0]. Disable **Map gamepad** if present. Some Linux devices also expose the touchpad or motion sensors as separate joysticks. Choose the entry whose axes respond as described above. All three driving axes should be close to zero at rest. Verify the raw readings before enabling Teleoperated. This configuration is specific to the requested axis layout, not a universal DualSense mapping.

| Button | Behavior |
| --- | --- |
| R1 | Hold for memory-assisted search |
| L1 | Hold for camera-only search |
| Triangle | Reset robot pose, map and gamepieces |
| Circle | Remove the first gamepiece, when R1 is not held |
| Cross | Toggle drivetrain speed mode |

R1 has priority if both search buttons are down. Releasing the search button returns control to the driver. The manual command requires enabled teleop and a connected joystick with sufficient axes and buttons. Loss of the controller cancels a held search. The Swerve retains its translation shaping, quadratic rotation and heading hold.

## AdvantageScope (2D)

Connect to localhost using live NT4. Use the 2D Field tab to avoid the additional 3D rendering overhead.

| Field under `/AdvantageKit/RealOutputs` | Visualization |
| --- | --- |
| `SGL/2D/Robot` | Robot |
| `SGL/Visiveis` | Visible gamepiece positions |
| `SGL/Memoria` | Remembered gamepiece positions |
| `SGL/Alvo` | Selected target |
| `SGL/Gabarito` | Simulated ground truth |

Use independent marker/pose layers rather than a trajectory joining unrelated pieces. The same information is also available in the Field2d at `/SmartDashboard/SGL/Campo`. The `MostrarGabarito` flag only controls the displayed reference positions.

### Spatial overlays

Add the following layers from `/AdvantageKit/RealOutputs/SGL/2D` to the same 2D Field tab. The display colors are configured in AdvantageScope, not encoded in the log.

| Topic | Object type | Suggested color |
| --- | --- | --- |
| `CameraFOV` | Trajectory | Cyan |
| `RobotTrail` | Trajectory | Blue |
| `TargetBearing` | Trajectory | Red |
| `ActiveTarget` | Independent marker/pose | Red |
| `MemoryHigh` | Independent marker/pose | Orange |
| `MemoryLow` | Independent marker/pose | Gray |

Use `SGL/Visiveis` as the green marker layer, and optionally `SGL/Gabarito` in a neutral color. Hide the original `SGL/Memoria` and `SGL/Alvo` layers if using their new alternatives; otherwise the markers would overlap. Choose a field with the matching dimensions, keep the blue origin, and use the camera locked to the robot if desired.

The cyan outline is the nominal 70° field of view and 5 m range projected from the estimated robot pose. It is not a camera detection or a map of obstacles. The red bearing is a straight reference line to the currently locked target, not a planned drive path. It disappears when the search ends, or when the target is lost. The trail retains up to 120 spatial samples and is reset between trials. Memory is broken into colors at a confidence score of 0.5. The score is a heuristic, not a calibrated probability.

Additional scalar fields in the same namespace are `TargetLocked`, `TargetConfidence`, `TargetDistance_m` and `TargetAge_s`. Distance and age are -1 when no target is locked. Plot the locked flag as a discrete field and the other values in a separate graph if needed.

In Line Graph, select the scalar topics directly under `/SmartDashboard/SGL`, not the pose arrays nested under `Campo`.

| Topic | Graph destination | Meaning |
| --- | --- | --- |
| `Visiveis` | Left Axis | Visible count |
| `Memoria` | Left Axis | Remembered count |
| `TempoBusca_s` | Right Axis | Search elapsed seconds |
| `Estado` | Discrete Fields | Search phase |
| `AlvoID` | Discrete Fields | Selected target ID |
| `ControleTeleop` | Discrete Fields | Driver input enabled |
| `Controller/Forward`, `Strafe`, `Rotation` | Separate Line Graph | Signed joystick inputs before shaping |

The `Mapa` array repeats six values per track: ID, x, y, confidence score, age in seconds and visibility (0 or 1). Existing Portuguese topic names and phase strings remain unchanged to preserve saved layouts and replay compatibility.

## Repeatable autonomous scenarios

Select a routine in `SGL/Autonomo` while disabled, then enable Autonomous. Reset the scenario before each trial. Adjust `SGL/GiroInicialGraus` before reset to choose a signed angle between 45° and 150° in magnitude.

- **SGL | Memoria** — observe, rotate away, then use memory.
- **SGL | So camera** — same setup, camera-only search.
- **SGL | Peca retirada** — remove the first gamepiece after rotation and test rejection.
- **TrackingFuel** — existing PathPlanner route followed by the named search command.
- **AutoSquare** — existing trajectory regression.

The integration test runs the HAL, simulated modules and command scheduler at 20 ms intervals. Each routine has a 15 s window. Arrival requires estimated distance at most 0.55 m and angular error below 0.14 rad; the test also checks the final pose within 0.65 m of a piece. Collision, collection, complete slip dynamics and camera latency are not modeled.

To regenerate the 19 trial rows and five replays from the Java tests:

```bash
SGL_REPLAY=1 bash gradlew test --tests frc.robot.SglSimulationTest --rerun-tasks --console=plain > ensaio.log && python3 docs/exportar.py < ensaio.log
```

The HTML replay runs locally in a browser. It samples the +115° trials at 10 Hz. Free-drive mode is a separate kinematic illustration using WASD, Q/E and Space, or a browser gamepad with its own standard axis mapping. The research numbers come from the Java integration tests, not this browser illustration.
