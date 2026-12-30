# Experiment notebook — December 30, 2026

## Field coordinates rather than camera angles

Saving a bearing alone is not very useful after the robot turns. I chose to store positions in field coordinates instead. If the robot is at (2, 4), facing positive X, and detects a ball 3 m ahead, the estimated ball position is (5, 4). Turning in place should not change that position.

The simulated camera adds noise to distance and bearing. The [Localizer](../src/main/java/frc/robot/sharks/sgl/Localizer.java) transforms observations using estimated odometry. Ground truth is reserved for the simulated camera and evaluation, never supplied directly to the localization algorithm.

## Tracking the same piece over time

At approximately 10 frames per second, a single ball could produce 20 observations in two seconds. I associate observations with the closest track within 0.35 m. An update retains 65% of the old position and uses 35% of the new measurement. Each track accepts at most one observation per frame.

Two observations are required before target selection. The confidence score reaches its initial maximum at three observations, then decays with age. Tracks expire after 15 s. This score is a heuristic, not a calibrated probability. Closely spaced or moving pieces could still cause identity swaps.

## Trial 01 — correcting an unfair comparison

The robot observes the field for 0.6 s, rotates across the configured threshold, brakes and waits 0.35 s. The search timer then starts. Actual rotation can slightly exceed the threshold because of the drivetrain dynamics.

The initial camera-only scan ran at 1.25 rad/s while the memory search could turn at 3 rad/s. After matching the speed limits, the camera-only time fell from 5.32 s to 3.70 s. The original comparison is excluded from the results below.

## Trial 02 — eight angles, two strategies

| Initial turn | SGL | Camera only | Camera minus SGL |
| ---: | ---: | ---: | ---: |
| −150° | 3.20 s | 3.58 s | +0.38 s |
| −115° | 2.98 s | 3.00 s | +0.02 s |
| −90° | 2.84 s | 2.86 s | +0.02 s |
| −60° | 2.66 s | 3.24 s | +0.58 s |
| +60° | 2.70 s | 2.52 s | −0.18 s |
| +90° | 2.88 s | 3.86 s | +0.98 s |
| +115° | 3.04 s | 3.70 s | +0.66 s |
| +150° | 3.26 s | 3.90 s | +0.64 s |

Means were 2.945 s and 3.3325 s respectively, or an 11.6% reduction for this set when reaching any piece counts as success. At +60°, the two strategies reached different pieces. The final coordinates are in the [CSV](angulos.csv).

Deterministic simulation is useful for detecting regressions, but rerunning the same seed does not add independent samples.

## Trial 03 — stale memory

The first gamepiece was removed after the +115° turn. Search terminated with `Ausente` (missing) in 1.62 s. The robot remained at its original location to millimeter rounding. The rejection timer starts once bearing error is below 0.19 rad and the predicted target is within the camera's range. A remembered target beyond 5 m may instead time out after 9 s.

The 650 ms confirmation window remains a hypothesis. A real camera can temporarily miss an existing ball. I need to measure that behavior before using the threshold in competition.

## Trial 04 — existing autonomous routines

TrackingFuel ran GoForward through PathPlanner and then invoked SGL. The measured search phase took 1.60 s, ending at (3.450, 7.149) m.

AutoSquare ended at (1.257, 7.379) m after 15 s, compared with the initial reference of (1.257, 7.380) m. Its search time is zero because it does not invoke SGL. This millimeter-scale difference is internal to the model, not a measured physical accuracy.

## Next steps

The competition policy I want to investigate is normal path following, followed by live-vision tracking whenever a target is available. Memory would act only as a fallback when there is no live detection, with bounded reconfirmation time and a safe return to the planned autonomous sequence.

At SENAI, I want to alternate the order of camera-only and memory-assisted trials, film the field from above and record complete collection cycles, including failures and driver interventions. Pieces should be moved, removed or occluded between observations. This is the evidence needed to decide whether the additional complexity is justified. Physical measurements and mentor evaluation are still pending.
