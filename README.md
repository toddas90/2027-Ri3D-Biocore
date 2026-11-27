# Code

## Dependency baseline

This branch uses stable 2026 libraries for the legacy roboRIO control system.
It is a starting point for 2027 Ri3D, not a migration to SystemCore or the 2027
alpha libraries.

| Dependency | Version |
| --- | --- |
| WPILib / GradleRIO | 2026.2.1 |
| REVLib | 2026.0.5 |
| PhotonLib / PhotonVision | v2026.3.4 |
| AdvantageKit | 26.0.2 |
| CTRE Phoenix 5 | 5.36.0 |
| CTRE Phoenix 6 | 26.3.1 |
| Studica (legacy navX) | 2026.0.0 |
| JUnit Jupiter | 5.14.5 |

Phoenix 6 supplies the low-level libraries required by Phoenix 5; adding it does
not change the robot's motor controller configuration. Studica 2026.0.0 is the
latest 2026 release of the legacy AHRS library used by the MXP SPI navX.
StudicaLib's newer releases target a different API and are not a drop-in update.
WPILib New Commands follows the WPILib version automatically. JUnit stays on the
latest 5.x release compatible with the existing Gradle test runner.

Use JDK 17 (for example, the JDK bundled with WPILib 2026) to build:

```sh
./gradlew build
```

The Gradle wrapper stays at 8.11, matching GradleRIO 2026.2.1. It cannot run on
Java 25. A compatible build environment can be installed separately in distrobox.

PhotonLib and AdvantageKit update URLs are pinned to their stable 2026 releases
because their rolling URLs now offer 2027 alphas. When deploying, update the
PhotonVision coprocessor to v2026.3.4 as well, and verify the roboRIO image and
vendor device firmware against the 2026 release requirements. Dependency changes
do not install or update device firmware.

## Vision Stuff

### Tower April Tags
**Blue**: 
Right Far: 18
Right Close: 27
Front Right: 26
Front Left: 25
Left Close: 24
Left Far: 21
Back Right: 19
Back Left: 20

**Red**:
Right Far: 2
Right Close: 11
Front Right: 10
Front Left: 9
Left Close: 8
Left Far: 5
Back Right: 3
Back Left: 4

### Andrew Notes (end of night 1):
Added a drive subsystem and the vision subsystem from Advantage Kit.

Have pose estimation using vision. Simulation is fully set up to support driving and vision targets.

Currently am not doing anything with april tags in terms of aligning, targeting, etc. Auto is possible with Pathplanner/Pathweaver/Choreo/etc due to pose estimation.

None of the physical drive/vision constants are defined due to not having a robot.

PhotonVision on the orange pi (backpack) needs to match the version in the
dependency baseline above.

The navX and PhotonLib dependencies now use stable 2026 releases.

Rio needs to be updated once it has power and is able.

Vision improvements and Auto pathing can be completely done right now while we don't have a robot to work with. Once mechanisms are better defined we can write those.

### Andrew Notes (end of night 2):
Got physics calculations for shooter working (seems like). Constant auto-lock on the hub unless otherwise told.
Hood angle, turret angle, and flywheel velocity all calculated as needed. Hopefully takes motion into account.
The movement compensation is a little jank. ie: can't actually shoot through the lift, but while moving it allows it?

Very tired implementation of climb code. Probably doesn't work. Skeleton of Intake code created.

TODO:
1. Intake subsystem (create)
2. Climb subsystem (sim testing and tuning)
3. Shooter subsystem (real testing and tuning)
4. Drive subsystem (real testing and tuning)
5. Vision subsystem (Photonvision setup, real testing and tuning)
6. Verify device firmware and the roboRIO image for the dependency baseline above.
7. Clean up scattered constants
8. Map out all of the devices
9. Probably forgetting things
10. Fix controls, they're a bit jank atm