# Code

## Dependency baseline

This branch uses stable 2026 libraries for the legacy roboRIO control system.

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

## Changelog

Newest entries first. Use local time, 24-hour clock.
Add an entry before handing off or going to sleep.

### Nov 27, ~23:30 — Example — Intake
- Changed: Added intake speed control and driver button bindings.
- Tested: Builds; ran on robot. Intake direction is correct.
- Watch out: Current limit is still a guess. Not tested with a game piece.
- Next: Tune current limit and check for jams.

### Nov 27, ~12:30 — Andrew — Whole Project
- Changed: Created base project from old 2026 Ri3D code.
- Tested: Used simulator.
- Watch out: Whole subsystems will change. drivebase will likely be the same.
- Next: Architect entire codebase once a robot design has been settled. I'd like to try
        using a state-machine architecture to keep things clean.