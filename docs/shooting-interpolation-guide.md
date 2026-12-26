# Shooting + Shoot-On-The-Fly Interpolation Guide

## 1) What the current code does
- The interpolation table is **distance -> hood angle only**.
- Flywheel RPM is computed from physics, not looked up in the table.
- Shoot-on-the-fly uses velocity compensation (lead + radial-speed RPM compensation).

Active code path:
- `Constants.ShotParameters.SHOT_LOOKUP` seeds the table.
- `ShotModel.calculate(...)` computes:
  - compensated turret yaw
  - compensated range
  - hood angle from table
  - flywheel RPM from physics constants
- `Supervisor.handleShooting()` commands flywheel + hood from `RobotState`.

## 2) Data you need to collect

### A. Interpolation table data (required)
Collect pairs of:
- `distance_m` (horizontal shooter-to-hub distance)
- `hood_deg` (hood angle that scores reliably at that distance)

Recommended:
- 6-10 distances across your scoring range (for example every 0.5 m).
- 5-10 shots per distance.
- Record make %, miss high/low.

### B. Physics constants (required for RPM quality)
Collect/verify:
- `HUB_HEIGHT_ABOVE_SHOOTER_METERS` (hub opening height minus shooter exit height)
- `FLYWHEEL_WHEEL_DIAMETER_METERS` (effective contact diameter)
- `FLYWHEEL_EFFICIENCY` (empirical fudge factor for slip/compression)

### C. Shoot-on-the-fly validation data (required to trust moving shots)
For moving-shot test passes, log:
- `robot_vx_mps`, `robot_vy_mps`
- `robot_omega_radps`
- `distance_m` and `compensated_range_m`
- commanded `hood_deg`, commanded `flywheel_rpm`, commanded turret yaw
- shot result (made/missed, miss direction)

## 3) About your diagonal question
- Yes, a **diagonal line out from the hub is fine**.
- Because the table is 1D by distance, any radial line from the hub center works.
- Best practice: start with one clean radial line (your diagonal), then validate at a second heading to confirm no hidden bias.

## 4) Where constants and setpoints are in code

Main shot tuning constants:
- `src/main/java/frc/robot/Constants.java`
  - `ShotParameters.SHOT_LOOKUP`
  - `ShotParameters.MAX_RANGE_METERS`
  - `ShotParameters.HUB_HEIGHT_ABOVE_SHOOTER_METERS`
  - `ShotParameters.FLYWHEEL_WHEEL_DIAMETER_METERS`
  - `ShotParameters.FLYWHEEL_EFFICIENCY`

Shooter mechanism constants:
- `src/main/java/frc/robot/subsystems/Shooter/ShooterConstants.java`
  - `FlyWheel` PID/FF and limits
  - `VariableHood` limits and PID/FF
  - `Turret` limits/profile/FF

Shot model + interpolation behavior:
- `src/main/java/frc/robot/util/ShotModel.java`
- `src/main/java/frc/robot/util/InterpolatingTable.java`

Where shoot mode actually applies setpoints:
- `src/main/java/frc/robot/Supervisor.java` (`handleShooting`)
- `src/main/java/frc/robot/RobotState.java` (`getShotSetpoint`, `calculateTurretControl`)
- `src/main/java/frc/robot/commands/Shooter/AutoAimTurret.java`

Hub target location:
- `src/main/java/frc/robot/FieldLayout.java` (`Hub.HUB_CENTER`)

## 5) Practical tuning procedure
1. Measure and update geometry constants first (`HUB_HEIGHT...`, wheel diameter).
2. Enable tuning mode and use hood sweep + shot model RPM to find best hood angles at each distance.
3. Replace `SHOT_LOOKUP` entries with your measured `(distance, hood)` points.
4. Tune `FLYWHEEL_EFFICIENCY` using a mid-range reference shot first, then verify near/far.
5. Run shoot-on-the-fly passes:
   - toward hub
   - away from hub
   - lateral left/right
   at multiple speeds.
6. If moving shots miss consistently:
   - high/low misses: adjust `FLYWHEEL_EFFICIENCY` and/or table hood points
   - side misses: inspect lead compensation logs and turret dynamics
7. Watch `ShotModel/PhysicsGuardActive`; if true, your hood point is too low for that distance.
