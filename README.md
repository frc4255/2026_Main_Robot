# FRC Team 4255: 2026 Competition Robot

Java/WPILib code for the Robodores' 2026 robot. The robot tracks its own position, chooses a target from where it is on the field, and sets its turret, hood, and flywheel to make the shot. Code supports both simulated and teleoperated states.

## Features

- **Position Estimation.** Wheel odometry and gyro data are combined with vision estimation from two cameras mounted on the front swerve modules.
- **Autonomous target selection.** In its own alliance zone, the robot aims at the hub. Elsewhere, it aims at one of two passing ("shuttle") spots. The robot is aware of obstacles like the hub and will select a new target based on those obstacles.
- **Autonomous Aiming.** Hood angle and flywheel speed are interpolated from a table of shot data.
- **Subsystem Coordination: ** Supervisor decides what the intake, spindexer, hood, and flywheel do, ensuring that conflicting commands aren't called at the same time.
- **Autonomous routines.** Choreo trajectories are followed with feedforward plus PID on x, y, and heading. Autos are stitched together from sets of paths (begin, middle, end), enabling the creation of significantly more paths fitting a wide range of plans, while being adaptable to other team's autos. 

## Code Logic

```
cameras -> VisionSubsystem -+
                            +-> Swerve (pose estimate) -> RobotState -> target and shot setpoints
wheels + gyro --------------+                                 |
                                                  +-----------+-----------+
                                                  v                       v
driver buttons ------------------------------> Supervisor           AutoAimTurret
                                                  |                       |
                                    intake, spindexer, hood, flywheel   turret
```

| Path in `src/main/java/frc/robot` | Purpose |
|---|---|
| `RobotState.java` | Shared pose, target choice, shot setpoints, turret angle selection |
| `Supervisor.java` | Driver-controlled modes: idle, intake, shoot, eject, unjam, post-shot, stow |
| `Swerve/`, `subsystems/` | One folder per mechanism |
| `sim/` | Simulated cameras and 3D mechanism poses |
| `tuning/` | Gains and test setpoints that can be changed from the dashboard |
| `autos/`, `commands/Auto/` | Autonomous routines |

## Design decisions

The primary goal when designing the software for our 2026 robot was to enable as much autonomous behavior as possible. Ultimately, the robot operated mostly autonomously. The driver controlled its motion and used buttons to indicate when the robot should intake and/or shoot.

### Inputs and Outputs are separated from subsystem logic

Each mechanism talks to an interface, such as `TurretIO`, with a real version and a simulated version. The control code then executes both indiscriminately.

- **Benefit:** features could be tested and verified without hardware.
- **Cost:** mechanisms became significantly more complicated to write. Simulation is only accurate to the code logic and thus cannot account for other issues. 

### Interpolation table of shots instead of a physics model

We tried a physics-based shot model, but opted for a table of distances, hood angles, and flywheel speeds measured on the physical robot as our limited manpower and resources prevented us from fully developing the model in the timeframe necessary for competition.

- **Benefit:** the table captures effects that are hard to model and makes tuning extremely simple and fast.
- **Cost:** it is only reliable inside the measured range, and has to be redone with physical changes to the robot.

### Shooting while driving

We built velocity compensation, which adjusts the turret angle and flywheel speed for the robot's motion so the ball still reaches the target. `VectorAdditionShootOnTheFly` contains the solver.

We removed it from the final competition code because we ran out of time to tune it. The competition version aims as if the robot is still.

- **Benefit:** the final robot only ran tested and tuned code.
- **Cost:** shots taken while moving are less accurate, meaning robot velocity had to be reduced. 

### Robot Supervisor

In driver control, modes have a fixed priority: unjam, eject, stow, shoot, then intake. During autonomous, the supervisor is not used as behavior is predetermined.

- **Benefit:** when two buttons are held, the result is predictable.
- **Cost:** implementing new behavior is more complicated.

### Turret wrap-around

The turret can turn up to 380 degrees.

- `RobotState` checks every equivalent angle, picks the closest one the turret can reach, and clamps to the limits if there isn't one.
- `Turret` uses a trapezoidal motion profile for moves over 30 degrees and PID for tracking.
- During a long wrap, small goal changes are ignored so the turret doesn't reverse partway.

### Filtering camera measurements

A camera's position estimate is rejected if it falls outside the field, is at an impossible height, or comes from a single ambiguous tag. Accepted estimates count for less when tags are farther away, and for more when several are visible.

## Run it

You need the [WPILib 2026 tools](https://docs.wpilib.org/), which include Java 17.

```bash
git clone https://github.com/frc4255/2026_Main_Robot.git
cd 2026_Main_Robot
./gradlew build
./gradlew simulateJava
```

On Windows, use `gradlew.bat` instead of `./gradlew`. You can also run **WPILib: Simulate Robot Code** in WPILib VS Code.

### See it in 3D

We view the robot's CAD model in AdvantageScope, which moves the model using the telemetry this code publishes. This works with the simulator and with data from the real robot, so we can compare the two.

Connect AdvantageScope and open `Swerve/FusedPose` for the robot's position. In simulation, `Sim/Mechanism3d/Components` also moves the turret, hood, intake, and spindexer. The CAD files are stored on our computers, not in this repo. `src/main/deploy/mechanisms3d/README.txt` explains how to set up your own (each component will have to have its position configured in a .json file).

To deploy, connect to the robot and run `./gradlew deploy`.

## Driver controls

| Button | Action |
|---|---|
| Right bumper (hold) | Aim and shoot | -> robot aims automatically, and begins shooting when ready
| Left bumper (hold) | Intake | -> intake extends and rollers begin spinning
| X / Y (hold) | Eject / unjam |
| B | Stow on or off | -> intake fully retracts into robot for defense
| A | Cycle target: automatic, hub, shuttle | -> optional: manual control of targeting
| Triggers | Move the intake in or out manually |
| Start / Back | Reset heading/drive robot-relative (hold) |

## Logging and tuning

AdvantageKit logs sensor inputs, targets, and setpoints on the robot and in simulation. Simulation logs are saved in `logs/`. Turning on tuning mode from the dashboard hands control to test setpoints, so gains and shots can be adjusted without redeploying.

## Current limitations

- **Moving-shot compensation is not active.** See "Shooting while driving" above.
- **Autonomous aiming during the autonomous period is untested on the robot.** The fix that aims the turret during autonomous was merged after the season.
- **Motor fault detection is a placeholder.** The check runs but is not connected to real fault signals.
- **`docs/shooting-interpolation-guide.md` is partly out of date.** It describes the earlier physics and moving-shot versions.

## Credits

Built by FRC Team 4255, the Robodores.

- **Radmehr**: Co-Captain, Programming lead
- **Mikayla Fisher** Co-Captain, CAD Lead
- **Juha**: Programmer

Commits made with AI assistance are marked as co-authored in the Git history.
