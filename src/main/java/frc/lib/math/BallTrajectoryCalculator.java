package frc.lib.math;

/**
 * A utility for predicting the horizontal and vertical motion of a launched ball
 * in the presence of quadratic air resistance. The ball
 * is assumed to experience a drag force proportional to its speed squared and
 * gravity acts downward.  All angles are specified in degrees for ease of use
 * but are converted internally to radians.
 */
public final class BallTrajectoryCalculator {
    /*
     * These fields represent the relative position of the target in the
     * shooter’s coordinate system.  They are computed internally from the
     * absolute target position, the robot’s pose on the field and the
     * mechanical offset between the robot origin and the muzzle of the
     * shooter.  x_i1 and y_i1 correspond to the horizontal displacement from
     * the shooter to the target while z_i is the height of the ball above
     * ground at the moment of launch.  Callers should not set these
     * directly; instead use the {@link #configure} method to provide
     * absolute field coordinates and the shooter offset.
     */
    private double x_i1;
    private double y_i1;
    private double z_i;

    // Ball velocity relative to the robot at the muzzle (m/s)
    private double v_i;

    // Linear speed of the robot chassis (m/s)
    private double v_b;

    // Launch pitch angle in radians (0 is horizontal, positive pitches up)
    private double theta_v;

    // Robot’s current heading in radians (0 is field‑x, CCW positive)
    private double theta_b;

    // Delay between vision measurement and when the ball leaves the shooter (s)
    private double t_h;

    /*
     * Internal values derived from the above inputs.  xi/yi correspond to the
     * effective horizontal coordinates of the target at the moment of launch,
     * theta_h is the turret yaw angle required to aim at that target, and v
     * is the magnitude of the ball’s velocity with respect to the field once
     * the robot’s motion has been taken into account.
     */
    private double xi;
    private double yi;
    private double theta_h;
    private double v;

    /*
     * Physical constants.  These match the values used in the Desmos model.
     *
     * ρ      – density of air (kg/m³)
     * C_D    – drag coefficient of the spherical game piece
     * radius – radius of the ball (m)
     * m      – mass of the ball (kg)
     * g      – gravitational acceleration (m/s²)
     */
    private static final double AIR_DENSITY = 1.206;
    private static final double DRAG_COEFFICIENT = 0.45;
    private static final double BALL_RADIUS = 0.15;
    private static final double BALL_MASS = 0.226796;
    private static final double GRAVITY = 10.0;

    // Simulation parameters: step size and maximum simulation time (s)
    private double dt = 0.01;
    private double tMax = 5.0;

    // Pre‑computed constants for drag and weight
    private final double area;
    private final double dragConstant;
    private final double weight;

    /*
     * The following fields store the absolute pose of the robot and target
     * along with the shooter’s offset.  They are used to derive the
     * relative launch position x_i1/y_i1/z_i and to convert the simulated
     * horizontal travel back into absolute field coordinates.  All angles are
     * specified in degrees for the convenience of callers.
     */
    private double robotX;
    private double robotY;
    private double robotZ;

    private double targetX;
    private double targetY;
    private double targetZ;

    private double offsetX;
    private double offsetY;
    private double offsetZ;

    // Cached launch point in field coordinates computed from robot pose and offset
    private double ballX;
    private double ballY;
    private double ballZ;

    // Optional stopping height for the simulation.  If useTargetHeight is
    // true then the vertical integration terminates when the ball’s height
    // reaches this value (measured from the ground).  This allows the
    // calculator to predict the horizontal distance when the ball crosses a
    // specified goal height.  When false the integration runs until the
    // ball hits the ground (height ≤ 0).
    private boolean useTargetHeight;
    private double targetHeight;

    /**
     * Constructs a new calculator.  The physical constants are fixed but
     * simulation parameters such as dt and tMax can be altered via their
     * respective setters if finer or coarser integration steps are desired.
     */
    public BallTrajectoryCalculator() {
        // cross‑sectional area of the ball
        area = Math.PI * BALL_RADIUS * BALL_RADIUS;
        // constant factor in quadratic drag: ½·ρ·C_D·A
        dragConstant = 0.5 * AIR_DENSITY * DRAG_COEFFICIENT * area;
        // gravitational force = m·g
        weight = BALL_MASS * GRAVITY;
    }

    /**
     * Sets the measurements and conditions for the next calculation.  Angles
     * supplied in degrees are converted internally to radians.
     *
     * @param x_i1      initial x coordinate of the target (m)
     * @param y_i1      initial y coordinate of the target (m)
     * @param z_i       initial height of the ball above the ground (m)
     * @param v_i       muzzle velocity of the ball relative to the robot (m/s)
     * @param v_b       speed of the robot (m/s)
     * @param theta_v   launch pitch angle in degrees
     * @param theta_b   robot heading angle in degrees
     * @param t_h       delay between detection and launch (s)
     */
    public void setInitialConditions(double x_i1, double y_i1, double z_i,
                                     double v_i, double v_b,
                                     double theta_v, double theta_b,
                                     double t_h) {
        this.x_i1 = x_i1;
        this.y_i1 = y_i1;
        this.z_i = z_i;
        this.v_i = v_i;
        this.v_b = v_b;
        // convert to radians for internal use
        this.theta_v = Math.toRadians(theta_v);
        this.theta_b = Math.toRadians(theta_b);
        this.t_h = t_h;
        // default to ground impact when target height is not provided
        this.useTargetHeight = false;
        this.targetHeight = 0.0;
    }

    /**
     * Configures the calculator using absolute field coordinates.  This
     * convenience method accepts the robot’s pose, the mechanical offset
     * between the robot origin and the muzzle of the shooter, and the
     * location of the target.  It computes the ball’s launch point in field
     * coordinates, derives the relative horizontal displacement to the target
     * and delegates to {@link #setInitialConditions(double, double, double,
     * double, double, double, double, double)}.  All angles are supplied
     * in degrees.
     *
     * @param targetX  x coordinate of the target on the field (m)
     * @param targetY  y coordinate of the target on the field (m)
     * @param targetZ  z coordinate of the target on the field (m).  If this
     *                 value is positive the vertical integration will stop when
     *                 the ball’s height falls to {@code targetZ}, allowing the
     *                 caller to compute the distance to a raised goal.  Non‑positive
     *                 values disable this feature and the simulation will run
     *                 until the ball hits the ground.
     * @param robotX   x coordinate of the robot on the field (m)
     * @param robotY   y coordinate of the robot on the field (m)
     * @param robotZ   z coordinate of the robot on the field (m)
     * @param offsetX  x offset of the shooter muzzle relative to the robot origin (m)
     * @param offsetY  y offset of the shooter muzzle relative to the robot origin (m)
     * @param offsetZ  z offset of the shooter muzzle relative to the robot origin (m)
     * @param v_i      muzzle velocity of the ball relative to the robot (m/s)
     * @param v_b      linear speed of the robot chassis (m/s)
     * @param theta_v  launch pitch angle in degrees (0 = horizontal)
     * @param theta_b  robot heading in degrees (0 = field x, positive CCW)
     * @param t_h      delay between vision measurement and launch (s)
     */
    public void configure(double targetX, double targetY, double targetZ,
                          double robotX, double robotY, double robotZ,
                          double offsetX, double offsetY, double offsetZ,
                          double v_i, double v_b,
                          double theta_v, double theta_b,
                          double t_h) {
        this.targetX = targetX;
        this.targetY = targetY;
        this.targetZ = targetZ;
        this.robotX = robotX;
        this.robotY = robotY;
        this.robotZ = robotZ;
        this.offsetX = offsetX;
        this.offsetY = offsetY;
        this.offsetZ = offsetZ;
        // Determine whether to stop the simulation at a particular height.
        // A positive targetZ indicates the desired hit height above the ground.
        // Non‑positive values (≤ 0) disable the height stopping condition.
        if (targetZ > 0.0) {
            this.useTargetHeight = true;
            this.targetHeight = targetZ;
        } else {
            this.useTargetHeight = false;
            this.targetHeight = 0.0;
        }
        // compute the ball’s launch point in field coordinates by rotating the
        // shooter offset around the robot’s heading and adding it to the
        // robot’s position.  The rotation accounts for the robot’s yaw only
        // (pitch and roll are assumed negligible for targeting purposes).
        double headingRad = Math.toRadians(theta_b);
        this.ballX = robotX + offsetX * Math.cos(headingRad) - offsetY * Math.sin(headingRad);
        this.ballY = robotY + offsetX * Math.sin(headingRad) + offsetY * Math.cos(headingRad);
        this.ballZ = robotZ + offsetZ;
        // derive the relative displacement from the muzzle to the target.  For
        // the horizontal components we subtract the ball’s position from the
        // absolute target position.  The vertical component z_i is simply the
        // height of the ball at launch.
        double relX = targetX - this.ballX;
        double relY = targetY - this.ballY;
        double relZ = this.ballZ;
        // delegate to the original setter to populate the rest of the fields.
        setInitialConditions(relX, relY, relZ, v_i, v_b, theta_v, theta_b, t_h);
    }

    /**
     * Optional: override the numerical integration step.  Smaller values will
     * increase accuracy at the cost of computation time.
     */
    public void setTimeStep(double dt) {
        if (dt <= 0) {
            throw new IllegalArgumentException("Time step must be positive");
        }
        this.dt = dt;
    }

    /**
     * Optional: override the maximum integration time.  The simulation will
     * terminate earlier if the ball hits the ground.
     */
    public void setMaxTime(double tMax) {
        if (tMax <= 0) {
            throw new IllegalArgumentException("Maximum time must be positive");
        }
        this.tMax = tMax;
    }

    /**
     * Computes the effective horizontal target position at the moment the ball
     * leaves the shooter.  The target’s measured coordinates (x_i1, y_i1) are
     * adjusted for the time delay t_h and the robot’s motion v_b along its
     * heading theta_b.  After calling this method the fields {@link #xi}
     * and {@link #yi} contain these updated coordinates.
     */
    public void computeLaunchCoordinates() {
        // If there is a delay before firing, the robot moves forwards and
        // therefore the relative coordinates of the goal change.
        xi = x_i1 - (t_h * v_b * Math.cos(theta_b));
        yi = y_i1 - (t_h * v_b * Math.sin(theta_b));
    }

    /**
     * Determines the turret yaw angle required to align the shooter with the
     * target.  The formula used here is a direct transcription of the
     * Desmos expression for θ_h, derived by resolving the relative motion of
     * the robot and the ball’s initial velocity.  This method assumes
     * {@link #computeLaunchCoordinates()} has already been called.
     */
    public void computeTurretAngle() {
        // project the vector difference between the robot and the target onto
        // the robot’s heading to obtain the horizontal error.  The arcsin
        // formulation comes from the law of sines in the velocity triangle.
        double numer = yi * v_b * Math.cos(theta_b) - xi * v_b * Math.sin(theta_b);
        double denom = v_i * Math.cos(theta_v) * Math.hypot(xi, yi);
        // avoid division by zero or invalid asin arguments.  If denom is zero
        // (e.g. the ball is shot straight up or the target lies directly
        // above/below), the first term vanishes and the turret should simply
        // aim directly at the target’s horizontal bearing.
        if (Math.abs(denom) < 1e-9) {
            // theta_h is just the direction to the target in the x/y plane
            // relative to the robot: atan2(y, x)
            theta_h = Math.atan2(yi, xi);
        } else {
            double ratio = numer / denom;
            // clamp to [-1,1] to avoid NaNs from asin due to rounding
            ratio = Math.max(-1.0, Math.min(1.0, ratio));
            double arcsinTerm = Math.asin(ratio);
            double arctanTerm = Math.atan2(-yi, xi);
            theta_h = arcsinTerm - arctanTerm;
        }
    }

    /**
     * Computes the ball’s speed relative to the field at launch by combining
     * the robot’s velocity vector with the ball’s muzzle velocity vector by
     * resolving both into field-frame components and summing them.
     */
    public void computeFieldRelativeSpeed() {
        // Resolve the muzzle and chassis velocities into field-frame components
        // and sum them to obtain the launch velocity vector.
        double muzzleHorizontal = v_i * Math.cos(theta_v);
        double muzzleYaw = theta_b + theta_h;
        double muzzleVx = muzzleHorizontal * Math.cos(muzzleYaw);
        double muzzleVy = muzzleHorizontal * Math.sin(muzzleYaw);
        double muzzleVz = v_i * Math.sin(theta_v);

        double robotVx = v_b * Math.cos(theta_b);
        double robotVy = v_b * Math.sin(theta_b);
        // robot has no vertical velocity component in this model

        double totalVx = muzzleVx + robotVx;
        double totalVy = muzzleVy + robotVy;
        double totalVz = muzzleVz;
        v = Math.sqrt(totalVx * totalVx + totalVy * totalVy + totalVz * totalVz);
    }

    /**
     * Returns the turret yaw angle θₕ in degrees once computed via
     * {@link #computeTurretAngle()}.  If the angle has not been computed yet
     * this method returns 0.
     */
    public double getTurretAngleDegrees() {
        return Math.toDegrees(theta_h);
    }

    /**
     * Returns the ball’s speed relative to the field at launch (m/s).  Call
     * {@link #computeFieldRelativeSpeed()} before using this value.
     */
    public double getFieldRelativeSpeed() {
        return v;
    }

    /**
     * Numerically integrates the ball’s equations of motion in the vertical
     * plane using a simple trapezoidal scheme.  At each time step the
     * instantaneous acceleration components due to drag and gravity are
     * computed and used to update the velocity components; the position
     * components are then updated by averaging the old and new velocities.
     *
     * <p>The simulation terminates early if the ball’s height drops to zero or
     * below, indicating it has hit the ground.  The returned array contains
     * the horizontal travel distance along the shooter’s forward axis and the
     * final height at the end of the simulation (which will typically be
     * zero).</p>
     *
     * <p>Note that this integration deals only with the vertical plane.  The
     * caller is responsible for projecting these results into the field
     * coordinate frame using the turret angle and the robot’s heading.</p>
     *
     * If a positive {@code targetZ} was provided to {@link #configure}, the
     * integration will terminate early when the ball’s height drops to that
     * value.  Otherwise the integration continues until the ball hits the
     * ground (height ≤ 0).  The returned array contains three values: the
     * horizontal distance travelled in the shooter’s plane, the height at
     * the stopping point (either {@code targetZ} or 0), and the elapsed time.
     *
     * @return an array {horizontalDistance, heightAtStop, time} where the
     *         second element is the height at which the simulation stopped
     */
    public double[] simulateVerticalTrajectory() {
        // initial horizontal velocity in the shooter’s plane combines the
        // robot’s speed along the turret direction and the muzzle’s horizontal
        // component.  The turret yaw theta_h is measured relative to the robot
        // heading, so the robot’s projection onto the turret axis is v_b*cos(theta_h).
        double vx = v_b * Math.cos(theta_h) + v_i * Math.cos(theta_v);
        // initial vertical velocity comes solely from the muzzle velocity
        double vy = v_i * Math.sin(theta_v);
        // initial position: start at the measured launch height
        double x = 0.0;
        double y = z_i;
        double time = 0.0;

        int steps = (int) Math.ceil(tMax / dt);
        // variables to store the previous step's position for interpolation
        double prevX = x;
        double prevY = y;
        double prevTime = time;
        for (int i = 0; i < steps; i++) {
            // magnitude of the velocity vector
            double v1 = Math.hypot(vx, vy);
            // scaled drag coefficient C·v = (½·ρ·C_D·A) * v
            double Cv = dragConstant * v1;

            // accelerations from drag and gravity
            double ax = (Cv * vx) / BALL_MASS;
            double ay = (Cv * vy + weight) / BALL_MASS;

            // update velocities (explicit Euler)
            double newVx = vx - ax * dt;
            double newVy = vy - ay * dt;

            // update positions using trapezoidal integration
            double nextX = x + dt * (newVx + vx) * 0.5;
            double nextY = y + dt * (newVy + vy) * 0.5;

            // increment time
            double nextTime = time + dt;

            // check whether we should stop at a specific height
            if (useTargetHeight) {
                // If the height has dropped below or equal to the target height,
                // linearly interpolate between the previous and current states
                // to estimate the exact crossing point.
                if (nextY <= targetHeight) {
                    if (prevY > targetHeight) {
                        double fraction = (prevY - targetHeight) / (prevY - nextY);
                        // linear interpolation for x and time
                        x = prevX + fraction * (nextX - prevX);
                        y = targetHeight;
                        time = prevTime + fraction * (nextTime - prevTime);
                    } else {
                        // already below the target height; just clamp
                        x = nextX;
                        y = targetHeight;
                        time = nextTime;
                    }
                    return new double[]{x, y, time};
                }
            }

            // update state
            prevX = x;
            prevY = y;
            prevTime = time;
            x = nextX;
            y = nextY;
            vx = newVx;
            vy = newVy;
            time = nextTime;

            // stop if ball reaches or drops below the ground
            if (y <= 0.0) {
                y = 0.0;
                return new double[]{x, y, time};
            }
        }
        // return horizontal distance, final height and flight time
        return new double[]{x, y, time};
    }

    /**
     * Projects the result of {@link #simulateVerticalTrajectory()} into the
     * field coordinate frame.  This method uses the turret angle θₕ and the
     * robot heading θ_b to rotate the horizontal distance travelled by the
     * ball in the shooter plane into an (x, y) pair in field coordinates.
     *
     * @param horizontalDistance the distance travelled in the shooter’s plane
     * @return a two element array containing the x and y offsets in field
     * coordinates relative to the shooter
     */
    private double[] rotateToFieldFrame(double horizontalDistance) {
        // total yaw = robot heading + turret yaw
        double yaw = theta_b + theta_h;
        double dx = horizontalDistance * Math.cos(yaw);
        double dy = horizontalDistance * Math.sin(yaw);
        return new double[]{dx, dy};
    }

    /**
     * Computes the full predicted flight of the ball in field coordinates.  This
     * convenience method executes all the necessary steps: adjusting the target
     * position for robot motion, computing the turret angle and field‑relative
     * speed, integrating the vertical trajectory and then rotating the result
     * back into the field frame.  The returned array contains three values:
     * the absolute landing coordinates (x, y) in the field frame and the
     * actual flight time until the simulation stops.  If a positive goal
     * height was specified in {@link #configure}, the simulation will stop
     * when the ball reaches that height; otherwise it runs until the ball
     * hits the ground.  The returned x and y are absolute positions rather than
     * offsets from the shooter origin.
     *
     * @return an array {finalX, finalY, flightTime}
     */
    public double[] predictLandingPoint() {
        computeLaunchCoordinates();
        computeTurretAngle();
        computeFieldRelativeSpeed();
        // integrate the vertical motion
        double[] vertical = simulateVerticalTrajectory();
        double horizontal = vertical[0];
        // rotate the horizontal travel into the field frame using the turret
        // yaw and the robot’s heading.  The returned offset is relative to
        // the shooter’s muzzle at the moment of launch.  During the delay
        // between detection and launch the robot travels t_h metres at v_b,
        // therefore the muzzle translates accordingly.  We add this
        // translation to the pre‑computed muzzle position (ballX/ballY) and
        // then apply the rotated offset to obtain absolute landing
        // coordinates.
        double[] offset = rotateToFieldFrame(horizontal);
        double ballXAtLaunch = ballX + v_b * Math.cos(theta_b) * t_h;
        double ballYAtLaunch = ballY + v_b * Math.sin(theta_b) * t_h;
        double finalX = ballXAtLaunch + offset[0];
        double finalY = ballYAtLaunch + offset[1];
        // use the actual elapsed time from the vertical integration for the
        // flight time.  horizontal is vertical[0], vertical[2] stores time.
        double flightTime = vertical[2];
        return new double[]{finalX, finalY, flightTime};
    }

    /**
     * Convenience entry point that takes absolute field/robot data, runs the
     * full solution pipeline, and returns the key outputs in a single object.
     */
    public ShotSolution solveShot(double targetX, double targetY, double targetZ,
                                  double robotX, double robotY, double robotZ,
                                  double offsetX, double offsetY, double offsetZ,
                                  double v_i, double v_b,
                                  double theta_v, double theta_b,
                                  double t_h) {
        configure(targetX, targetY, targetZ,
                robotX, robotY, robotZ,
                offsetX, offsetY, offsetZ,
                v_i, v_b, theta_v, theta_b, t_h);
        double[] landing = predictLandingPoint();
        return new ShotSolution(
                landing[0],
                landing[1],
                landing[2],
                getTurretAngleDegrees(),
                getFieldRelativeSpeed()
        );
    }

    /**
     * Immutable value object describing a solved shot.
     */
    public static final class ShotSolution {
        public final double landingX;
        public final double landingY;
        public final double flightTimeSeconds;
        public final double turretAngleDegrees;
        public final double fieldRelativeSpeed;

        public ShotSolution(double landingX, double landingY, double flightTimeSeconds,
                            double turretAngleDegrees, double fieldRelativeSpeed) {
            this.landingX = landingX;
            this.landingY = landingY;
            this.flightTimeSeconds = flightTimeSeconds;
            this.turretAngleDegrees = turretAngleDegrees;
            this.fieldRelativeSpeed = fieldRelativeSpeed;
        }
    }
}
