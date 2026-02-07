package frc.lib.math;

/**
 * A utility for predicting the horizontal and vertical motion of a launched ball
 * in the presence of quadratic air resistance. The ball
 * is assumed to experience a drag force proportional to its speed squared and
 * gravity acts downward.  All angles are specified in degrees for ease of use
 * but are converted internally to radians.
 *
 */
public final class BallTrajectoryCalculator {
    /*
     * These fields represent the initial measurement of the goal's position at
     * the moment the vision system spots it.  x_i1 and y_i1 are measured in
     * metres in the field’s coordinate frame while z_i describes the height of
     * the ball’s centre above the ground at launch.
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
        double arcsinTerm = Math.asin(numer / denom);
        double arctanTerm = Math.atan2(-yi, xi);
        theta_h = arcsinTerm - arctanTerm;
    }

    /**
     * Computes the ball’s speed relative to the field at launch by combining
     * the robot’s velocity vector with the ball’s muzzle velocity vector.  The
     * expression under the square root follows directly from the law of
     * cosines applied to the two velocity vectors.  The original snippet
     * contained an extra square root call; that has been corrected here.
     */
    public void computeFieldRelativeSpeed() {
        double term = Math.pow(v_b, 2)
                + Math.pow(v_i, 2)
                + 2.0 * v_i * v_b * Math.cos(theta_v) * Math.cos(theta_h - theta_b);
        v = Math.sqrt(term);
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
     * @return a two element array where index 0 is the horizontal distance
     * travelled and index 1 is the final height
     */
    public double[] simulateVerticalTrajectory() {
        // initial velocity components in the shooter’s plane
        double vx = v * Math.cos(theta_v);
        double vy = v * Math.sin(theta_v);
        // initial position: start at the measured launch height
        double x = 0.0;
        double y = z_i;

        int steps = (int) Math.ceil(tMax / dt);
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
            x += dt * (newVx + vx) * 0.5;
            y += dt * (newVy + vy) * 0.5;

            vx = newVx;
            vy = newVy;

            // stop if ball hits ground
            if (y <= 0.0) {
                y = 0.0;
                break;
            }
        }
        return new double[]{x, y};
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
     * the predicted x and y offsets from the shooter to the landing point and
     * the flight time in seconds.
     *
     * @return an array {xOffset, yOffset, flightTime}
     */
    public double[] predictLandingPoint() {
        computeLaunchCoordinates();
        computeTurretAngle();
        computeFieldRelativeSpeed();
        // integrate the vertical motion
        double[] vertical = simulateVerticalTrajectory();
        double horizontal = vertical[0];
        // rotate into field frame using turret and robot heading
        double[] field = rotateToFieldFrame(horizontal);
        // estimate flight time: number of integration steps multiplied by dt
        // note: simulateVerticalTrajectory() terminates early when y <= 0,
        // so we recompute the time based on the distance traveled and
        // average speed.  For a simple estimate we divide horizontal distance
        // by the horizontal component of the initial velocity.
        double initialVx = v * Math.cos(theta_v);
        double flightTime = horizontal / (initialVx + 1e-9);
        return new double[]{field[0], field[1], flightTime};
    }
}