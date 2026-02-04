package frc.lib.math;

import java.lang.Math;

public class BallTrajectoryCalculator {

    //initial conditions
    private double x_i1;
    private double y_i1;
    private double z_i;

    //init ball velocity
    private double v_i;

    //robot velocity 
    private double v_b;

    //angle of velocity
    private double theta_v;
    //angle of the robot horizontally
    private double theta_b;

    //delay time between sensor and reaching shooter
    private double t_h;





    //dependent variables

    private double xi;
    private double yi;

    private double theta_h;

    private double v; 


    public BallTrajectoryCalculator() {

    }

    public void find_xi() {
        xi = x_i1 - (t_h * v_b * Math.cos(theta_b));
    }

    public void find_yi() {
        yi = y_i1 - (t_h * v_b * Math.sin(theta_b));
    }

    public void find_v() {
        double squareRootFunction = Math.sqrt(Math.pow(v_b, 2) + Math.pow(v_i, 2) 
            + (2*v_i*v_b * Math.cos(theta_v) * Math.cos(theta_h - theta_b)));
        v = Math.sqrt(squareRootFunction);
    }

    public void find_Theta_h() {
        double arcsinFunction = Math.asin((yi * v_b * Math.cos(theta_b) 
            - xi * v_b * Math.sin(theta_b)) 
            / (v_i * Math.cos(theta_v) * Math.sqrt(Math.pow(xi, 2) + Math.pow(yi, 2))));

        double arctanFunction = Math.atan2(-yi, xi);

        theta_h = arcsinFunction - arctanFunction;
    }
}
