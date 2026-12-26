package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.Alliance;

/**
 * Reusable closed-loop heading aim controller (usable in both TeleOp and Autonomous).
 * Computes the turn power (+ = CW, - = CCW) to point the robot at any field (x, y) target
 * while allowing full translation/strafing simultaneously.
 */
public class AimController {
    // Angle offset of your shooter relative to the robot's +X (front) axis:
    //   0.0   = shooter shoots out the FRONT
    //   180.0 = shooter shoots out the BACK
    //   90.0  = shooter shoots out the LEFT, -90.0 = RIGHT
    public static double SHOOTER_HEADING_OFFSET_DEG = 180.0;

    // Measured by Pedro ForesightTuner (heading kP + linear/quadratic braking curve)
    public static double kP = 0.79007;
    public static double BRAKE_LINEAR = 0.04616;
    public static double BRAKE_QUAD   = 0.00540;
    public static double kS = 0.05; // minimum power to overcome static friction

    public static double MAX_TURN_POWER = 0.85;
    public static double AIM_TOLERANCE_DEG = 2.5;
    public static double MIN_TARGET_DIST_IN = 1.5; // don't spin wildly right on top of target

    private final ElapsedTime timer = new ElapsedTime();
    private boolean initialized = false;
    private double prevHeadingRad = 0.0;
    private double filteredHeadingVel = 0.0;
    private double lastErrorRad = 0.0;
    private boolean aimed = false;

    /** Call when toggling Aim ON or starting an autonomous aim step. */
    public void reset() {
        initialized = false;
        filteredHeadingVel = 0.0;
        lastErrorRad = 0.0;
        aimed = false;
    }

    /** Convenience overload to aim at the given Alliance's hive coordinates. */
    public double calculate(Pose currentPose, Alliance alliance) {
        return calculate(currentPose, alliance.hiveX, alliance.hiveY);
    }

    /**
     * Computes turn power in MecanumDrive convention (+ = clockwise, - = counter-clockwise).
     */
    public double calculate(Pose currentPose, double targetX, double targetY) {
        double dx = targetX - currentPose.x();
        double dy = targetY - currentPose.y();
        double dist = Math.hypot(dx, dy);

        double headingRad = currentPose.heading();
        double dt = initialized ? Math.min(timer.seconds(), 0.1) : 0.0;
        timer.reset();

        if (initialized && dt > 1e-4) {
            double rawVel = Angle.normalizeSigned(headingRad - prevHeadingRad) / dt;
            // Light low-pass filter on derivative to keep D-term smooth
            filteredHeadingVel = 0.7 * filteredHeadingVel + 0.3 * rawVel;
        } else {
            filteredHeadingVel = 0.0;
            initialized = true;
        }
        prevHeadingRad = headingRad;

        if (dist < MIN_TARGET_DIST_IN) {
            lastErrorRad = 0.0;
            aimed = true;
            return 0.0;
        }

        double offsetRad = Math.toRadians(SHOOTER_HEADING_OFFSET_DEG);
        double targetHeadingRad = Angle.normalizeSigned(Math.atan2(dy, dx) + offsetRad);
        double errorRad = Angle.normalizeSigned(targetHeadingRad - headingRad);
        lastErrorRad = errorRad;

        double toleranceRad = Math.toRadians(AIM_TOLERANCE_DEG);
        aimed = Math.abs(errorRad) <= toleranceRad;
        if (aimed) {
            return 0.0;
        }

        // Predict where heading will coast to using measured braking curve (linear*v + quad*v*|v|)
        double brakingLeadRad = BRAKE_LINEAR * filteredHeadingVel
                + BRAKE_QUAD * filteredHeadingVel * Math.abs(filteredHeadingVel);
        double predictedErrorRad = errorRad - brakingLeadRad;

        // Positive errorRad = need to turn CCW (+heading).
        double ccwOutput = kP * predictedErrorRad + Math.copySign(kS, predictedErrorRad);
        ccwOutput = Range.clip(ccwOutput, -MAX_TURN_POWER, MAX_TURN_POWER);

        // Negate because MecanumDrive positive turn = CW (opposite of +heading CCW).
        return -ccwOutput;
    }

    public boolean isAimed() {
        return aimed;
    }

    public double getErrorDegrees() {
        return Math.toDegrees(lastErrorRad);
    }
}
