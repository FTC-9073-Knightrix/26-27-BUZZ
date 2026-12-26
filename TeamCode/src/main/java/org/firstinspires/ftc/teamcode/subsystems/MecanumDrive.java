package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;

/**
 * Robot-centric mecanum drivetrain subsystem with:
 *  - 30% RC cubic expo + rescaled deadband
 *  - Asymmetric slew-rate limiter (snappy accel, smooth decel to protect belts)
 *  - Voltage compensation (consistent feel from 13.8V down to 11.5V)
 *  - Motor write caching (cuts redundant USB/RS485 writes)
 *  - Direct turn-override path for closed-loop AimController (no expo/slew lag in PID)
 */
public class MecanumDrive {
    private static final double DEADBAND = 0.05;
    private static final double EXPO = 0.30; // 30% RC-style cubic expo
    private static final double STRAFE_SCALE = 1.1;
    private static final double SLOW_MODE_SCALE = 0.4;

    // Max power change per second (units/sec). Lower DECEL = softer stops.
    private static final double ACCEL_SLEW_RATE = 12.0; // ~0.08s 0 -> 1 (snappy)
    private static final double DECEL_SLEW_RATE = 4.5;  // ~0.22s 1 -> 0 (saves belts)

    // Voltage compensation
    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double VOLTAGE_POLL_INTERVAL_SEC = 0.25;

    // Skip motor.setPower() if change is smaller than this (unless stopping to 0)
    private static final double WRITE_EPSILON = 0.005;

    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private final VoltageSensor voltageSensor;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private boolean timerStarted = false;

    private double curY = 0.0;
    private double curX = 0.0;
    private double curRx = 0.0;

    private double cachedVoltage = NOMINAL_VOLTAGE;
    private double lastFl = Double.NaN;
    private double lastFr = Double.NaN;
    private double lastBl = Double.NaN;
    private double lastBr = Double.NaN;

    public MecanumDrive(HardwareMap hardwareMap) {
        frontLeft  = hardwareMap.get(DcMotorEx.class, RobotConfig.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotorEx.class, RobotConfig.FRONT_RIGHT);
        backLeft   = hardwareMap.get(DcMotorEx.class, RobotConfig.BACK_LEFT);
        backRight  = hardwareMap.get(DcMotorEx.class, RobotConfig.BACK_RIGHT);

        frontLeft.setDirection(RobotConfig.FRONT_LEFT_DIR);
        frontRight.setDirection(RobotConfig.FRONT_RIGHT_DIR);
        backLeft.setDirection(RobotConfig.BACK_LEFT_DIR);
        backRight.setDirection(RobotConfig.BACK_RIGHT_DIR);

        for (DcMotorEx motor : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        VoltageSensor sensor = null;
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            if (vs.getVoltage() > 0) {
                sensor = vs;
                break;
            }
        }
        voltageSensor = sensor;
        refreshVoltage(true);
    }

    /**
     * Standard manual robot-centric drive (expo + slew applied to forward, strafe, and turn).
     */
    public void drive(double forward, double strafe, double turn, boolean slowMode) {
        double dt = stepDt();

        double targetY  = shapeInput(forward);
        double targetX  = shapeInput(strafe) * STRAFE_SCALE;
        double targetRx = shapeInput(turn);

        curY  = slewLimit(curY,  targetY,  dt);
        curX  = slewLimit(curX,  targetX,  dt);
        curRx = slewLimit(curRx, targetRx, dt);

        applyMecanum(curY, curX, curRx, slowMode);
    }

    /**
     * Drive/strafe normally with expo + slew, while overriding turn directly from
     * a closed-loop controller (e.g. AimController) with zero expo or slew lag.
     */
    public void driveWithAim(double forward, double strafe, double aimTurnPower, boolean slowMode) {
        double dt = stepDt();

        double targetY = shapeInput(forward);
        double targetX = shapeInput(strafe) * STRAFE_SCALE;

        curY  = slewLimit(curY, targetY, dt);
        curX  = slewLimit(curX, targetX, dt);
        curRx = aimTurnPower; // keep slew state synced for smooth handoff when Aim toggles off

        // Scale translation if slowMode is held, but keep full aimTurnPower so aim stays crisp
        double transScale = slowMode ? SLOW_MODE_SCALE : 1.0;
        applyMecanum(curY * transScale, curX * transScale, aimTurnPower, false);
    }

    public void stop() {
        curY = 0.0;
        curX = 0.0;
        curRx = 0.0;
        timerStarted = false;
        setMotorPowers(0.0, 0.0, 0.0, 0.0);
    }

    public double getBatteryVoltage() {
        return cachedVoltage;
    }

    private void applyMecanum(double y, double x, double rx, boolean slowMode) {
        refreshVoltage(false);

        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        double scale = (slowMode ? SLOW_MODE_SCALE : 1.0) * (NOMINAL_VOLTAGE / cachedVoltage);

        double fl = Range.clip(((y + x + rx) / denom) * scale, -1.0, 1.0);
        double bl = Range.clip(((y - x + rx) / denom) * scale, -1.0, 1.0);
        double fr = Range.clip(((y - x - rx) / denom) * scale, -1.0, 1.0);
        double br = Range.clip(((y + x - rx) / denom) * scale, -1.0, 1.0);

        setMotorPowers(fl, fr, bl, br);
    }

    private void setMotorPowers(double fl, double fr, double bl, double br) {
        if (shouldWrite(fl, lastFl)) { frontLeft.setPower(fl);  lastFl = fl; }
        if (shouldWrite(fr, lastFr)) { frontRight.setPower(fr); lastFr = fr; }
        if (shouldWrite(bl, lastBl)) { backLeft.setPower(bl);   lastBl = bl; }
        if (shouldWrite(br, lastBr)) { backRight.setPower(br);  lastBr = br; }
    }

    private static boolean shouldWrite(double next, double prev) {
        if (Double.isNaN(prev)) return true;
        if (next == 0.0 && prev != 0.0) return true;
        return Math.abs(next - prev) > WRITE_EPSILON;
    }

    private double stepDt() {
        double dt = timerStarted ? Math.min(loopTimer.seconds(), 0.1) : 0.0;
        loopTimer.reset();
        timerStarted = true;
        return dt;
    }

    private void refreshVoltage(boolean force) {
        if (voltageSensor == null) return;
        if (force || voltageTimer.seconds() >= VOLTAGE_POLL_INTERVAL_SEC) {
            double v = voltageSensor.getVoltage();
            if (v > 6.0 && v < 18.0) {
                cachedVoltage = v;
            }
            voltageTimer.reset();
        }
    }

    /** Applies deadband (rescaled to avoid a jump) + 30% RC cubic expo: e*x^3 + (1-e)*x. */
    private static double shapeInput(double value) {
        double abs = Math.abs(value);
        if (abs < DEADBAND) {
            return 0.0;
        }
        double scaled = Math.copySign((abs - DEADBAND) / (1.0 - DEADBAND), value);
        return EXPO * scaled * scaled * scaled + (1.0 - EXPO) * scaled;
    }

    /** Asymmetric slew-rate limiter: fast accel, gentler decel (and gentler when reversing through 0). */
    private static double slewLimit(double current, double target, double dt) {
        double diff = target - current;
        boolean decelerating = (Math.abs(target) < Math.abs(current)) || (target * current < 0);
        double maxRate = decelerating ? DECEL_SLEW_RATE : ACCEL_SLEW_RATE;
        double maxStep = maxRate * dt;

        if (Math.abs(diff) <= maxStep) {
            return target;
        }
        return current + Math.copySign(maxStep, diff);
    }
}
