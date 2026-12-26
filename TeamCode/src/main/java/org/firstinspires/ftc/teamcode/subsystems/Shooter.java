package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;

/**
 * Fixed-angle flywheel shooter + gate servo.
 * Always uses FLOAT (coast) so stopping doesn't shock gears/belts.
 */
public class Shooter {
    public static DcMotorSimple.Direction MOTOR_DIR = DcMotorSimple.Direction.FORWARD;

    // Bare 6000 RPM motor = 28 ticks/rev (do not rely on Control Hub XML motor type)
    public static final double TICKS_PER_REV = 28.0;

    // Velocity control in RPM. Flip USE_VELOCITY_PID = false if testing without encoder.
    public static boolean USE_VELOCITY_PID = true;
    public static double TARGET_RPM = 3200.0;
    public static double RPM_TOLERANCE = 150.0;
    public static double OPEN_LOOP_POWER = 0.80;

    // Gate servo positions (tune on robot: 0.0 to 1.0)
    public static double GATE_CLOSED = 0.0;
    public static double GATE_OPEN   = 0.65;

    private final DcMotorEx motor;
    private final Servo gate;

    private boolean enabled = false;
    private boolean gateOpen = false;
    private double lastVelocity = 0.0;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER);
        motor.setDirection(MOTOR_DIR);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(USE_VELOCITY_PID
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate = hardwareMap.get(Servo.class, RobotConfig.SHOOTER_GATE);
        gate.setPosition(GATE_CLOSED);
    }

    public void toggle() {
        setEnabled(!enabled);
    }

    public void setEnabled(boolean enable) {
        this.enabled = enable;
        if (!enable) {
            setGateOpen(false);
        }
    }

    /**
     * Call every loop. Opens the shooter gate only when wantFire is true AND flywheel is ready.
     *
     * @return true if the gate is currently open (actively firing)
     */
    public boolean update(boolean wantFire) {
        lastVelocity = motor.getVelocity();

        if (enabled) {
            if (USE_VELOCITY_PID) {
                motor.setVelocity(rpmToTps(TARGET_RPM));
            } else {
                motor.setPower(OPEN_LOOP_POWER);
            }
        } else {
            motor.setPower(0.0);
        }

        boolean shouldOpen = wantFire && isReady();
        setGateOpen(shouldOpen);
        return shouldOpen;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean isReady() {
        if (!enabled) return false;
        if (!USE_VELOCITY_PID) return true;
        return Math.abs(getRpm() - TARGET_RPM) <= RPM_TOLERANCE;
    }

    public double getVelocity() {
        return lastVelocity;
    }

    public double getRpm() {
        return (lastVelocity / TICKS_PER_REV) * 60.0;
    }

    public double getTargetRpm() {
        return TARGET_RPM;
    }

    private static double rpmToTps(double rpm) {
        return (rpm / 60.0) * TICKS_PER_REV;
    }

    public void stop() {
        enabled = false;
        motor.setPower(0.0);
        setGateOpen(false);
    }

    private void setGateOpen(boolean open) {
        if (open != gateOpen) {
            gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
            gateOpen = open;
        }
    }
}
