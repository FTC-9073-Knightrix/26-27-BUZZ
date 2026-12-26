package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;

/**
 * Minimal tuner for shootergate servo endpoints.
 * Starts at 0.50 (safe middle).
 *   D-Pad Left / Right : -0.02 / +0.02 (fine)
 *   D-Pad Down / Up    : -0.05 / +0.05 (coarse)
 */
@TeleOp(name = "Test: Gate Servo", group = "Test")
public class GateServoTest extends OpMode {
    private Servo gate;
    private double pos = 0.50;

    private boolean prevLeft, prevRight, prevUp, prevDown;

    @Override
    public void init() {
        gate = hardwareMap.get(Servo.class, RobotConfig.SHOOTER_GATE);
        gate.setPosition(pos);
        telemetry.addLine("D-Pad L/R: +-0.02 | D-Pad D/U: +-0.05");
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_right && !prevRight) pos += 0.02;
        if (gamepad1.dpad_left  && !prevLeft)  pos -= 0.02;
        if (gamepad1.dpad_up    && !prevUp)    pos += 0.05;
        if (gamepad1.dpad_down  && !prevDown)  pos -= 0.05;

        prevRight = gamepad1.dpad_right;
        prevLeft  = gamepad1.dpad_left;
        prevUp    = gamepad1.dpad_up;
        prevDown  = gamepad1.dpad_down;

        pos = Range.clip(pos, 0.0, 1.0);
        gate.setPosition(pos);

        telemetry.addData("shootergate pos", "%.2f", pos);
    }
}
