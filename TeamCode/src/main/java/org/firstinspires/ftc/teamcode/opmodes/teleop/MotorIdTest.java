package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;

import java.util.List;

/**
 * Hold A / B / X / Y on gamepad1 to spin motor1 / motor2 / motor3 / motor4
 * at low positive power (+0.3) one at a time.
 *
 * Record for each motor:
 *   1. Physical corner (FL / FR / BL / BR)
 *   2. Spin direction when given +0.3 (drives robot FORWARD or BACKWARD)
 */
@TeleOp(name = "Test: Motor ID", group = "Test")
public class MotorIdTest extends OpMode {
    private static final double TEST_POWER = 0.3;

    private List<LynxModule> allHubs;
    private DcMotorEx m1, m2, m3, m4;

    @Override
    public void init() {
        allHubs = RobotConfig.initBulkCaching(hardwareMap);

        m1 = hardwareMap.get(DcMotorEx.class, RobotConfig.MOTOR_1);
        m2 = hardwareMap.get(DcMotorEx.class, RobotConfig.MOTOR_2);
        m3 = hardwareMap.get(DcMotorEx.class, RobotConfig.MOTOR_3);
        m4 = hardwareMap.get(DcMotorEx.class, RobotConfig.MOTOR_4);

        for (DcMotorEx m : new DcMotorEx[]{m1, m2, m3, m4}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addLine("Hold A=motor1, B=motor2, X=motor3, Y=motor4 (+0.3 power)");
    }

    @Override
    public void loop() {
        RobotConfig.clearBulkCache(allHubs);

        double p1 = gamepad1.a ? TEST_POWER : 0.0;
        double p2 = gamepad1.b ? TEST_POWER : 0.0;
        double p3 = gamepad1.x ? TEST_POWER : 0.0;
        double p4 = gamepad1.y ? TEST_POWER : 0.0;

        m1.setPower(p1);
        m2.setPower(p2);
        m3.setPower(p3);
        m4.setPower(p4);

        telemetry.addData("A -> motor1", "pwr=%.1f  ticks=%d", p1, m1.getCurrentPosition());
        telemetry.addData("B -> motor2", "pwr=%.1f  ticks=%d", p2, m2.getCurrentPosition());
        telemetry.addData("X -> motor3", "pwr=%.1f  ticks=%d", p3, m3.getCurrentPosition());
        telemetry.addData("Y -> motor4", "pwr=%.1f  ticks=%d", p4, m4.getCurrentPosition());
    }
}
