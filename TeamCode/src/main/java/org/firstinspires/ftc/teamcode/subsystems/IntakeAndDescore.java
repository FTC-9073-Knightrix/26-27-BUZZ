package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;

/**
 * Combined intake/transfer motor + flower descore servo.
 */
public class IntakeAndDescore {
    public static DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.REVERSE;
    public static double INTAKE_POWER = 1.0;
    public static double EJECT_POWER  = -1.0;

    // Flower descore servo positions (programmed to physical extremes: 0.0 to 1.0)
    public static double FLOWER_STOWED   = 0.0;
    public static double FLOWER_DEPLOYED = 1.0;

    private final DcMotorEx intake;
    private final Servo flower;

    private double lastPower = Double.NaN;
    private boolean flowerDeployed = false;

    public IntakeAndDescore(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE);
        intake.setDirection(INTAKE_DIR);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flower = hardwareMap.get(Servo.class, RobotConfig.FLOWER_MECH);
        flower.setPosition(FLOWER_STOWED);
    }

    public void setIntakePower(double power) {
        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) > 0.01) {
            intake.setPower(power);
            lastPower = power;
        }
    }

    public void intake() {
        setIntakePower(INTAKE_POWER);
    }

    public void eject() {
        setIntakePower(EJECT_POWER);
    }

    public void stopIntake() {
        setIntakePower(0.0);
    }

    public void setFlowerDeployed(boolean deploy) {
        if (deploy != flowerDeployed) {
            flower.setPosition(deploy ? FLOWER_DEPLOYED : FLOWER_STOWED);
            flowerDeployed = deploy;
        }
    }

    public void toggleFlower() {
        setFlowerDeployed(!flowerDeployed);
    }

    public boolean isFlowerDeployed() {
        return flowerDeployed;
    }

    public void stop() {
        stopIntake();
        setFlowerDeployed(false);
    }
}
