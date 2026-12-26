package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.hardware.Alliance;
import org.firstinspires.ftc.teamcode.hardware.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.AimController;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

import java.util.List;

/**
 * Shared TeleOp logic for both alliances.
 * Subclasses (RedTeleOp / BlueTeleOp) only pass the Alliance so all code stays in one place.
 */
public abstract class BaseTeleOp extends OpMode {
    protected final Alliance alliance;

    private List<LynxModule> allHubs;
    private MecanumDrive drive;
    private PinpointLocalizer localizer;
    private AimController aimController;

    private boolean aimEnabled = false;
    private boolean prevRightBumper = false;
    private boolean prevDpadDown = false;

    protected BaseTeleOp(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        allHubs = RobotConfig.initBulkCaching(hardwareMap);
        drive = new MecanumDrive(hardwareMap);
        localizer = new PinpointLocalizer(hardwareMap, RobotConfig.createPinpointConfig());
        localizer.setPose(Pose.zero());
        aimController = new AimController();

        telemetry.addData("Alliance", "%s  Hive=(%.1f, %.1f)", alliance, alliance.hiveX, alliance.hiveY);
        telemetry.addLine("Left Stick: Drive/Strafe | Right Stick: Turn");
        telemetry.addLine("LB: Slow | RB: Toggle Aim | D-Pad Down: Zero Pose (0,0)");
    }

    @Override
    public void loop() {
        RobotConfig.clearBulkCache(allHubs);
        localizer.update();
        Pose pose = localizer.pose();

        // Rising-edge toggle for Aim on Right Bumper
        boolean rb = gamepad1.right_bumper;
        if (rb && !prevRightBumper) {
            aimEnabled = !aimEnabled;
            if (aimEnabled) {
                aimController.reset();
            }
        }
        prevRightBumper = rb;

        // Rising-edge pose zero on D-Pad Down (handy for testing Aim to (0, 0))
        boolean dpadDown = gamepad1.dpad_down;
        if (dpadDown && !prevDpadDown) {
            localizer.setPose(Pose.zero());
            aimController.reset();
        }
        prevDpadDown = dpadDown;

        double forward = -gamepad1.left_stick_y;
        double strafe  =  gamepad1.left_stick_x;
        double turn    =  gamepad1.right_stick_x;
        boolean slow   =  gamepad1.left_bumper;

        if (aimEnabled) {
            double aimTurn = aimController.calculate(pose, alliance);
            drive.driveWithAim(forward, strafe, aimTurn, slow);
        } else {
            drive.drive(forward, strafe, turn, slow);
        }

        telemetry.addData("Alliance", "%s  Target=(%.1f, %.1f)", alliance, alliance.hiveX, alliance.hiveY);
        telemetry.addData("Pose", "x=%.1f in  y=%.1f in  hdg=%.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aim", aimEnabled
                ? String.format("ON | err=%.1f deg | aimed=%b", aimController.getErrorDegrees(), aimController.isAimed())
                : "OFF");
        telemetry.addData("Battery", "%.2f V", drive.getBatteryVoltage());
    }

    @Override
    public void stop() {
        if (drive != null) {
            drive.stop();
        }
    }
}
