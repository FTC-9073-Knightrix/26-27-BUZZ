package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.hardware.Alliance;
import org.firstinspires.ftc.teamcode.hardware.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.AimController;
import org.firstinspires.ftc.teamcode.subsystems.IntakeAndDescore;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

/**
 * Shared 1-driver TeleOp for both alliances.
 *
 * Controls (gamepad1):
 *   Left Stick   : Drive / Strafe (auto-flips to shooter-centric while Aim is ON)
 *   Right Stick X: Turn (manual when Aim is OFF)
 *   LB (tap)     : Toggle Aim to alliance hive
 *   Y  (tap)     : Toggle Shooter flywheel ON/OFF
 *   RT (hold)    : Fire (opens gate + feeds once shooter is at speed)
 *   LT (tap)     : Toggle intake / transfer ON/OFF
 *   RB (hold)    : Eject (reverse intake, also turns intake toggle off)
 *   B  (tap)     : Toggle flower descore
 *   D-Pad Down   : Zero Pinpoint pose to (0, 0, 0 deg)
 */
public abstract class BaseTeleOp extends OpMode {
    private static final double TRIGGER_THRESHOLD = 0.2;

    protected final Alliance alliance;

    private List<LynxModule> allHubs;
    private MecanumDrive drive;
    private PinpointLocalizer localizer;
    private AimController aimController;
    private Shooter shooter;
    private IntakeAndDescore intake;

    private boolean aimEnabled = false;
    private double aimRefHeading = 0.0;
    private boolean intakeEnabled = false;
    private boolean prevLB = false;
    private boolean prevLT = false;
    private boolean prevY = false;
    private boolean prevB = false;
    private boolean prevDpadDown = false;
    private boolean wasShooterReady = false;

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
        shooter = new Shooter(hardwareMap);
        intake = new IntakeAndDescore(hardwareMap);

        telemetry.addData("Alliance", "%s  Hive=(%.1f, %.1f)", alliance, alliance.hiveX, alliance.hiveY);
        telemetry.addLine("LB: Aim | Y: Shooter | RT: Fire | LT: Intake | RB: Eject | B: Flower");
    }

    @Override
    public void loop() {
        RobotConfig.clearBulkCache(allHubs);
        localizer.update();
        Pose pose = localizer.pose();

        // --- Edge-triggered toggles ---
        if (gamepad1.left_bumper && !prevLB) {
            aimEnabled = !aimEnabled;
            if (aimEnabled) {
                aimRefHeading = pose.heading();
                aimController.reset();
            }
        }
        prevLB = gamepad1.left_bumper;

        if (gamepad1.y && !prevY) {
            shooter.toggle();
        }
        prevY = gamepad1.y;

        if (gamepad1.b && !prevB) {
            intake.toggleFlower();
        }
        prevB = gamepad1.b;

        boolean ltPressed = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        if (ltPressed && !prevLT) {
            intakeEnabled = !intakeEnabled;
        }
        prevLT = ltPressed;

        if (gamepad1.dpad_down && !prevDpadDown) {
            localizer.setPose(Pose.zero());
            aimRefHeading = 0.0;
            aimController.reset();
        }
        prevDpadDown = gamepad1.dpad_down;

        // --- Drive ---
        double forward = -gamepad1.left_stick_y;
        double strafe  =  gamepad1.left_stick_x;
        double turn    =  gamepad1.right_stick_x;

        if (aimEnabled) {
            double aimTurn = aimController.calculate(pose, alliance);
            // Rotate left-stick vector by -(heading - aimRefHeading) so translation
            // stays in a straight line while the chassis rotates in place to stay aimed.
            double dTheta = pose.heading() - aimRefHeading;
            double cos = Math.cos(dTheta);
            double sin = Math.sin(dTheta);
            double refX = -forward;
            double refY = strafe;
            double robotFwd   =  refX * cos + refY * sin;
            double robotRight = -(-refX * sin + refY * cos);
            drive.driveWithAim(robotFwd, robotRight, aimTurn, false);
        } else {
            drive.drive(forward, strafe, turn, false);
        }

        // --- Shooter + Gate (rumble once when flywheel hits target speed) ---
        boolean wantFire = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean firing = shooter.update(wantFire);

        boolean readyNow = shooter.isReady();
        if (readyNow && !wasShooterReady) {
            gamepad1.rumble(150);
        }
        wasShooterReady = readyNow;

        // --- Intake ---
        boolean wantEject = gamepad1.right_bumper;

        if (wantEject) {
            intakeEnabled = false; // don't suck ball back in right after unjamming
            intake.eject();
        } else if (intakeEnabled || firing) {
            intake.intake();
        } else {
            intake.stopIntake();
        }

        // --- Telemetry ---
        telemetry.addData("Pose", "x=%.1f  y=%.1f  hdg=%.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aim", aimEnabled
                ? String.format("ON | err=%.1f deg | aimed=%b", aimController.getErrorDegrees(), aimController.isAimed())
                : "OFF");
        telemetry.addData("Shooter", "%s | %.0f/%.0f RPM (%.0f tps) | ready=%b | firing=%b",
                shooter.isEnabled() ? "ON" : "OFF",
                shooter.getRpm(), shooter.getTargetRpm(), shooter.getVelocity(), readyNow, firing);
        telemetry.addData("Intake", wantEject ? "EJECT" : (intakeEnabled || firing ? "ON" : "OFF"));
        telemetry.addData("Flower", intake.isFlowerDeployed() ? "DEPLOYED" : "STOWED");
        telemetry.addData("Battery", "%.2f V", drive.getBatteryVoltage());
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
    }
}
