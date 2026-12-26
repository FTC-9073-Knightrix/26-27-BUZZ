package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

/**
 * Single source of truth for all Control Hub / Expansion Hub config names
 * and motor directions. Keep these strings matching the Robot Configuration XML.
 */
public final class RobotConfig {
    private RobotConfig() {}

    // --- Raw Control Hub drive motor names (map to FL/FR/BL/BR after MotorIdTest) ---
    public static final String MOTOR_1 = "motor1";
    public static final String MOTOR_2 = "motor2";
    public static final String MOTOR_3 = "motor3";
    public static final String MOTOR_4 = "motor4";

    // --- Logical drivetrain mapping (TODO: update after running MotorIdTest) ---
    public static final String FRONT_LEFT  = MOTOR_4;
    //motor4
    public static final String FRONT_RIGHT = MOTOR_2;
    //motor two
    public static final String BACK_LEFT   = MOTOR_3;

    public static final String BACK_RIGHT  = MOTOR_1;
    //motor1
    public static final DcMotorSimple.Direction FRONT_LEFT_DIR  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_LEFT_DIR   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIR  = DcMotorSimple.Direction.REVERSE;

    /** Shared Pedro Mecanum config (used by AutoTuner and Pedro Autonomous). */
    public static MecanumConfig createMecanumConfig() {
        return new MecanumConfig(c -> {
            c.frontLeftName.set(FRONT_LEFT);
            c.frontRightName.set(FRONT_RIGHT);
            c.backLeftName.set(BACK_LEFT);
            c.backRightName.set(BACK_RIGHT);
            c.frontLeftDirection.set(FRONT_LEFT_DIR);
            c.frontRightDirection.set(FRONT_RIGHT_DIR);
            c.backLeftDirection.set(BACK_LEFT_DIR);
            c.backRightDirection.set(BACK_RIGHT_DIR);
        });
    }

    // --- Localization (Control Hub I2C Bus 0) ---
    public static final String PINPOINT = "pinpoint";

    /**
     * Shared Pinpoint configuration (used by both TeleOp and Pedro Pathing).
     * TODO: Run Pedro's Pinpoint Tuner and paste your exact pod type, offsets, and directions here.
     */
    public static PinpointConfig createPinpointConfig() {
        return new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodOffset.set(-2.415358073249024);
            c.yPodOffset.set(-5.135848779843668);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });
    }


    // --- Expansion Hub motors ---
    public static final String SHOOTER = "shooter";
    public static final String INTAKE  = "intake";

    // --- Servos ---
    public static final String SHOOTER_GATE = "shootergate"; // port 0
    public static final String FLOWER_MECH  = "flowermech";  // port 1

    /**
     * Enables MANUAL bulk caching on all Control/Expansion Hubs so hardware reads
     * happen in one USB/RS485 transaction per loop instead of one per call.
     */
    public static List<LynxModule> initBulkCaching(HardwareMap hardwareMap) {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        return allHubs;
    }

    /** Call once at the top of every loop() iteration. */
    public static void clearBulkCache(List<LynxModule> allHubs) {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
}
