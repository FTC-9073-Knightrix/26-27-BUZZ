package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeAndDescore;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * 2-Tip Autonomous scaled to fit on a 3x3 mat (all coords within 0..30" X, 0..28" Y).
 * Place robot in the back-right corner of the 3x3 mat with:
 *   - SHOOTER facing forward across the mat toward the mock hive (+X)
 *   - INTAKE  facing back (-X)
 *
 * Flow:
 *   1. Spin up & shoot 4 preloaded balls across the mat toward hive (+X)
 *   2. Turn around, drop flowermech + drive intake-first to Flower 1 (intaking)
 *   3. Stow flowermech + line up at Shoot pose (shooter facing hive +X) + shoot
 *   4. Turn around, drop flowermech + drive intake-first to Flower 2 (intaking)
 *   5. Stow flowermech + line up at Shoot pose (shooter facing hive +X) + shoot
 *
 * For full field later: just swap the 4 Pose constants below (and curve control points).
 */
@Autonomous(name = "Auto: 2-Tip (3x3 Mock)", group = "Auto")
public class TwoTipMockAuto extends OpMode {

    // --- Timings (seconds) ---
    public static double PRELOAD_SHOOT_SEC = 2.0; // time gate stays open for 4 preloads
    public static double CYCLE_SHOOT_SEC   = 1.6; // time gate stays open for tip 1 & tip 2
    public static double FLOWER_DWELL_SEC  = 0.5; // brief pause at flower to finish intaking
    public static double MAX_SHOOT_WAIT_SEC = 4.0; // safety timeout if flywheel never hits RPM

    // --- 3x3 Mat Mock Waypoints (swap to full-field coords later) ---
    // Heading 180 deg = shooter faces +X (mock hive at front of mat).
    // Heading   0 deg = intake  faces +X (driving intake-first into flowers).
    private static final Pose START_POSE    = new Pose(0, 0, Math.toRadians(180));
    private static final Pose FLOWER_1_POSE = new Pose(30, 6, Math.toRadians(0));
    private static final Pose SHOOT_POSE    = new Pose(10, 16, Math.toRadians(180));
    private static final Pose FLOWER_2_POSE = new Pose(30, 28, Math.toRadians(15));

    private enum State {
        SHOOT_PRELOAD,
        TO_FLOWER_1,
        COLLECT_FLOWER_1,
        TO_SHOOT_1,
        SHOOT_1,
        TO_FLOWER_2,
        COLLECT_FLOWER_2,
        TO_SHOOT_2,
        SHOOT_2,
        DONE
    }

    private List<LynxModule> allHubs;
    private Follower follower;
    private Shooter shooter;
    private IntakeAndDescore intake;

    private Path toFlower1, toShoot1, toFlower2, toShoot2;

    private State state = State.SHOOT_PRELOAD;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime fireTimer  = new ElapsedTime();
    private boolean fireTimerStarted = false;

    @Override
    public void init() {
        allHubs  = RobotConfig.initBulkCaching(hardwareMap);
        follower = Constants.create(hardwareMap);
        shooter  = new Shooter(hardwareMap);
        intake   = new IntakeAndDescore(hardwareMap);

        follower.setPose(START_POSE);

        // Build all 4 path legs once in init()
        toFlower1 = line(START_POSE, FLOWER_1_POSE).constant(FLOWER_1_POSE.heading());
        toShoot1  = curve(FLOWER_1_POSE, new Pose(18, 12), SHOOT_POSE).constant(SHOOT_POSE.heading());
        toFlower2 = curve(SHOOT_POSE, new Pose(20, 24), FLOWER_2_POSE).constant(FLOWER_2_POSE.heading());
        toShoot2  = curve(FLOWER_2_POSE, new Pose(20, 20), SHOOT_POSE).constant(SHOOT_POSE.heading());

        telemetry.addLine("Place robot back-right of 3x3 mat, SHOOTER facing forward (+X)");
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        shooter.setEnabled(true); // keep flywheel spun up the entire auto
        enterState(State.SHOOT_PRELOAD);
    }

    @Override
    public void loop() {
        RobotConfig.clearBulkCache(allHubs);
        follower.update();

        boolean wantFire = false;
        boolean wantIntake = false;
        boolean wantFlower = false;

        switch (state) {
            case SHOOT_PRELOAD:
                wantFire = true;
                if (finishedShooting(PRELOAD_SHOOT_SEC)) {
                    follower.follow(toFlower1);
                    enterState(State.TO_FLOWER_1);
                }
                break;

            case TO_FLOWER_1:
                wantFlower = true;
                wantIntake = true;
                if (follower.atParametricEnd()) {
                    enterState(State.COLLECT_FLOWER_1);
                }
                break;

            case COLLECT_FLOWER_1:
                wantFlower = true;
                wantIntake = true;
                if (stateTimer.seconds() >= FLOWER_DWELL_SEC) {
                    follower.follow(toShoot1);
                    enterState(State.TO_SHOOT_1);
                }
                break;

            case TO_SHOOT_1:
                wantIntake = true; // pull balls up into transfer while driving back
                if (follower.atParametricEnd()) {
                    enterState(State.SHOOT_1);
                }
                break;

            case SHOOT_1:
                wantFire = true;
                if (finishedShooting(CYCLE_SHOOT_SEC)) {
                    follower.follow(toFlower2);
                    enterState(State.TO_FLOWER_2);
                }
                break;

            case TO_FLOWER_2:
                wantFlower = true;
                wantIntake = true;
                if (follower.atParametricEnd()) {
                    enterState(State.COLLECT_FLOWER_2);
                }
                break;

            case COLLECT_FLOWER_2:
                wantFlower = true;
                wantIntake = true;
                if (stateTimer.seconds() >= FLOWER_DWELL_SEC) {
                    follower.follow(toShoot2);
                    enterState(State.TO_SHOOT_2);
                }
                break;

            case TO_SHOOT_2:
                wantIntake = true;
                if (follower.atParametricEnd()) {
                    enterState(State.SHOOT_2);
                }
                break;

            case SHOOT_2:
                wantFire = true;
                if (finishedShooting(CYCLE_SHOOT_SEC)) {
                    shooter.setEnabled(false);
                    enterState(State.DONE);
                }
                break;

            case DONE:
                break;
        }

        // Update mechanisms every loop in parallel with Pedro Follower
        boolean firing = shooter.update(wantFire);
        if (wantFire && firing && !fireTimerStarted) {
            fireTimer.reset();
            fireTimerStarted = true;
        }

        if (wantIntake || firing) {
            intake.intake();
        } else {
            intake.stopIntake();
        }
        intake.setFlowerDeployed(wantFlower);

        Pose p = follower.pose();
        telemetry.addData("State", "%s (%.1fs)", state, stateTimer.seconds());
        telemetry.addData("Pose", "x=%.1f  y=%.1f  hdg=%.1f deg",
                p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Shooter", "%.0f/%.0f RPM | ready=%b | firing=%b",
                shooter.getRpm(), shooter.getTargetRpm(), shooter.isReady(), firing);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
    }

    private void enterState(State next) {
        state = next;
        stateTimer.reset();
        fireTimerStarted = false;
    }

    private boolean finishedShooting(double shootDurationSec) {
        boolean doneFiring = fireTimerStarted && fireTimer.seconds() >= shootDurationSec;
        boolean timedOut = stateTimer.seconds() >= MAX_SHOOT_WAIT_SEC;
        return doneFiring || timedOut;
    }
}
