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

import java.util.List;

import static com.pedropathing.api.Paths.curve;

/**
 * 3x3 mat Bezier test auto (28" x 28" arc out and back to (0, 0)).
 * Place robot near the back-right of the 3x3 mat facing forward (+X, with +Y to its left).
 */
@Autonomous(name = "Test: Bezier Auto", group = "Test")
public class BezierTestAuto extends OpMode {
    private enum State {
        CURVE_OUT,
        HOLD_AT_CORNER,
        CURVE_BACK,
        DONE
    }

    private List<LynxModule> allHubs;
    private Follower follower;
    private Path outCurve;
    private Path backCurve;

    private State state = State.CURVE_OUT;
    private final ElapsedTime stateTimer = new ElapsedTime();

    @Override
    public void init() {
        allHubs = RobotConfig.initBulkCaching(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(Pose.zero());

        Pose start   = Pose.zero();
        Pose control = new Pose(28, 0);
        Pose corner  = new Pose(28, 28);

        outCurve  = curve(start, control, corner).tangent();
        backCurve = curve(corner, control, start).constant(0);

        telemetry.addLine("Place robot back-right of 3x3 mat facing forward (+X)");
    }

    @Override
    public void start() {
        follower.setPose(Pose.zero());
        follower.follow(outCurve);
        state = State.CURVE_OUT;
        stateTimer.reset();
    }

    @Override
    public void loop() {
        RobotConfig.clearBulkCache(allHubs);
        follower.update();

        switch (state) {
            case CURVE_OUT:
                if (follower.atParametricEnd()) {
                    stateTimer.reset();
                    state = State.HOLD_AT_CORNER;
                }
                break;

            case HOLD_AT_CORNER:
                if (stateTimer.seconds() >= 0.5) {
                    follower.follow(backCurve);
                    state = State.CURVE_BACK;
                }
                break;

            case CURVE_BACK:
                if (follower.atParametricEnd()) {
                    state = State.DONE;
                }
                break;

            case DONE:
                break;
        }

        Pose p = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Pose", "x=%.1f  y=%.1f  hdg=%.1f deg",
                p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
