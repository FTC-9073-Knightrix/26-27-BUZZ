package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;

public class Tuning {
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner(hw -> new Mecanum(hw, RobotConfig.createMecanumConfig()));
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hw -> new PinpointLocalizer(hw, RobotConfig.createPinpointConfig()),
                hw -> new Mecanum(hw, RobotConfig.createMecanumConfig())
        );
    }
}
