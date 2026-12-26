package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Alliance;

@TeleOp(name = "TeleOp - RED", group = "Competition")
public class RedTeleOp extends BaseTeleOp {
    public RedTeleOp() {
        super(Alliance.RED);
    }
}
