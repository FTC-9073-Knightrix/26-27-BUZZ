package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Alliance;

@TeleOp(name = "TeleOp - BLUE", group = "Competition")
public class BlueTeleOp extends BaseTeleOp {
    public BlueTeleOp() {
        super(Alliance.BLUE);
    }
}
