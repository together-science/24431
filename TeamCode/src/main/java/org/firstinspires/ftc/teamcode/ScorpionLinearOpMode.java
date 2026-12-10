package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.BaseAuto;
import org.firstinspires.ftc.teamcode.util.TempMessages;

public abstract class ScorpionLinearOpMode extends LinearOpMode {
    public TempMessages tms = new TempMessages();

    public boolean isAuto() {
        return this instanceof BaseAuto;
    }
}