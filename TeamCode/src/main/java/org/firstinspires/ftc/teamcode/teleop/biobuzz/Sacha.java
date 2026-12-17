package org.firstinspires.ftc.teamcode.teleop.biobuzz;
import static org.firstinspires.ftc.teamcode.util.Position.headingFromRelativePosition;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="Sacha BioBuzz", group="BioBuzz")

public class Sacha extends Generic {
    @Override
    protected void teleIteration() {
        chassis.cameraTest();
    }
}