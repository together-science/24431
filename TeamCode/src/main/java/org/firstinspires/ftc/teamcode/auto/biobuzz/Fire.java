package org.firstinspires.ftc.teamcode.auto.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "fire!")
public class Fire extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        chassis.strafeTo(10, 10, 0.2);
    }
}
