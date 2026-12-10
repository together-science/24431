package org.firstinspires.ftc.teamcode.auto.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "-- fire!")
public class Fire extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        devices.launcher.fire();
        //sleep(5000);
    }
}
