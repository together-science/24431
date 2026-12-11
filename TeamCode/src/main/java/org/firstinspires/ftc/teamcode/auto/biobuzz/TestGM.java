package org.firstinspires.ftc.teamcode.auto.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

@Autonomous(name = "-- TestGM")
public class TestGM extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        chassis.strafeTo(12, 0, ScorpChassisBase.DRIVE_SPEED_NORMAL);
        sleep(5000);
        chassis.strafeTo(12, 12, ScorpChassisBase.DRIVE_SPEED_NORMAL);
        sleep(5000);
        chassis.strafeTo(0, 12, ScorpChassisBase.DRIVE_SPEED_NORMAL);
        sleep(5000);
        chassis.strafeTo(0, 0, ScorpChassisBase.DRIVE_SPEED_NORMAL);
        sleep(5000);
        //sleep(5000);
    }
}
