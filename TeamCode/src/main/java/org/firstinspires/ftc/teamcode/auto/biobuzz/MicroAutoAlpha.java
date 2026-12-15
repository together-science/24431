package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

/*
7:36AM 12/12/2016
Matthew Martinez
Hopefully tips then leaves in auto
 */

@Autonomous(name = "Micro-Alpha")
public class MicroAutoAlpha extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        sleep(20000);
        devices.launcher.fire();
        sleep(200);
        chassis.strafeTo(12, 0, ScorpChassisBase.DRIVE_SPEED_NORMAL);
    }
}
