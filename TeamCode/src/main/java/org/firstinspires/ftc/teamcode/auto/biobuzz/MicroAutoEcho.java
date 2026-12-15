package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

/*
7:48AM 12/12/2026
Matthew Martinez
Start at bottom, fire, go left, go forward, park
 */

@Autonomous(name = "Micro-Echo")
public class MicroAutoEcho extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        devices.launcher.fire();
        sleep(200);
        chassis.strafeTo(12, 36, ScorpChassisBase.DRIVE_SPEED_NORMAL);
        chassis.strafeTo(42, 36, ScorpChassisBase.DRIVE_SPEED_NORMAL);
        chassis.strafeTo(42, 40, ScorpChassisBase.DRIVE_SPEED_NORMAL);
    }
}
