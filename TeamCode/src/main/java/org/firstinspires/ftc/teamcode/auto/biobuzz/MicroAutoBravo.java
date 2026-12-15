package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

/*
7:35AM 12/12/2026
Matthew Martinez
Hopefully tips, leaves, and parks in auto
 */

@Autonomous(name = "Micro-Bravo")
public class MicroAutoBravo extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        devices.launcher.fire();
        chassis.strafeTo(108, 0, ScorpChassisBase.DRIVE_SPEED_NORMAL); // Go 4.5 tiles forward
        chassis.strafeTo(120, 60, ScorpChassisBase.DRIVE_SPEED_NORMAL); // Go 2.5 tiles left
    }
}