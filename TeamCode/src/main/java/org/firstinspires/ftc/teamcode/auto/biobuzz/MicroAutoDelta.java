package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

/*
7:43AM 12/12/2026
Matthew Martinez
Emergency plan: All else has failed, get leave and park (Moves forward 12 inches in desired direction)
 */

@Autonomous(name = "Micro-Delta")
public class MicroAutoDelta extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        chassis.strafeTo(12, 0, ScorpChassisBase.DRIVE_SPEED_NORMAL);
    }
}