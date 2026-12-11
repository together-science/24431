package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

@Autonomous(name = "TestB")
public class BioShoot extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        try {
            devices.launcher.fire();
        } catch (Exception e) {
            tms.add("Tried to fire but lowkey just didn't feel like it", 1000);
        }
        sleep(200);
        chassis.strafeTo(12, 0, ScorpChassisBase.DRIVE_SPEED_FAST);
//        chassis.strafeTo(107, 45, ScorpChassisBase.DRIVE_SPEED_NORMAL);
    }
}
// X = Forward, Y = Left

/**
 * The 3 R's
 * Retrospect
 * Revise
 * Repeat
 */