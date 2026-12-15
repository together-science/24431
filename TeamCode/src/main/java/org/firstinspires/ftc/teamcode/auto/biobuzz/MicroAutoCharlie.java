package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;

/*
7:39AM 12/12/2026
Matthew Martinez
Made to accommodate capable alliance partners by waiting 15 seconds the firing on the
opposite to starting side (Assumes during initial 15 seconds partners made a tip), then leaves
 */

@Autonomous(name = "Micro-Charlie")
public class MicroAutoCharlie extends BaseAutoBiobuzz {
    @Override
    protected void auto() {
        sleep(15000);
        devices.launcher.fire();
        chassis.strafeTo(12, 0, ScorpChassisBase.DRIVE_SPEED_NORMAL);
    }
}
