package org.firstinspires.ftc.teamcode.auto.biobuzz;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.auto.BaseAuto;
import org.firstinspires.ftc.teamcode.chassis.ScorpChassisBase;
import org.firstinspires.ftc.teamcode.devices.biobuzz.Devices;

public abstract class BaseAutoBiobuzz extends BaseAuto {
    protected Devices devices = null;
    @Override
    protected void autoStart() {
    }
    @Override
    protected void autoInit() {
        super.autoInit();
        devices = new Devices(this);
        devices.launcher.reset();

    }
}