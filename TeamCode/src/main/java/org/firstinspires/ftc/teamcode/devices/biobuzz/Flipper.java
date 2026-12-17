package org.firstinspires.ftc.teamcode.devices.biobuzz;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.ScorpionLinearOpMode;
import org.firstinspires.ftc.teamcode.teleop.BaseTeleOp;

public class Flipper {
    private Servo flipperServo = null;
    private static final double OPEN = -1.0;
    private static final double CLOSED = 1.0;
    private final ScorpionLinearOpMode op;
    private Thread thread;

    Flipper(ScorpionLinearOpMode op, String flipperName) {
        this.op = op;

        try {
            flipperServo = op.hardwareMap.get(Servo.class, flipperName);
        } catch (Exception e) {

        }
    }

    public void open() {
        if (flipperServo == null) {
            return ;
        }

        if (thread != null) {
            thread.interrupt();
            thread = null;
        }
        op.tms.add("Flipper:in open");
        flipperServo.setPosition(OPEN);
    }

    public void close() {
        if (flipperServo == null) {
            return ;
        }

        if (thread != null) {
            thread.interrupt();
            thread = null;
        }
        op.tms.add("Flipper:in close");
        flipperServo.setPosition(CLOSED);
    }

    public void on() {
        if (flipperServo == null) {
            return ;
        }

        // thread already up? all done here
        if (thread != null) {
            return;
        }

        thread = new Thread(()->{
            try {
                do {
                    op.tms.add("Flipper:before open");
                    flipperServo.setPosition(OPEN);
                    //noinspection BusyWait
                    Thread.sleep(1000);
                    op.tms.add("Flipper:before close");
                    flipperServo.setPosition(CLOSED);
                    //noinspection BusyWait
                    Thread.sleep(1000);
                } while (true);
            } catch (InterruptedException ex) {
                op.tms.add("Flipper thread stopped");
            }  catch (Exception ex) {
                op.tms.add("Flipper thread exception: "+ex.getMessage());
            }
        });
        thread.start();
        op.tms.add("Flipper on");
    }

    public void off() {
        if (flipperServo == null) {
            return ;
        }

        if (thread == null) {
            return;
        }

        op.tms.add("Flipper: interrupting thread");
        thread.interrupt();
        thread = null;
        close();
        op.tms.add("Flipper off");
    }


    public void toggle() {
        if (flipperServo == null) {
            return ;
        }

        if (thread == null) {
            on();
        } else {
            off();
        }
    }
}
