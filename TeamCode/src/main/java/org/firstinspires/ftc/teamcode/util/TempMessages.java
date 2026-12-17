package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.stream.Collectors;

public class TempMessages {
    private static class TempMessageEntry {
        public TempMessageEntry (String msg, long expires) {
            this.msg = msg;
            this.expires = expires;
        }
        String msg;
        long expires;
    }

    private ArrayList<TempMessageEntry> msgs = new ArrayList<>();

    public void add(String msg, int ms) {
        msgs.add(new TempMessageEntry(msg, System.currentTimeMillis() + ms));
    }

    public void add(String msg) {
        add(msg, 5000);
    }

    public String[] getAllCurrent() {
        String[] result = new String[0];
        try {
            long now = System.currentTimeMillis();
            msgs = msgs.stream()
                    .filter((TempMessageEntry e) -> e.expires > now)
                    .collect(Collectors.toCollection(ArrayList::new));
            result = msgs.stream()
                    .map((TempMessageEntry e) -> e.msg)
                    .toArray(String[]::new);
        } catch (Exception e) {
            result = new String[] {"Exception in tms: "+e.getMessage()};
        }
        return result;

    }

    public void display(Telemetry tel) {
        for (String s : getAllCurrent()) {
            tel.addData("Temp:", s);
        }
        tel.update();
    }
}
