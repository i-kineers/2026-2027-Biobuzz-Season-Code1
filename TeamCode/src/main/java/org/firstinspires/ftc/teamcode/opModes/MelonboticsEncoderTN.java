package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

@TeleOp(name = "TN Encoder Test", group = "Calibration")
public class MelonboticsEncoderTN extends OpMode {

    private AnalogInput encoder;

    private double voltage;
    private double angle;

    @Override
    public void init() {
        encoder = hardwareMap.get(AnalogInput.class, "encoder");
    }

    @Override
    public void loop() {
        voltage = encoder.getVoltage();
        angle = (voltage / 3.3) * 360.0;

        telemetry.addData("Voltage", voltage);
        telemetry.addData("Angle", angle);
        telemetry.update();
    }
}