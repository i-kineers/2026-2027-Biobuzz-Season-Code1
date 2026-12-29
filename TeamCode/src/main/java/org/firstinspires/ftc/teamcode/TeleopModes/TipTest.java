package org.firstinspires.ftc.teamcode.TeleopModes;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.WebcamVisionSubsystem;

@TeleOp(name = "Tip Test")
public class TipTest extends OpMode {

    private WebcamVisionSubsystem vision;
    private boolean isBlue = true;          // change for your side
    private boolean isAudienceSide = true;  // change for your side

    @Override
    public void init() {
        vision = new WebcamVisionSubsystem(hardwareMap);
    }
    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) isBlue = true;                 // X = blue
        if (gamepad1.dpad_right) isBlue = false;                // B = red
        if (gamepad1.dpad_down) isAudienceSide = true;  // audience
        if (gamepad1.dpad_up) isAudienceSide = false;   // scoring

        vision.update();
        telemetry.addData("Looking for", (isBlue ? "BLUE " : "RED ")
                + (isAudienceSide ? "AUDIENCE" : "SCORING"));
        vision.addTelemetry(telemetry);
        telemetry.update();
    }
    @Override
    public void start() {
        vision.resetTipDetection();
    }

    @Override
    public void loop() {
        vision.update();
        vision.updateTipDetection(isBlue, isAudienceSide);

        // press A on gamepad 1 to start over
        if (gamepad1.a) {
            vision.resetTipDetection();
        }

        telemetry.addLine("===== TIP TEST =====");
        telemetry.addData("Tip State", vision.getTipState());
        telemetry.addData("Can Shoot", vision.canShoot());
        telemetry.addData("Has Tipped", vision.hasTipped());
        telemetry.addData("Tip Count", vision.getTipCount());

        vision.addTelemetry(telemetry);
        telemetry.update();
    }
    @Override
    public void stop() {
        vision.close();
    }
}