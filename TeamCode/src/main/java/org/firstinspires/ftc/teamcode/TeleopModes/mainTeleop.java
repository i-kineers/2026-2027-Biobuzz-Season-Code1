package org.firstinspires.ftc.teamcode.TeleopModes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.utils.AutoPoseHandoff;

@Configurable
@TeleOp(name = "Main TeleOp")
public class mainTeleop extends OpMode {

    public static double DEFAULT_START_X = 133.63006482982172;
    public static double DEFAULT_START_Y = 31.62155591572124;
    public static double DEFAULT_START_HEADING_DEGREES = 180;

    private boolean isBlue = true;
    private Robot master;

    @Override
    public void init() {
        telemetry.addLine("Main TeleOp Initialized.");
        telemetry.addLine("Wait for side selection in init_loop...");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.yWasPressed()) {
            isBlue = !isBlue;
        }

        // --- Telemetry Display ---
        telemetry.addLine("=== PRE-MATCH SELECTION ===");
        telemetry.addData("Selected Alliance", isBlue ? "BLUE" : "RED");
        Pose autoPose = AutoPoseHandoff.peek();
        if (autoPose != null) {
            telemetry.addData("Starting pose (Auto)", "X %.1f in, Y %.1f in, heading %.1f deg",
                    autoPose.x(), autoPose.y(), Math.toDegrees(autoPose.heading()));
        } else {
            telemetry.addData("Starting pose (Default)", "X %.1f in, Y %.1f in, heading %.1f deg",
                    DEFAULT_START_X, DEFAULT_START_Y, DEFAULT_START_HEADING_DEGREES);
        }
        telemetry.addLine("Press (Y) on Gamepad 1 to Toggle");
        telemetry.addLine("----------------------------------");
        telemetry.addLine("Press START when ready.");
        telemetry.addLine("Point turret straight back before START to set zero.");
        telemetry.addLine("GP1 RB toggles turret auto-aim. Right stick steers.");
        telemetry.addLine("Shooter idles after START. GP1 RT: shoot | Start/Options: off/on.");
        telemetry.addLine("GP1 Back/Share: reset driving reference | LT: intake | LB: outtake.");
        telemetry.update();
    }

    @Override
    public void start() {
        Pose autoPose = AutoPoseHandoff.consume();
        if (autoPose != null) {
            master = new Robot(hardwareMap, isBlue, autoPose.x(), autoPose.y(),
                    Math.toDegrees(autoPose.heading()));
        } else {
            master = new Robot(hardwareMap, isBlue,
                    DEFAULT_START_X, DEFAULT_START_Y, DEFAULT_START_HEADING_DEGREES);
        }
    }

    @Override
    public void loop() {
        master.mainLogic(gamepad1, gamepad2, telemetry);
    }

    @Override
    public void stop() {
        if (master != null) {
            master.stop();
        }
    }

}
