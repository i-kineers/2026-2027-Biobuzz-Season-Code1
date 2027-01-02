
package org.firstinspires.ftc.teamcode.TeleopModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp(name = "Servo Break In", group = "Testing")
public class ServoBreakin extends OpMode {

    private TurretSubsystem turret;
    // Test static feedforward directly, with PID disabled.
    private int powerThousandths;

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);
        turret.setServo(0);
    }

    @Override
    public void loop() {

        if (gamepad1.dpadUpWasPressed()) powerThousandths += 10;
        if (gamepad1.dpadDownWasPressed()) powerThousandths -= 10;
        if (gamepad1.dpadRightWasPressed()) powerThousandths++;
        if (gamepad1.dpadLeftWasPressed()) powerThousandths--;
        powerThousandths = Math.max(0, Math.min(1000, powerThousandths));
        if (gamepad1.b) powerThousandths = 0;

        double kS = powerThousandths / 1000.0;
        double power = 0.0;
        if (gamepad1.right_bumper != gamepad1.left_bumper) {
            power = gamepad1.right_bumper ? kS : -kS;
        }
        turret.setServo(power);
        turret.getEncoderAngle();

        telemetry.addLine("D-pad up/down +/-0.010 | right/left +/-0.001");
        telemetry.addLine("Hold RB (+) or LB (-) | Release to stop | B resets");
        telemetry.addData("Static feedforward (kS)", "%.3f", kS);
        telemetry.addData("Servo power", "%.3f", power);
        telemetry.addData("Turret angle (deg)", "%.2f", turret.getTurretAccumulatedAngle());
        telemetry.addData("Velocity (deg/s)", "%.2f", turret.getAngularVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.setServo(0);
    }
}
