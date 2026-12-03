package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeSubsystem {

    private static final double GATE_POSITION_STEP = 0.05;

    private final DcMotor frontIntake;
    private final Servo Deflowerer;

    // Keep tuned presets between loops; reset them when this subsystem is recreated.

    private final double deflowererDown = 0.7;
    private final double deflowererUp = 0.2;
    private boolean teleOpInitialized;

    public enum IntakeState {IDLE, INTAKE,INTAKEFLOWER, OUTTAKE}
    public IntakeState currentIntakeState = IntakeState.IDLE;
    private final ElapsedTime autoIntakeTimer = new ElapsedTime();

    public IntakeSubsystem(HardwareMap hardwareMap) {
        frontIntake = hardwareMap.get(DcMotor.class, "intake");
        Deflowerer = hardwareMap.get(Servo.class, "Deflowerer");
        frontIntake.setDirection(DcMotor.Direction.FORWARD);
        frontIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void runIntake(Gamepad gamepad, double power) {
        if (!teleOpInitialized) {
            raiseDeflowerer();
            teleOpInitialized = true;
        }

        if (gamepad.left_trigger > 0.1) {
            currentIntakeState = IntakeState.INTAKE;
            setFrontIntake(power);
        } else if (gamepad.left_bumper) {
            currentIntakeState = IntakeState.OUTTAKE;
            setFrontIntake(-power);
        } else {
            currentIntakeState = IntakeState.IDLE;
            setFrontIntake(0);
        }

        if (gamepad.aWasPressed()) {
            toggleDeflowerer();
        }
    }

    public void toggleDeflowerer() {
        if (Deflowerer.getPosition() == deflowererUp) {
            lowerDeflowerer();
        } else {
            raiseDeflowerer();
        }
    }

    public void lowerDeflowerer() {
        Deflowerer.setPosition(deflowererDown);
    }

    public void raiseDeflowerer() {
        Deflowerer.setPosition(deflowererUp);
    }

    public void setFrontIntake(double power) {
        frontIntake.setPower(power);
    }


    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake state", currentIntakeState);
        telemetry.addLine("GP1 LT: intake | LB: outtake | A: toggle deflowerer");
    }

    public void stop() {
        currentIntakeState = IntakeState.IDLE;
        setFrontIntake(0);
        raiseDeflowerer();
    }
}
