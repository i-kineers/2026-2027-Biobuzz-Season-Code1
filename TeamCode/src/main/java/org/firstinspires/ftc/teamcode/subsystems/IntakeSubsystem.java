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

    private final double deflowererDown = 0;
    private final double deflowererUp = 1;
    private double lastDeflowererPosition;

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

        if (gamepad.left_trigger > 0.1) {
            currentIntakeState = IntakeState.INTAKE;

        } else if (gamepad.aWasPressed()) {
            currentIntakeState = IntakeState.INTAKEFLOWER;

        } else if (gamepad.left_bumper) {
            currentIntakeState = IntakeState.OUTTAKE;

         } else {
            currentIntakeState = IntakeState.IDLE;
         }

        intakeFSM(power);
    }

    public void intakeFSM(double power) {
        switch (currentIntakeState) {

            case INTAKE:
                setFrontIntake(-power);
                break;
            case INTAKEFLOWER:
                toggleDeflowerer();
                break;
            case OUTTAKE:
                setFrontIntake(power);
                Deflowerer.setPosition(deflowererUp);
                break;

            case IDLE:
                setFrontIntake(0);
                Deflowerer.setPosition(deflowererUp);
                break;
        }
    }

    public void toggleDeflowerer() {
        lastDeflowererPosition = Deflowerer.getPosition();

        Deflowerer.setPosition(lastDeflowererPosition == deflowererUp ? deflowererDown : deflowererUp);
    }

    public void setFrontIntake(double power) {
        frontIntake.setPower(power);
    }

    public Command autoOPMODEintake(long durationMs){
        return Command.build()

                .setStart(() -> {
                    currentIntakeState = IntakeState.INTAKE;
                    autoIntakeTimer.reset();
                })

                .setExecute(() -> {
                    intakeFSM(1);
                })

                .setDone(() ->
                        autoIntakeTimer.milliseconds() >= durationMs
                )

                .setEnd(endCondition -> {
                    stop();
                });
    }
//    This is next method is based on when we need to intake for flower during auto
    public Command autoOPMODEintakeFLOWER(long durationMs){
        return Command.build()

                .setStart(() -> {
                    currentIntakeState = IntakeState.INTAKEFLOWER;
                    autoIntakeTimer.reset();
                })

                .setExecute(() -> {
                    intakeFSM(1);
                })

                .setDone(() ->
                        autoIntakeTimer.milliseconds() >= durationMs
                )

                .setEnd(endCondition -> {
                    stop();
                });
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake state", currentIntakeState);
        telemetry.addLine("GP1 LT: intake | LB: outtake");
    }

    public void stop() {
        currentIntakeState = IntakeState.IDLE;
        setFrontIntake(0);
        Deflowerer.setPosition(0);
    }
}
