package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeSubsystem {

    private final DcMotor leftIntake;
    private final DcMotor rightIntake;
    private final Servo deflowerer;

    // Deflowerer positions
    private final double deflowererDown = 0.7;
    private final double deflowererUp = 0.2;
    private boolean deflowererLowered = false;

    // Intake FSM
    public enum IntakeState {
        IDLE,
        INTAKE,
        INTAKEFLOWER,
        OUTTAKE
    }

    private IntakeState currentIntakeState = IntakeState.IDLE;
    private double intakePower = 0;

    public IntakeSubsystem(HardwareMap hardwareMap) {

        leftIntake = hardwareMap.get(DcMotor.class, "leftIntake");
        rightIntake = hardwareMap.get(DcMotor.class, "rightIntake");
        deflowerer = hardwareMap.get(Servo.class, "Deflowerer");

        leftIntake.setDirection(DcMotor.Direction.FORWARD);
        rightIntake.setDirection(DcMotor.Direction.REVERSE);

        leftIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        leftIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        setIntakePower(0);
        raiseDeflowerer();
    }

    // Changes the intake FSM state
    public void setState(IntakeState newState, double power) {

        power = Range.clip(Math.abs(power), 0, 1);

        if (currentIntakeState == newState && intakePower == power) {
            return;
        }

        currentIntakeState = newState;
        intakePower = power;

        switch (currentIntakeState) {

            case IDLE:
                setIntakePower(0);
                break;

            case INTAKE: // The INTAKE and INTAKEFLOWER case both share the same line of code
            case INTAKEFLOWER:
                setIntakePower(intakePower);
                break;

            case OUTTAKE:
                setIntakePower(-intakePower);
                break;
        }
    }

    // TeleOp intake controls
    public void runIntake(Gamepad gamepad, double feedPower, boolean feeding) {

        if (feeding) {
            setState(IntakeState.INTAKE, feedPower);
        } else if (gamepad.left_trigger > 0.1) {
            setState(IntakeState.INTAKE, 1.0);

        } else if (gamepad.left_bumper) {
            setState(IntakeState.OUTTAKE, 1.0);

        } else {
            setState(IntakeState.IDLE, 0);
        }

        // Independent deflowerer control
        if (gamepad.aWasPressed()) {
            toggleDeflowerer();
        }
    }

    // Independent deflowerer controls
    public void raiseDeflowerer() {
        deflowerer.setPosition(deflowererUp);
        deflowererLowered = false;
    }

    public void lowerDeflowerer() {
        deflowerer.setPosition(deflowererDown);
        deflowererLowered = true;
    }

    public void toggleDeflowerer() {

        if (deflowererLowered) {
            raiseDeflowerer();
        } else {
            lowerDeflowerer();
        }
    }

    // Intake motor control
    private void setIntakePower(double power) {
        leftIntake.setPower(power);
        rightIntake.setPower(power);
    }

    public IntakeState getCurrentState() {
        return currentIntakeState;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake State", currentIntakeState);
        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Deflowerer Lowered", deflowererLowered);
        telemetry.addLine("GP1 LT: Intake | LB: Outtake | A: Toggle Deflowerer");
    }

    // Stops intake motors without changing deflowerer position
    public void stop() {
        setState(IntakeState.IDLE, 0);
    }
}
