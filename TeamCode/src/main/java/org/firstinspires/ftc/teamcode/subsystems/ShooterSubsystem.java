package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;

/** Single-motor flywheel control. Call update(gamepad) once per TeleOp loop. */
public class ShooterSubsystem {

    // Starting values from last year's shooter; tune for this motor and gearing.
    public double kP = 0.0035;
    public double kI = 0.00001;
    public double kD = 0.000001;

    public double kF_LOW = 0.000467;
    public double kF_HIGH = 0.000392;
    public double LOW_TARGET_TPS = 760;
    public double HIGH_TARGET_TPS = 1460;

    // Operating speeds, independent of the feedforward calibration points above.
    // Idle is a separately tunable preset; changing the shooting target leaves it unchanged.
    public static double SHOOTING_TARGET_TPS = 1700;
    public double IDLE_TARGET_TPS = SHOOTING_TARGET_TPS * 1;

    private static final double RECOVERY_START_RATIO = 0.95;
    private static final double READY_SPEED_RATIO = 0.98;
    public double DANGER_THRESHOLD = RECOVERY_START_RATIO;
    // Maximum power change per update(), matching last year's units.
    // 1.0 permits an immediate change across the full power range.
    public double RECOVERY_SLEW = 1.0;

    private final DcMotorEx flywheel;
    private final Servo gate;
    private final VoltageSensor batteryVoltage;
    private final ElapsedTime pidTimer = new ElapsedTime();
    private final ElapsedTime recoveryTimer = new ElapsedTime();

    private static double targetTPS = 0.0;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastPower = 0.0;
    private boolean hasLastError = false;
    private boolean wasBangBang = false;
    private boolean isRecovering = false;
    private double lastRecoveryTime = 0.0;
    private static final double GATE_OPEN = 0.9;
    private static final double GATE_CLOSED = 0.0;
    private boolean gateOpen = false;

    public enum ShooterState {OFF, SHOOTING, INTAKING}
    public ShooterState shooterState = ShooterState.INTAKING;
    public ShooterSubsystem(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(0.0);

        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        flywheel.setPower(0.0);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Read encoder velocity while this class controls motor power itself.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        resetController();
    }

    private void handleShotStates(Gamepad gamepad, Gamepad gamepad2) {
        // OFF stays latched until Start is pressed again.
        if (gamepad.startWasPressed()) {
            shooterState = shooterState == ShooterState.OFF
                    ? ShooterState.INTAKING : ShooterState.OFF;
        }
        if (shooterState != ShooterState.OFF) {
            shooterState = gamepad.right_trigger > 0.3
                    ? ShooterState.SHOOTING : ShooterState.INTAKING;
        }
        if (gamepad2.dpadUpWasPressed()) {
            increaseTargetTPS();
        } else if (gamepad2.dpadDownWasPressed()) {
            decreaseTargetTPS();
        }
    }

    public void handleShotLogic() {
        switch (shooterState)  {
            case OFF:
                stop();
                break;
            case INTAKING:
                gate.setPosition(0);
                setTargetTPS(IDLE_TARGET_TPS);
                break;
            case SHOOTING:
                setTargetTPS(SHOOTING_TARGET_TPS);
                gate.setPosition(targetTPS > 0.0 ? 0.9 : 0.0);
                break;
        }
    }
    public Command autoOPMODEShoot(long durationMs, IntakeSubsystem intakeSubsystem) {
        ShootingCommands shootingCommands = new ShootingCommands(this, intakeSubsystem);
        return durationMs > 0 ? shootingCommands.shoot(durationMs / 1000.0)
                : shootingCommands.stopShooter();
    }

    public void prepareShot() {
        shooterState = ShooterState.INTAKING;
        gate.setPosition(0);
        setTargetTPS(SHOOTING_TARGET_TPS);
    }

    public boolean isAtTargetSpeed() {
        return targetTPS > 0.0 && getVelocity() >= targetTPS * READY_SPEED_RATIO;
    }

    /** Selects idle/shooting/off, applies the gate state, and updates motor power. */
    public void update(Gamepad gamepad, Gamepad gamepad2) {
        handleShotStates(gamepad, gamepad2);
        handleShotLogic();
        update();
    }

    /** Runs velocity control for a target supplied through setTargetTPS(). */
    public void update() {
        if (targetTPS <= 0.0) {
            stop();
            return;
        }

        double currentTPS = getVelocity();
        double dt = Math.max(pidTimer.seconds(), 0.001);
        pidTimer.reset();

        double rawPower = calculatePIDF(currentTPS, dt);
        double voltage = batteryVoltage.getVoltage();
        if (Double.isNaN(voltage) || Double.isInfinite(voltage) || voltage <= 0.0) {
            voltage = 12.0;
        }

        // Limit before slewing so lastPower always represents a real motor command.
        double requestedPower = Range.clip(rawPower * (12.0 / voltage), 0.0, 1.0);
        lastPower = applySlew(requestedPower);
        flywheel.setPower(lastPower);
        monitorRecovery(currentTPS);
    }

    private double calculatePIDF(double currentTPS, double dt) {
        double error = targetTPS - currentTPS;
        boolean bangBang = currentTPS < targetTPS * DANGER_THRESHOLD;

        // Avoid a derivative kick on startup or when leaving full-power recovery.
        double derivative = hasLastError && !wasBangBang ? (error - lastError) / dt : 0.0;
        lastError = error;
        hasLastError = true;
        wasBangBang = bangBang;

        if (bangBang) {
            integralSum = 0.0;
            return 1.0;
        }

        if (Math.abs(error) < 150.0) {
            integralSum += error * dt;
        } else {
            integralSum = 0.0;
        }

        double targetRange = HIGH_TARGET_TPS - LOW_TARGET_TPS;
        double slope = targetRange == 0.0 ? 0.0 : (kF_HIGH - kF_LOW) / targetRange;
        double kF = kF_LOW + (targetTPS - LOW_TARGET_TPS) * slope;
        return targetTPS * kF + kP * error + kI * integralSum + kD * derivative;
    }

    private double applySlew(double requestedPower) {
        double maxChange = Range.clip(RECOVERY_SLEW, 0.0, 1.0);
        double change = Range.clip(requestedPower - lastPower, -maxChange, maxChange);
        return Range.clip(lastPower + change, 0.0, 1.0);
    }

    private void monitorRecovery(double currentTPS) {
        double ratio = currentTPS / targetTPS;
        // Measure recovery even when full-power recovery is disabled for PID tuning.
        if (!isRecovering && ratio < RECOVERY_START_RATIO) {
            isRecovering = true;
            recoveryTimer.reset();
        }
        if (isRecovering && ratio >= READY_SPEED_RATIO) {
            isRecovering = false;
            lastRecoveryTime = recoveryTimer.milliseconds();
        }
    }

    /**
     * Supplies the shooting preset, including targets from a future dynamic speed system.
     * Call before update(gamepad). Units are encoder ticks per second, not RPM.
     */
    public void setShootingTargetTPS(double tps) {
        if (Double.isNaN(tps) || Double.isInfinite(tps) || tps <= 0.0) {
            throw new IllegalArgumentException("Shooting target TPS must be finite and positive");
        }
        SHOOTING_TARGET_TPS = tps;
    }

    /**
     * Direct target for update() without a gamepad. Zero stops the motor immediately.
     * update(gamepad) selects its own target from the idle/shooting presets.
     */
    public void setTargetTPS(double tps) {
        if (Double.isNaN(tps) || Double.isInfinite(tps)) {
            throw new IllegalArgumentException("Shooter target TPS must be finite");
        }
        double newTarget = Math.max(0.0, tps);
        if (newTarget <= 0.0) {
            stop();
        } else if (newTarget != targetTPS) {
            targetTPS = newTarget;
            resetController();
        }
    }

    /** Stops immediately, bypassing the slew limit. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter state", getShooterState());
        telemetry.addData("Shooter target (TPS)", getTargetTPS());
        telemetry.addData("Shooter actual (TPS)", getVelocity());
        telemetry.addData("Shooter power", "%.2f", getPower());
        addRecoveryTelemetry(telemetry);
        telemetry.addLine("GP1 RT: shoot | Start/Options: toggle shooter off/on");
    }

    public void addRecoveryTelemetry(Telemetry telemetry) {
        telemetry.addData("Last shooter recovery (ms)",
                lastRecoveryTime > 0.0 ? Math.round(lastRecoveryTime) : "Pending");
    }

    public void stop() {
        shooterState = ShooterState.OFF;
        targetTPS = 0.0;
        lastPower = 0.0;
        gate.setPosition(0);
        flywheel.setPower(0.0);
        resetController();
    }
    private void resetController() {
        integralSum = 0.0;
        lastError = 0.0;
        hasLastError = false;
        wasBangBang = false;
        isRecovering = false;
        pidTimer.reset();
        recoveryTimer.reset();
    }
    public void openGate() {
        gateOpen = true;
        gate.setPosition(GATE_OPEN);
    }

    public void closeGate() {
        gateOpen = false;
        gate.setPosition(GATE_CLOSED);
    }

    public boolean isGateOpen() {
        return gateOpen;
    }
    public double getTargetTPS() {
        return targetTPS;
    }

    public static void increaseTargetTPS() {
        SHOOTING_TARGET_TPS += 10;
    }

    public static void decreaseTargetTPS() {
        SHOOTING_TARGET_TPS -= 10;
    }

    public ShooterState getShooterState() {
        return shooterState;
    }

    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public double getPower() {
        return lastPower;
    }

    public boolean isRecovering() {
        return isRecovering;
    }

    public double getLastRecoveryTime() {
        return lastRecoveryTime;
    }
}
