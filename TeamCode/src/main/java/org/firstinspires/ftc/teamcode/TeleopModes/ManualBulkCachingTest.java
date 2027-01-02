package org.firstinspires.ftc.teamcode.TeleopModes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.Arrays;
import java.util.List;

@TeleOp(name = "Manual Bulk Caching Test", group = "Calibration")
public class ManualBulkCachingTest extends LinearOpMode {
    private static final long WARMUP_NS = 3_000_000_000L;
    private static final long SAMPLE_NS = 30_000_000_000L;
    private static final long DISPLAY_NS = 200_000_000L;
    private static final String[] MOTOR_NAMES = {
            "shooter", "leftIntake", "rightIntake", "flmotor", "frmotor", "blmotor", "brmotor"
    };
    private static final int CALLS = MOTOR_NAMES.length * 2 + 1;

    private final DcMotorEx[] motors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] velocities = new double[motors.length];
    private final int[] positions = new int[motors.length];
    private double turretVoltage;

    // Keep raw samples and sort a scratch copy only at display time.
    private long[] samples = new long[65536];
    private long[] scratch = new long[samples.length];
    private int count;
    private long totalRead, totalLoop, lastRead, lastLoop;

    @Override
    public void runOpMode() {
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }
        AnalogInput encoder = hardwareMap.get(AnalogInput.class, "encoder");
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        LynxModule.BulkCachingMode[] original = new LynxModule.BulkCachingMode[hubs.size()];
        for (int i = 0; i < hubs.size(); i++) {
            original[i] = hubs.get(i).getBulkCachingMode();
        }

        try {
            for (LynxModule hub : hubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
            // The loop schedules updates at 5 Hz. Avoid throttling the final frame twice.
            telemetry.setMsTransmissionInterval(0);
            telemetry.addLine("Ready | 3 s warm-up, 30 s test | A restarts");
            telemetry.update();
            waitForStart();

            boolean previousA = false;
            boolean finished = false;
            long start = System.nanoTime();
            long nextDisplay = start;
            long previousStart = 0;
            while (opModeIsActive()) {
                long now = System.nanoTime();
                boolean a = gamepad1.a;
                if (a && !previousA) {
                    start = now;
                    nextDisplay = now;
                    count = 0;
                    totalRead = totalLoop = lastRead = lastLoop = 0;
                    finished = false;
                }
                previousA = a;

                long elapsed = now - start;
                // Close the preceding measured loop, including any telemetry work.
                if (!finished && count > 0) {
                    lastLoop = now - previousStart;
                    totalLoop += lastLoop;
                }
                finished = elapsed >= WARMUP_NS + SAMPLE_NS;
                if (finished) {
                    if (now >= nextDisplay) {
                        showResults(elapsed, true);
                        nextDisplay = Long.MAX_VALUE;
                    }
                    continue;
                }

                previousStart = now;
                long readStart = System.nanoTime();
                for (int i = 0; i < hubs.size(); i++) {
                    hubs.get(i).clearBulkCache();
                }
                for (int i = 0; i < motors.length; i++) {
                    velocities[i] = motors[i].getVelocity();
                    positions[i] = motors[i].getCurrentPosition();
                }
                turretVoltage = encoder.getVoltage();
                long duration = System.nanoTime() - readStart;

                // Display only completed loop statistics before adding this sample.
                if (now >= nextDisplay) {
                    showResults(elapsed, false);
                    nextDisplay = now + DISPLAY_NS;
                }
                if (elapsed >= WARMUP_NS) {
                    if (count == samples.length) {
                        samples = Arrays.copyOf(samples, count * 2);
                        scratch = new long[samples.length];
                    }
                    samples[count++] = duration;
                    lastRead = duration;
                    totalRead += duration;
                }
            }
        } finally {
            for (int i = 0; i < hubs.size(); i++) {
                hubs.get(i).setBulkCachingMode(original[i]);
            }
        }
    }

    private void showResults(long elapsed, boolean finished) {
        boolean warming = elapsed < WARMUP_NS;
        telemetry.addData("Cache", "MANUAL | A restarts");
        telemetry.addData("Phase", "%s | %.1f s left",
                finished ? "Final" : warming ? "Warm-up" : "Measuring",
                Math.max(0L, WARMUP_NS + (warming ? 0 : SAMPLE_NS) - elapsed) / 1e9);
        telemetry.addData("Completed loops", count);
        telemetry.addData("Getter calls/loop (not hub transactions)", CALLS);
        if (count > 0) {
            System.arraycopy(samples, 0, scratch, 0, count);
            Arrays.sort(scratch, 0, count);
            int p95 = count - count / 20 - 1;
            double hz = count * 1e9 / totalLoop;
            telemetry.addData("Read ms (last / avg)", "%.3f / %.3f",
                    lastRead / 1e6, totalRead / 1e6 / count);
            telemetry.addData("Read ms (min / max / p95)", "%.3f / %.3f / %.3f",
                    scratch[0] / 1e6, scratch[count - 1] / 1e6, scratch[p95] / 1e6);
            telemetry.addData("Loop ms (last / avg)", "%.3f / %.3f",
                    lastLoop / 1e6, totalLoop / 1e6 / count);
            telemetry.addData("Average loop Hz", "%.2f", hz);
            telemetry.addData("Estimated getter calls/s", "%.1f", hz * CALLS);
            telemetry.addData("Shooter (ticks/s, ticks)", "%.1f, %d", velocities[0], positions[0]);
            telemetry.addData("Turret voltage", "%.3f V", turretVoltage);
        }
        telemetry.update();
    }
}
