package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shooter tuner (test setup using already-configured motors, no reconfiguring needed).
 * Motor A ("port 0") spins FORWARD, motor B ("port 1") spins BACKWARD.
 * Right stick up = speed (the stick is the magnitude). B = stop.
 * Telemetry shows each motor's velocity in ticks/sec.
 * A missing motor just prints NOT CONNECTED instead of crashing.
 *
 * TEST ONLY: with drive motors, put the robot on a stand with the wheels off the ground!
 */
@TeleOp(name = "ShooterTuner", group = "Tuning")
public class ShooterTuner extends LinearOpMode {

    // =====================================================================
    // WHICH MOTORS - edit these two lines to change what gets tested
    // Options: BioBuzzConstants.FL / FR / BL / BR / INTAKE / TRANSFER
    // For the real shooter later: BioBuzzConstants.SHOOTER_L / SHOOTER_R
    // =====================================================================
    private static final String MOTOR_A_NAME = BioBuzzConstants.FL;   // "port 0" -> spins FORWARD
    private static final String MOTOR_B_NAME = BioBuzzConstants.FR;   // "port 1" -> spins BACKWARD

    // Direction flags. With positive power:
    //   fl / bl : REVERSED = true  -> wheel spins forward,  false -> backward
    //   fr / br : REVERSED = false -> wheel spins forward,  true  -> backward
    // So fl = A (forward) needs true, and fr = B (backward) needs true.
    // If you change the motors above, change these to match (or just flip one if it spins the wrong way).
    private static final boolean MOTOR_A_REVERSED = true;
    private static final boolean MOTOR_B_REVERSED = true;

    // =====================================================================
    // TUNING VARIABLES
    // =====================================================================
    // Max power per motor (0.0 - 1.0): stick fully up = this much power
    private static final double MOTOR_A_MAX_POWER = 1.0;
    private static final double MOTOR_B_MAX_POWER = 1.0;

    private static final double STICK_DEADZONE = 0.05;

    // false = stick down does nothing. true = pushing down runs both motors the opposite way.
    private static final boolean ALLOW_REVERSE = false;

    // =====================================================================

    private DcMotorEx motorA, motorB;                        // either can be null
    private final List<String> status = new ArrayList<>();
    private String lastError = "";

    private DcMotorEx getMotor(String label, String name, boolean reversed) {
        try {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
            m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast down when released
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            status.add(label + " (" + name + "): OK");
            return m;
        } catch (Exception e) {
            status.add(label + " (" + name + "): NOT CONNECTED");
            return null;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        motorA = getMotor("Motor A, forward", MOTOR_A_NAME, MOTOR_A_REVERSED);
        motorB = getMotor("Motor B, backward", MOTOR_B_NAME, MOTOR_B_REVERSED);

        telemetry.addLine("ShooterTuner: A forward, B backward");
        for (String s : status) telemetry.addLine(s);
        telemetry.addLine("Right stick up = speed, B = stop");
        telemetry.addLine("Wheels off the ground / keep clear, then press START");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                double mag = 0;
                try {
                    double stick = -gamepad1.right_stick_y;               // up = positive
                    if (Math.abs(stick) < STICK_DEADZONE) stick = 0;
                    mag = ALLOW_REVERSE ? stick : Math.max(0.0, stick);
                    if (gamepad1.b) mag = 0;

                    setPower(motorA, mag * clip01(MOTOR_A_MAX_POWER));
                    setPower(motorB, mag * clip01(MOTOR_B_MAX_POWER));
                } catch (Exception e) {
                    lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
                    stopMotors();
                    if (Thread.currentThread().isInterrupted()) break;
                }

                try {
                    for (String s : status) telemetry.addLine(s);
                    if (!lastError.isEmpty()) telemetry.addData("Last error", lastError);
                    telemetry.addData("Stick magnitude", "%.2f", mag);
                    telemetry.addData("A power / velocity (ticks/s)", "%s / %s", power(motorA), velocity(motorA));
                    telemetry.addData("B power / velocity (ticks/s)", "%s / %s", power(motorB), velocity(motorB));
                    telemetry.update();
                } catch (Exception ignored) { }
            }
        } finally {
            stopMotors();
        }
    }

    // ---------------------------------------------------------------------

    private static double clip01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    private void setPower(DcMotorEx m, double p) {
        if (m == null) return;
        try {
            m.setPower(p);
        } catch (Exception e) {
            lastError = "Motor: " + e.getMessage();
        }
    }

    private void stopMotors() {
        setPower(motorA, 0);
        setPower(motorB, 0);
    }

    private String power(DcMotorEx m) {
        if (m == null) return "n/a";
        try {
            return String.format(Locale.US, "%.2f", m.getPower());
        } catch (Exception e) {
            return "error";
        }
    }

    private String velocity(DcMotorEx m) {
        if (m == null) return "n/a";
        try {
            return String.format(Locale.US, "%.0f", m.getVelocity());
        } catch (Exception e) {
            return "error";
        }
    }
}