with open('Tune2627v1.java', 'w') as f:
    f.write("""package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Drivetrain tuner - tests all 4 drivetrain motors with field-centric drive.
 * Left stick = translation, right stick = rotation.
 * <p>
 * Fixes:
 * - Deadzone on joystick to ensure braking at 0
 * - Forward/backward direction fixed (removed extra negation)
 * - LED indicators for movement direction (Blinkin patterns)
 */
@TeleOp(name = "Tune2627v1", group = "Tuning")
public class Tune2627v1 extends LinearOpMode {

    private DcMotorEx fl, fr, bl, br;
    private GoBildaPinpointDriver pinpoint;
    private RevBlinkinLedDriver blinkin;
    private final ElapsedTime runtime = new ElapsedTime();

    // Deadzone threshold for joystick inputs
    private static final double DEADZONE = 0.05;

    @Override
    public void runOpMode() throws InterruptedException {
        // --- Diagnostic: list ALL motors in hardwareMap ---
        telemetry.addLine("=== ALL MOTORS IN HARDWARE MAP ===");
        for (String name : hardwareMap.getAllNames(DcMotorEx.class)) {
            telemetry.addLine("  Found: " + name);
        }
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            telemetry.addLine("  Found (DcMotor): " + name);
        }
        telemetry.addLine("=====================================");
        telemetry.update();
        sleep(2000); // Time to read the list

        // --- Hardware init ---
        fl = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.FL);
        fr = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.FR);
        bl = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.BL);
        br = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.BR);

        // --- Diagnostic: check which motors are actually connected ---
        int connected = 0;
        if (fl == null) telemetry.addLine("FL: NOT FOUND (name: " + BioBuzzConstants.FL + ")");
        else { telemetry.addLine("FL: OK"); connected++; }
        if (fr == null) telemetry.addLine("FR: NOT FOUND (name: " + BioBuzzConstants.FR + ")");
        else { telemetry.addLine("FR: OK"); connected++; }
        if (bl == null) telemetry.addLine("BL: NOT FOUND (name: " + BioBuzzConstants.BL + ")");
        else { telemetry.addLine("BL: OK"); connected++; }
        if (br == null) telemetry.addLine("BR: NOT FOUND (name: " + BioBuzzConstants.BR + ")");
        else { telemetry.addLine("BR: OK"); connected++; }
        telemetry.addData("Motors connected", connected + "/4");
        telemetry.addLine("Check Robot Configuration -> motor names must match exactly:");
        telemetry.addLine("  fl, fr, bl, br  (case-sensitive)");
        telemetry.update();

        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            if (m != null) {
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
        }

        // LED strips (Blinkin) - use predefined patterns
        try {
            blinkin = hardwareMap.get(RevBlinkinLedDriver.class, "blinkin");
            if (blinkin != null) {
                blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLACK);
                telemetry.addLine("LED strips: OK");
            }
        } catch (Exception e) {
            telemetry.addLine("LED strips not connected: " + e.getMessage());
            blinkin = null;
        }

        // Pinpoint (optional - will show heading if connected)
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, BioBuzzConstants.PINPOINT);
            pinpoint.setOffsets(BioBuzzConstants.PINPOINT_X_OFFSET_MM, BioBuzzConstants.PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
        } catch (Exception e) {
            telemetry.addLine("Pinpoint not connected: " + e.getMessage());
            pinpoint = null;
        }

        telemetry.addLine("Tune2627v1: 4-motor drivetrain test + LED direction");
        telemetry.addLine("Left stick = translate, Right stick X = rotate");
        telemetry.addLine("Deadzone: " + DEADZONE + " (motors brake at 0)");
        telemetry.addLine("LED: Fwd=Orange, Back=Blue, Left=Red, Right=Green");
        telemetry.addLine("Press START");
        telemetry.update();
        waitForStart();
        runtime.reset();

        if (pinpoint != null) {
            try {
                pinpoint.resetPosAndIMU();
            } catch (Exception ignored) { }
        }

        while (opModeIsActive()) {
            // Read raw joystick values
            double rawY = gamepad1.left_stick_y;   // forward/back (negative = forward on gamepad)
            double rawX = gamepad1.left_stick_x;   // strafe
            double rawRx = gamepad1.right_stick_x; // rotate

            // Apply deadzone - motors brake when input is near 0
            double directionY = applyDeadzone(rawY, DEADZONE);
            double directionX = applyDeadzone(rawX, DEADZONE);
            double pivot = applyDeadzone(rawRx, DEADZONE);

            // FIX: Forward/backward was inverted - removed extra negation
            directionY = -directionY;  // gamepad Y is inverted (up = negative)

            double heading = 0;
            if (pinpoint != null) {
                try { heading = pinpoint.getHeading(AngleUnit.RADIANS); } catch (Exception e) { heading = 0; }
            }

            // Update LEDs based on movement direction
            updateLEDs(directionY, directionX, pivot);

            fieldCentric(directionY, directionX, pivot, heading);

            telemetry.addData("Heading", Math.toDegrees(heading));
            telemetry.addData("FL power", "%.2f", fl.getPower());
            telemetry.addData("FR power", "%.2f", fr.getPower());
            telemetry.addData("BL power", "%.2f", bl.getPower());
            telemetry.addData("BR power", "%.2f", br.getPower());
            if (pinpoint != null) {
                try {
                    telemetry.addData("Pinpoint X", "%.1f", pinpoint.getPosition().getX(DistanceUnit.INCH));
                    telemetry.addData("Pinpoint Y", "%.1f", pinpoint.getPosition().getY(DistanceUnit.INCH));
                } catch (Exception ignored) { }
            }
            telemetry.update();
        }
    }

    // Deadzone threshold for joystick inputs
    private static final double DEADZONE = 0.05;

    private RevBlinkinLedDriver blinkin;

    /** Apply deadzone: returns 0 if |value| < threshold, else returns value. */
    private double applyDeadzone(double value, double threshold) {
        if (Math.abs(value) < threshold) {
            return 0.0;
        }
        return value;
    }

    /** Update LEDs based on movement direction using Blinkin patterns. */
    private void updateLEDs(double y, double x, double rx) {
        if (blinkin == null) return;

        double absY = Math.abs(y);
        double absX = Math.abs(x);
        double absRx = Math.abs(rx);

        RevBlinkinLedDriver.BlinkinPattern pattern = RevBlinkinLedDriver.BlinkinPattern.BLACK;

        if (absY > absX && absY > absRx) {
            // Primarily forward/backward
            if (y > 0) {
                pattern = RevBlinkinLedDriver.BlinkinPattern.ORANGE;  // Forward
            } else {
                pattern = RevBlinkinLedDriver.BlinkinPattern.BLUE;    // Backward
            }
        } else if (absX > absY && absX > absRx) {
            // Primarily left/right strafe
            if (x > 0) {
                pattern = RevBlinkinLedDriver.BlinkinPattern.GREEN;   // Right
            } else {
                pattern = RevBlinkinLedDriver.BlinkinPattern.RED;     // Left
            }
        } else if (absRx > absY && absRx > absX) {
            // Primarily rotation - use pivot direction
            if (rx > 0) {
                pattern = RevBlinkinLedDriver.BlinkinPattern.GREEN;   // Rotate right
            } else {
                pattern = RevBlinkinLedDriver.BlinkinPattern.RED;     // Rotate left
            }
        }

        // Set all 3 strips to same pattern
        if (blinkin != null) {
            blinkin.setPattern(pattern);
        }
    }

    /** Apply deadzone: returns 0 if |value| < threshold, else returns value. */
    private double applyDeadzone(double value, double threshold) {
        if (Math.abs(value) < threshold) {
            return 0.0;
        }
        return value;
    }

    /** Field-centric mecanum drive (same as TeleOp2627v1). */
    private void fieldCentric(double y, double x, double rx, double heading) {
        fl.setDirection(DcMotor.Direction.REVERSE);
        fr.setDirection(DcMotor.Direction.FORWARD);
        bl.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.FORWARD);

        double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
        rotX *= BioBuzzConstants.STRAFE_CORRECTION;

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        fl.setPower((rotY + rotX + rx) / denominator);
        fr.setPower((rotY - rotX - rx) / denominator);
        bl.setPower((rotY - rotX + rx) / denominator);
        br.setPower((rotY + rotX - rx) / denominator);
    }
}
""")
print("File written successfully")