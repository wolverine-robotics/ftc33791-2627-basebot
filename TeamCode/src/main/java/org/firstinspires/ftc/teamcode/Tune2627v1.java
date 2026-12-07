package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// goBILDA Prism driver (official files, package "Prism" with a capital P)
import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

import java.util.ArrayList;
import java.util.List;

/**
 * Drivetrain + intake/transfer tuner.
 * - Field-centric mecanum with braking deadzone (robot-centric if Pinpoint is missing)
 * - Intake and transfer motors on the Expansion Hub (ports 0 and 1)
 * - Prism LEDs (3 chained strips x 6 LEDs): first 5 LEDs of each strip show direction
 *   (Fwd=Orange, Back=Blue, Left=Red, Right=Green), 6th LED of each strip is always purple.
 * - Any missing device is reported as "NOT CONNECTED" instead of crashing.
 *
 * Controls (gamepad1):
 *   Left stick = translate, Right stick X = rotate
 *   Right trigger = intake in, Left trigger = intake out
 *   Right bumper = transfer forward, Left bumper = transfer reverse
 */
@TeleOp(name = "Tune2627v1", group = "Tuning")
public class Tune2627v1 extends LinearOpMode {

    // =====================================================================
    // TUNING VARIABLES - edit these
    // =====================================================================

    // --- Max power per motor (0.0 - 1.0) ---
    // Note: unequal drivetrain values will bend the driving direction.
    private static final double FL_MAX_POWER       = 1.0;
    private static final double FR_MAX_POWER       = 1.0;
    private static final double BL_MAX_POWER       = 1.0;
    private static final double BR_MAX_POWER       = 1.0;
    private static final double TRANSFER_MAX_POWER = 1.0;

    // --- Intake limits (start from BioBuzzConstants; edit here to tune) ---
    private static final double INTAKE_MAX_POWER         = BioBuzzConstants.INTAKE_POWER;                    // forward
    private static final double INTAKE_REVERSE_MAX_POWER = Math.abs(BioBuzzConstants.INTAKE_REVERSE_POWER);  // reverse

    // --- Rotation scale (applied to right-stick rotation only) ---
    private static final double PIVOT_MULTIPLIER = BioBuzzConstants.PIVOT_MULTIPLIER;

    // --- Flip these if a mechanism spins the wrong way ---
    private static final boolean INTAKE_REVERSED   = false;
    private static final boolean TRANSFER_REVERSED = false;

    // --- Input deadzone for sticks and triggers ---
    private static final double DEADZONE = 0.05;

    // --- LED setup ---
    private static final int NUM_STRIPS = 3;
    private static final int LEDS_PER_STRIP = 6;
    private static final int BRIGHTNESS = 100;           // 0-100

    private static final Color ORANGE = new Color(255, 80, 0);   // lower the 80 if it looks yellow
    private static final Color BLUE   = new Color(0, 0, 255);
    private static final Color RED    = new Color(255, 0, 0);
    private static final Color GREEN  = new Color(0, 255, 0);
    private static final Color PURPLE = new Color(160, 0, 255);
    private static final Color OFF    = new Color(0, 0, 0);

    // =====================================================================

    private DcMotorEx fl, fr, bl, br;                    // any of these can be null
    private DcMotorEx intake, transfer;                  // any of these can be null
    private GoBildaPinpointDriver pinpoint;              // null if not connected
    private GoBildaPrismDriver prism;                    // null if not connected
    private final PrismAnimations.Solid[] dirAnims = new PrismAnimations.Solid[NUM_STRIPS];
    private Color lastColor = null;

    private final List<String> status = new ArrayList<>();   // device status lines, shown every loop
    private final ElapsedTime runtime = new ElapsedTime();

    // ---------------------------------------------------------------------

    private DcMotorEx getMotor(String label, String name) {
        try {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            status.add(label + ": OK");
            return m;
        } catch (Exception e) {
            status.add(label + ": NOT CONNECTED (name: " + name + ")");
            return null;
        }
    }

    private void showStatus() {
        for (String line : status) telemetry.addLine(line);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        // --- Drivetrain motors (each one optional) ---
        fl = getMotor("FL", BioBuzzConstants.FL);
        fr = getMotor("FR", BioBuzzConstants.FR);
        bl = getMotor("BL", BioBuzzConstants.BL);
        br = getMotor("BR", BioBuzzConstants.BR);

        if (fl != null) fl.setDirection(DcMotor.Direction.REVERSE);
        if (fr != null) fr.setDirection(DcMotor.Direction.FORWARD);
        if (bl != null) bl.setDirection(DcMotor.Direction.REVERSE);
        if (br != null) br.setDirection(DcMotor.Direction.FORWARD);

        // --- Intake + transfer (Expansion Hub ports 0 and 1) ---
        intake = getMotor("Intake", BioBuzzConstants.INTAKE);
        transfer = getMotor("Transfer", BioBuzzConstants.TRANSFER);
        if (intake != null) {
            intake.setDirection(INTAKE_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        }
        if (transfer != null) {
            transfer.setDirection(TRANSFER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        }

        // --- Pinpoint (optional) ---
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, BioBuzzConstants.PINPOINT);
            pinpoint.setOffsets(BioBuzzConstants.PINPOINT_X_OFFSET_MM, BioBuzzConstants.PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            status.add("Pinpoint: OK");
        } catch (Exception e) {
            pinpoint = null;
            status.add("Pinpoint: NOT CONNECTED -> ROBOT-CENTRIC drive");
        }

        // --- Prism LEDs (optional) ---
        initLeds();

        telemetry.addLine("Tune2627v1: drivetrain + intake/transfer + LEDs");
        showStatus();
        telemetry.addLine("Sticks = drive | RT/LT = intake in/out | RB/LB = transfer fwd/rev");
        telemetry.addLine("Keep the robot still, then press START");
        telemetry.update();
        waitForStart();
        runtime.reset();

        if (pinpoint != null) {
            try { pinpoint.resetPosAndIMU(); } catch (Exception ignored) { }
        }

        while (opModeIsActive()) {
            // gamepad Y is inverted (up = negative), so negate for forward = positive
            double directionY = -applyDeadzone(gamepad1.left_stick_y, DEADZONE);
            double directionX = applyDeadzone(gamepad1.left_stick_x, DEADZONE);
            double pivot = applyDeadzone(gamepad1.right_stick_x, DEADZONE);

            // heading = 0 makes the math below identical to robot-centric driving
            double heading = 0;
            boolean fieldCentricActive = false;
            if (pinpoint != null) {
                try {
                    pinpoint.update();   // refreshes heading/position data
                    heading = pinpoint.getHeading(AngleUnit.RADIANS);
                    fieldCentricActive = true;
                } catch (Exception e) {
                    heading = 0;         // Pinpoint failed this loop -> robot-centric
                }
            }

            // Intake: right trigger in, left trigger out (separate forward/reverse limits).
            double intakeCmd = applyDeadzone(gamepad1.right_trigger - gamepad1.left_trigger, DEADZONE);
            double intakeLimit = intakeCmd >= 0 ? INTAKE_MAX_POWER : INTAKE_REVERSE_MAX_POWER;
            // Transfer: right bumper forward, left bumper reverse.
            double transferCmd = (gamepad1.right_bumper ? 1.0 : 0.0) - (gamepad1.left_bumper ? 1.0 : 0.0);

            updateLeds(directionY, directionX, pivot);          // LEDs use the raw stick values
            drive(directionY, directionX, pivot * PIVOT_MULTIPLIER, heading);
            setPower(intake, intakeCmd, intakeLimit);
            setPower(transfer, transferCmd, TRANSFER_MAX_POWER);

            telemetry.addData("Drive mode", fieldCentricActive ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            showStatus();
            telemetry.addData("Heading", Math.toDegrees(heading));
            telemetry.addData("FL power", power(fl));
            telemetry.addData("FR power", power(fr));
            telemetry.addData("BL power", power(bl));
            telemetry.addData("BR power", power(br));
            telemetry.addData("Intake power", power(intake));
            telemetry.addData("Transfer power", power(transfer));
            if (fieldCentricActive) {
                try {
                    telemetry.addData("Pinpoint X", "%.1f", pinpoint.getPosition().getX(DistanceUnit.INCH));
                    telemetry.addData("Pinpoint Y", "%.1f", pinpoint.getPosition().getY(DistanceUnit.INCH));
                } catch (Exception ignored) { }
            }
            telemetry.update();
        }

        // Stop mechanisms and turn the direction LEDs off when the OpMode ends (purple stays as set)
        setPower(intake, 0, 1.0);
        setPower(transfer, 0, 1.0);
        setDirectionColor(OFF);
    }

    // ---------------------------------------------------------------------
    // LEDs
    // ---------------------------------------------------------------------

    private void initLeds() {
        try {
            prism = hardwareMap.get(GoBildaPrismDriver.class, BioBuzzConstants.PRISM);

            // Tell the Prism how many LEDs are chained (3 strips x 6 = 18), and clear old animations
            prism.setStripLength(NUM_STRIPS * LEDS_PER_STRIP);
            prism.clearAllAnimations();

            GoBildaPrismDriver.LayerHeight[] layers = GoBildaPrismDriver.LayerHeight.values();
            int layerIdx = 0;

            for (int s = 0; s < NUM_STRIPS; s++) {
                int base = s * LEDS_PER_STRIP;

                // Direction animation: first 5 LEDs of this strip (starts off)
                PrismAnimations.Solid dir =
                        new PrismAnimations.Solid(OFF, BRIGHTNESS, base, base + LEDS_PER_STRIP - 2);
                dirAnims[s] = dir;
                prism.insertAndUpdateAnimation(layers[layerIdx++], dir);

                // 6th LED of this strip: always purple
                PrismAnimations.Solid purple =
                        new PrismAnimations.Solid(PURPLE, BRIGHTNESS, base + LEDS_PER_STRIP - 1, base + LEDS_PER_STRIP - 1);
                prism.insertAndUpdateAnimation(layers[layerIdx++], purple);
            }
            status.add("Prism LEDs: OK");
        } catch (Exception e) {
            prism = null;
            status.add("Prism LEDs: NOT CONNECTED");
        }
    }

    /** Pick the dominant movement direction and show it on all strips. */
    private void updateLeds(double y, double x, double rx) {
        if (prism == null) return;

        double absY = Math.abs(y), absX = Math.abs(x), absRx = Math.abs(rx);
        Color color = OFF;

        if (absY > absX && absY > absRx) {
            color = (y > 0) ? ORANGE : BLUE;     // forward / back
        } else if (absX > absY && absX > absRx) {
            color = (x > 0) ? GREEN : RED;       // right / left
        } else if (absRx > absY && absRx > absX) {
            color = (rx > 0) ? GREEN : RED;      // rotate right / left
        }

        setDirectionColor(color);
    }

    /** Only talks over I2C when the color actually changes. */
    private void setDirectionColor(Color color) {
        if (prism == null || color == lastColor) return;
        lastColor = color;

        try {
            GoBildaPrismDriver.LayerHeight[] layers = GoBildaPrismDriver.LayerHeight.values();
            for (int s = 0; s < NUM_STRIPS; s++) {
                if (dirAnims[s] == null) continue;
                dirAnims[s].setPrimaryColor(color);   // use the Color overload (the int,int,int one overflows above 127)
                prism.insertAndUpdateAnimation(layers[s * 2], dirAnims[s]);
            }
        } catch (Exception e) {
            prism = null;   // LED communication failed; stop trying and keep driving
            status.add("Prism LEDs: lost connection");
        }
    }

    // ---------------------------------------------------------------------
    // Driving / motors
    // ---------------------------------------------------------------------

    /** Returns 0 if |value| < threshold, else returns value. */
    private double applyDeadzone(double value, double threshold) {
        return Math.abs(value) < threshold ? 0.0 : value;
    }

    private double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    /** Sets power scaled by maxPower (0-1); does nothing if the motor isn't connected. */
    private void setPower(DcMotorEx motor, double power, double maxPower) {
        if (motor != null) motor.setPower(power * clamp01(maxPower));
    }

    private String power(DcMotorEx motor) {
        return motor != null ? String.format("%.2f", motor.getPower()) : "n/a";
    }

    /** Mecanum drive. heading = 0 gives robot-centric; a real heading gives field-centric. */
    private void drive(double y, double x, double rx, double heading) {
        double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
        rotX *= BioBuzzConstants.STRAFE_CORRECTION;

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        setPower(fl, (rotY + rotX + rx) / denominator, FL_MAX_POWER);
        setPower(fr, (rotY - rotX - rx) / denominator, FR_MAX_POWER);
        setPower(bl, (rotY - rotX + rx) / denominator, BL_MAX_POWER);
        setPower(br, (rotY + rotX - rx) / denominator, BR_MAX_POWER);
    }
}