package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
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
 * Drivetrain + intake/transfer + servo tuner.
 * - Field-centric mecanum with braking deadzone (robot-centric if Pinpoint is missing)
 * - Intake and transfer motors on the Expansion Hub (ports 0 and 1)
 * - Blocker servo (stops balls entering the shooter) and a toggle servo, both on the Control Hub
 * - Prism LEDs (3 chained strips x 6 LEDs): first 5 LEDs of each strip show direction
 *   (Fwd=Orange, Back=Blue, Left=Red, Right=Green), 6th LED of each strip is always purple.
 * - Any missing device is reported as "NOT CONNECTED" instead of crashing.
 *
 * Controls (gamepad1):
 *   Left stick = translate, Right stick X = rotate
 *   Cross (A) = intake in, Triangle (Y) = intake out
 *   Right bumper = transfer forward, Left bumper = transfer reverse
 *   R2 = blocker pulse (down 90 deg, back up after BLOCKER_HOLD_SEC)
 *   L2 = toggle servo (down 90 deg / up 90 deg each press)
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

    // --- Input deadzone for sticks ---
    private static final double DEADZONE = 0.05;

    // --- Servos (both on the Control Hub) ---
    // Full travel of your servo in degrees (0.0 -> 1.0 position). Measure a real 90 deg move once;
    // if it's off, adjust THIS number until it's right.
    private static final double SERVO_RANGE_DEG = 270.0;
    private static final double MOVE_DEG = 90.0;
    private static final double MOVE_POS = MOVE_DEG / SERVO_RANGE_DEG;   // position change for a 90 deg move

    // Blocker (R2): config name, resting position, which way is "down", how long it stays down
    private static final String BLOCKER_NAME       = BioBuzzConstants.BLOCKER;
    private static final double BLOCKER_HOME_POS   = 0.5;   // where it rests - match how the horn is mounted
    private static final double BLOCKER_DOWN_SIGN  = 1.0;   // +1.0 or -1.0: flip if it moves the wrong way
    private static final double BLOCKER_HOLD_SEC   = 0.5;   // time spent down before returning

    // Toggle servo (L2): config name, up position, which way is "down"
    private static final String TOGGLE_SERVO_NAME  = BioBuzzConstants.DEPOL;
    private static final double TOGGLE_UP_POS      = 0.5;
    private static final double TOGGLE_DOWN_SIGN   = 1.0;   // +1.0 or -1.0

    private static final double BLOCKER_DOWN_POS = clip01(BLOCKER_HOME_POS + BLOCKER_DOWN_SIGN * MOVE_POS);
    private static final double TOGGLE_DOWN_POS  = clip01(TOGGLE_UP_POS + TOGGLE_DOWN_SIGN * MOVE_POS);

    // How far R2 / L2 must be pressed to count as a button press
    private static final double TRIGGER_PRESS = 0.5;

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
    private Servo blockerServo, toggleServo;             // any of these can be null
    private GoBildaPinpointDriver pinpoint;              // null if not connected
    private GoBildaPrismDriver prism;                    // null if not connected
    private final PrismAnimations.Solid[] dirAnims = new PrismAnimations.Solid[NUM_STRIPS];
    private Color lastColor = null;

    private final List<String> status = new ArrayList<>();   // device status lines, shown every loop
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime blockerTimer = new ElapsedTime();

    // Shared between control + telemetry
    private double heading = 0;
    private boolean fieldCentricActive = false;
    private boolean blockerActive = false;
    private boolean toggleDown = false;
    private boolean lastR2 = false, lastL2 = false;
    private String lastError = "";

    // ---------------------------------------------------------------------
    // Hardware lookup (every one is optional and can never crash the OpMode)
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

    private Servo getServo(String label, String name) {
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            status.add(label + ": OK");
            return s;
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

        try {
            if (fl != null) fl.setDirection(DcMotor.Direction.REVERSE);
            if (fr != null) fr.setDirection(DcMotor.Direction.FORWARD);
            if (bl != null) bl.setDirection(DcMotor.Direction.REVERSE);
            if (br != null) br.setDirection(DcMotor.Direction.FORWARD);
        } catch (Exception e) {
            lastError = "Drive direction: " + e.getMessage();
        }

        // --- Intake + transfer (Expansion Hub ports 0 and 1) ---
        intake = getMotor("Intake", BioBuzzConstants.INTAKE);
        transfer = getMotor("Transfer", BioBuzzConstants.TRANSFER);
        try {
            if (intake != null) {
                intake.setDirection(INTAKE_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            }
            if (transfer != null) {
                transfer.setDirection(TRANSFER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            }
        } catch (Exception e) {
            lastError = "Mechanism direction: " + e.getMessage();
        }

        // --- Servos (Control Hub) - moved to their resting position at init ---
        blockerServo = getServo("Blocker servo", BLOCKER_NAME);
        toggleServo = getServo("Toggle servo", TOGGLE_SERVO_NAME);
        setServo(blockerServo, BLOCKER_HOME_POS);
        setServo(toggleServo, TOGGLE_UP_POS);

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

        telemetry.addLine("Tune2627v1: drivetrain + intake/transfer + servos + LEDs");
        showStatus();
        telemetry.addLine("Sticks = drive | Cross/Triangle = intake in/out | RB/LB = transfer");
        telemetry.addLine("R2 = blocker pulse | L2 = toggle servo");
        telemetry.addLine("Keep the robot still, then press START");
        telemetry.update();
        waitForStart();
        runtime.reset();

        if (pinpoint != null) {
            try { pinpoint.resetPosAndIMU(); } catch (Exception ignored) { }
        }

        try {
            while (opModeIsActive()) {
                try {
                    runControls();
                } catch (Exception e) {
                    // Never let a control error take down the OpMode: stop everything and keep going
                    lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
                    stopMotors();
                    if (Thread.currentThread().isInterrupted()) break;
                }
                try {
                    showTelemetry();
                } catch (Exception ignored) { }
            }
        } finally {
            // Always leave the robot in a safe state
            stopMotors();
            setServo(blockerServo, BLOCKER_HOME_POS);
            setServo(toggleServo, TOGGLE_UP_POS);
            setDirectionColor(OFF);   // direction LEDs off, purple stays as set
        }
    }

    // ---------------------------------------------------------------------
    // Control loop
    // ---------------------------------------------------------------------

    private void runControls() {
        // gamepad Y is inverted (up = negative), so negate for forward = positive
        double directionY = -applyDeadzone(gamepad1.left_stick_y, DEADZONE);
        double directionX = applyDeadzone(gamepad1.left_stick_x, DEADZONE);
        double pivot = applyDeadzone(gamepad1.right_stick_x, DEADZONE);

        // heading = 0 makes the drive math identical to robot-centric driving
        heading = 0;
        fieldCentricActive = false;
        if (pinpoint != null) {
            try {
                pinpoint.update();   // refreshes heading/position data
                heading = pinpoint.getHeading(AngleUnit.RADIANS);
                fieldCentricActive = true;
            } catch (Exception e) {
                heading = 0;         // Pinpoint failed this loop -> robot-centric
            }
        }

        // Intake: Cross = in, Triangle = out (separate forward/reverse limits)
        double intakeCmd = (gamepad1.a ? 1.0 : 0.0) - (gamepad1.y ? 1.0 : 0.0);
        double intakeLimit = intakeCmd >= 0 ? INTAKE_MAX_POWER : INTAKE_REVERSE_MAX_POWER;
        // Transfer: right bumper forward, left bumper reverse
        double transferCmd = (gamepad1.right_bumper ? 1.0 : 0.0) - (gamepad1.left_bumper ? 1.0 : 0.0);

        updateLeds(directionY, directionX, pivot);          // LEDs use the raw stick values
        drive(directionY, directionX, pivot * PIVOT_MULTIPLIER, heading);
        setPower(intake, intakeCmd, intakeLimit);
        setPower(transfer, transferCmd, TRANSFER_MAX_POWER);

        runServos();
    }

    private void runServos() {
        boolean r2 = gamepad1.right_trigger > TRIGGER_PRESS;
        boolean l2 = gamepad1.left_trigger > TRIGGER_PRESS;

        // R2: blocker goes down, returns after BLOCKER_HOLD_SEC. Ignored while already down
        // or if the blocker servo isn't in the configuration.
        if (r2 && !lastR2 && !blockerActive && blockerServo != null) {
            blockerActive = true;
            blockerTimer.reset();
            setServo(blockerServo, BLOCKER_DOWN_POS);
        }
        if (blockerActive && blockerTimer.seconds() >= BLOCKER_HOLD_SEC) {
            blockerActive = false;
            setServo(blockerServo, BLOCKER_HOME_POS);
        }

        // L2: each press toggles the servo between up and down
        if (l2 && !lastL2 && toggleServo != null) {
            toggleDown = !toggleDown;
            setServo(toggleServo, toggleDown ? TOGGLE_DOWN_POS : TOGGLE_UP_POS);
        }

        lastR2 = r2;
        lastL2 = l2;
    }

    private void showTelemetry() {
        telemetry.addData("Drive mode", fieldCentricActive ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        showStatus();
        if (!lastError.isEmpty()) telemetry.addData("Last error", lastError);
        telemetry.addData("Heading", Math.toDegrees(heading));
        telemetry.addData("FL power", power(fl));
        telemetry.addData("FR power", power(fr));
        telemetry.addData("BL power", power(bl));
        telemetry.addData("BR power", power(br));
        telemetry.addData("Intake power", power(intake));
        telemetry.addData("Transfer power", power(transfer));
        telemetry.addData("Blocker", blockerActive ? "DOWN" : "ready");
        telemetry.addData("Toggle servo", toggleDown ? "DOWN" : "UP");
        telemetry.addData("Blocker / toggle travel (deg)", "%.0f / %.0f",
                Math.abs(BLOCKER_DOWN_POS - BLOCKER_HOME_POS) * SERVO_RANGE_DEG,
                Math.abs(TOGGLE_DOWN_POS - TOGGLE_UP_POS) * SERVO_RANGE_DEG);
        if (fieldCentricActive) {
            try {
                telemetry.addData("Pinpoint X", "%.1f", pinpoint.getPosition().getX(DistanceUnit.INCH));
                telemetry.addData("Pinpoint Y", "%.1f", pinpoint.getPosition().getY(DistanceUnit.INCH));
            } catch (Exception ignored) { }
        }
        telemetry.update();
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
    // Driving / motors / servos (every hardware call is guarded)
    // ---------------------------------------------------------------------

    /** Returns 0 if |value| < threshold, else returns value. */
    private double applyDeadzone(double value, double threshold) {
        return Math.abs(value) < threshold ? 0.0 : value;
    }

    private static double clip01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    /** Sets power scaled by maxPower (0-1); does nothing if the motor isn't connected, never throws. */
    private void setPower(DcMotorEx motor, double power, double maxPower) {
        if (motor == null) return;
        try {
            motor.setPower(power * clip01(maxPower));
        } catch (Exception e) {
            lastError = "Motor: " + e.getMessage();
        }
    }

    private void setServo(Servo servo, double position) {
        if (servo == null) return;
        try {
            servo.setPosition(clip01(position));
        } catch (Exception e) {
            lastError = "Servo: " + e.getMessage();
        }
    }

    private void stopMotors() {
        setPower(fl, 0, 1.0);
        setPower(fr, 0, 1.0);
        setPower(bl, 0, 1.0);
        setPower(br, 0, 1.0);
        setPower(intake, 0, 1.0);
        setPower(transfer, 0, 1.0);
    }

    private String power(DcMotorEx motor) {
        if (motor == null) return "n/a";
        try {
            return String.format("%.2f", motor.getPower());
        } catch (Exception e) {
            return "error";
        }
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