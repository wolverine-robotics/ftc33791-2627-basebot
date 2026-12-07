package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.vision.PollenDistanceConversion;

import java.util.ArrayList;
import java.util.List;

/**
 * Pollen Eater Tuner.
 * Limelight tx/ty -> PollenDistanceConversion -> drive to the nearest pollen in view -> eat -> keep looking.
 * No Pinpoint needed, no spinning to search: everything is relative to the robot, recomputed every frame.
 *
 * Gamepad1: hold A to allow driving (only if REQUIRE_HOLD_A_TO_DRIVE), hold B to pause driving.
 */
@TeleOp(name = "Pollen Eater Tuner", group = "Tuning")
public class PollenEaterTuner extends LinearOpMode {

    // =====================================================================
    // TUNING VARIABLES - starting guesses, tune on the robot
    // =====================================================================

    // true = robot only moves while A is held (vision keeps running). Recommended for first runs.
    private static final boolean REQUIRE_HOLD_A_TO_DRIVE = false;

    // --- Approach (steering toward the pollen while the camera can see it) ---
    private static final double COMMIT_RANGE_IN     = 9.0;   // forward distance (Y, inches) where it stops steering and lunges
    private static final double FWD_KP              = 0.03;  // forward power per inch of distance
    private static final double APPROACH_MAX_POWER  = 0.5;
    private static final double APPROACH_MIN_POWER  = 0.15;  // keeps it from stalling near the end
    private static final double TURN_KP             = 0.02;  // turn power per degree of bearing error
    private static final double TURN_MAX_POWER      = 0.4;
    private static final double TURN_MIN_POWER      = 0.08;  // overcomes friction when it has to turn
    private static final double TURN_TOLERANCE_DEG  = 2.0;   // no turning inside this
    private static final double TURN_ONLY_DEG       = 15.0;  // beyond this it turns in place before driving

    // --- Dropouts / blind spot ---
    // The camera reports pollen only ~50% of frames, so a "miss" means nothing. We only give up on a
    // pollen after this long with NO sighting (about 15 camera frames at 30 fps).
    private static final double LOST_AFTER_SEC = 0.5;
    private static final double BLIND_RANGE_IN = 14.0;      // if lost inside this range, assume it went under the camera -> commit

    // --- Commit (blind lunge) and eat ---
    private static final double COMMIT_POWER   = 0.35;
    private static final double COMMIT_SEC     = 0.6;   // how long the lunge lasts
    private static final double EAT_DWELL_SEC  = 0.5;   // sit still with intake on after the lunge

    // --- Limelight ---
    private static final String LIMELIGHT_NAME   = "limelight";
    private static final int    POLLEN_PIPELINE  = 0;     // Pollen_Detector slot on the Limelight
    private static final int    POLL_RATE_HZ     = 100;   // how often the SDK asks the Limelight for results
    private static final int    MAX_TARGETS      = 8;
    // Safety only (frozen/unplugged camera): ignore a result older than this. Healthy frames are far younger.
    private static final long   MAX_FRAME_AGE_MS = 500;

    // --- Intake ---
    private static final boolean INTAKE_REVERSED = false;

    // =====================================================================

    private enum State { SEARCH, APPROACH, COMMIT, EAT }

    private DcMotorEx fl, fr, bl, br, intake;       // any can be null
    private Limelight3A limelight;                  // null if not connected

    private final PollenDistanceConversion converter = new PollenDistanceConversion();
    private final PollenDistanceConversion.Buffer buffer = new PollenDistanceConversion.Buffer(MAX_TARGETS);

    private final List<String> status = new ArrayList<>();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime sinceSeen = new ElapsedTime();

    private State state = State.SEARCH;
    private boolean haveTarget = false;
    private double targetX = 0, targetY = 0;        // inches: X right (+), Y forward (+)
    private int rawBlobs = 0;
    private long frameAgeMs = -1;
    private int eaten = 0;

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

    private void enter(State s) {
        state = s;
        stateTimer.reset();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        fl = getMotor("FL", BioBuzzConstants.FL);
        fr = getMotor("FR", BioBuzzConstants.FR);
        bl = getMotor("BL", BioBuzzConstants.BL);
        br = getMotor("BR", BioBuzzConstants.BR);
        intake = getMotor("Intake", BioBuzzConstants.INTAKE);

        if (fl != null) fl.setDirection(DcMotor.Direction.REVERSE);
        if (fr != null) fr.setDirection(DcMotor.Direction.FORWARD);
        if (bl != null) bl.setDirection(DcMotor.Direction.REVERSE);
        if (br != null) br.setDirection(DcMotor.Direction.FORWARD);
        if (intake != null) {
            intake.setDirection(INTAKE_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        }

        // Start the camera at init so it has time to boot
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(POLLEN_PIPELINE);
            limelight.setPollRateHz(POLL_RATE_HZ);
            limelight.start();
            status.add("Limelight: OK (pipeline " + POLLEN_PIPELINE + ")");
        } catch (Exception e) {
            limelight = null;
            status.add("Limelight: NOT CONNECTED (name: " + LIMELIGHT_NAME + ")");
        }

        telemetry.addLine("Pollen Eater Tuner");
        for (String s : status) telemetry.addLine(s);
        telemetry.addLine(REQUIRE_HOLD_A_TO_DRIVE ? "Hold A to drive, B to pause" : "Drives automatically after START, hold B to pause");
        telemetry.addLine("Put the robot on a stand the first time!");
        telemetry.update();
        waitForStart();
        enter(State.SEARCH);

        while (opModeIsActive()) {
            // ---- 1. Look every loop. An empty frame just means we read the next one. ----
            int found = lookForPollen();
            boolean enabled = (!REQUIRE_HOLD_A_TO_DRIVE || gamepad1.a) && !gamepad1.b;

            if (!enabled) {
                // Paused: keep looking and showing telemetry, but don't move
                stopDrive();
                setIntake(0);
                haveTarget = false;
                enter(State.SEARCH);
            } else {
                // A fresh nearest pollen replaces the target while we're still steering
                if ((state == State.SEARCH || state == State.APPROACH) && found > 0) {
                    targetX = buffer.x[0];
                    targetY = buffer.y[0];
                    haveTarget = true;
                    sinceSeen.reset();
                    if (state == State.SEARCH) enter(State.APPROACH);
                }
                runState();
            }

            // ---- Telemetry ----
            telemetry.addData("State", state + (enabled ? "" : " (PAUSED)"));
            for (String s : status) telemetry.addLine(s);
            telemetry.addData("Blobs seen / converted", rawBlobs + " / " + found);
            telemetry.addData("Frame age (ms)", frameAgeMs);
            if (haveTarget) {
                telemetry.addData("Target X, Y (in)", "%.1f, %.1f", targetX, targetY);
                telemetry.addData("Bearing (deg)", "%.1f", Math.toDegrees(Math.atan2(targetX, Math.max(targetY, 0.1))));
                telemetry.addData("Seconds since seen", "%.2f", sinceSeen.seconds());
            } else {
                telemetry.addLine("Target: none");
            }
            telemetry.addData("Pollen eaten", eaten);
            telemetry.update();
        }

        stopDrive();
        setIntake(0);
        if (limelight != null) {
            try { limelight.stop(); } catch (Exception ignored) { }
        }
    }

    // ---------------------------------------------------------------------
    // State machine
    // ---------------------------------------------------------------------

    private void runState() {
        switch (state) {
            case SEARCH:
                // No spinning: sit still and keep looking at what's in front
                setIntake(0);
                stopDrive();
                break;

            case APPROACH: {
                setIntake(BioBuzzConstants.INTAKE_POWER);

                boolean lost = sinceSeen.seconds() > LOST_AFTER_SEC;
                if (lost) {
                    if (targetY <= BLIND_RANGE_IN) {
                        enter(State.COMMIT);          // it went under the camera -> lunge
                    } else {
                        haveTarget = false;           // really lost it, far away
                        enter(State.SEARCH);
                    }
                    break;
                }
                if (targetY <= COMMIT_RANGE_IN) {
                    enter(State.COMMIT);
                    break;
                }

                // Face the pollen, drive at it (uses the last known position between sightings)
                double bearing = Math.toDegrees(Math.atan2(targetX, Math.max(targetY, 0.1)));
                double turn = 0;
                if (Math.abs(bearing) > TURN_TOLERANCE_DEG) {
                    turn = clampAbs(TURN_KP * bearing, TURN_MAX_POWER);
                    if (Math.abs(turn) < TURN_MIN_POWER) turn = Math.signum(bearing) * TURN_MIN_POWER;
                }
                double fwd = 0;
                if (Math.abs(bearing) <= TURN_ONLY_DEG) {
                    fwd = FWD_KP * (targetY - COMMIT_RANGE_IN);
                    fwd = Math.max(APPROACH_MIN_POWER, Math.min(APPROACH_MAX_POWER, fwd));
                }
                drive(fwd, turn);
                break;
            }

            case COMMIT:
                setIntake(BioBuzzConstants.INTAKE_POWER);
                drive(COMMIT_POWER, 0);
                if (stateTimer.seconds() >= COMMIT_SEC) enter(State.EAT);
                break;

            case EAT:
                setIntake(BioBuzzConstants.INTAKE_POWER);
                stopDrive();
                if (stateTimer.seconds() >= EAT_DWELL_SEC) {
                    eaten++;
                    haveTarget = false;
                    enter(State.SEARCH);
                }
                break;
        }
    }

    // ---------------------------------------------------------------------
    // Vision (PollenDistanceConversion does all the math)
    // ---------------------------------------------------------------------

    /** Reads the latest Limelight frame into the buffer (nearest first). Returns how many pollen were converted. */
    private int lookForPollen() {
        buffer.clear();
        rawBlobs = 0;
        if (limelight == null) return 0;

        try {
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid()) return 0;   // empty frame -> next loop reads the next one

            frameAgeMs = result.getStaleness();
            if (frameAgeMs > MAX_FRAME_AGE_MS) return 0;         // frozen camera safety

            List<LLResultTypes.ColorResult> blobs = result.getColorResults();
            if (blobs != null) {
                for (int i = 0; i < blobs.size(); i++) {
                    LLResultTypes.ColorResult c = blobs.get(i);
                    rawBlobs++;
                    converter.addTo(buffer, c.getTargetXDegrees(), c.getTargetYDegrees());
                }
            }
        } catch (Exception e) {
            return 0;
        }
        return buffer.count;
    }

    // ---------------------------------------------------------------------
    // Motors
    // ---------------------------------------------------------------------

    private double clampAbs(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }

    private void setIntake(double power) {
        if (intake != null) intake.setPower(power);
    }

    private void setPower(DcMotorEx m, double p) {
        if (m != null) m.setPower(p);
    }

    private void stopDrive() {
        drive(0, 0);
    }

    /** forward: + = forward. turn: + = turn right (clockwise). */
    private void drive(double forward, double turn) {
        double denom = Math.max(Math.abs(forward) + Math.abs(turn), 1.0);
        setPower(fl, (forward + turn) / denom);
        setPower(fr, (forward - turn) / denom);
        setPower(bl, (forward + turn) / denom);
        setPower(br, (forward - turn) / denom);
    }
}