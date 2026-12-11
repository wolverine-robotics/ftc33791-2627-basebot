package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * The four turret servos (turret1..turret4). Standalone: only needs the FTC SDK.
 *
 *   setAll(30)              all four turn the turret the same way by 30 deg
 *   setAngles(a, b, c, d)   each servo to its own angle
 *   setAngle(2, -15)        one servo (index 0-3 = turret1-turret4)
 *   setMirrored(0, 1, 30)   servo 0 goes +30, servo 1 goes -30 (same degrees, opposite way)
 *
 * REVERSED fixes each servo's physical orientation once, so +angle means the same turret
 * direction on every servo. Two servos that must spin opposite ways: set REVERSED differently.
 *
 * Nothing in here throws: a missing servo is just "not connected" and every call is safe.
 */
public class TurretServos {

    // =====================================================================
    // CONFIG - one entry per servo: index 0 = turret1 ... index 3 = turret4
    // =====================================================================
    private static final String[] NAMES = { "turret1", "turret2", "turret3", "turret4" };

    /** true = this servo turns the opposite way for the same angle. Flip per servo. */
    private static final boolean[] REVERSED = { false, false, false, false };

    /** Raw servo position (0-1) that counts as 0 degrees for each servo. */
    private static final double[] CENTER_POS = { 0.5, 0.5, 0.5, 0.5 };

    /** Soft limits in degrees - set these to the turret's real mechanical limits. */
    private static final double[] MIN_DEG = { -135, -135, -135, -135 };
    private static final double[] MAX_DEG = {  135,  135,  135,  135 };

    /** Full travel of the servo (position 0 -> 1) in degrees. Calibrate with the tuner. */
    private static final double RANGE_DEG = 270.0;
    /** true = stretch the pulses to 500-2500 us so position 0..1 covers the servo's full travel. */
    private static final boolean FULL_PWM_RANGE = true;
    // =====================================================================

    public static final int COUNT = 4;

    private final Servo[] servos = new Servo[COUNT];
    private final boolean[] reversed = REVERSED.clone();
    private final double[] centerPos = CENTER_POS.clone();
    private final double[] angle = new double[COUNT];       // last commanded angle
    private final double[] position = new double[COUNT];    // last raw position sent (NaN = none yet)
    private final String[] error = new String[COUNT];

    public TurretServos(HardwareMap hw) {
        for (int i = 0; i < COUNT; i++) {
            position[i] = Double.NaN;
            error[i] = "";
            try {
                servos[i] = hw.get(Servo.class, NAMES[i]);
                if (FULL_PWM_RANGE) {
                    try {
                        ((ServoImplEx) servos[i]).setPwmRange(new PwmControl.PwmRange(500, 2500));
                    } catch (Exception ignored) { }
                }
            } catch (Exception e) {
                servos[i] = null;
                error[i] = "not in configuration";
            }
        }
    }

    // ---- commands ----

    /** One servo to an angle in degrees (clamped to its limits). Bad index = ignored. */
    public void setAngle(int i, double deg) {
        if (!valid(i)) return;
        angle[i] = Math.max(MIN_DEG[i], Math.min(MAX_DEG[i], deg));
        apply(i);
    }

    public void setAngles(double a1, double a2, double a3, double a4) {
        setAngle(0, a1);
        setAngle(1, a2);
        setAngle(2, a3);
        setAngle(3, a4);
    }

    /** All four to the same angle (REVERSED makes that the same physical direction). */
    public void setAll(double deg) {
        for (int i = 0; i < COUNT; i++) setAngle(i, deg);
    }

    /** Servo a goes +deg and servo b goes -deg: the same degrees in opposite directions. */
    public void setMirrored(int a, int b, double deg) {
        setAngle(a, deg);
        setAngle(b, -deg);
    }

    public void center() {
        setAll(0);
    }

    /** Flip one servo's direction (keeps the same angle command, so the servo jumps to the mirror spot). */
    public void toggleReversed(int i) {
        if (!valid(i)) return;
        reversed[i] = !reversed[i];
        apply(i);
    }

    /** The servo's current position becomes its new 0 degrees. */
    public void zeroHere(int i) {
        if (!valid(i)) return;
        if (!Double.isNaN(position[i])) centerPos[i] = position[i];
        angle[i] = 0;
        apply(i);
    }

    // ---- info ----
    public boolean isConnected(int i) { return valid(i) && servos[i] != null; }
    public boolean isReversed(int i)  { return valid(i) && reversed[i]; }
    public double angle(int i)        { return valid(i) ? angle[i] : Double.NaN; }
    public double position(int i)     { return valid(i) ? position[i] : Double.NaN; }
    public double centerPos(int i)    { return valid(i) ? centerPos[i] : Double.NaN; }
    public String error(int i)        { return valid(i) ? error[i] : ""; }

    // ---- internals ----
    private boolean valid(int i) {
        return i >= 0 && i < COUNT;
    }

    private void apply(int i) {
        double sign = reversed[i] ? -1.0 : 1.0;
        double pos = centerPos[i] + sign * angle[i] / Math.max(1.0, RANGE_DEG);
        pos = Math.max(0.0, Math.min(1.0, pos));
        position[i] = pos;
        if (servos[i] == null) return;
        try {
            servos[i].setPosition(pos);
        } catch (Exception e) {
            error[i] = "servo error";
        }
    }
}