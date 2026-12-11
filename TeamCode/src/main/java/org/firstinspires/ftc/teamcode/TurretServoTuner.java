package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;

/**
 * Turret Servo Tuner: test turret1-turret4 one at a time.
 *
 * Gamepad1:
 *   D-pad left/right = select servo        D-pad up/down = nudge angle (+/-)
 *   Left bumper held = 1 deg steps, right bumper held = 15 deg steps, otherwise 5 deg
 *   A = selected servo to 0 deg            X = ALL servos to 0 deg
 *   B = flip the selected servo's direction
 *   Y = make the current spot 0 deg (new center for that servo)
 * Telemetry prints the lines to paste into TurretServos.
 *
 * SAFETY: the four servos normally drive ONE turret together. Moving one by itself can fight
 * the others, so test unloaded / horns off, or one at a time.
 */
@TeleOp(name = "Turret Servo Tuner", group = "Tuning")
public class TurretServoTuner extends LinearOpMode {

    private static final double FINE_STEP_DEG   = 1.0;
    private static final double STEP_DEG        = 5.0;
    private static final double COARSE_STEP_DEG = 15.0;

    @Override
    public void runOpMode() {
        TurretServos turret = new TurretServos(hardwareMap);
        int n = TurretServos.COUNT;
        int selected = 0;

        boolean pUp = false, pDown = false, pLeft = false, pRight = false;
        boolean pA = false, pB = false, pX = false, pY = false;

        telemetry.addLine("Turret Servo Tuner - nothing moves until you press a button");
        for (int i = 0; i < n; i++) {
            telemetry.addLine("turret" + (i + 1) + ": " + (turret.isConnected(i) ? "OK" : "NOT CONNECTED"));
        }
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            double step = gamepad1.left_bumper ? FINE_STEP_DEG : gamepad1.right_bumper ? COARSE_STEP_DEG : STEP_DEG;

            if (right && !pRight) selected = (selected + 1) % n;
            if (left && !pLeft)   selected = (selected + n - 1) % n;

            if (up && !pUp)     turret.setAngle(selected, turret.angle(selected) + step);
            if (down && !pDown) turret.setAngle(selected, turret.angle(selected) - step);
            if (a && !pA)       turret.setAngle(selected, 0);
            if (b && !pB)       turret.toggleReversed(selected);
            if (y && !pY)       turret.zeroHere(selected);
            if (x && !pX)       turret.center();

            pUp = up; pDown = down; pLeft = left; pRight = right;
            pA = a; pB = b; pX = x; pY = y;

            telemetry.addLine("DPAD L/R select | U/D nudge | A center | B flip direction | X all center | Y zero here");
            for (int i = 0; i < n; i++) {
                double pos = Double.isNaN(turret.position(i)) ? turret.centerPos(i) : turret.position(i);
                telemetry.addLine(String.format(Locale.US, "%s turret%d  angle %+7.1f  pos %.3f  %s  %s",
                        i == selected ? ">>" : "  ", i + 1, turret.angle(i), pos,
                        turret.isReversed(i) ? "REVERSED" : "normal  ",
                        turret.isConnected(i) ? "OK" : "NOT CONNECTED"));
            }

            StringBuilder rev = new StringBuilder("{ ");
            StringBuilder ctr = new StringBuilder("{ ");
            for (int i = 0; i < n; i++) {
                String sep = i < n - 1 ? ", " : " }";
                rev.append(turret.isReversed(i)).append(sep);
                ctr.append(String.format(Locale.US, "%.3f", turret.centerPos(i))).append(sep);
            }
            telemetry.addLine("--- paste into TurretServos ---");
            telemetry.addLine("REVERSED   = " + rev);
            telemetry.addLine("CENTER_POS = " + ctr);
            telemetry.update();
        }
    }
}