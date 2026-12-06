package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Drivetrain tuner — tests all 4 drivetrain motors with field-centric drive.
 * Left stick = translation, right stick = rotation.
 */
@TeleOp(name = "Tune2627", group = "Tuning")
public class Tune2627 extends LinearOpMode {

    private DcMotorEx fl, fr, bl, br;
    private GoBildaPinpointDriver pinpoint;
    private final ElapsedTime runtime = new ElapsedTime();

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
        telemetry.addLine("Check Robot Configuration → motor names must match exactly:");
        telemetry.addLine("  fl, fr, bl, br  (case-sensitive)");
        telemetry.update();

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

        telemetry.addLine("Tune2627: 4-motor drivetrain test");
        telemetry.addLine("Left stick = translate, Right stick X = rotate");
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
            double directionY = -gamepad1.left_stick_y;  // forward
            double directionX = gamepad1.left_stick_x;   // strafe
            double pivot = gamepad1.right_stick_x;       // rotate

            double heading = 0;
            if (pinpoint != null) {
                try { heading = pinpoint.getHeading(AngleUnit.RADIANS); } catch (Exception e) { heading = 0; }
            }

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