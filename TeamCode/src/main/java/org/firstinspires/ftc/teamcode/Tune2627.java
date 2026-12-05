package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.robotcore.hardware.CRServo;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.Servo;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//
//import java.util.ArrayList;
//import java.util.List;
//import java.util.Locale;

/**
 * Field tuner — currently reduced to {@code fl} only for motor checkout.
 * Left stick Y drives front-left; other hardware commented out below.
 */
@TeleOp(name = "Tune2627", group = "Tuning")
public class Tune2627 extends LinearOpMode {

    private DcMotorEx fl;

//    private GoBildaPinpointDriver pinpoint;
//    private DcMotorEx fr, bl, br, shooterL, shooterR;
//    private Servo hood1, hood2;
//    private final List<CRServo> turretMotors = new ArrayList<>();
//
//    private boolean redAlliance = true;
//    private double shooterTargetVel;
//    private double tbhPowerL, tbhPowerR;
//    private double shooterPlusOffset = BioBuzzConstants.SHOOTER_PLUS;
//    private double turretKpLive = BioBuzzConstants.TURRET_KP;
//    private double manualHoodServo = 0.35;
//    private boolean useManualHood = false;

    @Override
    public void runOpMode() throws InterruptedException {
        fl = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.FL);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

//        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, BioBuzzConstants.PINPOINT);
//        TeleOp2627v1.configurePinpoint(pinpoint);
//
//        fr = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.FR);
//        bl = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.BL);
//        br = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.BR);
//        shooterL = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.SHOOTER_L);
//        shooterR = hardwareMap.get(DcMotorEx.class, BioBuzzConstants.SHOOTER_R);
//        shooterL.setDirection(DcMotorSimple.Direction.REVERSE);
//        shooterR.setDirection(DcMotorSimple.Direction.FORWARD);
//        shooterL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        shooterR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//
//        hood1 = getServo(BioBuzzConstants.HOOD1);
//        hood2 = getServo(BioBuzzConstants.HOOD2);
//        for (String name : new String[]{
//                BioBuzzConstants.TURRET1, BioBuzzConstants.TURRET2,
//                BioBuzzConstants.TURRET3, BioBuzzConstants.TURRET4}) {
//            if (hardwareMap.getAllNames(CRServo.class).contains(name)) {
//                turretMotors.add(hardwareMap.get(CRServo.class, name));
//            }
//        }
        telemetry.addLine("test");
        telemetry.addLine("Tune2627: fl only — left stick Y");
        telemetry.update();
        waitForStart();

//        if (TeleOp2627v1.hasEndOfAutoPose) {
//            pinpoint.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(
//                    DistanceUnit.INCH, TeleOp2627v1.endOfAutoXIn, TeleOp2627v1.endOfAutoYIn,
//                    AngleUnit.DEGREES, TeleOp2627v1.endOfAutoHeadingDeg));
//        }

        while (opModeIsActive()) {
            fl.setPower(-gamepad1.left_stick_y);

            telemetry.addData("fl power", "%.2f", fl.getPower());
            telemetry.update();
        }

        fl.setPower(0);

//        pinpoint.update();
//
//        if (gamepad1.touchpadWasPressed()) {
//            redAlliance = !redAlliance;
//        }
//        ... (full tuner loop commented — restore from git when re-enabling)
//
//        stopShooter();
//        stopTurret();
    }

//    private double hiveDistanceIn() {
//        double rx = pinpoint.getPosition().getX(DistanceUnit.INCH);
//        double ry = pinpoint.getPosition().getY(DistanceUnit.INCH);
//        double hx = redAlliance ? BioBuzzConstants.HIVE_RED_X : BioBuzzConstants.HIVE_BLUE_X;
//        double hy = redAlliance ? BioBuzzConstants.HIVE_RED_Y : BioBuzzConstants.HIVE_BLUE_Y;
//        return Math.hypot(hx - rx, hy - ry);
//    }
//
//    private double turretErrorDeg(boolean red) {
//        double rx = pinpoint.getPosition().getX(DistanceUnit.INCH);
//        double ry = pinpoint.getPosition().getY(DistanceUnit.INCH);
//        double hx = red ? BioBuzzConstants.HIVE_RED_X : BioBuzzConstants.HIVE_BLUE_X;
//        double hy = red ? BioBuzzConstants.HIVE_BLUE_Y : BioBuzzConstants.HIVE_BLUE_Y;
//        double bearing = Math.toDegrees(Math.atan2(hy - ry, hx - rx));
//        return AngleUnit.normalizeDegrees(bearing - pinpoint.getHeading(AngleUnit.DEGREES));
//    }
//
//    private static double hoodAngleForDistance(double distanceInches) {
//        double t = Range.clip((distanceInches - BioBuzzConstants.HOOD_DISTANCE_NEAR_IN)
//                / (BioBuzzConstants.HOOD_DISTANCE_FAR_IN - BioBuzzConstants.HOOD_DISTANCE_NEAR_IN), 0, 1);
//        return BioBuzzConstants.HOOD_ANGLE_NEAR_DEG
//                + t * (BioBuzzConstants.HOOD_ANGLE_FAR_DEG - BioBuzzConstants.HOOD_ANGLE_NEAR_DEG);
//    }
//
//    private void setHoodFromModel(double hoodDeg) {
//        if (hood1 == null || hood2 == null) return;
//        double span = BioBuzzConstants.HOOD_ANGLE_FAR_DEG - BioBuzzConstants.HOOD_ANGLE_NEAR_DEG;
//        double u = Range.clip((hoodDeg - BioBuzzConstants.HOOD_ANGLE_NEAR_DEG) / span, 0, 1);
//        double pos = BioBuzzConstants.HOOD_SERVO_MIN
//                + u * (BioBuzzConstants.HOOD_SERVO_MAX - BioBuzzConstants.HOOD_SERVO_MIN);
//        hood1.setPosition(pos);
//        hood2.setPosition(pos);
//    }
//
//    private void setHoodServo(double pos) {
//        if (hood1 != null) hood1.setPosition(pos);
//        if (hood2 != null) hood2.setPosition(pos);
//    }
//
//    private void driveTurret(double turretErrorDeg) {
//        if (turretMotors.isEmpty()) return;
//        double power = Range.clip(turretErrorDeg * turretKpLive,
//                -BioBuzzConstants.TURRET_MAX_POWER, BioBuzzConstants.TURRET_MAX_POWER);
//        if (Math.abs(turretErrorDeg) < 1.5) power = 0;
//        for (CRServo t : turretMotors) t.setPower(power);
//    }
//
//    private void stopTurret() {
//        for (CRServo t : turretMotors) t.setPower(0);
//    }
//
//    private static double predictShooterVelocity(double distanceInches) {
//        double[] d = BioBuzzConstants.SHOOTER_DISTANCES_IN;
//        double[] v = BioBuzzConstants.SHOOTER_VELOCITIES_TICKS_PER_SEC;
//        if (distanceInches <= d[0]) return v[0];
//        int last = d.length - 1;
//        if (distanceInches >= d[last]) return v[last];
//        for (int i = 0; i < last; i++) {
//            if (distanceInches >= d[i] && distanceInches <= d[i + 1]) {
//                double t = (distanceInches - d[i]) / (d[i + 1] - d[i]);
//                return v[i] + t * (v[i + 1] - v[i]);
//            }
//        }
//        return v[last];
//    }
//
//    private void updateShooter() {
//        if (shooterTargetVel <= 0) {
//            shooterL.setPower(0);
//            shooterR.setPower(0);
//            return;
//        }
//        tbhPowerL = tbh(shooterTargetVel, shooterL.getVelocity(), tbhPowerL);
//        tbhPowerR = tbh(shooterTargetVel, shooterR.getVelocity(), tbhPowerR);
//        shooterL.setPower(tbhPowerL);
//        shooterR.setPower(tbhPowerR);
//    }
//
//    private static double tbh(double target, double current, double last) {
//        if (current >= target - BioBuzzConstants.TBH_TOLERANCE) {
//            return Math.max(BioBuzzConstants.TBH_MIN_POWER,
//                    Math.min(1.0, last * BioBuzzConstants.TBH_HALF_FACTOR));
//        }
//        return BioBuzzConstants.TBH_FULL_POWER;
//    }
//
//    private void stopShooter() {
//        shooterTargetVel = 0;
//        tbhPowerL = tbhPowerR = 0;
//        shooterL.setPower(0);
//        shooterR.setPower(0);
//    }
//
//    private int avgShooterVel() {
//        return (int) ((shooterL.getVelocity() + shooterR.getVelocity()) * 0.5);
//    }
//
//    private void fieldCentric(double y, double x, double rx, double heading) {
//        fl.setDirection(DcMotor.Direction.REVERSE);
//        fr.setDirection(DcMotor.Direction.FORWARD);
//        bl.setDirection(DcMotor.Direction.REVERSE);
//        br.setDirection(DcMotor.Direction.FORWARD);
//        double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
//        double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
//        rotX *= BioBuzzConstants.STRAFE_CORRECTION;
//        double den = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
//        fl.setPower((rotY + rotX + rx) / den);
//        fr.setPower((rotY - rotX - rx) / den);
//        bl.setPower((rotY - rotX + rx) / den);
//        br.setPower((rotY + rotX - rx) / den);
//    }
//
//    private void stopDrive() {
//        fl.setPower(0);
//        fr.setPower(0);
//        bl.setPower(0);
//        br.setPower(0);
//    }
//
//    private Servo getServo(String name) {
//        return hardwareMap.getAllNames(Servo.class).contains(name)
//                ? hardwareMap.get(Servo.class, name) : null;
//    }
}