
package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

@TeleOp(name = "TurretShooterRed")
@Config
public class TurretShooterRed extends OpMode {

    // TURRET
    public static double TURRET_TARGET_VOLTAGE = 11.5;
    public static double TURRET_POWER = 0.3;
    public static double TURRET_MAX_DEG = 135.0;
    public static double TURRET_SLOW_DEG = 60.0;
    public static double TURRET_TICKS_PER_REV = 28.0 * 2.89 * 2.0;
    public static double TURRET_LOCK_P = 0.02;
    public static double TURRET_LOCK_DEADBAND_DEG = 1.0;
    public static double SEARCH_SWEEP_DEG = 60.0;

    // LIMELIGHT
    public static int APRILTAG_PIPELINE = 0;
    public static double LIMELIGHT_MOUNT_ANGLE_DEG = 30.0;
    public static double LIMELIGHT_LENS_HEIGHT_IN = 12.4;
    public static double CELL_UP_HEIGHT_IN = 43.95;
    public static double MAX_TAG_AGE_MS = 100.0;
    public static double DISTANCE_HOLD_SECONDS = 0.5;

    // SHOOTER: 1:1 gearing, 28 TPR
    public static double ShooterTargetRPM = 2200.0;
    public static double SHOOTER_TICKS_PER_REV = 28.0;

    // FEED AND INTAKE
    // 146.46 TPR already includes the 5.23:1 gearbox reduction.
    public static double INTAKE_TICKS_PER_REV = 146.46;
    public static double FeedTargetRPM = 200.0;
    public static double IntakeTargetRPM = 200.0;

    // GATE
    public static double GATE_POWER = 0.5;
    public static double GATE_DEGREES_PER_SECOND = 180.0;
    public static double GATE_OPEN_DEGREES = 0.0;
    public static double GATE_CLOSED_DEGREES = 20.0;

    // ARM
    public static double ARM_POWER = 0.6;
    public static double ARM_DEGREES_PER_SECOND = 90.0;

    // HARDWARE
    private DcMotorEx LB, LF, RB, RF;
    private DcMotorEx turret;
    private DcMotorEx shooterL, shooterR;
    private DcMotorEx intake;

    private CRServo gate;
    private CRServo arm;

    private Limelight3A limelight;
    private VoltageSensor voltageSensor;
    private IMU imu;

    // LIMELIGHT STATE
    private boolean tagVisible = false;
    private boolean lowCellSeen = false;

    private double tagErrorDeg = 0.0;
    private double tagHeightIn = 0.0;
    private double distanceIn = 0.0;

    private boolean distanceSeen = false;
    private final ElapsedTime distanceTimer = new ElapsedTime();

    // TURRET STATE
    private boolean locked = false;
    private boolean searching = false;

    private double searchLow;
    private double searchHigh;
    private double searchTarget;

    // GATE STATE
    private double gateAngle = 0.0;
    private double gateTargetAngle = 0.0;

    private boolean gateMoving = false;
    private double gateMoveSeconds = 0.0;

    private final ElapsedTime gateTimer = new ElapsedTime();

    // ARM STATE
    private final ElapsedTime armTimer = new ElapsedTime();

    private boolean armMoving = false;

    private double armMoveSeconds = 0.0;
    private double armAngle = 0.0;
    private double armTargetAngle = 0.0;

    @Override
    public void init() {

        // DRIVE
        LB = hardwareMap.get(DcMotorEx.class, "LB");
        LF = hardwareMap.get(DcMotorEx.class, "LF");
        RB = hardwareMap.get(DcMotorEx.class, "RB");
        RF = hardwareMap.get(DcMotorEx.class, "RF");

        LB.setDirection(DcMotor.Direction.REVERSE);
        LF.setDirection(DcMotor.Direction.FORWARD);
        RB.setDirection(DcMotor.Direction.REVERSE);
        RF.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{LB, LF, RB, RF}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.DOWN
                )
        ));

        // TURRET
        turret = hardwareMap.get(DcMotorEx.class, "Turret");

        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // SHOOTER AND INTAKE
        shooterL = hardwareMap.get(DcMotorEx.class, "Shooterl");
        shooterR = hardwareMap.get(DcMotorEx.class, "Shooterr");
        intake = hardwareMap.get(DcMotorEx.class, "Intake");

        shooterL.setDirection(DcMotor.Direction.FORWARD);
        shooterR.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{
                shooterL, shooterR, intake
        }) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // GATE AND ARM
        gate = hardwareMap.get(CRServo.class, "Gate");
        arm = hardwareMap.get(CRServo.class, "Arm");

        // LIMELIGHT
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        // BATTERY
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void start() {
        imu.resetYaw();
    }

    @Override
    public void loop() {
        readLimelight();
        drive();
        turret();
        shooter();
        feed();
        arm();
        showTelemetry();
    }

    @Override
    public void stop() {

        if (limelight != null) {
            limelight.stop();
        }

        shooterL.setPower(0);
        shooterR.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        gate.setPower(0);
        arm.setPower(0);
    }

    // LIMELIGHT
    private void readLimelight() {

        tagVisible = false;
        lowCellSeen = false;

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()
                || result.getStaleness() > MAX_TAG_AGE_MS) {
            return;
        }

        // Red alliance tags: 30-37
        int firstId = 30;

        double tilt = Math.toRadians(LIMELIGHT_MOUNT_ANGLE_DEG);

        double angleSum = 0.0;
        double distanceSum = 0.0;
        int count = 0;

        for (LLResultTypes.FiducialResult tag :
                result.getFiducialResults()) {

            int id = tag.getFiducialId();

            if (id < firstId || id > firstId + 7) {
                continue;
            }

            Position p = tag.getTargetPoseCameraSpace()
                    .getPosition()
                    .toUnit(DistanceUnit.INCH);

            if (p.z <= 0) {
                continue;
            }

            tagHeightIn = LIMELIGHT_LENS_HEIGHT_IN
                    + p.z * Math.sin(tilt)
                    - p.y * Math.cos(tilt);

            if (tagHeightIn < CELL_UP_HEIGHT_IN) {
                lowCellSeen = true;
                continue;
            }

            angleSum += tag.getTargetXDegrees();

            distanceSum += p.z * Math.cos(tilt)
                    + p.y * Math.sin(tilt);

            count++;
        }

        if (count == 0) {
            return;
        }

        tagVisible = true;
        tagErrorDeg = angleSum / count;
        distanceIn = distanceSum / count;

        distanceSeen = true;
        distanceTimer.reset();
    }

    // FIELD-CENTRIC DRIVE
    private void drive() {

        if (gamepad1.back) {
            imu.resetYaw();
        }

        double heading = imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.RADIANS);

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        double f = y * Math.cos(heading)
                - x * Math.sin(heading);

        double s = x * Math.cos(heading)
                + y * Math.sin(heading);

        double max = Math.max(1.0,
                Math.abs(f) + Math.abs(s) + Math.abs(turn));

        LB.setPower((f - s + turn) / max);
        LF.setPower((f + s + turn) / max);
        RB.setPower((f + s - turn) / max);
        RF.setPower((f - s - turn) / max);
    }

    // TURRET ENCODER CONVERSION
    private double turretDegrees() {

        return turret.getCurrentPosition()
                / TURRET_TICKS_PER_REV * 360.0;
    }

    // TURRET CONTROL
    private void turret() {

        double degrees = turretDegrees();
        double power = 0.0;

        if (Math.abs(gamepad2.right_stick_x) > 0.1) {

            power = -gamepad2.right_stick_x * TURRET_POWER;

            locked = false;
            searching = false;

        } else if (tagVisible) {

            locked = true;
            searching = false;

            if (Math.abs(tagErrorDeg) > TURRET_LOCK_DEADBAND_DEG) {
                power = -tagErrorDeg * TURRET_LOCK_P;
            }

        } else {

            boolean lost = locked
                    && distanceTimer.seconds() > DISTANCE_HOLD_SECONDS;

            if (!searching && (lowCellSeen || lost)) {
                startSearch(degrees);
            }

            if (searching) {

                if (Math.abs(searchTarget - degrees) < 5.0) {
                    searchTarget = (searchTarget == searchHigh)
                            ? searchLow : searchHigh;
                }

                power = (searchTarget - degrees) * TURRET_LOCK_P;
            }
        }

        double maxPower = TURRET_POWER
                * (TURRET_MAX_DEG - degrees) / TURRET_SLOW_DEG;

        double minPower = -TURRET_POWER
                * (TURRET_MAX_DEG + degrees) / TURRET_SLOW_DEG;

        power = Math.max(minPower, Math.min(maxPower, power));
        power = Math.max(-TURRET_POWER, Math.min(TURRET_POWER, power));

        double voltage = voltageSensor.getVoltage();

        if (voltage > 1.0) {
            power *= TURRET_TARGET_VOLTAGE / voltage;
        }

        turret.setPower(power);
    }

    private void startSearch(double degrees) {

        double edge = TURRET_MAX_DEG - 20.0;

        searchLow = Math.max(-edge, degrees - SEARCH_SWEEP_DEG);
        searchHigh = Math.min(edge, degrees + SEARCH_SWEEP_DEG);

        searchTarget = searchHigh;

        searching = true;
        locked = false;
    }

    // SHOOTER
    private void shooter() {

        // Convert RPM to ticks per second.
        // Both motors receive the same reverse velocity command.
        double shooterTicksPerSecond =
                -(ShooterTargetRPM * SHOOTER_TICKS_PER_REV) / 60.0;

        shooterL.setVelocity(shooterTicksPerSecond);
        shooterR.setVelocity(shooterTicksPerSecond);
    }

    // FEED AND INTAKE
    private void feed() {

        boolean holdingIntake = gamepad1.left_bumper;
        boolean feeding = gamepad1.left_trigger > 0.5;

        double targetRPM = 0.0;

        // LT = Feed
        // LB = Intake
        // Neither = Stop
        if (feeding) {
            targetRPM = FeedTargetRPM;
        } else if (holdingIntake) {
            targetRPM = IntakeTargetRPM;
        }

        // 146.46 TPR already includes the gearbox reduction.
        // No additional 5.23 multiplication.
        double targetTicksPerSecond =
                (targetRPM * INTAKE_TICKS_PER_REV) / 60.0;

        intake.setVelocity(targetTicksPerSecond);

        // LB closes gate.
        // Releasing LB opens gate.
        // LT leaves gate untouched.
        if (!feeding) {
            moveGateTo(holdingIntake
                    ? GATE_CLOSED_DEGREES
                    : GATE_OPEN_DEGREES);
        }
    }

    // GATE MOVEMENT
    private void moveGateTo(double targetAngle) {

        if (gateMoving) {

            if (gateTimer.seconds() < gateMoveSeconds) {
                return;
            }

            gate.setPower(0.0);
            gateAngle = gateTargetAngle;
            gateMoving = false;
        }

        if (targetAngle == gateAngle) {
            return;
        }

        gateTargetAngle = targetAngle;

        gateMoveSeconds = Math.abs(targetAngle - gateAngle)
                / GATE_DEGREES_PER_SECOND;

        gate.setPower(GATE_POWER
                * Math.signum(targetAngle - gateAngle));

        gateTimer.reset();
        gateMoving = true;
    }

    // ARM
    private void arm() {

        if (armMoving) {

            if (armTimer.seconds() < armMoveSeconds) {
                return;
            }

            arm.setPower(0.0);
            armAngle = armTargetAngle;
            armMoving = false;
            return;
        }

        double requested = armAngle;

        if (gamepad1.y) {
            requested = 90.0;
        } else if (gamepad1.x) {
            requested = 45.0;
        } else if (gamepad1.a) {
            requested = 0.0;
        }

        if (requested == armAngle) {
            return;
        }

        armTargetAngle = requested;

        armMoveSeconds = Math.abs(requested - armAngle)
                / ARM_DEGREES_PER_SECOND;

        arm.setPower(ARM_POWER
                * Math.signum(requested - armAngle));

        armTimer.reset();
        armMoving = true;
    }

    // TELEMETRY
    private void showTelemetry() {

        telemetry.addData("Alliance", "RED");

        telemetry.addData("Heading (deg)", "%.1f",
                imu.getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.DEGREES));

        telemetry.addData("Raised cell",
                tagVisible ? "LOCKED"
                        : (searching ? "searching" : "not seen"));

        telemetry.addData("Tag height (in)", "%.1f", tagHeightIn);
        telemetry.addData("Distance (in)", "%.1f", distanceIn);

        telemetry.addData("Turret (deg)", "%.1f", turretDegrees());

        telemetry.addData("Feed Target RPM", "%.1f", FeedTargetRPM);
        telemetry.addData("Intake Target RPM", "%.1f", IntakeTargetRPM);
        telemetry.addData("Shooter Target RPM", "%.1f", ShooterTargetRPM);

        telemetry.addData("Feed/Intake Actual RPM", "%.1f",
                intake.getVelocity() * 60.0 / INTAKE_TICKS_PER_REV);

        telemetry.addData("Shooter L Actual RPM", "%.1f",
                Math.abs(shooterL.getVelocity() * 60.0
                        / SHOOTER_TICKS_PER_REV));

        telemetry.addData("Shooter R Actual RPM", "%.1f",
                Math.abs(shooterR.getVelocity() * 60.0
                        / SHOOTER_TICKS_PER_REV));

        telemetry.update();
    }
}
