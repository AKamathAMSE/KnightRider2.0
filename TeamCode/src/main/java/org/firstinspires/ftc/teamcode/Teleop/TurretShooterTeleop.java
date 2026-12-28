package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ftc.localization.localizers.TwoWheelLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "TurretShooterTeleop")
@Config
public class TurretShooterTeleop extends OpMode {

    //drive
    public static double STRAFE_SIGN = 1.0; //change to -1.0 if strafe is backwards

    //turret
    public static double TURRET_TARGET_VOLTAGE = 11.5; //turret voltage cap
    public static double TURRET_POWER = 0.3; //turret max power
    public static double TURRET_MAX_DEG = 135.0; //turret limit each side (135 + 135 = 270)
    public static double TURRET_SLOW_DEG = 60.0; //turret slows down this close to the limit, raise if it coasts past
    public static double TURRET_GEAR_RATIO = 2.0; //motor turns per turret turn
    public static double TICKS_PER_MOTOR_REV = 28.0 * 2.89; //need to fix: 28 x each UltraPlanetary cartridge (3:1 = 2.89, 4:1 = 3.61, 5:1 = 5.23)
    public static double TURRET_LOCK_P = 0.02; //turret lock strength, lower if it shakes
    public static double TURRET_LOCK_DEADBAND_DEG = 1.0; //turret lock allowed error

    //limelight
    public static int APRILTAG_PIPELINE = 0; //limelight pipeline number
    public static int BLUE_GOAL_TAG_ID = 7; //blue goal tag
    public static int RED_GOAL_TAG_ID = 4; //red goal tag
    public static double LIMELIGHT_MOUNT_ANGLE_DEG = 25.0; //need to measure: camera tilt up from flat
    public static double LIMELIGHT_LENS_HEIGHT_IN = 10.0; //need to measure: floor to camera lens
    public static double TARGET_TAG_HEIGHT_IN = 36.0; //need to measure: floor to center of goal tag
    public static double MAX_TAG_AGE_MS = 100.0; //ignore camera data older than this
    public static double DISTANCE_HOLD_SECONDS = 0.5; //keep last distance this long if tag is lost

    //shooter
    public static double SHOOTER_VELOCITY = 1760.0; //shooter ticks per second when no tag is seen
    public static double SHOOTER_REVERSE_VELOCITY = -2500.0; //shooter reverse ticks per second
    public static double SHOOTER_TICKS_PER_REV = 28.0; //shooter encoder ticks per turn
    public static double MIN_SHOOTER_RPM = 2500.0; //slowest shot
    public static double MAX_SHOOTER_RPM = 5200.0; //fastest shot
    public static double BASE_SHOOTER_RPM = 2200.0; //need to tune: rpm at zero distance
    public static double RPM_PER_INCH = 15.0; //need to tune: rpm added per inch
    public static double RPM_PER_INCH_SQUARED = 0.03; //need to tune: extra rpm for far shots
    public static double SHOOTER_P = 0.001; //shooter P
    public static double SHOOTER_I = 0.0; //shooter I
    public static double SHOOTER_D = 0.0; //shooter D
    public static double SHOOTER_F = 0.0002; //shooter F, raise if speed stays under target

    //intake, gate, arm
    public static double INTAKE_POWER = 1.0; //intake power
    public static double GATE_HOME_POSITION = 0.0; //gate closed
    public static double GATE_OPEN_POSITION = 0.5; //gate open
    public static double ARM_POWER = 0.6; //arm power
    public static double ARM_DEGREES_PER_SECOND = 90.0; //arm speed estimate

    private DcMotorEx LB, LF, RB, RF;
    private DcMotorEx turret, shooterL, shooterR, intakeL, intakeR;
    private Servo gate;
    private CRServo arm;
    private Limelight3A limelight;
    private VoltageSensor voltageSensor;
    private TwoWheelLocalizer odometry;

    private boolean isRedAlliance = false;
    private double headingOffset = 0.0;

    private boolean tagVisible = false;
    private double tagErrorDeg = 0.0;
    private double distanceIn = 0.0;
    private boolean distanceSeen = false;
    private final ElapsedTime distanceTimer = new ElapsedTime();

    private KnightShiftTeleop.BasicPIDController pidL, pidR;
    private boolean shooterRunning = false;
    private double shooterTarget = 0.0;

    private final ElapsedTime armTimer = new ElapsedTime();
    private boolean armMoving = false;
    private double armMoveSeconds = 0.0;
    private double armAngle = 0.0;
    private double armTargetAngle = 0.0;

    @Override
    public void init() {
        //drive motors
        LB = hardwareMap.get(DcMotorEx.class, "LB");
        LF = hardwareMap.get(DcMotorEx.class, "LF");
        RB = hardwareMap.get(DcMotorEx.class, "RB");
        RF = hardwareMap.get(DcMotorEx.class, "RF");
        for (DcMotorEx m : new DcMotorEx[]{LB, LF, RB, RF}) {
            m.setDirection(DcMotor.Direction.REVERSE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); //LF and RF ports read the odometry pods
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //odometry pods and imu, heading starts at 0
        odometry = new TwoWheelLocalizer(hardwareMap, Constants.localizerConstants, new Pose(0, 0, 0));

        //turret, point it straight ahead before init
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        turret.setDirection(DcMotor.Direction.FORWARD); //change to REVERSE if turret moves the wrong way
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //shooter
        shooterL = hardwareMap.get(DcMotorEx.class, "Shooterl");
        shooterR = hardwareMap.get(DcMotorEx.class, "Shooterr");
        shooterL.setDirection(DcMotor.Direction.FORWARD);
        shooterR.setDirection(DcMotor.Direction.REVERSE);

        //intake
        intakeL = hardwareMap.get(DcMotorEx.class, "Intakel");
        intakeR = hardwareMap.get(DcMotorEx.class, "Intaker");
        intakeL.setDirection(DcMotor.Direction.FORWARD);
        intakeR.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{shooterL, shooterR, intakeL, intakeR}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER); //hub handles battery voltage
        }

        //gate and arm
        gate = hardwareMap.get(Servo.class, "Gate");
        arm = hardwareMap.get(CRServo.class, "Arm");
        gate.setPosition(GATE_HOME_POSITION);

        //limelight
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        //battery
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void init_loop() {
        chooseAlliance();
        telemetry.addData("Alliance (dpad left = blue, right = red)", isRedAlliance ? "RED" : "BLUE");
        telemetry.update();
    }

    @Override
    public void loop() {
        chooseAlliance();
        odometry.update();
        readLimelight();
        drive();
        turret();
        shooter();
        intakeAndGate();
        arm();
        showTelemetry();
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }

    //alliance
    private void chooseAlliance() {
        boolean wasRed = isRedAlliance;
        if (gamepad1.dpad_right) isRedAlliance = true;
        if (gamepad1.dpad_left) isRedAlliance = false;
        if (wasRed != isRedAlliance) distanceSeen = false;
    }

    //april tag angle and distance
    private void readLimelight() {
        tagVisible = false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_TAG_AGE_MS) return;

        int goalId = isRedAlliance ? RED_GOAL_TAG_ID : BLUE_GOAL_TAG_ID;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() != goalId) continue;
            tagVisible = true;
            tagErrorDeg = tag.getTargetXDegrees();
            double angle = Math.toRadians(LIMELIGHT_MOUNT_ANGLE_DEG + tag.getTargetYDegrees());
            double distance = (TARGET_TAG_HEIGHT_IN - LIMELIGHT_LENS_HEIGHT_IN) / Math.tan(angle);
            if (distance > 0 && distance < 250) {
                distanceIn = distance;
                distanceSeen = true;
                distanceTimer.reset();
            }
            return;
        }
    }

    //field oriented drive
    private void drive() {
        double heading = odometry.getPose().getHeading();
        if (gamepad1.back) headingOffset = heading; //reset forward direction
        double h = heading - headingOffset;

        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        double f = forward * Math.cos(h) + strafe * Math.sin(h);
        double s = (-forward * Math.sin(h) + strafe * Math.cos(h)) * STRAFE_SIGN;

        double max = Math.max(1.0, Math.abs(f) + Math.abs(s) + Math.abs(turn));
        LB.setPower((f - s + turn) / max);
        LF.setPower((f + s + turn) / max);
        RB.setPower((f + s - turn) / max);
        RF.setPower((f - s - turn) / max);
    }

    //turret angle from encoder
    private double turretDegrees() {
        return turret.getCurrentPosition() / TICKS_PER_MOTOR_REV * 360.0 / TURRET_GEAR_RATIO;
    }

    //turret, stick overrides the goal lock
    private void turret() {
        double power = 0.0;
        if (Math.abs(gamepad2.right_stick_x) > 0.1) {
            power = -gamepad2.right_stick_x * TURRET_POWER;
        } else if (tagVisible && Math.abs(tagErrorDeg) > TURRET_LOCK_DEADBAND_DEG) {
            power = -tagErrorDeg * TURRET_LOCK_P;
        }
        power = Math.max(-TURRET_POWER, Math.min(TURRET_POWER, power));

        //270 degree limit
        double degrees = turretDegrees();
        double maxPower = TURRET_POWER * (TURRET_MAX_DEG - degrees) / TURRET_SLOW_DEG;
        double minPower = -TURRET_POWER * (TURRET_MAX_DEG + degrees) / TURRET_SLOW_DEG;
        power = Math.max(minPower, Math.min(maxPower, power)); //slows near the limit, pushes back if past it
        power = Math.max(-TURRET_POWER, Math.min(TURRET_POWER, power));

        //voltage cap
        double voltage = voltageSensor.getVoltage();
        if (voltage > 1.0) power *= TURRET_TARGET_VOLTAGE / voltage;
        turret.setPower(power);
    }

    //shooter speed from distance
    private double shotVelocity() {
        if (!distanceSeen || distanceTimer.seconds() > DISTANCE_HOLD_SECONDS) return SHOOTER_VELOCITY;
        double rpm = BASE_SHOOTER_RPM + distanceIn * RPM_PER_INCH + distanceIn * distanceIn * RPM_PER_INCH_SQUARED;
        rpm = Math.max(MIN_SHOOTER_RPM, Math.min(MAX_SHOOTER_RPM, rpm));
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    //shooter
    private void shooter() {
        if (gamepad2.right_trigger > 0.5) shooterTarget = shotVelocity();
        else if (gamepad2.left_trigger > 0.5) shooterTarget = SHOOTER_REVERSE_VELOCITY;
        else shooterTarget = 0.0;

        if (shooterTarget == 0.0) {
            shooterRunning = false;
            shooterL.setPower(0);
            shooterR.setPower(0);
            return;
        }
        if (!shooterRunning) {
            pidL = new KnightShiftTeleop.BasicPIDController(SHOOTER_P, SHOOTER_I, SHOOTER_D);
            pidR = new KnightShiftTeleop.BasicPIDController(SHOOTER_P, SHOOTER_I, SHOOTER_D);
            shooterRunning = true;
        }
        pidL.setPID(SHOOTER_P, SHOOTER_I, SHOOTER_D);
        pidR.setPID(SHOOTER_P, SHOOTER_I, SHOOTER_D);
        shooterL.setPower(pidL.update(shooterTarget, shooterL.getVelocity()) + shooterTarget * SHOOTER_F);
        shooterR.setPower(pidR.update(shooterTarget, shooterR.getVelocity()) + shooterTarget * SHOOTER_F);
    }

    //intake and gate
    private void intakeAndGate() {
        boolean feeding = gamepad1.right_trigger > 0.1;
        double power = feeding ? INTAKE_POWER : (gamepad1.b ? -INTAKE_POWER : 0.0);
        intakeL.setPower(power);
        intakeR.setPower(power);
        gate.setPosition(feeding ? GATE_OPEN_POSITION : GATE_HOME_POSITION);
    }

    //arm
    private void arm() {
        if (armMoving) {
            if (armTimer.seconds() < armMoveSeconds) return;
            arm.setPower(0.0);
            armAngle = armTargetAngle;
            armMoving = false;
            return;
        }
        double requested = armAngle;
        if (gamepad1.y) requested = 90.0;
        else if (gamepad1.x) requested = 45.0;
        else if (gamepad1.a) requested = 0.0;
        if (requested == armAngle) return;

        armTargetAngle = requested;
        armMoveSeconds = Math.abs(requested - armAngle) / ARM_DEGREES_PER_SECOND;
        arm.setPower(ARM_POWER * Math.signum(requested - armAngle));
        armTimer.reset();
        armMoving = true;
    }

    //telemetry
    private void showTelemetry() {
        Pose pose = odometry.getPose();
        double heading = Math.toDegrees(pose.getHeading() - headingOffset);
        telemetry.addData("Alliance", isRedAlliance ? "RED" : "BLUE");
        telemetry.addData("x / y (in)", "%.1f / %.1f", pose.getX(), pose.getY());
        telemetry.addData("Heading (deg)", "%.1f", Math.IEEEremainder(heading, 360.0));
        telemetry.addData("Goal tag", tagVisible ? "LOCKED" : "not seen");
        telemetry.addData("Distance (in)", "%.1f", distanceIn);
        telemetry.addData("Turret (deg)", "%.1f", turretDegrees());
        telemetry.addData("Shooter target", "%.0f", shooterTarget);
        telemetry.addData("Shooter L / R", "%.0f / %.0f", shooterL.getVelocity(), shooterR.getVelocity());
        telemetry.update();
    }
}
