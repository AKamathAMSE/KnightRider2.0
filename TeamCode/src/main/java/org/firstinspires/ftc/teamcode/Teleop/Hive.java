/*
 * HiveTurret: aims the turret at the raised HIVE cell using Pedro odometry,
 * with Limelight trim from BIOBUZZ AprilTags 30-45.
 *
 * UNTESTED: not compiled or run on hardware.
 *
 * ISSUES:
 * - HIVE coordinates (RED/BLUE_*_X/Y) are placeholders at (72, 72). Measure them
 *   in the Pedro field frame before use.
 * - Odometry heading must match turret zero. Turret 0 = robot front, and
 *   robot heading must be 0 when the robot faces the field's +X direction.
 *   Confirm start pose and headingOffset in the OpMode agree with this.
 * - Raised cell is not detected. audienceUp must be toggled manually after each tip.
 * - Camera trim assumes the Limelight is mounted on the turret. If it is on the
 *   chassis, trim will be wrong. Trim sign is unverified.
 * - Turret must start facing straight forward. Encoder zero is set at construction.
 * - TICKS_PER_REV must match the installed UltraPlanetary cartridges.
 * - Turret motor direction must be bench-tested. Positive power should turn
 *   counterclockwise, and the angle should increase.
 * - Staleness limit (100 ms) and the 135-degree limit are unverified.
 *
 * NEEDED INFO:
 * - Measured HIVE center positions for red and blue, audience and scoring cells.
 * - Turret gear ratio and cartridge stack.
 * - Limelight mount location (turret or chassis) and its orientation.
 * - Starting pose on the field and which way the robot faces at start.
 *
 * NOTE: Package uses lowercase "teleop" to match this folder. TurretShooterTeleop
 * currently uses "Teleop", so one of them must change or the import will fail.
 */

package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Keeps the turret pointed at our alliance's raised HIVE cell.
 * Angles are in degrees. Positive = counterclockwise seen from above.
 * 0 = turret facing the front of the robot.
 */
@Config
public class HiveTurret {

    // Pedro field coordinates in inches. PLACEHOLDERS: measure these on your field.
    public static double RED_AUDIENCE_X = 72, RED_AUDIENCE_Y = 72;
    public static double RED_SCORING_X = 72, RED_SCORING_Y = 72;
    public static double BLUE_AUDIENCE_X = 72, BLUE_AUDIENCE_Y = 72;
    public static double BLUE_SCORING_X = 72, BLUE_SCORING_Y = 72;

    public static double LIMIT_DEG = 135.0;           // 270 degrees total
    public static double GEAR_RATIO = 2.0;            // motor output turns per turret turn
    public static double TICKS_PER_REV = 28.0 * 2.89; // CHECK: must match your cartridges
    public static double KP = 0.02;
    public static double MAX_POWER = 0.3;
    public static double DEADBAND_DEG = 1.0;
    public static double TRIM_GAIN = 0.05;            // set to 0 to turn off camera correction
    public static double MAX_TRIM_DEG = 15.0;

    private final DcMotorEx motor;
    private double target = 0.0;
    private double trim = 0.0;
    private double distanceIn = 0.0;

    /** Turret must be facing straight forward when this runs. */
    public HiveTurret(DcMotorEx motor) {
        this.motor = motor;
        motor.setDirection(DcMotor.Direction.FORWARD); // positive power must turn counterclockwise
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public double angleDegrees() {
        return motor.getCurrentPosition() / TICKS_PER_REV * 360.0 / GEAR_RATIO;
    }

    public double distanceInches() {
        return distanceIn;
    }

    public void update(Pose robot, boolean red, boolean audienceUp,
                       LLResult camera, double stick) {
        double x = red ? (audienceUp ? RED_AUDIENCE_X : RED_SCORING_X)
                       : (audienceUp ? BLUE_AUDIENCE_X : BLUE_SCORING_X);
        double y = red ? (audienceUp ? RED_AUDIENCE_Y : RED_SCORING_Y)
                       : (audienceUp ? BLUE_AUDIENCE_Y : BLUE_SCORING_Y);

        double dx = x - robot.getX();
        double dy = y - robot.getY();
        distanceIn = Math.hypot(dx, dy); // measured from robot center

        double angle = angleDegrees();

        // Manual override
        if (Math.abs(stick) > 0.1) {
            double power = -stick * MAX_POWER;
            if ((angle >= LIMIT_DEG && power > 0) || (angle <= -LIMIT_DEG && power < 0)) power = 0;
            motor.setPower(power);
            target = angle;
            return;
        }

        updateTrim(red, audienceUp, camera);

        double desired = Math.toDegrees(Math.atan2(dy, dx) - robot.getHeading()) + trim;
        desired = Math.IEEEremainder(desired, 360.0); // wrap to -180..180

        if (Math.abs(desired) <= LIMIT_DEG) {
            target = desired;
        } else {
            // Out of reach: stay at the limit on the side we are already on.
            // This stops it swinging end to end when the hive is directly behind.
            target = Math.copySign(LIMIT_DEG, target);
        }

        double error = target - angle;
        double power = Math.abs(error) < DEADBAND_DEG ? 0.0 : error * KP;
        motor.setPower(Math.max(-MAX_POWER, Math.min(MAX_POWER, power)));
    }

    /** Uses the camera (assumed mounted on the turret) to slowly cancel odometry drift. */
    private void updateTrim(boolean red, boolean audienceUp, LLResult camera) {
        if (camera == null || !camera.isValid() || camera.getStaleness() > 100) return;

        // Tag IDs from the BIOBUZZ Competition Manual
        int first = red ? (audienceUp ? 34 : 30) : (audienceUp ? 38 : 42);

        double sum = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : camera.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= first && id <= first + 3) {
                sum += tag.getTargetXDegrees();
                count++;
            }
        }
        if (count == 0) return;

        // Camera: positive x means the target is to the right (clockwise)
        trim -= TRIM_GAIN * (sum / count);
        trim = Math.max(-MAX_TRIM_DEG, Math.min(MAX_TRIM_DEG, trim));
    }
}
