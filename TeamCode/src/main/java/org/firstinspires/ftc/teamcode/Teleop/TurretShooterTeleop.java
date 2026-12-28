package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "TurretShooterTeleop")
@Config
public class TurretShooterTeleop extends OpMode {

    public static double TURRET_TARGET_VOLTAGE = 11.5; //turret power is scaled to this voltage
    public static double TURRET_POWER = 0.3; //turret max power before voltage scaling
    public static double TURRET_MAX_DEG = 135.0; //turret limit on each side of zero (135 + 135 = 270)
    public static double TURRET_GEAR_RATIO = 2.0; //motor turns per one turret turn (small gear to big gear)
    public static double TICKS_PER_MOTOR_REV = 537.7; //need to fix: placeholder, look up ticks/rev on the motor datasheet
    public static double SHOOTER_VELOCITY = 1760.0; //shooter target speed in ticks per second
    public static double SHOOTER_P = 0.001; //shooter PIDF P, from KnightShiftTeleop, tune later
    public static double SHOOTER_I = 0.0; //shooter PIDF I, from KnightShiftTeleop, tune later
    public static double SHOOTER_D = 0.0; //shooter PIDF D, from KnightShiftTeleop, tune later
    public static double SHOOTER_F = 0.0; //shooter PIDF F, from KnightShiftTeleop, tune later

    private DcMotorEx turret, shooterL, shooterR;
    private VoltageSensor voltageSensor;
    private double voltage = 12.0;

    @Override
    public void init() {
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        shooterL = hardwareMap.get(DcMotorEx.class, "Shooterl");
        shooterR = hardwareMap.get(DcMotorEx.class, "Shooterr");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        turret.setDirection(DcMotor.Direction.FORWARD); //flip to REVERSE if turret moves the wrong way
        shooterL.setDirection(DcMotor.Direction.FORWARD);
        shooterR.setDirection(DcMotor.Direction.REVERSE);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); //turret zero is wherever it sits at init
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); //manual power, voltage scaled below

        shooterL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterL.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        shooterR.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
    }

    @Override
    public void loop() {
        voltage = voltageSensor.getVoltage(); //read battery once per loop

        // Turret: gamepad2 right stick x
        double vComp = (voltage > 1.0) ? TURRET_TARGET_VOLTAGE / voltage : 1.0; //scale factor to target voltage
        double turretPower = -gamepad2.right_stick_x * TURRET_POWER * vComp; //negative so stick right turns turret right
        turretPower = Math.max(-1.0, Math.min(1.0, turretPower)); //clamp to motor range

        double turretDeg = turret.getCurrentPosition() / TICKS_PER_MOTOR_REV * 360.0 / TURRET_GEAR_RATIO; //turret angle from encoder
        if (turretDeg >= TURRET_MAX_DEG && turretPower > 0) turretPower = 0; //stop at positive limit
        if (turretDeg <= -TURRET_MAX_DEG && turretPower < 0) turretPower = 0; //stop at negative limit
        turret.setPower(turretPower);

        // Shooter: hold gamepad2 right trigger to spin up
        if (gamepad2.right_trigger > 0.5) {
            shooterL.setVelocity(SHOOTER_VELOCITY); //SDK velocity control already compensates for voltage
            shooterR.setVelocity(SHOOTER_VELOCITY);
        } else {
            shooterL.setVelocity(0);
            shooterR.setVelocity(0);
        }

        telemetry.addData("Turret deg", "%.1f", turretDeg);
        telemetry.addData("Battery V", "%.2f", voltage);
        telemetry.addData("Shooter L/R vel", "%.0f / %.0f", shooterL.getVelocity(), shooterR.getVelocity());
        telemetry.update();
    }
}
