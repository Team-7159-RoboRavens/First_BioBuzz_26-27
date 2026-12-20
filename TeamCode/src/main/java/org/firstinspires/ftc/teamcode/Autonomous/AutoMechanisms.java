package org.firstinspires.ftc.teamcode.Autonomous;

import android.util.Log;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.IntakeJamGuard;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Shooter.CustomFlywheel;
import org.firstinspires.ftc.teamcode.Shooter.FlywheelSpinUp;

public class AutoMechanisms {
    public static final String FLYWHEEL_NAME = "shootMotor";
    public static final String INTAKE_MOTOR_NAME = "intakeMotor";
    public static final String SHOOT_FEED_SERVO_NAME = "transferServo";

    // Flywheel encoder ticks per output revolution
    public static final double FLYWHEEL_TICKS_PER_REV = 383.6;
    public static final double FLYWHEEL_P = 12.0;
    public static final double FLYWHEEL_I = 0.5;
    public static final double FLYWHEEL_D = 0.1;
    public static final double FLYWHEEL_F = 14.5;

    // Flywheel RPM from the park drive to the end of every auto
    public static final double PARK_RPM = 192;

    // Full power (the motor isn't reversed in auto, so negative pulls balls in)
    public static final double INTAKE_POWER = -1.0;
    // Intake power whenever the transfer spins, same as teleop
    public static final double INTAKE_WITH_TRANSFER_POWER = -1.0;

    // FIX: Changed from 1.0 to -1.0 to spin the continuous servo in the opposite direction
    public static final double SHOOT_FEED_POWER = 1.0;

    private final DcMotorEx flywheel;
    public final DcMotorEx intakeMotor;
    private final CRServo transferServo;
    // Power ramp then RPM control, so the first shot doesn't overshoot
    private final FlywheelSpinUp flywheelSpinUp;
    // Own feedforward + recovery control, used instead of the spin up when Robot.USE_CUSTOM_FLYWHEEL is on
    private final CustomFlywheel customFlywheel;
    private final boolean useCustom;
    // Reverses the intake for a moment when it stalls
    public final IntakeJamGuard intakeJamGuard;
    // Wanted intake power and the last power sent
    private double intakeCommand = 0;
    private double intakeSent = Double.NaN;
    // A battery dip makes the hub cut the motor and it stays off, so restart it when it draws nothing this long
    public static double INTAKE_DEAD_AMPS = 0.1;
    public static double INTAKE_DEAD_SECONDS = 0.3;
    private final ElapsedTime intakeAliveTimer = new ElapsedTime();

    public Servo flowerServo;

    // Battery is read every VOLTAGE_READ_SECONDS for the flywheel voltage compensation, each read is a hub command
    // 2026-12-09: 0.1 checked in a PC sim, no gain (see TeleOpWorkingBot.VOLTAGE_READ_SECONDS)
    public static double VOLTAGE_READ_SECONDS = 0.5;
    private final VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();

    public AutoMechanisms(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR_NAME);
        transferServo = hardwareMap.get(CRServo.class, SHOOT_FEED_SERVO_NAME);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelSpinUp = new FlywheelSpinUp(flywheel, FLYWHEEL_TICKS_PER_REV,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        flywheelSpinUp.setBatteryVoltage(voltageSensor.getVoltage());
        useCustom = Robot.USE_CUSTOM_FLYWHEEL;
        customFlywheel = new CustomFlywheel(flywheel, FLYWHEEL_TICKS_PER_REV);
        customFlywheel.setBatteryVoltage(voltageSensor.getVoltage());
        intakeJamGuard = new IntakeJamGuard(intakeMotor, -1);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        reset();
    }

    // Last commanded state, so the same hub command isn't sent every loop
    private double flywheelRPM = 0;
    private boolean feederOn = true;
    private boolean transferUsed = false;
    private double flowerPosition = Double.NaN;

    public void spinUpFlywheel(double rpm) {
        setFlywheelRPM(rpm);
    }

    private void setFlywheelRPM(double rpm) {
        flywheelRPM = rpm;
        sendFlywheel();
    }

    private void sendFlywheel() {
        if (useCustom) {
            customFlywheel.update(flywheelRPM);
        } else {
            flywheelSpinUp.setTargetRPM(flywheelRPM);
        }
    }

    // Call every loop, the spin up ramp changes its power as the flywheel speeds up
    public void update() {
        if (voltageTimer.seconds() >= VOLTAGE_READ_SECONDS) {
            voltageTimer.reset();
            double volts = voltageSensor.getVoltage();
            flywheelSpinUp.setBatteryVoltage(volts);
            customFlywheel.setBatteryVoltage(volts);
        }
        sendFlywheel();
        applyIntake();
    }

    private void setIntake(double power) {
        // Off until the transfer has turned on once, in every auto
        intakeCommand = transferUsed ? power : 0;
        applyIntake();
    }

    // Sends the intake power through the jam guard, only when it changed
    private void applyIntake() {
        double power = intakeJamGuard.update(intakeCommand);
        if (power != intakeSent) {
            intakeMotor.setPower(power);
            intakeSent = power;
        }
        restartDeadIntake();
    }

    private void restartDeadIntake() {
        // Only while pulling in, the jam guard reads the current then
        if (!IntakeJamGuard.ENABLED || intakeSent != intakeCommand || intakeCommand >= -IntakeJamGuard.MIN_POWER
                || intakeJamGuard.getCurrent() >= INTAKE_DEAD_AMPS) {
            intakeAliveTimer.reset();
            return;
        }
        if (intakeAliveTimer.seconds() < INTAKE_DEAD_SECONDS) {
            return;
        }
        intakeAliveTimer.reset();
        // 0 first, the SDK skips a power it thinks the motor already has
        intakeMotor.setPower(0);
        intakeMotor.setMotorDisable();
        intakeMotor.setMotorEnable();
        intakeMotor.setPower(intakeSent);
        Log.i("AutoMechanisms", "intake drew no current, restarted it");
    }

    // false = a lower RPM only coasts down. Only the custom flywheel control, the hub PID always can brake
    public void setFlywheelBrake(boolean allow) {
        customFlywheel.getControl().allowBrake = allow;
    }

    public boolean isFlywheelRamping() {
        if (useCustom) {
            return customFlywheel.isSpinningUp();
        }
        return flywheelSpinUp.isRamping();
    }

    public void extendFeeder() {
        transferUsed = true;
        if (!feederOn) {
            transferServo.setPower(SHOOT_FEED_POWER);
            feederOn = true;
        }
    }

    public void startShoot(double rpm) {
        stopIntake();
        spinUpFlywheel(rpm);
    }
    public void shoot() {
        extendFeeder();
        setIntake(INTAKE_WITH_TRANSFER_POWER);
    }

    // Stops only the transfer, the intake keeps running like shoot() (while jiggling)
    public void stopTransferKeepIntake() {
        resetFeeder();
        setIntake(INTAKE_WITH_TRANSFER_POWER);
    }

    // Stops the transfer and intake between balls, the flywheel keeps its RPM
    public void pauseFeed() {
        resetFeeder();
        setIntake(0.0);
    }

    public void intake() {
        resetFeeder();
        stopFlywheel();
        setIntake(INTAKE_POWER);
    }

    // Full intake with the transfer on, picks up a flower while still shooting
    public void intakeAndShoot() {
        extendFeeder();
        setIntake(INTAKE_POWER);
    }

    // Intake without stopping the flywheel, for intaking between two volleys
    public void intakeKeepFlywheel() {
        resetFeeder();
        setIntake(INTAKE_POWER);
    }

    public double getFlywheelRPM() {
        return flywheelSpinUp.getRPM();
    }

    // For the shot counter's current check
    public DcMotorEx getFlywheel() {
        return flywheel;
    }

    // For the drive log
    public double getIntakeSent() { return intakeSent; }
    public boolean isFeederOn() { return feederOn; }
    public double getFlowerPosition() { return flowerPosition; }
    public double getFlywheelTargetRPM() { return flywheelRPM; }

    public void lowerFlower(){
        setFlower(0.90);
    }

    public void raiseFlower(){
        // 1/22 of the way from 0.40 to down
        setFlower(0.40 + (0.90 - 0.40) / 22);
    }

    // Some states call these every loop, only send a new position
    private void setFlower(double position) {
        if (position != flowerPosition) {
            flowerServo.setPosition(position);
            flowerPosition = position;
        }
    }

    public void resetFeeder() {
        if (feederOn) {
            transferServo.setPower(0.0);
            feederOn = false;
        }
    }

    public void stopIntake() {
        setIntake(0.0);
    }

    public void stopFlywheel() {
        setFlywheelRPM(0.0);
    }

    public void reset() {
        stopFlywheel();
        resetFeeder();
        stopIntake();
    }
}
