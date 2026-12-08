package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

// Unjams the intake: when its motor current stays high (a stuck ball stalls it), it runs backwards for a moment and
// then goes back to the wanted power. Used by teleop (Robot) and auto (AutoMechanisms). Only watches the intake
// pulling balls in, running it backwards by hand is left alone
public class IntakeJamGuard {
    // ---------------- Tuning ----------------
    public static boolean ENABLED = true;
    // Current that counts as stalled, amps, at JAM_MEASURED_POWER, and how long it has to stay above it, seconds.
    // From BallCountDataTest 2026-11-27 at 0.6 power: stuck balls held 4.5-5 A, above 4.0 A for 0.6-4 s at a time.
    // Normal 1-4 ball feeds peaked at 4.25 A and were never above 4.0 A for more than 0.1 s.
    // A stuck motor's current goes up with its power, so the limit is scaled by power / JAM_MEASURED_POWER
    // (1.0 power = 7.3 A, 0.5 = 3.7 A). Not checked on the robot at 1.0 yet
    // Raised 2026-12-07 (was 4.0 A / 3.0 A / 0.4 s): the intake does more now and was reversing on normal feeds
    public static double JAM_CURRENT_AMPS = 4.4;
    public static double JAM_MEASURED_POWER = 0.6;
    // The scaled limit never goes below this, so normal feeds at low power don't count as stuck
    public static double MIN_JAM_CURRENT_AMPS = 3.5;
    public static double JAM_TIME = 0.7;
    // How long and how hard it runs backwards (was 0.25 s)
    public static double REVERSE_TIME = 0.08;
    public static double REVERSE_POWER = 0.6;
    // Current spike when the motor starts up is ignored for this long, seconds
    public static double START_IGNORE_TIME = 0.3;
    // Each current read is its own hub command (not bulk cached), so it is only read this often, seconds
    public static double CHECK_EVERY = 0.05;
    // Gives up after this many jams in a row (a full robot also stalls the intake), until the intake is turned off
    public static int MAX_REVERSALS = 3;
    // A jam counts as "in a row" if it comes within this many seconds of the last reverse
    public static double REPEAT_WINDOW = 1.5;
    // Powers below this are not watched
    public static double MIN_POWER = 0.2;
    // ----------------------------------------

    private final DcMotorEx motor;
    // Sign of the power that pulls balls in (teleop reverses the motor, auto doesn't)
    private final double inSign;
    private double lastCurrent = 0;
    private int jams = 0;
    private int reversalsInARow = 0;
    private boolean gaveUp = false;
    private double lastPower = 0;
    private double highSince = -1;
    private double reverseUntil = -1;
    private double lastReverseEnd = Double.NEGATIVE_INFINITY;
    private double ignoreUntil = 0;
    private double nextCheck = 0;

    public IntakeJamGuard(DcMotorEx motor, double inSign) {
        this.motor = motor;
        this.inSign = Math.signum(inSign);
    }

    // Call every loop with the wanted intake power, returns the power to send to the motor
    public double update(double power) {
        double now = System.nanoTime() / 1e9;
        if (!ENABLED || power * inSign < MIN_POWER) {
            // Intake off or running backwards: forget everything, the next start gets a fresh set of reversals
            lastPower = 0;
            highSince = -1;
            reverseUntil = -1;
            reversalsInARow = 0;
            gaveUp = false;
            return power;
        }
        double sign = Math.signum(power);
        if (power != lastPower) {
            // Just turned on or changed speed, the current jumps for a moment
            boolean wasOff = lastPower == 0;
            lastPower = power;
            highSince = -1;
            if (wasOff) {
                reverseUntil = -1;
            }
            if (reverseUntil < 0) {
                ignoreUntil = now + START_IGNORE_TIME;
            }
        }
        if (reverseUntil >= 0) {
            if (now < reverseUntil) {
                return -sign * REVERSE_POWER;
            }
            reverseUntil = -1;
            lastReverseEnd = now;
            ignoreUntil = now + START_IGNORE_TIME;
        }
        if (gaveUp) {
            return power;
        }
        if (now >= nextCheck) {
            nextCheck = now + CHECK_EVERY;
            lastCurrent = motor.getCurrent(CurrentUnit.AMPS);
        }
        if (now < ignoreUntil || lastCurrent < getJamCurrent(power)) {
            highSince = -1;
            return power;
        }
        if (highSince < 0) {
            highSince = now;
        }
        if (now - highSince < JAM_TIME) {
            return power;
        }
        // Jammed
        highSince = -1;
        jams++;
        reversalsInARow = now - lastReverseEnd <= REPEAT_WINDOW ? reversalsInARow + 1 : 1;
        if (reversalsInARow > MAX_REVERSALS) {
            gaveUp = true;
            return power;
        }
        reverseUntil = now + REVERSE_TIME;
        return -sign * REVERSE_POWER;
    }

    // Current that counts as stuck at this power, amps
    public static double getJamCurrent(double power) {
        return Math.max(MIN_JAM_CURRENT_AMPS, JAM_CURRENT_AMPS * Math.abs(power) / JAM_MEASURED_POWER);
    }

    // Last current read, amps (only read while the intake runs)
    public double getCurrent() {
        return lastCurrent;
    }

    // Jams cleared since the op mode started
    public int getJams() {
        return jams;
    }

    public boolean isReversing() {
        return reverseUntil >= 0;
    }

    // Stopped reversing because it kept jamming (probably full), until the intake is turned off
    public boolean gaveUp() {
        return gaveUp;
    }
}
