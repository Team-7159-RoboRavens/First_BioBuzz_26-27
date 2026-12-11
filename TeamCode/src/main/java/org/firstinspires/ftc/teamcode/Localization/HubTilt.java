package org.firstinspires.ftc.teamcode.Localization;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Acceleration;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

/**
 * Tilt of the robot from how it sat at the first read, from the Control Hub IMU. Works with either config type of the
 * BNO055: "REV internal IMU (BNO055)" (the IMU interface) or the legacy "REV Expansion Hub IMU" (BNO055IMU), which
 * tryGet(IMU.class) can't see. Looks for "imu" first, then any IMU in the config.
 */
public final class HubTilt {
    private final IMU imu;
    private final BNO055IMU legacyImu;
    // What was found, for init notes and PreMatchCheck
    public final String description;

    private boolean haveLevel = false;
    private double levelPitchDeg, levelRollDeg;
    private double levelGx, levelGy, levelGz;

    public HubTilt(HardwareMap hardwareMap) {
        IMU found = hardwareMap.tryGet(IMU.class, "imu");
        BNO055IMU legacy = null;
        String what = found != null ? "\"imu\"" : "";
        if (found == null) {
            legacy = hardwareMap.tryGet(BNO055IMU.class, "imu");
            if (legacy != null) {
                what = "\"imu\" (legacy BNO055 type)";
            }
        }
        if (found == null && legacy == null) {
            List<IMU> imus = hardwareMap.getAll(IMU.class);
            if (!imus.isEmpty()) {
                found = imus.get(0);
                what = "\"" + firstName(hardwareMap, found) + "\" (not named imu)";
            }
        }
        if (found == null && legacy == null) {
            List<BNO055IMU> legacyImus = hardwareMap.getAll(BNO055IMU.class);
            if (!legacyImus.isEmpty()) {
                legacy = legacyImus.get(0);
                what = "\"" + firstName(hardwareMap, legacy) + "\" (legacy BNO055 type, not named imu)";
            }
        }

        if (found != null) {
            // Hub stands on the right side at the back, USB ports up, motor ports toward the center. Only the size
            // of the tilt is used, so it works the same if the logo really faces forward
            found.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        } else if (legacy != null) {
            // Chip axes, not the robot's: tilt comes from the gravity direction, which doesn't care how the hub is mounted
            BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
            parameters.angleUnit = BNO055IMU.AngleUnit.DEGREES;
            legacy.initialize(parameters);
        }
        imu = found;
        legacyImu = legacy;
        description = found != null || legacy != null ? "found " + what : "not in the robot config";
    }

    public boolean isFound() {
        return imu != null || legacyImu != null;
    }

    /** Degrees of tilt from the first good read, NaN if there is no IMU or the read failed */
    public double readTiltDeg() {
        if (imu != null) {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            double pitch = angles.getPitch(AngleUnit.DEGREES);
            double roll = angles.getRoll(AngleUnit.DEGREES);
            if (!Double.isFinite(pitch) || !Double.isFinite(roll)) {
                return Double.NaN;
            }
            if (!haveLevel) {
                levelPitchDeg = pitch;
                levelRollDeg = roll;
                haveLevel = true;
            }
            return Math.hypot(pitch - levelPitchDeg, roll - levelRollDeg);
        }
        if (legacyImu != null) {
            Acceleration g = legacyImu.getGravity();
            double norm = Math.sqrt(g.xAccel * g.xAccel + g.yAccel * g.yAccel + g.zAccel * g.zAccel);
            if (!(norm > 1)) {
                return Double.NaN;
            }
            double gx = g.xAccel / norm, gy = g.yAccel / norm, gz = g.zAccel / norm;
            if (!haveLevel) {
                levelGx = gx;
                levelGy = gy;
                levelGz = gz;
                haveLevel = true;
            }
            // Angle between gravity now and at level
            double dot = Math.max(-1, Math.min(1, gx * levelGx + gy * levelGy + gz * levelGz));
            return Math.toDegrees(Math.acos(dot));
        }
        return Double.NaN;
    }

    private static String firstName(HardwareMap hardwareMap, Object device) {
        for (String name : hardwareMap.getNamesOf((com.qualcomm.robotcore.hardware.HardwareDevice) device)) {
            return name;
        }
        return "?";
    }
}
