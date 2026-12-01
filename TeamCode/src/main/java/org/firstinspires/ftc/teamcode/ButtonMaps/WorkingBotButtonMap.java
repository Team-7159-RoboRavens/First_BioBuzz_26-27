package org.firstinspires.ftc.teamcode.ButtonMaps;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Autonomous.SimpleParkBase;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Limelight.Limelight;
import org.firstinspires.ftc.teamcode.Limelight.LimelightBlue;
import org.firstinspires.ftc.teamcode.Limelight.calculatePosition;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;
import org.firstinspires.ftc.teamcode.Localization.SlipDetector;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.BallCounter;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;
import org.firstinspires.ftc.teamcode.Shooter.ShotCounter;
import org.firstinspires.ftc.teamcode.TeleOp.TeleOpData;

import java.util.Locale;

// Gamepad 1: drive, hold RT to aim at our HIVE, hold LT to strafe along the shooting line while aiming,
//            B = turn the strafe around, A = turn the intake to face the nearest flower, hold left bumper = wiggle side to side to free a stuck
//            flower, hold right bumper = shoot, back = relocalize from the Limelight
// Gamepad 2: triggers intake, bumpers transfer, x flower, back = make the current facing forward,
//            dpad up fixed RPM / down automatic RPM, ball count: dpad right +1, dpad left -1, B = 4, A = 0
public class WorkingBotButtonMap extends PinpointBM {
    // ---------------- Tuning: turning to aim ----------------
    // Turn power per radian of aim error. Higher = snappier aim, too high wobbles around the target
    public static double ROTATE_KP = 1.2;
    // Turn power per rad/s the robot turns slower than the aim heading moves, slows the turn before it gets there so
    // it doesn't swing past. Raise it if the aim still overshoots, then raise ROTATE_KP for a faster aim. 0 turns it off
    public static double ROTATE_KD = 0.1;
    // Turn power per rad/s the aim heading moves while driving, so the aim keeps up instead of trailing behind.
    // Raise it if "aim err" stays on one side while strafing, lower it if the robot turns ahead of the aim. 0 turns it off
    public static double ROTATE_KF = 0.15;
    public static double ROTATE_MAX_POWER = 0.7;
    // Smallest turn power used outside the tolerance, so it doesn't stall just short of the target
    public static double ROTATE_MIN_POWER = 0.06;
    public static double ROTATE_TOLERANCE_DEG = 1;

    // ---------------- Tuning: shooting (g1 right bumper) ----------------
    // Transfer and intake power while g1 right bumper is held (same direction as g2 right bumper / right trigger)
    public static double SHOOT_TRANSFER_POWER = 0.7;
    public static double SHOOT_INTAKE_POWER = 0.6;

    // ---------------- Tuning: strafing (LT) ----------------
    // The strafe line runs along x, this many inches from the field center (along y) on the robot's side, measured
    // to the robot's center. Bigger = strafes further from the HIVE. Auto shot 1 is at about 52
    public static double STRAFE_LINE_DISTANCE = 48;
    // How far the robot strafes to the left and to the right of our HIVE, as seen from the shooter looking at it, inches
    public static double STRAFE_LEFT = 32;
    public static double STRAFE_RIGHT = 32;
    // Power along the line while strafing. Faster makes the moving shot math matter more
    public static double STRAFE_POWER = 0.8;
    // Getting onto the line: power per inch away, the most power used, and how close counts as on the line
    public static double APPROACH_KP = 0.08;
    public static double APPROACH_MAX_POWER = 1.0;
    public static double APPROACH_TOLERANCE = 2;
    // Power per inch off the line while strafing, keeps it on the line
    public static double LINE_KP = 0.05;
    // Turns around this many inches before the end of the line (the robot slides a little while reversing)
    public static double END_TOLERANCE = 1.5;
    // When holding one spot on the line (tests), stops pushing this close to it, inches
    public static double HOLD_TOLERANCE = 0.3;

    // ---------------- Tuning: wiggle (left bumper) ----------------
    // Goes this far right first, then twice this far left, then twice this far right, and so on (inches)
    public static double WIGGLE_DISTANCE = 1.5;
    // Power per inch from the wiggle target, the most and least power used. Raise the max for a harder shake
    public static double WIGGLE_KP = 0.25;
    public static double WIGGLE_MAX_POWER = 0.6;
    public static double WIGGLE_MIN_POWER = 0.15;
    // Turns around this close to the target, inches
    public static double WIGGLE_TOLERANCE = 0.3;
    // Turns around after this many seconds even if it didn't get there (stuck on the flower)
    public static double WIGGLE_LEG_TIMEOUT = 0.5;

    // ---------------- Tuning: shooter ----------------
    // Runs the clearance model only while RT / LT is held. It was 9 ms of a 36 ms loop (p90 24 ms, teleop
    // 2026-11-30) every loop. Otherwise the RPM comes from ShotCalculator's model RPM table. False = every loop
    public static boolean MODEL_ONLY_WHILE_AIMING = true;
    // While aiming, the model runs every this many loops. 1 = every loop
    // Replay (2026-11-30) with 2: on the loops in between, the ball's smallest gap to the opening's edge shrank 0.08 in
    // (median), 0.41 (p90), 1.09 at worst (fast strafing and turning). Kept at 1: the aim matters more than the time
    public static int MODEL_EVERY_LOOPS = 1;
    // False = only the lines a driver needs (shot, modes, balls), set by the match teleops
    public boolean debugTelemetry = true;
    private int modelLoop = 0;
    // RPM used with dpad up (the old fixed value), and when the automatic RPM can't be worked out
    public static double FIXED_RPM = 192;

    // ---------------- Tuning: Limelight ----------------
    // Most Limelight position solves per second, more just adds loop time
    public static double LIMELIGHT_SOLVES_PER_SECOND = 15;
    // Limelight position uses the odometry heading instead of the tags' own (much steadier). false = old tag only solve
    public static boolean USE_ODOMETRY_HEADING = true;
    // While the drive wheels and pods disagree (hit, pushed, pod skipping), the position gets this much less certain
    // per second (square inches), so the Limelight pulls it back quickly. 0 turns it off
    public static double SLIP_VARIANCE_PER_SECOND = 20;
    // Skips Limelight frames while the robot is tilted more than this from how it sat at init (a tilted camera puts
    // the position off). The Control Hub IMU is only read when a Limelight frame is used. false = no IMU reads
    public static boolean USE_TILT_CHECK = true;
    public static double TILT_LIMIT_DEG = 2;
    // While tilted (a pod may be off the ground) the position gets this much less certain per second, square inches
    public static double TILT_VARIANCE_PER_SECOND = 20;
    // Limelight poses averaged together for a g1 back relocalize
    public static int RELOCALIZE_SAMPLES = 5;
    // Also take the heading from the Limelight on relocalize (false keeps the Pinpoint heading)
    public static boolean RELOCALIZE_HEADING = true;

    // ---------------- Tuning: speed estimate ----------------
    // Smoothing time for the speed / acceleration, seconds. Same at any loop time (0 = no smoothing, higher = smoother but slower)
    // The old per loop values 0.5 / 0.2 were about these at 20 ms loops
    public static double VELOCITY_SMOOTHING_TIME = 0.03;
    public static double ACCELERATION_SMOOTHING_TIME = 0.09;

    // ---------------- Tuning: ball count ----------------
    // Count balls leaving from flywheel dips while the transfer feeds (ShotCounter has the thresholds)
    public static boolean COUNT_SHOTS = true;

    private static final double TRIGGER_PRESSED = 0.3;
    private static final double MM_PER_INCH = 25.4;

    private final Robot robot;
    private final Telemetry telemetry;
    private final boolean red;
    private final Limelight limelight;
    // getPosition() uses every HIVE tag, so the Blue class works for both alliances
    private final LimelightBlue limelightPosition;
    private final SlipDetector slipDetector = new SlipDetector();
    private final DcMotorEx[] driveMotors;
    private final double[] wheelVelocities = new double[4];
    // Control Hub IMU, null if not found. Pitch and roll at the first read are the level values
    private final IMU imu;
    private boolean haveLevel = false;
    private double levelPitchDeg, levelRollDeg;
    private double tiltDeg = 0;
    private boolean tilted = false;
    private final KalmanPositionFilter positionFilter;
    private long previousUpdateNanos = System.nanoTime();
    private long lastSolveNanos = 0;
    // Loop time for telemetry: this loop, a smoothed average and the slowest in the last second, seconds
    private double loopSeconds = 0, averageLoopSeconds = 0, maxLoopSeconds = 0, shownMaxLoopSeconds = 0;
    private long maxLoopWindowStartNanos = System.nanoTime();
    private boolean firstLoop = true;

    // Last finite Pinpoint reading (mm, mm, radians, mm/s)
    private double pinpointX = 0;
    private double pinpointY = 0;
    private double pinpointHeading = 0;
    private double pinpointVelX = 0;
    private double pinpointVelY = 0;
    private double pinpointTurnRate = 0;
    private boolean havePinpointReading = false;
    private double startPinpointHeading = 0;

    // Driving forward is away from our park wall, unless g2 back set a custom one (stored as a raw Pinpoint heading
    // so Limelight corrections don't turn it)
    private boolean customForward = false;
    private double customForwardPinpointHeading = 0;

    // g1 back relocalize: Limelight minus estimate offsets collected so far
    private boolean relocalizing = false;
    private int relocalizeCount = 0;
    private double relocalizeSumX, relocalizeSumY, relocalizeSumCos, relocalizeSumSin;

    // Smoothed field velocity (in/s) and acceleration (in/s^2)
    private double velX, velY, accelX, accelY;
    // Smoothed turn rate, rad/s counterclockwise
    private double turnRate;

    // A: field heading the intake is turning to
    private boolean flowerTurning = false;
    private double flowerTargetHeading = 0;

    // Left bumper wiggle: where it started, the robot's right at the start, and which side it is heading to
    private boolean wiggling = false;
    private double wiggleStartX, wiggleStartY, wiggleRightX, wiggleRightY;
    private int wiggleSide = 1;
    private long wiggleLegStartNanos = 0;

    private enum StrafeStage { APPROACH, STRAFE }
    private StrafeStage strafeStage = StrafeStage.APPROACH;
    // +1 strafing toward +x, -1 toward -x
    private int strafeDirection = 1;

    // Shooter modes, kept until the other button is pressed
    private boolean automaticRPM = true;

    // Balls in the robot, see BallCounter
    private final BallCounter ballCounter;
    private final ShotCounter shotCounter;
    private int lastShots = 0;

    // Results of this loop's getPowers(), used by getState()
    private ShotCalculator.Shot shot = null;
    private KalmanPositionFilter.FieldPosition lastPosition = null;
    private boolean limelightSolved = false;
    private Pose lastLimelightPose = null;
    private double lastHeadingError = 0;

    // Reused every loop so getPowers() / getState() don't make new objects
    private final MotorPowers drivePowers = new MotorPowers();
    private final double[] state = new double[4];
    // Field (x, y) power set by the wiggle / strafe
    private double fieldPowerX, fieldPowerY;

    public WorkingBotButtonMap(OpMode op, Robot r, boolean red) {
        super(op, r);
        robot = r;
        telemetry = op.telemetry;
        this.red = red;
        Limelight ll = null;
        try {
            ll = new Limelight(r);
            ll.useAprilTagPipeline();
        } catch (Exception e) {
            // No Limelight plugged in or configured, teleop still drives on the Pinpoint alone
            telemetry.addLine("Limelight not found, running without it");
        }
        limelight = ll;
        ballCounter = new BallCounter(g1, g2);
        shotCounter = new ShotCounter(r.shootMotor);
        limelightPosition = new LimelightBlue(limelight, telemetry);
        // Starts from where the auto ended. Without an auto, from the corner by our park spot (SimpleParkBase start)
        Pose autoEndPose = TeleOpData.autoEndPose;
        Pose startPose = autoEndPose != null ? autoEndPose : (red ? SimpleParkBase.RED_START : SimpleParkBase.BLUE_START);
        positionFilter = new KalmanPositionFilter(startPose);
        // The model's RPM by distance, for when not aiming and as the model's starting guess. Made on the PC
        // (tools/gen_model_table.ps1). If the settings changed since, it's built here on its own thread (a few seconds,
        // the tested table is used until then)
        if (ShotCalculator.USE_CLEARANCE_MODEL) {
            ShotCalculator.loadOrBuildModelTable();
            if (ShotCalculator.isSavedTableStale()) {
                telemetry.addLine("RPM table out of date, building it now. Run tools/gen_model_table.ps1 and upload");
            }
        }
        DcMotorEx[] motors = r.getDriveMotors();
        boolean allMotors = true;
        for (DcMotorEx m : motors) {
            allMotors &= m != null;
        }
        driveMotors = allMotors ? motors : null;
        IMU hubImu = USE_TILT_CHECK ? op.hardwareMap.tryGet(IMU.class, "imu") : null;
        if (hubImu != null) {
            // Hub stands on the right side at the back, USB ports up, motor ports toward the center. Only the size
            // of the tilt is used, so it works the same if the logo really faces forward
            hubImu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        } else if (USE_TILT_CHECK) {
            telemetry.addLine("Control Hub IMU not found, no tilt check");
        }
        imu = hubImu;
        // Level is how the robot sits at init (the floor and hub mount are never quite flat)
        updateTilt();
        telemetry.addData("Start pose", String.format(Locale.US, "%s (%.1f, %.1f, %.0f deg)",
                autoEndPose != null ? "from auto" : "park corner", startPose.x(), startPose.y(),
                Math.toDegrees(startPose.heading())));
        // Used once, a later teleop run starts somewhere else
        TeleOpData.autoEndPose = null;
    }

    @Override
    public MotorPowers getPowers() {
        long startNanos = System.nanoTime();
        robot.pinpointUpdate();
        readPinpoint();
        long pinpointNanos = System.nanoTime();
        KalmanPositionFilter.FieldPosition position = updatePosition();
        long positionNanos = System.nanoTime();
        maxPinpointMs = Math.max(maxPinpointMs, (pinpointNanos - startNanos) / 1e6);
        maxPositionMs = Math.max(maxPositionMs, (positionNanos - pinpointNanos) / 1e6);
        boolean fieldPoseKnown = positionFilter.hasFieldPose();

        if (g2.backWasPressed()) {
            customForward = true;
            customForwardPinpointHeading = pinpointHeading;
        }
        if (g1.backWasPressed() && limelight != null) {
            relocalizing = true;
            relocalizeCount = 0;
            relocalizeSumX = relocalizeSumY = relocalizeSumCos = relocalizeSumSin = 0;
        }

        double forward = getDpadForward(g1.dpad_up, g1.dpad_down);
        double right = getDpadRight(g1.dpad_left, g1.dpad_right);
        getMovement(g1.left_stick_x, g1.left_stick_y, stickMovement);
        forward += stickMovement[0];
        right += stickMovement[1];
        // Only the right stick turns, the bumpers don't
        double driverRotate = getRotation(g1.right_stick_x);
        boolean driverTranslating = forward != 0 || right != 0;
        boolean driverRotating = driverRotate != 0;

        boolean strafeHeld = isStrafeHeld();
        boolean aimHeld = g1.right_trigger > TRIGGER_PRESSED;
        boolean aiming = (strafeHeld || aimHeld) && fieldPoseKnown;
        lastAiming = aiming;
        if (!strafeHeld || driverTranslating) {
            // Getting back onto the line first once the trigger is held again or the driver lets go
            strafeStage = StrafeStage.APPROACH;
        }
        // B turns the strafe around. Read every loop so an old press doesn't count later
        if (g1.bWasPressed() && strafeStage == StrafeStage.STRAFE) {
            strafeDirection = -strafeDirection;
        }

        long aimStartNanos = System.nanoTime();
        // The clearance model only while aiming: otherwise the heading isn't used, and the model RPM table (built at
        // init) gives the RPM, also for shooting without aiming
        boolean wantModel = ShotCalculator.USE_CLEARANCE_MODEL && (aiming || !MODEL_ONLY_WHILE_AIMING);
        // Every MODEL_EVERY_LOOPS loops, the loops in between reuse its last correction on this loop's plain aim
        boolean useModel = wantModel && (modelLoop++ % Math.max(1, MODEL_EVERY_LOOPS) == 0);
        shot = fieldPoseKnown ? ShotCalculator.solve(position.xInches, position.yInches, position.headingRadians,
                velX, velY, accelX, accelY, turnRate, red, useModel, wantModel && !useModel) : null;
        if (!wantModel) {
            // Run it on the first loop of the next aim
            modelLoop = 0;
        }
        maxAimMs = Math.max(maxAimMs, (System.nanoTime() - aimStartNanos) / 1e6);
        boolean shotValid = shot != null && shot.valid;
        double headingError = shotValid
                ? Math.IEEEremainder(shot.heading - position.headingRadians, 2 * Math.PI) : 0;
        lastPosition = position;
        lastHeadingError = headingError;

        if (g1.aWasPressed() && fieldPoseKnown) {
            flowerTurning = true;
            flowerTargetHeading = getNearestFlowerHeading(position.xInches - 72, position.yInches - 72);
        }
        if (driverRotating) {
            flowerTurning = false;
        }

        // Rotation: the driver always wins, then the A turn, otherwise aim while a trigger is held
        double rotate = driverRotate;
        if (flowerTurning) {
            double flowerError = Math.IEEEremainder(flowerTargetHeading - position.headingRadians, 2 * Math.PI);
            rotate = getAimRotationPower(flowerError, 0);
            if (rotate == 0) {
                flowerTurning = false;
            }
        } else if (!driverRotating && aiming && shotValid) {
            rotate = getAimRotationPower(headingError, shot.headingRate);
        }

        if (debugTelemetry) {
            telemetry.addData("Field pose", "known(%b) x(%.1f) y(%.1f) heading(%.1f deg)", fieldPoseKnown,
                    position.xInches, position.yInches, Math.toDegrees(position.headingRadians));
        }
        if (shotValid) {
            telemetry.addData("Shot", "dist %.1f in, rpm %.0f, aim err %.1f deg",
                    shot.distance, shot.rpm, Math.toDegrees(headingError));
            if (debugTelemetry) {
                telemetry.addData("Moving shot", "opening %.1f in, air %.2f s, aim turns %.0f deg/s, robot %.0f deg/s",
                        shot.openingDistance, shot.flightTime, Math.toDegrees(shot.headingRate), Math.toDegrees(turnRate));
            }
            if (debugTelemetry && ShotCalculator.USE_CLEARANCE_MODEL) {
                String table = ShotCalculator.isModelTableBuilding() ? "building (out of date, run the table script)"
                        : ShotCalculator.isTableFromFile() ? "from PC"
                        : ShotCalculator.isModelTableBuilt() ? "built here (out of date, run the table script)" : "none";
                String mode = shot.fromModel ? "aiming" : useModel ? "no shot, table" : "not aiming, table";
                telemetry.addData("Clearance model", "%s, gap %.1f in, RPM table %s", mode, shot.clearance, table);
            }
        } else {
            telemetry.addData("Shot", "none");
        }
        telemetry.addData("Modes", "rpm %s%s", getRPMModeName(),
                relocalizing ? ", RELOCALIZING" : "");
        if (debugTelemetry) {
            telemetry.addData("Position", "sd %.2f in, wheels vs pods %.1f in/s%s", positionFilter.getPositionSigma(),
                    slipDetector.getDifference(), slipDetector.isSlipping() ? ", SLIPPING" : "");
            if (imu != null) {
                telemetry.addData("Tilt", "%.1f deg%s", tiltDeg, tilted ? ", TILTED (Limelight skipped)" : "");
            }
            telemetry.addData("Loop", "%.1f ms, avg %.1f ms, max %.1f ms",
                    loopSeconds * 1000, averageLoopSeconds * 1000, shownMaxLoopSeconds * 1000);
        }

        // Translation: the driver always wins, then the wiggle, otherwise strafe while LT is held
        boolean wiggleHeld = g1.left_bumper && !driverTranslating;
        if (!wiggleHeld) {
            wiggling = false;
        }
        boolean useFieldPower = false;
        if (wiggleHeld) {
            setWiggleFieldPower(position);
            useFieldPower = true;
        } else if (strafeHeld && fieldPoseKnown && !driverTranslating) {
            setStrafeFieldPower(position);
            useFieldPower = true;
        }
        if (useFieldPower) {
            double cos = Math.cos(position.headingRadians);
            double sin = Math.sin(position.headingRadians);
            double robotForward = fieldPowerX * cos + fieldPowerY * sin;
            double robotRight = fieldPowerX * sin - fieldPowerY * cos;
            return Mechanumdrive.setMotorPowers(robotForward, robotRight, rotate, drivePowers);
        }
        return Mechanumdrive.fieldOrientedDrive(forward, right, rotate,
                Math.PI / 2 + getDriveHeading(position, fieldPoseKnown), drivePowers);
    }

    // Robot heading measured from the driving forward direction, radians
    private double getDriveHeading(KalmanPositionFilter.FieldPosition position, boolean fieldPoseKnown) {
        if (customForward) {
            return pinpointHeading - customForwardPinpointHeading;
        }
        if (fieldPoseKnown) {
            // Blue parks on the x = 144 wall so forward is -x, red parks on the x = 0 wall so forward is +x
            double forwardHeading = red ? 0 : Math.PI;
            return position.headingRadians - forwardHeading;
        }
        // No field position yet: forward is the way the robot faced when teleop started
        return pinpointHeading - startPinpointHeading;
    }

    // The lines y = x and y = -x split the field into 4 quadrants with one flower each, at the wall on the +x, +y, -x
    // or -y side. Returns the Pedro heading (intake end) that faces that wall
    public static double getNearestFlowerHeading(double x, double y) {
        if (Math.abs(x) > Math.abs(y)) {
            return x > 0 ? 0 : Math.PI;
        }
        return y > 0 ? Math.PI / 2 : -Math.PI / 2;
    }

    // Sets the field (x, y) power for the wiggle: right WIGGLE_DISTANCE from where it started, then back and forth
    // between WIGGLE_DISTANCE left and right of that start. Works without a field position, it only needs to move
    private void setWiggleFieldPower(KalmanPositionFilter.FieldPosition position) {
        long now = System.nanoTime();
        if (!wiggling) {
            wiggling = true;
            wiggleStartX = position.xInches;
            wiggleStartY = position.yInches;
            // Robot right is the heading turned 90 deg clockwise
            wiggleRightX = Math.sin(position.headingRadians);
            wiggleRightY = -Math.cos(position.headingRadians);
            wiggleSide = 1;
            wiggleLegStartNanos = now;
        }
        double along = (position.xInches - wiggleStartX) * wiggleRightX + (position.yInches - wiggleStartY) * wiggleRightY;
        double error = wiggleSide * WIGGLE_DISTANCE - along;
        boolean legTimedOut = (now - wiggleLegStartNanos) / 1_000_000_000.0 > WIGGLE_LEG_TIMEOUT;
        if (Math.abs(error) < WIGGLE_TOLERANCE || legTimedOut) {
            wiggleSide = -wiggleSide;
            wiggleLegStartNanos = now;
            error = wiggleSide * WIGGLE_DISTANCE - along;
        }
        double power = Math.max(WIGGLE_MIN_POWER, Math.min(WIGGLE_MAX_POWER, Math.abs(error) * WIGGLE_KP));
        power = Math.copySign(power, error);
        fieldPowerX = wiggleRightX * power;
        fieldPowerY = wiggleRightY * power;
    }

    // targetRate = how fast the target heading moves, rad/s counterclockwise (0 for a target that stays put)
    private double getAimRotationPower(double error, double targetRate) {
        // Keeps turning with the target, even inside the tolerance
        double feedforward = targetRate * ROTATE_KF;
        if (Math.abs(error) < Math.toRadians(ROTATE_TOLERANCE_DEG)) {
            return -Math.max(-ROTATE_MAX_POWER, Math.min(ROTATE_MAX_POWER, feedforward));
        }
        // Counterclockwise power: toward the target, minus some for how fast it closes in
        double ccw = error * ROTATE_KP + (targetRate - turnRate) * ROTATE_KD;
        if (Math.signum(ccw) == Math.signum(error)) {
            // Still pushing toward the target, keep at least the min power so it doesn't stall
            ccw = Math.signum(error) * Math.max(ROTATE_MIN_POWER, Math.abs(ccw));
        }
        // Pushing the other way means it comes in too fast, that brakes it
        ccw = Math.max(-ROTATE_MAX_POWER, Math.min(ROTATE_MAX_POWER, ccw + feedforward));
        // Headings grow counterclockwise and rotation power is clockwise
        return -ccw;
    }

    // ---------------- Tuning: radial strafe (tests only) ----------------
    // Instead of along the strafe line, back and forth straight toward and away from our CELL, at the HIVE's x.
    // Robot center distance from the CELL at the near and far ends, inches (farther hits the wall), and the power
    public static double RADIAL_NEAR = 26;
    public static double RADIAL_FAR = 48;
    public static double RADIAL_POWER = 0.6;
    // Where it sits for the hold at the end, inches from the CELL
    public static double RADIAL_HOLD = 37;

    // Inches to the nearer end of the strafe (or radial) line, for tests that only feed near or away from the ends.
    // NaN until strafing
    private double lastEndDistance = Double.NaN;
    public double getEndDistance() { return lastEndDistance; }
    public double getAccelX() { return accelX; }
    public double getAccelY() { return accelY; }

    // True = LT drives toward and away from the CELL (RADIAL_ settings) instead of along the strafe line. Tests only
    protected boolean isRadialStrafe() { return false; }

    // Back and forth straight toward and away from our CELL. Same stages as the strafe
    private void setRadialFieldPower(KalmanPositionFilter.FieldPosition position) {
        double hiveX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double side = position.yInches >= 72 ? 1 : -1;
        double cellY = 72 + side * ShotCalculator.CELL_Y_FROM_CENTER;
        double nearY = cellY + side * RADIAL_NEAR;
        double farY = cellY + side * RADIAL_FAR;
        double minY = Math.min(nearY, farY);
        double maxY = Math.max(nearY, farY);
        double holdX = getStrafeHoldX();
        double targetY = !Double.isNaN(holdX) ? cellY + side * RADIAL_HOLD
                : Math.max(minY, Math.min(maxY, position.yInches));
        if (strafeStage == StrafeStage.APPROACH || !Double.isNaN(holdX)) {
            double errorX = hiveX - position.xInches;
            double errorY = targetY - position.yInches;
            double distance = Math.hypot(errorX, errorY);
            double tolerance = Double.isNaN(holdX) ? APPROACH_TOLERANCE : HOLD_TOLERANCE;
            if (distance > tolerance || !Double.isNaN(holdX)) {
                double power = distance < tolerance ? 0 : Math.min(APPROACH_MAX_POWER, distance * APPROACH_KP);
                fieldPowerX = distance > 0 ? errorX / distance * power : 0;
                fieldPowerY = distance > 0 ? errorY / distance * power : 0;
                return;
            }
            strafeStage = StrafeStage.STRAFE;
            strafeDirection = (maxY - position.yInches) > (position.yInches - minY) ? 1 : -1;
        }
        if (strafeDirection > 0 && position.yInches >= maxY - END_TOLERANCE) {
            strafeDirection = -1;
        } else if (strafeDirection < 0 && position.yInches <= minY + END_TOLERANCE) {
            strafeDirection = 1;
        }
        lastEndDistance = Math.min(position.yInches - minY, maxY - position.yInches);
        fieldPowerY = strafeDirection * RADIAL_POWER;
        fieldPowerX = Math.max(-0.5, Math.min(0.5, (hiveX - position.xInches) * LINE_KP));
    }

    // Sets the field (x, y) power: get onto the strafe line as fast as possible, then go back and forth along it
    private void setStrafeFieldPower(KalmanPositionFilter.FieldPosition position) {
        if (isRadialStrafe()) {
            setRadialFieldPower(position);
            return;
        }
        double hiveX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double side = position.yInches >= 72 ? 1 : -1;
        double lineY = 72 + side * STRAFE_LINE_DISTANCE;
        // Looking at the HIVE from the +y side the shooter's right is -x, from the -y side it is +x
        double rightX = hiveX - side * STRAFE_RIGHT;
        double leftX = hiveX + side * STRAFE_LEFT;
        double minX = Math.min(leftX, rightX);
        double maxX = Math.max(leftX, rightX);

        if (strafeStage == StrafeStage.APPROACH) {
            double targetX = Math.max(minX, Math.min(maxX, position.xInches));
            double errorX = targetX - position.xInches;
            double errorY = lineY - position.yInches;
            double distance = Math.hypot(errorX, errorY);
            if (distance > APPROACH_TOLERANCE) {
                double power = Math.min(APPROACH_MAX_POWER, distance * APPROACH_KP);
                fieldPowerX = errorX / distance * power;
                fieldPowerY = errorY / distance * power;
                return;
            }
            strafeStage = StrafeStage.STRAFE;
            // Head for the far end first so the first sweep is a full one
            strafeDirection = (maxX - position.xInches) > (position.xInches - minX) ? 1 : -1;
        }
        double holdX = getStrafeHoldX();
        if (!Double.isNaN(holdX)) {
            // Sit at holdX on the line instead of going back and forth
            double errorX = holdX - position.xInches;
            double errorY = lineY - position.yInches;
            double distance = Math.hypot(errorX, errorY);
            double power = distance < HOLD_TOLERANCE ? 0 : Math.min(APPROACH_MAX_POWER, distance * APPROACH_KP);
            fieldPowerX = distance > 0 ? errorX / distance * power : 0;
            fieldPowerY = distance > 0 ? errorY / distance * power : 0;
            return;
        }
        if (strafeDirection > 0 && position.xInches >= maxX - END_TOLERANCE) {
            strafeDirection = -1;
        } else if (strafeDirection < 0 && position.xInches <= minX + END_TOLERANCE) {
            strafeDirection = 1;
        }
        lastEndDistance = Math.min(position.xInches - minX, maxX - position.xInches);
        fieldPowerX = strafeDirection * STRAFE_POWER;
        fieldPowerY = Math.max(-0.5, Math.min(0.5, (lineY - position.yInches) * LINE_KP));
    }

    // Keeps the last good reading, a NaN from the Pinpoint would throw in the filter and stop the op mode
    private void readPinpoint() {
        double x = robot.getPinpointX();
        double y = robot.getPinpointY();
        double heading = robot.pinpointAngle();
        if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading)) {
            pinpointX = x;
            pinpointY = y;
            pinpointHeading = heading;
            if (!havePinpointReading) {
                havePinpointReading = true;
                startPinpointHeading = heading;
            }
        }
        double vx = robot.getPinpointVelX();
        double vy = robot.getPinpointVelY();
        if (Double.isFinite(vx) && Double.isFinite(vy)) {
            pinpointVelX = vx;
            pinpointVelY = vy;
        }
        double w = robot.getPinpointHeadingVelocity();
        if (Double.isFinite(w)) {
            pinpointTurnRate = w;
        }
    }

    // Compares the drive wheel speeds with the pods, and loosens the estimate while they disagree
    private void updateSlip(double deltaTimeSeconds) {
        if (driveMotors == null || deltaTimeSeconds <= 0) {
            return;
        }
        for (int i = 0; i < 4; i++) {
            wheelVelocities[i] = driveMotors[i].getVelocity();
        }
        // Pinpoint speeds are in its own field frame, turned into the robot frame here
        double cos = Math.cos(pinpointHeading);
        double sin = Math.sin(pinpointHeading);
        double podForward = (cos * pinpointVelX + sin * pinpointVelY) / MM_PER_INCH;
        double podLeft = (-sin * pinpointVelX + cos * pinpointVelY) / MM_PER_INCH;
        if (slipDetector.update(wheelVelocities, podForward, podLeft, deltaTimeSeconds)) {
            positionFilter.addUncertainty(SLIP_VARIANCE_PER_SECOND * deltaTimeSeconds, 0);
        }
    }

    // Reads the Control Hub IMU (slow, so only when a Limelight frame is used) and checks the tilt from level
    private void updateTilt() {
        if (imu == null || !USE_TILT_CHECK) {
            tilted = false;
            return;
        }
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        double pitch = angles.getPitch(AngleUnit.DEGREES);
        double roll = angles.getRoll(AngleUnit.DEGREES);
        if (!Double.isFinite(pitch) || !Double.isFinite(roll)) {
            return;
        }
        if (!haveLevel) {
            levelPitchDeg = pitch;
            levelRollDeg = roll;
            haveLevel = true;
        }
        tiltDeg = Math.hypot(pitch - levelPitchDeg, roll - levelRollDeg);
        tilted = tiltDeg > TILT_LIMIT_DEG;
    }

    // Runs the filter on this loop's Pinpoint reading plus a Limelight pose when there is a new one
    private KalmanPositionFilter.FieldPosition updatePosition() {
        long now = System.nanoTime();
        double deltaTimeSeconds = (now - previousUpdateNanos) / 1_000_000_000.0;
        previousUpdateNanos = now;
        updateLoopTime(deltaTimeSeconds, now);

        Pose limelightPose = null;
        double latency = 0;
        limelightSolved = false;
        double positionVariance = 0;
        double headingVariance = 0;
        if (limelight != null) {
            limelight.update();
            // Only solve new frames, and not more often than LIMELIGHT_SOLVES_PER_SECOND
            boolean solveDue = now - lastSolveNanos >= 1_000_000_000.0 / LIMELIGHT_SOLVES_PER_SECOND;
            if (solveDue && limelight.isNewFrame()) {
                lastSolveNanos = now;
                latency = limelight.getLatencySeconds();
                // The position uses the odometry heading from when the image was taken. Not while relocalizing, which
                // may be fixing a wrong heading
                limelightPosition.knownHeading = USE_ODOMETRY_HEADING && positionFilter.hasFieldPose() && !relocalizing
                        ? positionFilter.headingSecondsAgo(latency) - calculatePosition.PEDRO_HEADING_OFFSET
                        : Double.NaN;
                limelightPose = limelightPosition.getPedroPose();
                limelightSolved = true;
                lastLimelightPose = limelightPose;
                // Frames from far away, from one tag, or taken while moving or turning count for less
                positionVariance = KalmanPositionFilter.limelightPositionVariance(limelightPosition.lastTagDistanceInches,
                        limelightPosition.lastSingleTag, Math.hypot(velX, velY));
                headingVariance = KalmanPositionFilter.limelightHeadingVariance(limelightPosition.lastTagDistanceInches,
                        limelightPosition.lastSingleTag, turnRate);
                if (!limelightPosition.lastHeadingFromTags) {
                    // The heading is just the odometry's own, so it can't correct anything
                    headingVariance = 1e6;
                }
                updateTilt();
                if (tilted) {
                    limelightPose = null;
                }
            }
        }
        long limelightDoneNanos = System.nanoTime();
        maxLimelightMs = Math.max(maxLimelightMs, (limelightDoneNanos - now) / 1e6);
        updateSlip(deltaTimeSeconds);
        long slipDoneNanos = System.nanoTime();
        maxSlipMs = Math.max(maxSlipMs, (slipDoneNanos - limelightDoneNanos) / 1e6);
        if (tilted && deltaTimeSeconds > 0) {
            positionFilter.addUncertainty(TILT_VARIANCE_PER_SECOND * deltaTimeSeconds, 0);
        }

        if (relocalizing && limelightPose != null) {
            addRelocalizeSample(limelightPose);
            // The old estimate is not trusted while relocalizing, the Limelight samples replace it
            limelightPose = null;
        }
        KalmanPositionFilter.FieldPosition position = positionFilter.update(
                pinpointX, pinpointY, pinpointHeading, limelightPose, latency, positionVariance, headingVariance,
                deltaTimeSeconds);
        if (!relocalizing && relocalizeCount > 0) {
            // A relocalize just finished, use the moved estimate this loop
            relocalizeCount = 0;
            position = positionFilter.getPosition();
        }
        updateVelocity(position.headingRadians, deltaTimeSeconds);
        maxFilterMs = Math.max(maxFilterMs, (System.nanoTime() - slipDoneNanos) / 1e6);
        return position;
    }

    // Collects how far the Limelight says the estimate is off, then moves the estimate by the average
    private void addRelocalizeSample(Pose limelightPose) {
        KalmanPositionFilter.FieldPosition estimate = positionFilter.getPosition();
        relocalizeSumX += limelightPose.x() - estimate.xInches;
        relocalizeSumY += limelightPose.y() - estimate.yInches;
        double headingOffset = limelightPose.heading() - estimate.headingRadians;
        relocalizeSumCos += Math.cos(headingOffset);
        relocalizeSumSin += Math.sin(headingOffset);
        relocalizeCount++;
        if (relocalizeCount >= RELOCALIZE_SAMPLES) {
            double headingShift = RELOCALIZE_HEADING ? Math.atan2(relocalizeSumSin, relocalizeSumCos) : 0;
            positionFilter.shiftEstimate(relocalizeSumX / relocalizeCount, relocalizeSumY / relocalizeCount, headingShift);
            relocalizing = false;
        }
    }

    // Pinpoint velocity turned into the field frame and smoothed, plus a smoothed acceleration
    private void updateVelocity(double fieldHeading, double deltaTimeSeconds) {
        double rotation = fieldHeading - pinpointHeading;
        double cos = Math.cos(rotation);
        double sin = Math.sin(rotation);
        double fieldVx = (pinpointVelX * cos - pinpointVelY * sin) / MM_PER_INCH;
        double fieldVy = (pinpointVelX * sin + pinpointVelY * cos) / MM_PER_INCH;
        // Share of the new reading to use, from this loop's real time, so a slow loop weighs in more
        double velocityBlend = getBlend(deltaTimeSeconds, VELOCITY_SMOOTHING_TIME);
        double accelBlend = getBlend(deltaTimeSeconds, ACCELERATION_SMOOTHING_TIME);
        double newVelX = velX + velocityBlend * (fieldVx - velX);
        double newVelY = velY + velocityBlend * (fieldVy - velY);
        if (deltaTimeSeconds > 1e-3) {
            accelX += accelBlend * ((newVelX - velX) / deltaTimeSeconds - accelX);
            accelY += accelBlend * ((newVelY - velY) / deltaTimeSeconds - accelY);
        }
        turnRate += velocityBlend * (pinpointTurnRate - turnRate);
        velX = newVelX;
        velY = newVelY;
    }

    // The first loop's time includes init, so it is skipped
    private void updateLoopTime(double deltaTimeSeconds, long now) {
        if (firstLoop) {
            firstLoop = false;
            maxLoopWindowStartNanos = now;
            return;
        }
        loopSeconds = deltaTimeSeconds;
        averageLoopSeconds = averageLoopSeconds == 0 ? loopSeconds : averageLoopSeconds + 0.05 * (loopSeconds - averageLoopSeconds);
        maxLoopSeconds = Math.max(maxLoopSeconds, loopSeconds);
        if (now - maxLoopWindowStartNanos >= 1_000_000_000L) {
            shownMaxLoopSeconds = maxLoopSeconds;
            maxLoopSeconds = 0;
            maxLoopWindowStartNanos = now;
        }
    }

    // 0 to 1, how much of a new reading to blend in after this much time for this smoothing time
    private static double getBlend(double deltaTimeSeconds, double smoothingTime) {
        if (smoothingTime <= 0) {
            return 1;
        }
        return 1 - Math.exp(-Math.max(0, deltaTimeSeconds) / smoothingTime);
    }

    // This loop's shot, null without a field position
    public ShotCalculator.Shot getShot() {
        return shot;
    }

    // Hold LT to strafe, StrafeShootTest replaces this
    protected boolean isStrafeHeld() {
        return g1.left_trigger > TRIGGER_PRESSED;
    }

    // g1 right bumper shoots, StrafeShootTest replaces this
    // X on the strafe line to sit at instead of strafing back and forth, NaN to strafe (tests override this)
    protected double getStrafeHoldX() { return Double.NaN; }

    protected boolean isShootHeld() {
        return g1.right_bumper;
    }

    // Slowest time in each part of getPowers() since the last call, ms: Pinpoint read, position filter (with the
    // Limelight), shot solve. Fills out and starts over, for the teleop log
    private double maxPinpointMs, maxPositionMs, maxAimMs, maxLimelightMs, maxSlipMs, maxFilterMs;
    // RT or LT held with a known field position, so the robot turns to the shot heading
    private boolean lastAiming = false;
    public boolean isAiming() { return lastAiming; }
    public void takeSectionMaxMs(double[] out) {
        out[0] = maxPinpointMs;
        out[1] = maxPositionMs;
        out[2] = maxAimMs;
        if (out.length >= 6) {
            out[3] = maxLimelightMs;
            out[4] = maxSlipMs;
            out[5] = maxFilterMs;
        }
        maxPinpointMs = maxPositionMs = maxAimMs = maxLimelightMs = maxSlipMs = maxFilterMs = 0;
    }

    // This loop's values, for StrafeShootTest's log
    public KalmanPositionFilter.FieldPosition getLastPosition() { return lastPosition; }
    // True if this loop solved a new Limelight frame, then getLastLimelightPose() is its pose (null if it had none)
    public boolean isLimelightSolved() { return limelightSolved; }
    public Pose getLastLimelightPose() { return lastLimelightPose; }
    public double getLimelightTagDistance() { return limelightPosition != null ? limelightPosition.lastTagDistanceInches : Double.NaN; }
    public boolean isLimelightSingleTag() { return limelightPosition == null || limelightPosition.lastSingleTag; }
    // Last finite Pinpoint reading as given to the filter (mm, mm, radians)
    public double getPinpointXMm() { return pinpointX; }
    public double getPinpointYMm() { return pinpointY; }
    public double getPinpointHeading() { return pinpointHeading; }
    public double getPositionSigma() { return positionFilter.getPositionSigma(); }
    // KalmanPositionFilter.LIMELIGHT_NONE, _USED, _REJECTED or _RESET for this loop's pose
    public int getLimelightResult() { return positionFilter.getLastLimelightResult(); }
    // Shot heading minus robot heading, radians
    public double getHeadingError() { return lastHeadingError; }
    public double getVelX() { return velX; }
    public double getVelY() { return velY; }
    public double getTurnRate() { return turnRate; }
    // True once on the strafe line and going back and forth
    public boolean isStrafing() { return strafeStage == StrafeStage.STRAFE; }
    public int getShotsCounted() { return lastShots; }

    // Shown on the Modes line
    protected String getRPMModeName() {
        return automaticRPM ? "auto" : "fixed";
    }

    // g2 dpad up = fixed RPM, down = automatic RPM. ShootTestButtonMap replaces this
    protected double getShooterRPM() {
        if (g2.dpadUpWasPressed()) {
            automaticRPM = false;
        }
        if (g2.dpadDownWasPressed()) {
            automaticRPM = true;
        }
        boolean shotValid = shot != null && shot.valid;
        return automaticRPM && shotValid ? shot.rpm : FIXED_RPM;
    }

    // ShootTestButtonMap uses g2's dpad left / right for the RPM, so it turns the hand count buttons off
    protected boolean ballCountButtonsEnabled() {
        return true;
    }

    public int getBallCount() {
        return ballCounter.getCount();
    }

    // Counts shots on this loop's readings and updates the count. Balls in only come from g2's buttons
    private void updateBallCount(double targetRPM, double transferPower) {
        double now = System.nanoTime() / 1e9;
        int ballsShot = 0;
        if (COUNT_SHOTS) {
            // Only while the transfer feeds forward, atSpeed false also keeps the next dip from counting
            boolean feeding = transferPower > 0 && !robot.isShooterRamping();
            shotCounter.update(robot.getShootRPM(), targetRPM, now, feeding);
            int shots = shotCounter.getShots();
            ballsShot = shots - lastShots;
            lastShots = shots;
        }
        ballCounter.update(ballsShot, ballCountButtonsEnabled());
        telemetry.addData("Balls", "%d%s", ballCounter.getCount(), ballCounter.isCapRemoved() ? " (no limit)" : "");
    }

    // {shooter RPM, intake power, transfer power, flower (1 = down)}, call after getPowers(), refills the same array
    public double[] getState() {
        double[] vals = state;
        vals[2] = 0;
        vals[3] = 0;
        vals[0] = getShooterRPM();

        // g1 right bumper shoots: transfer plus intake to push the balls through
        boolean shooting = isShootHeld();

        // g2's bumpers win over g1's shoot button
        if (g2.left_bumper) {
            vals[2] = -0.7;
        } else if (g2.right_bumper) {
            vals[2] = 0.7;
        } else if (shooting) {
            vals[2] = SHOOT_TRANSFER_POWER;
        }

        updateBallCount(vals[0], vals[2]);
        vals[1] = getIntakePower();
        if (vals[1] == 0 && shooting) {
            vals[1] = SHOOT_INTAKE_POWER;
        }
        // Hold x to lower the flower
        if (g2.x) {
            vals[3] = 1;
        }
        return vals;
    }
}
