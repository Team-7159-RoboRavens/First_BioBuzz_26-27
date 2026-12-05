package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;

// Shared poses for every Blue auto (three cycle, ExtraLoad, Safe, BackSide, GardenCycle), only the park pose is set per auto
public abstract class ThreeCycleBlueBase extends ThreeCycleAutoBase {
    // Start: intake on the y = 144 wall, park side edge 46.770 in - 46.989 mm from the park wall
    protected static final Pose SHOOT_POSE_1 = new Pose(88.7599, 132.3556, Math.toRadians(90));
    protected static final Pose SHOOT_POSE_1_0 = new Pose(88.7599, 129.3556, Math.toRadians(90));
    protected static final Pose SHOOT_POSE_1_1 = new Pose(84.7599, 122.3556, Math.toRadians(0));

    protected static final Pose INTAKE_POSE = new Pose(132.0489, 133.8556, Math.toRadians(0));
    protected static final Pose INTAKE_CONTROL = new Pose(95.7599, 139.6456);
    // -80 / -90 instead of 280 / 270 so the turn is the short way
    // Pre-shoot 2 and shoot 2 moved 3.5 in toward the wall to match where the robot actually ends up, then pre-shoot 2 back out 1.5 in
    // Volleys 2 and 3 aim this many degrees to the shooter's left (counterclockwise). 2026-12-04: at 0 they went in on
    // the shooter's right edge every time. Teleop's shot math (with its 2.3 deg trim) aims at -73.1 here and -71.6 at
    // shoot pose 2, 7-8.4 deg left; the model gave ~2 in of room at 0 where the balls touched, about 3 deg more
    protected static final double SHOT_2_3_AIM_LEFT_DEG = 8;
    protected static final Pose PRE_SHOOT_POSE_2 = new Pose(90.659, 18.1534, Math.toRadians(-80 + SHOT_2_3_AIM_LEFT_DEG));
    // RPM for volleys 2 and 3: model RPM here + 3.5, the gap between the model (188.5) and the accurate 192 at volley 1.
    // 197 / 201 shot just over every time
    protected static final double SHOT_2_RPM = 191;
    protected static final double SHOT_3_RPM = 192;
    // 1.5 in off the wall, the flower pickup ran into it
    protected static final Pose SHOOT_POSE_2 = new Pose(92.4599, 15.7556, Math.toRadians(-80 + SHOT_2_3_AIM_LEFT_DEG));
    protected static final Pose SHOOT_2_CONTROL = new Pose(114.5783, 49.385);
    protected static final Pose SHOOT_2_CONTROL_2 = new Pose(114.5783, 49.385);
    protected static final Pose PARK_CONTROL = new Pose(106.5421, 63.8548);

    // Extra flower on the park wall, set by hand so the 3.5 in shoot 2 shift doesn't push the pickup into the wall
    protected static final Pose EXTRA_INTAKE_END_POSE = new Pose(131.0599, 98.3556, Math.toRadians(10));
    // Was (128.6621, 96.5547), the robot turned into the flower that close to the wall
    protected static final Pose EXTRA_APPROACH_POSE = behind(EXTRA_INTAKE_END_POSE, EXTRA_APPROACH_DISTANCE);
    protected static final Pose EXTRA_PARK_CONTROL = new Pose(119.4599, 73.3556);

    // First shoot pose to pre-shoot pose 2 when the first shoot CELL tipped, around the HIVE on the park wall side.
    // Robot center stays about 19 in out from the side of our CELL
    protected static final Pose TIPPED_CONTROL_1 = new Pose(132, 110);
    protected static final Pose TIPPED_CONTROL_2 = new Pose(132, 34);

    @Override protected Pose getShootPose1() { return SHOOT_POSE_1; }
    @Override protected Pose getShootPose1_0() { return SHOOT_POSE_1_0; }
    @Override protected Pose getShootPose1_1() { return SHOOT_POSE_1_1; }
    @Override protected Pose getIntakePose() { return INTAKE_POSE; }
    @Override protected Pose getIntakeControl() { return INTAKE_CONTROL; }
    @Override protected Pose getPreShootPose2() { return PRE_SHOOT_POSE_2; }
    @Override protected Pose getShootPose2() { return SHOOT_POSE_2; }
    @Override protected Pose getShoot2Control() { return SHOOT_2_CONTROL; }
    @Override protected Pose getShoot2Control2() { return SHOOT_2_CONTROL_2; }
    @Override protected Pose getParkControl() { return PARK_CONTROL; }
    @Override protected double getShot2RPM() { return SHOT_2_RPM; }
    @Override protected double getShot3RPM() { return SHOT_3_RPM; }
    @Override protected Pose getExtraApproachPose() { return EXTRA_APPROACH_POSE; }
    @Override protected Pose getExtraIntakeEndPose() { return EXTRA_INTAKE_END_POSE; }
    @Override protected Pose getExtraParkControl() { return EXTRA_PARK_CONTROL; }
    @Override protected Pose getTippedControl1() { return TIPPED_CONTROL_1; }
    @Override protected Pose getTippedControl2() { return TIPPED_CONTROL_2; }
    @Override protected boolean isRed() { return false; }
}
