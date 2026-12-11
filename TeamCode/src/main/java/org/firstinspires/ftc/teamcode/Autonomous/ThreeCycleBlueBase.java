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
    // RPM for volleys 2 and 3: the clearance model's best RPM at each pose and the auto's heading (2026-12-06, ball
    // speed 1.150, lip raised 3.5 in; at 1.115 it was 189.1 / 190.2). Model range ~182-189 / 183-192
    // 197 / 201 shot just over every time
    protected static final double SHOT_2_RPM = 185.6;
    protected static final double SHOT_3_RPM = 187.2;
    // 1.5 in off the wall, the flower pickup ran into it
    // 2026-12-08: was (92.4599, 15.7556). Pushed the wall until the 2 s timeout in every 12-05 to 12-07 run,
    // stopped at (93.4-93.7, 16.9-17.1). Now where it stopped, 0.2 in back off the wall
    protected static final Pose SHOOT_POSE_2 = new Pose(93.5, 17.2, Math.toRadians(-80 + SHOT_2_3_AIM_LEFT_DEG));
    protected static final Pose SHOOT_2_CONTROL = new Pose(114.5783, 49.385);
    protected static final Pose SHOOT_2_CONTROL_2 = new Pose(114.5783, 49.385);
    protected static final Pose PARK_CONTROL = new Pose(106.5421, 63.8548);

    // Extra flower on the park wall, set by hand so the 3.5 in shoot 2 shift doesn't push the pickup into the wall
    // 2026-12-08: was (131.0599, 98.3556). Stopped against the wall at (125.3-126.3, 97.3-98.1) and timed out (2 s)
    // in all 3 12-05 / 12-07 runs. Now where it stops, no farther out, so it still touches the flower
    // 2026-12-10: x 125.8 -> 1 in closer to the wall (driver's request). A stall at the wall now counts as there
    protected static final Pose EXTRA_INTAKE_END_POSE = new Pose(126.8, 97.6, Math.toRadians(10));
    // Was (128.6621, 96.5547), the robot turned into the flower that close to the wall
    protected static final Pose EXTRA_APPROACH_POSE = behind(EXTRA_INTAKE_END_POSE, EXTRA_APPROACH_DISTANCE);
    protected static final Pose EXTRA_PARK_CONTROL = new Pose(119.4599, 73.3556);
    // Shoot pose 2 to the extra flower bends out toward the park wall, a straight line comes too close to the HIVE
    protected static final Pose EXTRA_APPROACH_CONTROL = new Pose(124, 32);

    // First shoot pose to pre-shoot pose 2 when the first shoot CELL tipped, around the HIVE on the park wall side.
    // Robot center stays about 19 in out from the side of our CELL
    protected static final Pose TIPPED_CONTROL_1 = new Pose(132, 110);
    protected static final Pose TIPPED_CONTROL_2 = new Pose(132, 34);

    // Park from the first shoot pose (GardenCycle), robot edge about 13 in from the HIVE's park wall side
    protected static final Pose SHOOT1_PARK_CONTROL_1 = new Pose(118, 124);
    protected static final Pose SHOOT1_PARK_CONTROL_2 = new Pose(124, 92);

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
    @Override protected Pose getShoot1ParkControl1() { return SHOOT1_PARK_CONTROL_1; }
    @Override protected Pose getShoot1ParkControl2() { return SHOOT1_PARK_CONTROL_2; }
    @Override protected Pose getExtraApproachControl() { return EXTRA_APPROACH_CONTROL; }
    @Override protected boolean isRed() { return false; }
}
