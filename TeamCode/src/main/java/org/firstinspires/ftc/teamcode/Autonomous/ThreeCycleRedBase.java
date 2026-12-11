package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;

// Shared poses for every Red auto (three cycle, ExtraLoad, Safe, BackSide, GardenCycle), only the park pose is set per auto
// Blue rotated 180 deg about (72, 72): x = 144 - x, y = 144 - y, heading + 180
public abstract class ThreeCycleRedBase extends ThreeCycleAutoBase {
    protected static final Pose SHOOT_POSE_1 = new Pose(55.2401, 11.6444, Math.toRadians(270));
    protected static final Pose SHOOT_POSE_1_0 = new Pose(55.2401, 14.6444, Math.toRadians(270));
    protected static final Pose SHOOT_POSE_1_1 = new Pose(59.2401, 21.6444, Math.toRadians(180));

    protected static final Pose INTAKE_POSE = new Pose(12.4511, 10.1444, Math.toRadians(180));
    protected static final Pose INTAKE_CONTROL = new Pose(48.2401, 4.3544);
    // Pre-shoot 2 and shoot 2 moved 3.5 in toward the wall to match where the robot actually ends up, then pre-shoot 2 back out 1.5 in
    // Volleys 2 and 3 aim this many degrees to the shooter's left (counterclockwise). 2026-12-04: at 0 they went in on
    // the shooter's right edge every time. Teleop's shot math (with its 2.3 deg trim) aims at 107.6 here and 108.4 at
    // shoot pose 2, 7-8.4 deg left; the model gave ~2 in of room at 0 where the balls touched, about 3 deg more
    protected static final double SHOT_2_3_AIM_LEFT_DEG = 8;
    protected static final Pose PRE_SHOOT_POSE_2 = new Pose(53.341, 124.3466, Math.toRadians(100 + SHOT_2_3_AIM_LEFT_DEG));
    // RPM for volleys 2 and 3: the clearance model's best RPM at each pose and the auto's heading (2026-12-06, ball
    // speed 1.150, lip raised 3.5 in; at 1.115 it was 189.8 / 189.8). Model range ~182-189 / 183-191
    // 195 / 200 shot just over every time
    protected static final double SHOT_2_RPM = 185.8;
    protected static final double SHOT_3_RPM = 186.8;
    // 1.5 in off the wall, the flower pickup ran into it
    // 2026-12-08: was (52.341, 128.1444). Pushed the wall until the 2 s timeout in every 12-05 to 12-07 run,
    // stopped at (52.4-53.1, 127.2-127.4). Now where it stopped, 0.2 in back off the wall
    protected static final Pose SHOOT_POSE_2 = new Pose(52.75, 127.05, Math.toRadians(100 + SHOT_2_3_AIM_LEFT_DEG));
    protected static final Pose SHOOT_2_CONTROL = new Pose(29.4217, 94.615);
    protected static final Pose SHOOT_2_CONTROL_2 = new Pose(29.4217, 94.615);
    protected static final Pose PARK_CONTROL = new Pose(37.4579, 80.1452);

    // Extra flower on the park wall, set by hand so the 3.5 in shoot 2 shift doesn't push the pickup into the wall
    // 2026-12-08: was (13.0401, 46.4453). Stopped against the wall at (16.8-17.5, 46.6-46.8)
    // in both 12-06 / 12-07 runs. Now where it stops, no farther out, so it still touches the flower
    // 2026-12-10: x 17.2 -> 1 in closer to the wall (driver's request). A stall at the wall now counts as there
    protected static final Pose EXTRA_INTAKE_END_POSE = new Pose(16.2, 46.7, Math.toRadians(190));
    // Was (16.8379, 47.4453), the robot turned into the flower that close to the wall
    protected static final Pose EXTRA_APPROACH_POSE = behind(EXTRA_INTAKE_END_POSE, EXTRA_APPROACH_DISTANCE);
    protected static final Pose EXTRA_PARK_CONTROL = new Pose(24.5401, 70.6444);
    // Shoot pose 2 to the extra flower bends out toward the park wall, the straight line ran into the HIVE
    protected static final Pose EXTRA_APPROACH_CONTROL = new Pose(20, 112);

    // First shoot pose to pre-shoot pose 2 when the first shoot CELL tipped, around the HIVE on the park wall side.
    // Robot center stays about 19 in out from the side of our CELL
    protected static final Pose TIPPED_CONTROL_1 = new Pose(12, 34);
    protected static final Pose TIPPED_CONTROL_2 = new Pose(12, 110);

    // Park from the first shoot pose (GardenCycle), robot edge about 13 in from the HIVE's park wall side
    protected static final Pose SHOOT1_PARK_CONTROL_1 = new Pose(26, 20);
    protected static final Pose SHOOT1_PARK_CONTROL_2 = new Pose(20, 52);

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
    @Override protected boolean isRed() { return true; }
}
