package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Essentials.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.TeleOpData;

import java.util.ArrayList;
import java.util.List;

import static com.pedropathing.api.Paths.line;

// Drives from the three cycle or BackSide start to the field corner picked at init (g1 / g2 dpad up / down) and pushes
// into it: back on that side's park wall, side on the other wall, same as teleop's start without an auto
public abstract class CornerParkBase extends OpMode {
    public enum Corner {
        RED_PARK("redPark", false, true),
        RED("red", false, false),
        BLUE_PARK("bluePark", true, false),
        BLUE("blue", true, true);

        public final String label;
        // On the x = 144 wall (blue park wall), else x = 0
        final boolean blueSide;
        // On the y = 144 wall, else y = 0
        final boolean top;

        Corner(String label, boolean blueSide, boolean top) {
            this.label = label;
            this.blueSide = blueSide;
            this.top = top;
        }

        // Same corner on the other alliance's side (Red from Blue rotation)
        public Corner mirrored() {
            switch (this) {
                case RED_PARK: return BLUE_PARK;
                case RED: return BLUE;
                case BLUE_PARK: return RED_PARK;
                default: return RED;
            }
        }

        // Back on the park wall, side on the other wall, intake facing away from the park wall
        public Pose pose() {
            Pose blue = new Pose(SimpleParkBase.BLUE_START.x(),
                    top ? 144 - SimpleParkBase.BLUE_START.y() : SimpleParkBase.BLUE_START.y(),
                    Math.toRadians(180));
            return blueSide ? blue : toRed(new Pose(blue.x(), 144 - blue.y(), blue.heading()));
        }

        // dx, dy toward the corner's walls
        public double towardX() { return blueSide ? 1 : -1; }
        public double towardY() { return top ? 1 : -1; }
    }

    // Straight back from the start wall before turning, inches. Turning needs the center 15 in off the wall
    protected static final double BACK_OFF = 9.5;
    // Last waypoint before the corner, this far off both walls
    public static final double STAGE_OFF = 5;
    // Holds a pose this far past both walls so it ends pressed flat into the corner
    public static final double PUSH_IN = 1.5;
    public static final double PUSH_TIME = 1.0;
    protected static final double LEG_TIMEOUT = 5.0;
    // Robot centers on the park wall lanes past the HIVE, x on Blue's side (Red's is 144 - x)
    protected static final double PARK_LANE_X = 122;

    private enum Stage { LEGS, PUSH, DONE }

    private Follower follower;
    private List<LynxModule> hubs;
    private AutoMechanisms mechanisms;
    private final Timer timer = new Timer();
    private Corner corner;
    private List<Pose> legs;
    private int leg;
    private Stage stage;
    private boolean upLast, downLast;

    protected abstract Pose getStartPose();
    protected abstract boolean isRed();
    protected abstract boolean isBackSide();

    // Waypoints between the back off and the corner's stage pose, Blue autos only. Red uses these rotated
    private static Pose[] blueRoute(boolean backSide, Corner c) {
        double redLaneX = 144 - PARK_LANE_X;
        if (!backSide) {
            switch (c) {
                case BLUE: return new Pose[] {};
                // Down the park wall past the HIVE, clear of the extra flower at about (140, 96)
                case BLUE_PARK: return new Pose[] {
                        p(PARK_LANE_X, 112, 180), p(PARK_LANE_X, 32, 180)};
                // Along the y = 144 wall, below Red's flower at about (49, 142)
                case RED_PARK: return new Pose[] {p(40, 122, 0)};
                default: return new Pose[] {
                        p(40, 122, 0), p(redLaneX, 104, 0), p(redLaneX, 32, 0)};
            }
        }
        switch (c) {
            // Along the y = 0 wall, above the volley 3 flower at about (95, 3)
            case BLUE_PARK: return new Pose[] {p(115, 22, 180)};
            case BLUE: return new Pose[] {p(PARK_LANE_X, 32, 180), p(PARK_LANE_X, 112, 180)};
            case RED: return new Pose[] {p(40, 22, 0)};
            default: return new Pose[] {
                    p(40, 22, 0), p(redLaneX, 40, 0), p(redLaneX, 112, 0)};
        }
    }

    private static Pose p(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static Pose toRed(Pose p) {
        return new Pose(144 - p.x(), 144 - p.y(), p.heading() - Math.PI);
    }

    // Back off, route, stage, corner. The push comes after
    private List<Pose> buildLegs(Corner c) {
        List<Pose> out = new ArrayList<>();
        Pose start = getStartPose();
        // Intake points at the start wall, back straight away from it
        out.add(new Pose(start.x() - BACK_OFF * Math.cos(start.heading()),
                start.y() - BACK_OFF * Math.sin(start.heading()), start.heading()));
        for (Pose w : blueRoute(isBackSide(), isRed() ? c.mirrored() : c)) {
            out.add(isRed() ? toRed(w) : w);
        }
        Pose end = c.pose();
        out.add(new Pose(end.x() - c.towardX() * STAGE_OFF, end.y() - c.towardY() * STAGE_OFF, end.heading()));
        out.add(end);
        return out;
    }

    @Override
    public void init() {
        // MANUAL bulk caching, cleared once at the top of every loop
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.createFollower(hardwareMap);
        mechanisms = new AutoMechanisms(hardwareMap);
        follower.setPose(getStartPose());
        AutoEndSave.setUp(this);
        TeleOpData.setAutoAlliance(isRed());
        TeleOpData.setAutoEndPose(getStartPose(), false);
        // Our own park corner unless changed
        corner = isRed() ? Corner.RED_PARK : Corner.BLUE_PARK;
    }

    @Override
    public void init_loop() {
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        Corner[] all = Corner.values();
        if (up && !upLast) {
            corner = all[(corner.ordinal() + all.length - 1) % all.length];
        }
        if (down && !downLast) {
            corner = all[(corner.ordinal() + 1) % all.length];
        }
        upLast = up;
        downLast = down;
        telemetry.addLine("dpad up / down to pick the corner");
        for (Corner c : all) {
            telemetry.addLine((c == corner ? ">> " : "   ") + c.label);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        legs = buildLegs(corner);
        leg = 0;
        stage = Stage.LEGS;
        followLeg(getStartPose());
        mechanisms.spinUpFlywheel(AutoMechanisms.PARK_RPM);
    }

    private void followLeg(Pose from) {
        Pose to = legs.get(leg);
        Pose start = new Pose(follower.pose().x(), follower.pose().y(), from.heading());
        // Last leg into the corner keeps the heading, the others turn evenly
        boolean last = leg == legs.size() - 1;
        follower.follow(last ? line(start, to).constant(to.heading()) : line(start, to).linear(start, to));
        timer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        follower.update();
        mechanisms.update();

        switch (stage) {
            case LEGS:
                if (!follower.isBusy() || timer.seconds() > LEG_TIMEOUT) {
                    leg++;
                    if (leg < legs.size()) {
                        followLeg(legs.get(leg - 1));
                    } else {
                        Pose end = corner.pose();
                        follower.hold(new Pose(end.x() + corner.towardX() * PUSH_IN,
                                end.y() + corner.towardY() * PUSH_IN, end.heading()));
                        timer.reset();
                        stage = Stage.PUSH;
                    }
                }
                break;
            case PUSH:
                if (timer.seconds() > PUSH_TIME) {
                    // Pose stays pure odometry (no Limelight, no snap) to compare against the corner
                    follower.stop();
                    stage = Stage.DONE;
                }
                break;
            default:
                break;
        }

        Pose pose = follower.pose();
        TeleOpData.setAutoEndPose(pose, stage == Stage.DONE, follower.velocity().vx, follower.velocity().vy);
        telemetry.addData("corner", corner.label);
        telemetry.addData("stage", stage + (stage == Stage.LEGS ? " " + (leg + 1) + "/" + legs.size() : ""));
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        // Odometry minus the corner pose, the robot's real pose once flat in the corner
        Pose end = corner.pose();
        telemetry.addData("corner error x / y / heading", "%.2f in / %.2f in / %.1f deg",
                pose.x() - end.x(), pose.y() - end.y(),
                Math.toDegrees(Math.IEEEremainder(pose.heading() - end.heading(), 2 * Math.PI)));
        telemetry.update();
    }

    @Override
    public void stop() {
        // Teleop starts its field position from where the robot stops rolling (stopped before play: nothing ran)
        if (stage != null) {
            AutoEndSave.settleAndSave(follower, hubs, hardwareMap, stage == Stage.DONE);
        }
        mechanisms.reset();
    }
}
