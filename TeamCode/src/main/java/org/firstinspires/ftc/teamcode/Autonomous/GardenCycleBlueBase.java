package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;

// Preload and garden pickup like the three cycle, then back to the first shoot pose and shoot once our CELL there
// is up, pick up the extra flower on the park wall, shoot again from the same spot, then park. Poses are in ThreeCycleBlueBase
public abstract class GardenCycleBlueBase extends ThreeCycleBlueBase {
    // Parks at 25.6 s instead of the three cycle deadline
    protected static final double GARDEN_PARK_DEADLINE = 25.6;
    // Lowers the flower this long into the drive to the extra flower, off the wall by then
    protected static final double EXTRA_LOWER_DELAY = 0.5;
    // Extra time at the garden flower, the wait that used to be before volley 2
    protected static final double GARDEN_EXTRA_WAIT = 0.8;
    // Back from the extra flower, waits at least this long before volley 3
    protected static final double RETURN_SETTLE_TIME = 1.0;
    // Stays at the extra flower only this long after the shake
    protected static final double EXTRA_AFTER_SHAKE_TIME = 0.3;

    // Always back to the first shoot pose, the volley there waits for our CELL to be up
    @Override
    protected PathState afterGardenIntake() {
        if (hive != null) {
            hive.check();
        }
        return PathState.RETURN_TO_SHOOT1;
    }
 
    // Its return volley waits for the CELL to be up instead of going around
    @Override protected boolean goAroundIfTipped() { return false; }
    // Back at the first shoot pose without seeing the HIVE, its CELL counts as down
    @Override protected boolean assumeDownIfUnseen() { return true; }
    @Override protected PathState afterExtraPickup() { return PathState.RETURN_TO_SHOOT1; }
    @Override protected double parkDeadlineFrom(Pose from, Pose start) { return GARDEN_PARK_DEADLINE; }
    @Override protected double getExtraLowerDelay() { return EXTRA_LOWER_DELAY; }
    @Override protected double getExtraAfterShakeTime() { return EXTRA_AFTER_SHAKE_TIME; }
    @Override protected double getReturnSettleTime() { return isSecondVolley() ? 0 : RETURN_SETTLE_TIME; }
    @Override protected double getGardenIntakeTime() { return INTAKE1_TIME + GARDEN_EXTRA_WAIT; }
    @Override protected boolean stopIntakeAtReturn() { return true; }
}
