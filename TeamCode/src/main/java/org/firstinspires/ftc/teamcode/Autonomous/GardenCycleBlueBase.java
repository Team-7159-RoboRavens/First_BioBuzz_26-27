package org.firstinspires.ftc.teamcode.Autonomous;

// Preload and garden pickup like the three cycle, then back to the first shoot pose and shoot once our CELL there
// is up, pick up the extra flower on the park wall, shoot again from the same spot, then park. Poses are in ThreeCycleBlueBase
public abstract class GardenCycleBlueBase extends ThreeCycleBlueBase {
    // Parks at 26 s instead of the three cycle deadline
    protected static final double GARDEN_PARK_DEADLINE = 26.0;
    // Lowers the flower this long into the drive to the extra flower, off the wall by then
    protected static final double EXTRA_LOWER_DELAY = 0.5;

    // Always back to the first shoot pose, the volley there waits for our CELL to be up
    @Override
    protected PathState afterGardenIntake() {
        if (hive != null) {
            hive.check();
        }
        return PathState.RETURN_TO_SHOOT1;
    }
 
    // No wait after a volley for the tip, the CELL is read again before the next volley there
    @Override protected boolean waitForTipAfter(PathState shot) { return false; }
    // Its return volley waits for the CELL to be up instead of going around
    @Override protected boolean goAroundIfTipped() { return false; }
    // Back at the first shoot pose without seeing the HIVE, its CELL counts as down
    @Override protected boolean assumeDownIfUnseen() { return true; }
    @Override protected PathState afterExtraPickup() { return PathState.RETURN_TO_SHOOT1; }
    @Override protected double getParkDeadline() { return GARDEN_PARK_DEADLINE; }
    @Override protected double getExtraLowerDelay() { return EXTRA_LOWER_DELAY; }
}
