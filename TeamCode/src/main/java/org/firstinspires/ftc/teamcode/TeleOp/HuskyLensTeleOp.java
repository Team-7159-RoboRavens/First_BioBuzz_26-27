package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "HuskyLens Multi-Color Tuner", group = "Tuning")
public class HuskyLensTeleOp extends LinearOpMode {

    private HuskyLens huskyLens;
    private ElapsedTime timer;
    private ElapsedTime oobTimer;

    @Override
    public void runOpMode() {
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        timer = new ElapsedTime();
        oobTimer = new ElapsedTime();

        double bottomRate = 0;

        while (opModeIsActive()) {
            HuskyLens.Block[] blocks = huskyLens.blocks();

            // Keep track of how many of your 3 colors are visible
            int ID1 = 0;
            int ID2  = 0;
            int ID3 = 0;

            double yellowY = 0;
            double dy = 0;

            for (HuskyLens.Block block : blocks) {
                int ballArea = block.width * block.height;

                // Separate the telemetry logic by the specific ID numbers you trained
                if (block.id == 1) {
                    ID1++;
                    telemetry.addLine("[ID 1] Block #" + ID1);
                    telemetry.addData("   Size", "W: %d | H: %d | pos: (%d, %d)", block.width, block.height, block.x, block.y);
                    telemetry.addData("   AREA", ballArea);
                }
                if (block.id == 2) {
                    ID2++;
                    telemetry.addLine("[ID 2] Block #" + ID2);
                    telemetry.addData("   Size", "W: %d | H: %d | pos: (%d, %d)", block.width, block.height, block.x, block.y);
                    telemetry.addData("   AREA", ballArea);
                }
                else if (block.id == 3) {
                    ID3++;
                    telemetry.addLine("[ID 3] Block #" + ID3);
                    telemetry.addData("   Size", "W: %d | H: %d | pos: (%d, %d)", block.width, block.height, block.x, block.y);
                    telemetry.addData("   AREA", ballArea);
                    dy = block.y - yellowY;
                    yellowY = block.y;
                }

                // Summary data at the bottom of the screen
                telemetry.addLine("\n=== DETECTION SUMMARY ===");
                telemetry.addData("Total tags on Screen", blocks.length);
                telemetry.addData("ID 1 Seen--Red", ID1);
                telemetry.addData("ID 2 Seen--Blue", ID2);
                telemetry.addData("ID 3 Seen--Yellow", ID3);
                sleep(10);
                bottomRate = dy / timer.milliseconds();
                timer.reset();
                telemetry.addData("bottonRate", bottomRate);
                telemetry.update();
            }
            /* TODO: Here is the ball counting algorithm as of now:
                * When a yellow ball pops into view, track the speed the lower bound of its bounding box moves down the screen (completed)
                * When it goes out of view, assume the location of the bounding box and find the aspect ratio or area or something of the box
                * This lets you keep track of the number of balls
             */
        }
    }
}
