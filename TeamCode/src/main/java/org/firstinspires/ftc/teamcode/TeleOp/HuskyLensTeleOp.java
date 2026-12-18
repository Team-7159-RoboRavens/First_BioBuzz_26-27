package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "HuskyLens Multi-Color Tuner", group = "Tuning")
public class HuskyLensTeleOp extends LinearOpMode {

    private HuskyLens huskyLens;
    private ElapsedTime timer;

    public double expectedSide(double y) {
        return 0.5*y+0.1;
    }

    @Override
    public void runOpMode() {
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        timer = new ElapsedTime();

        double a;
        double b;



        while (opModeIsActive()) {
            HuskyLens.Block[] blocks = huskyLens.blocks();


            // Keep track of how many of your 3 colors are visible
            int ID1 = 0;
            int ID2  = 0;
            int ID3 = 0;

            for (HuskyLens.Block block : blocks) {
                double sideLength = expectedSide(block.y);
                double bottomLength = expectedSide(block.y);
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
                    //calculate ID3
                    if (sideLength >= 0.2) {
                        a = Math.ceil(sideLength);
                        b = Math.ceil(bottomLength);
                        ID3 += Math.max((int) a, (int) b);
                    }
                    else {
                        ID3++;
                    }
                    telemetry.addLine("[ID 3] Block #" + ID3);
                    telemetry.addData("   Size", "W: %d | H: %d | pos: (%d, %d)", block.width, block.height, block.x, block.y);
                    telemetry.addData("   AREA", ballArea);

                }

                // Summary data at the bottom of the screen
                telemetry.addLine("\n=== DETECTION SUMMARY ===");
                telemetry.addData("Total tags on Screen", blocks.length);
                telemetry.addData("ID 1 Seen--Red", ID1);
                telemetry.addData("ID 2 Seen--Blue", ID2);
                telemetry.addData("ID 3 Seen--Yellow", ID3);
                sleep(10);
                timer.reset();
                telemetry.update();
            }
        }
    }
}
