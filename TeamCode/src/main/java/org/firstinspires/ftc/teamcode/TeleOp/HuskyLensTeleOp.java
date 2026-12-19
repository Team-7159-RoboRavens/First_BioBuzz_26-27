package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "HuskyLens Multi-Color Tuner", group = "Tuning")
public class HuskyLensTeleOp extends LinearOpMode {

    private HuskyLens huskylens;
    private ElapsedTime timer;

    public double expectedArea(double y) {
        return 0.2*y+40;
    }

    @Override
    public void runOpMode() {
        huskylens = hardwareMap.get(HuskyLens.class, "huskylens");

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        timer = new ElapsedTime();

        double b;

//        telemetry.addData("Before for loop", );
        while (opModeIsActive()) {
            HuskyLens.Block[] blocks = huskylens.blocks();


            // Keep track of how many of your 3 colors are visible
            int ID1 = 0;
            int ID2  = 0;
            int ID3 = 0;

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
                    //calculate ID3
                    if (ballArea >= 0.2) {
                        b = ballArea/expectedArea(block.y);
                        telemetry.addData("b1",b);
                        b = Math.ceil(b);
                        telemetry.addData("b2",b);
                        ID3 += b;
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
                sleep(1);
                timer.reset();
                telemetry.update();
            }
        }
    }
}
