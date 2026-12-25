package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "HuskyLens Yellow Color Test")
@Disabled
public class HuskyLensColorTest extends LinearOpMode {

    private HuskyLens huskyLens;

    @Override
    public void runOpMode() {
        // Retrieve the HuskyLens from the hardware map (configured as "huskylens" on I2C Port 1)
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");

        // Switch the HuskyLens into Color Recognition mode
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        // Verify communication with the sensor (optional, helpful for debugging)
        if (!huskyLens.knock()) {
            telemetry.addData("Status", "Problem communicating with HuskyLens!");
        } else {
            telemetry.addData("Status", "HuskyLens ready. Press PLAY to start.");
        }
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Request all blocks (detected color regions) currently visible to the HuskyLens
            HuskyLens.Block[] blocks = huskyLens.blocks();

            boolean seesColorId1 = false;
            int id1Count = 0;

            for (HuskyLens.Block block : blocks) {
                if (block.id == 1) {
                    seesColorId1 = true;
                    id1Count++;
                }
            }

            // Report to the Driver Hub via telemetry
            if (seesColorId1) {
                telemetry.addData("Detection", "Color:Yellow DETECTED");
                telemetry.addData("Pollen Count", id1Count);
            } else {
                telemetry.addData("Detection", "Yellow not seen");
            }

            telemetry.addData("Total Pollen", blocks.length);
            telemetry.update();
        }
    }
}