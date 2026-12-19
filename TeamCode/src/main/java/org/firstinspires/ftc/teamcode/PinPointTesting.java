package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "PinPointTesting")
public class PinPointTesting extends LinearOpMode {

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // 1. Set offsets to 0 to test raw pod tracking without rotation math
        odo.setOffsets(0.0, 0.0, DistanceUnit.MM);

        // 2. Match this to your pod model (or pass custom ticks/mm)
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        // 3. Start both as FORWARD, then flip to REVERSED if needed during testing
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        // 4. Zero position and calibrate IMU (keep robot completely still)
        odo.resetPosAndIMU();

        telemetry.addLine("Ready! Press Play to test pods.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            odo.update();
            Pose2D pos = odo.getPosition();

            // Scaled pod travel in millimeters
            telemetry.addData("X Pod Travel (mm)", "%.2f", pos.getX(DistanceUnit.MM));
            telemetry.addData("Y Pod Travel (mm)", "%.2f", pos.getY(DistanceUnit.MM));
            telemetry.addData("Heading (deg)", "%.2f", pos.getHeading(AngleUnit.DEGREES));

            // Raw encoder tick counts (useful if checking custom wheel resolution)
            telemetry.addData("Raw X Ticks", odo.getEncoderX());
            telemetry.addData("Raw Y Ticks", odo.getEncoderY());

            // Device status (confirms both pods are plugged in and communicating)
            telemetry.addData("Device Status", odo.getDeviceStatus());
            telemetry.update();
        }
    }
}
