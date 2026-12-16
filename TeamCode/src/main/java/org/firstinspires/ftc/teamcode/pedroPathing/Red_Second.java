package org.firstinspires.ftc.teamcode.pedroPathing;


import com.pedropathing.follower.Follower;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous
public class Red_Second extends OpMode {
    double stateStartTime = 0;
    private DcMotorEx Potato1;
    private DcMotorEx Potato2;
    private DcMotorEx Potato3;
    private Servo Servo7;
    private Servo Servo8;
    private Follower follower;
    private Timer pathTimer, OpModeTimer;


    public enum PathState {
        //name of paths




        Default,
    }
    PathState pathState;
    //poses and pathchains names

    public void buildPaths() {
        // build paths

    }

    public void statePathUpdate() {
        switch (pathState) {
            //state machine



            case Default:
                telemetry.addLine("No state commanded");
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        stateStartTime = getRuntime();
    }

    @Override
    public void init() {
        pathState = PathState.drive_start_shoot;
        pathTimer = new Timer();
        OpModeTimer = new Timer();
        OpModeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        // TODO add other mechanisms
        Potato1 = hardwareMap.get(DcMotorEx.class, "Potato1");
        Potato2 = hardwareMap.get(DcMotorEx.class, "Potato2");
        Potato3 = hardwareMap.get(DcMotorEx.class, "Potato3");
        Servo7 = hardwareMap.get(Servo.class, "Servo 7");
        Servo8 = hardwareMap.get(Servo.class, "Servo 8");
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(240.0, 0, 0.5, 12.8240);
        Potato1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        Potato2.setDirection(DcMotorSimple.Direction.REVERSE);
        Potato3.setDirection(DcMotorSimple.Direction.REVERSE);

        buildPaths();
        follower.setPose(startPose);

    }


    @Override
    public void loop() {
        follower.update();
        statePathUpdate();
        telemetry.addData("Path State", pathState.toString());
        telemetry.addData("X:", follower.getPose().getX());
        telemetry.addData("Y:", follower.getPose().getY());
        telemetry.addData("Heading:", follower.getPose().getHeading());
        telemetry.addData("Path Time:", pathTimer.getElapsedTimeSeconds());

    }

    public void intake(double motorPower,double servoSpeed) {
        Potato2.setPower(motorPower);
        Potato3.setPower(motorPower);
        Servo7.setPosition(servoSpeed);
        Servo8.setPosition(servoSpeed * -1);
        if (servoSpeed == 0.5) {
            Servo7.setPosition(0.5);
            Servo8.setPosition(0.5);
        }
    }

}
