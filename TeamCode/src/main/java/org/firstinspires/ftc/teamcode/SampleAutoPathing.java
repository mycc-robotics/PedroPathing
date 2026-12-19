package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

@Autonomous
public class SampleAutoPathing extends OpMode {
    private Follower follower;
    private Timer pathTimer, OpModeTimer;

    public enum PathState {
        // START position END POSITION
        // Drive > Movement State
        // Shoot > Attempt to score
        DRIVE_STARTPOS_SHOOT_POS,
        SHOOT_PRELOAD
    }

    PathState pathState;

    private final Pose startPose = new Pose(58.4, 130.5, Math.toRadians(-90));
    private final Pose shootPose = new Pose(58.4,112.9, Math.toRadians(-90));

    private Path driveStartPosShootPos;

    public void buildPath() {
        // put in  coordinates for starting and ending pos
        driveStartPosShootPos = line(startPose, shootPose).constant(Math.toRadians(-90));
    }

    public void statePathUpdate() {
        switch(pathState) {
            case DRIVE_STARTPOS_SHOOT_POS:
                follower.follow(driveStartPosShootPos);
                pathState = PathState.SHOOT_PRELOAD;
                break;
            case SHOOT_PRELOAD:
                if(!follower.isBusy()) {
                    telemetry.addLine("Done Path 1");
                    //transition to next state.
                }
                break;
            default:
                telemetry.addLine("No state commanded");
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.reset();
    }

    @Override
    public void init() {
        pathState = PathState.DRIVE_STARTPOS_SHOOT_POS;
        pathTimer = new Timer();
        OpModeTimer = new Timer();
        follower = Constants.create(hardwareMap);

        buildPath();
        follower.setPose(startPose);
    }

    public void start(){
        OpModeTimer.reset();
        setPathState(pathState);

    }


    public void loop() {
        follower.update();
        statePathUpdate();

        telemetry.addData("Path State", pathState);
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("Path Time", pathTimer.seconds());
        telemetry.update();
    }
}