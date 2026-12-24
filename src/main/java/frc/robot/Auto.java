// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import choreo.Choreo;
import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import frc.robot.util.AllianceUtil;

import java.util.List;
import java.util.Optional;

/**
 * This class has all the autonomous programs.
 */
public class Auto {

    // Required classes
    private Drive drive;

    // Class-wide variables
    private final Timer timer = new Timer();
    private final Timer waitTimer = new Timer();

    private Optional<Trajectory<SwerveSample>> testAuto;
    private boolean firstTime = true;
    private int step = 1;

    @SuppressWarnings("unchecked")
    public Auto(Drive drive) {
        this.drive = drive;

        testAuto = Choreo.loadTrajectory("testAuto");
    }

    public void resetAuto() {
        firstTime = true;
    }

    public int testAuto() {
        if (firstTime) {
            System.out.println("First time");
            firstTime = false;
            step = 1;
            restartTimer();
        }

        System.out.println("Running");

        int status = Robot.CONT;
        choreoPathFollower(testAuto);

        switch (step) {
            case 1:
                System.out.println("Step 1");
                status = atMarker(testAuto, "test marker");

                break;
            default:
                drive.stopWheels();
                return Robot.DONE;
        }

        if (status == Robot.DONE) {
            step++;
        }

        return Robot.CONT;
    }

    /////////////
    /* HELPERS */
    /////////////

    public int choreoPathFollower(Optional<Trajectory<SwerveSample>> trajectory) {
        if (trajectory.isPresent()) {
            Optional<SwerveSample> sample = trajectory.get().sampleAt(timer.get(), AllianceUtil.isRedAlliance());

            if (sample.isPresent()) {
                drive.followSample(sample.get());
                if (sample.get().t == trajectory.get().getFinalSample(AllianceUtil.isRedAlliance()).get().t) {
                    return Robot.DONE;
                }
                Telemetry.log("choreoSample", sample.get());
            }
        } else { // there isn't a trajectory
            System.err.println("ERROR 404: Trajectory not found");
            return Robot.FAIL;
        }

        return Robot.CONT;
    }

    /**
     * Checks whether the choreo path is at a marker.
     * Uses recursion, so try not to run trajectories with more than a couple markers that have the same name.
     * @param markerName The name of the marker.
     * @return Robot.DONE if at a marker, Robot.CONT if not.
     */
    public int atMarker(Optional<Trajectory<SwerveSample>> trajectory, String markerName) {
        List<EventMarker> events = trajectory.get().getEvents(markerName);

        for (int i = 0; i < events.size(); i++) {
            if (MathUtil.isNear(events.get(i).timestamp, timer.get(), 0.06)) return Robot.DONE;
        }

        return Robot.CONT;
    }

    public void restartTimer() {
        timer.restart();
    }
}
