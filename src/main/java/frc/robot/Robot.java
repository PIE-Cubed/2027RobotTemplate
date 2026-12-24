// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Timer;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchType;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import frc.robot.util.AllianceUtil;
import frc.robot.util.Elastic;
import frc.robot.util.Logger;
import frc.robot.util.Elastic.Notification;
import frc.robot.util.Elastic.NotificationLevel;

/**
 * Remember to feed the robot at least 3 FIRST brand lemons each day to keep it happy and bug-free.
 */
public class Robot extends TimedRobot {
    public static double totalCurrent = 0;

    public static final int FAIL = -1;
    public static final int PASS = 1;
    public static final int DONE = 2;
    public static final int CONT = 3;

    public static final int NEO_CURRENT_LIMIT = 60;
    public static final int NEO_550_CURRENT_LIMIT = 30;
    public static final int VORTEX_CURRENT_LIMIT = 80;

    private static final String kNoAuto = "No Auto";
    // private static final String kTestAuto = "Test Auto";
    private static final String kCenterOutAuto = "Center Outpost Auto";
    private static final String kCenterDepAuto = "Center Depot Auto";
    private static final String kOutpostAuto = "Outpost Auto (Safe)";
    // private static final String kRiskyOutpostAuto = "Outpost Auto (Risky)";
    private static final String kDepotAuto = "Depot Auto (Safe)";
    // private static final String kRiskyDepotAuto = "Depot Auto (Risky)";
    private static final String kMod1 = "Climb";
    private static final String kMod2 = "No Climb";
    private String m_sideSelected;
    private String m_modSelected;
    private final Selectable<String> side_chooser = new Selectable<>();
    private final Selectable<String> mod_chooser = new Selectable<>();

    private enum WheelState {
        TELEOP,
        LOCK_WHEELS,
        AUTO_DRIVE
    }

    WheelState currentWheelState = WheelState.TELEOP;

    double currentAdjustedHubDistance = 0;

    // private PowerDistribution pdh;

    private final Field2d field2d = new Field2d();

    private Controls controls;
    private Drive drive;
    private Odometry odometry;
    private Auto auto;
    private LED led;

    private Timer dsConnectTimer = new Timer();

    /**
     * This function is run when the robot is first started up and should be used for any
     * initialization code.
     */
    public Robot() {
        side_chooser.addDefault("No Auto", kNoAuto);
        side_chooser.add("Outpost", kOutpostAuto);
        side_chooser.add("Center -> Outpost", kCenterOutAuto);
        side_chooser.add("Center -> Depot", kCenterDepAuto);
        side_chooser.add("Depot", kDepotAuto);
        side_chooser.add("Magic 8 Ball", "Magic 8 Ball");

        mod_chooser.addDefault("Mod 1", kMod1);
        mod_chooser.add("Mod 2", kMod2);

        Telemetry.log("Auto | Side Chooser", side_chooser);
        Telemetry.log("Auto | Mod Chooser", mod_chooser);

        // Telemetry.log("TargetLeftHoodAngleDegrees", 0);
        // Telemetry.log("TargetLeftWheelRPM", 0);
        // Telemetry.log("TargetRightHoodAngleDegrees", 0);
        // Telemetry.log("TargetRightWheelRPM", 0);

        controls = new Controls();
        drive = new Drive();
        odometry = new Odometry(drive);
        auto = new Auto(drive);
        led = new LED();

        // Elastic.selectTab("Setup");
        Elastic.sendNotification(
            new Notification(
                NotificationLevel.INFO, 
                "DS Connected.", 
                MatchState.getMatchType().equals(MatchType.ELIMINATION) ?
                "high cortisol drive team" : "low cortisol drive team"
            )
            .withAutomaticHeight()
            .withDisplaySeconds(5)
        );
    }

    /**
     * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
     * that you want ran during disabled, autonomous, teleoperated and test.
     *
     * <p>This runs after the mode specific periodic functions, but before LiveWindow and
     * SmartDashboard integrated updating.
     */
    @Override
    public void robotPeriodic() {
        led.applyTeamColors();
        led.periodic();

        // Telemetry.log("Voltage", pdh.getVoltage());

        // Odometry and Pose
        odometry.updateVisionEstimators();

        drive.updatePoseEstimator();

        if (odometry.getCamera1Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera1Pose(), Odometry.CAMERA1_STD_DEVS);
            Logger.logStruct("Camera1Pose", odometry.getCamera1Pose().estimatedPose);
        }

        if (odometry.getCamera2Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera2Pose(), Odometry.CAMERA2_STD_DEVS);
            Logger.logStruct("Camera2Pose", odometry.getCamera2Pose().estimatedPose);
        }

        if (odometry.getCamera3Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera3Pose(), Odometry.CAMERA3_STD_DEVS);
            Logger.logStruct("Camera3Pose", odometry.getCamera3Pose().estimatedPose);
        }

        if (odometry.getCamera4Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera4Pose(), Odometry.CAMERA4_STD_DEVS);
            Logger.logStruct("Camera4Pose", odometry.getCamera4Pose().estimatedPose);
        }

        Logger.logStruct("CurrentPose2d", Drive.getPose());

        field2d.setRobotPose(Drive.getPose());
        Telemetry.log("Field", field2d);

        // // Match Time and Hub State
        double matchTime = MatchState.getMatchTime();
        Telemetry.log("Match Time", matchTime);

        m_sideSelected = side_chooser.getSelected();
        m_modSelected = mod_chooser.getSelected();

        drive.printSwerveState();

        totalCurrent = 0;

        drive.log();

        Telemetry.log("currents/totalCurrent", totalCurrent);
    }

    /**
     * This autonomous (along with the chooser code above) shows how to select between different
     * autonomous modes using the dashboard. The sendable chooser code works with the Java
     * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the chooser code and
     * uncomment the getString line to get the auto name from the text box below the Gyro
     *
     * <p>You can add additional auto modes by adding additional comparisons to the switch structure
     * below with additional strings. If using the SendableChooser make sure to add them to the
     * chooser code above as well.
     */
    @Override
    public void autonomousStart() {
        m_sideSelected = side_chooser.getSelected();
        m_modSelected = mod_chooser.getSelected();

        Elastic.selectTab("Autonomous");
        Elastic.sendNotification(
            new Notification(
                NotificationLevel.INFO, 
                "Autonomous Start", 
                "Drivers behind the lines..."
            )
            .withAutomaticHeight()
            .withDisplaySeconds(3)
        );
    }

    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {
        boolean modifier = m_modSelected == kMod2;

        switch (m_sideSelected) {
            default:
                // Put default auto code here
                break;
        }
    }

    /** This function is called once when teleop is enabled. */
    @Override
    public void teleopStart() {
        Elastic.selectTab("Teleop");
        Elastic.sendNotification(
            new Notification(
                NotificationLevel.INFO, 
                "Teleop Start", 
                "GO! GO! GO!"
            )
            .withAutomaticHeight()
            .withDisplaySeconds(3)
        );
    }

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {
        wheelControl();
        elasticControl();
    }

    /** This function is called once when the robot is disabled. */
    @Override
    public void disabledStart() {}

    /** This function is called periodically when disabled. */
    @Override
    public void disabledPeriodic() {}

    /** This function is called once when test mode is enabled. */
    @Override
    public void utilityStart() {}

    /** This function is called periodically during test mode. */
    @Override
    public void utilityPeriodic() {}

    /** This function is called once when the robot is first started up. */
    @Override
    public void simulationStart() {}

    /** This function is called periodically whilst in simulation. */
    @Override
    public void simulationPeriodic() {}

    private void wheelControl() {
        boolean resetGyro = controls.getResetGyro();
        boolean fieldDrive = controls.getFieldDrive();
        boolean lockWheels = controls.getWheelLock();

        double forwardPowerFwdPos = controls.getForwardPowerFwdPositive();
        double strafePowerLeftPos = controls.getStrafePowerLeftPositive();
        double rotatePowerCcwPos = controls.getRotatePowerCcwPositive();
        double rightStickY = controls.getRightY();

        if (resetGyro) {
            drive.resetGyro();
        }

        if (lockWheels) {
            currentWheelState = WheelState.LOCK_WHEELS;
        } else {
            currentWheelState = WheelState.TELEOP;
        }

        if (currentWheelState == WheelState.LOCK_WHEELS) {
            drive.lockWheels();
        } 
        else if (currentWheelState == WheelState.TELEOP) {
            drive.teleopDrive(
                forwardPowerFwdPos,
                strafePowerLeftPos,
                rotatePowerCcwPos,
                fieldDrive,
                drive.getCenterOfRotation(rotatePowerCcwPos, rightStickY)
            );
        }
    }

    public void elasticControl() {
        if (AllianceUtil.isRedAlliance()) {
            Elastic.selectTab("Teleop (Red)");
        } else {
            Elastic.selectTab("Teleop (Blue)");
        }
    }
}
