// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.LimelightHelpers.PoseEstimate;
import frc.robot.util.VisionStdevCalc;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;
    
    public static final RobotContainer m_robotContainer = new RobotContainer();

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    private static String[] limelightNames = new String[]{"limelight-fl", "limelight-fr", "limelight-rl", "limelight-rr"};

    private static boolean useVision = false;

    private static VisionStdevCalc visionStdevCalc = new VisionStdevCalc();

    public Robot() {
        m_robotContainer.drivetrain.setVisionMeasurementStdDevs(VecBuilder.fill(0.01, 0.01, 1000.0));
        m_robotContainer.drivetrain.setStateStdDevs(VecBuilder.fill(0.001,0.001,0.1));
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
        //m_robotContainer.drivetrain.setVisionMeasurementStdDevs(visionStdevCalc.getStDevMatrix());

        if( useVision) {
            for (String limelight: limelightNames) {
                SwerveDriveState driveState = m_robotContainer.drivetrain.getState();
                double headingDeg = driveState.Pose.getRotation().getDegrees();
                double omegaRps = Units.radiansToRotations(driveState.Speeds.omegaRadiansPerSecond);

                LimelightHelpers.SetRobotOrientation(limelight, headingDeg, 0, 0, 0, 0, 0);
                PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelight);
                if (estimate != null && omegaRps < 1.0 && estimate.tagCount > 1) {
                    m_robotContainer.drivetrain.addVisionMeasurement(estimate.pose, estimate.timestampSeconds);
                }
            }
        }
        
    }

    @Override
    public void disabledInit() {
        //SignalLogger.stop();
    }

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        //SignalLogger.start();
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}
}
