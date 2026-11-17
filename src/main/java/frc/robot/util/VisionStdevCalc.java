package frc.robot.util;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.Robot;

public class VisionStdevCalc {

    public VisionStdevCalc() {
    }


    public double getRobotSpeed() {
        double robotSpeedX = Robot.m_robotContainer.drivetrain.getState().Speeds.vxMetersPerSecond;
        double robotSpeedY = Robot.m_robotContainer.drivetrain.getState().Speeds.vyMetersPerSecond;

        double robotSpeed = Math.sqrt(robotSpeedX * robotSpeedX + robotSpeedY * robotSpeedY);

        return robotSpeed;
    }


    public Matrix <N3, N1> getStDevMatrix() {
        double matrixFiller;
        double robotSpeed = getRobotSpeed();

        if(robotSpeed > 2.0) {
            matrixFiller = 999999.9;
        } else {
            matrixFiller = robotSpeed * 5;
        }

        return VecBuilder.fill(matrixFiller,matrixFiller,999999.9);
    }





    
}
