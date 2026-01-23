// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Shooter;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.motorcontrol.PWMTalonFX;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.PWMSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.Constants.ShooterConstants;

public class ShooterSubsystem extends SubsystemBase {

  private boolean amIReal;

  private final ShooterStructure shooterStructure;
  private double goalRPM;

  private final TalonFX feeder = new TalonFX(ShooterConstants.FEEDER_MOTOR_CAN_ID);

  /** Creates a new ShooterSubsystem. */
  public ShooterSubsystem() {
    amIReal = Robot.isReal();
    if (amIReal)
      shooterStructure = new ShooterHardware();
    else
      shooterStructure = new ShooterSim();

    goalRPM = 0.0;
    SmartDashboard.putNumber("Flywheel Goal RPM", goalRPM);
    SmartDashboard.putNumber("FeederPower", -0.1);
  }

  @Override
  public void periodic() {
    if (amIReal) {
      shooterStructure.update();
      feeder.set(SmartDashboard.getNumber("FeederPower", -0.1));
    }

    goalRPM = SmartDashboard.getNumber("Flywheel Goal RPM", 0.0);
    SmartDashboard.putNumber("Shooter RPM", shooterStructure.getShooterVelocity()*60.0);
    SmartDashboard.putNumber("Hood RPM", shooterStructure.getHoodVelocity()*60.0);
    SmartDashboard.putNumber("Flywheel RPM", shooterStructure.getFlyWheelRpm());
    SmartDashboard.putNumber("Shooter Current", shooterStructure.getShooterCurrent());
    SmartDashboard.putNumber("Hood Current", shooterStructure.getHoodCurrent());

    shooterStructure.setFlyWheelRPM(goalRPM);
    
  }

  public void simulationPeriodic() {
    if (!amIReal) {
      shooterStructure.update();
    }
  }
}
