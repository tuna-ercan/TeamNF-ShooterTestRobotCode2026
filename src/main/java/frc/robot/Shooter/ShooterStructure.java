package frc.robot.Shooter;

public interface ShooterStructure {

    public double getShooterVelocity();
    public double getHoodVelocity();
    public double getFlyWheelRpm();
    public double getShooterCurrent();
    public double getHoodCurrent();

    public void setShooterMotor(double power);
    public void setHoodMotor(double power);
    public void setSubsystem(double shooterPower, double hoodPower);

    public void setShooterMotorPID(double goal);
    public void setHoodMotorPID(double goal);
    public void setSubsystemPID(double shooterGoal, double hoodGoal);

    public void setFlyWheelRPM(double rpm);

    public void update();
}
