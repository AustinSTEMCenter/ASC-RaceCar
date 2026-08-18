// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.RPM;

import java.util.function.DoubleConsumer;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.drive.MecanumDrive;

public class Robot extends TimedRobot {
  private final static boolean closedLoop = false;

  private final static int frDrive_id = 1;
  private final static int flDrive_id = 2;
  private final static int blDrive_id = 3;
  private final static int brDrive_id = 4;

  private final static AngularVelocity maxWheelSpeed = RPM.of(50);
  private final static double maxSpeedPercent = 1;
  private final static double maxRotPercent = 0.2;

  private final XboxController m_controller = new XboxController(0);
  private final MecanumDrive mecanumDrive;

  // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
  private final SlewRateLimiter m_xspeedLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter m_yspeedLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter m_rotLimiter = new SlewRateLimiter(3);

  private TalonFX frDrive_motor = new TalonFX(frDrive_id);
  private TalonFX flDrive_motor = new TalonFX(flDrive_id);
  private TalonFX blDrive_motor = new TalonFX(blDrive_id);
  private TalonFX brDrive_motor = new TalonFX(brDrive_id);

  private Supplier<Rotation2d> gyro = () -> Rotation2d.kZero;

  public Robot() {
    mecanumDrive = new MecanumDrive(talonFXSetter(flDrive_motor), talonFXSetter(blDrive_motor),
        talonFXSetter(frDrive_motor), talonFXSetter(brDrive_motor));

    for (TalonFX motor : new TalonFX[] { frDrive_motor,
        brDrive_motor, flDrive_motor,
        blDrive_motor }) {
      TalonFXConfigurator configurator = motor.getConfigurator();
      // This config is applied to all motors
      configurator.apply(new Slot0Configs().withKP(0.05));
    }

    for (TalonFX motor : new TalonFX[] { frDrive_motor,
        brDrive_motor }) {
      TalonFXConfigurator configurator = motor.getConfigurator();
      // This config is applied to motors on the right
      configurator.apply(new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive));
    }

    for (TalonFX motor : new TalonFX[] { flDrive_motor,
        blDrive_motor }) {
      // This config is applied to motors on the left
      TalonFXConfigurator configurator = motor.getConfigurator();
      configurator.apply(new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive));
    }
  }

  @Override
  public void autonomousPeriodic() {
    driveWithJoystick();
  }

  private DoubleConsumer talonFXSetter(TalonFX motor) {
    if(closedLoop){
      return (x) -> motor.setControl(new VelocityDutyCycle(maxWheelSpeed.times(x)));
    }
    return (x) -> motor.set(x);
  }

  @Override
  public void teleopPeriodic() {
    driveWithJoystick();
  }

  private void driveWithJoystick() {
    double xDemandedSpeed = -m_xspeedLimiter.calculate(m_controller.getLeftY()) * maxSpeedPercent;
    double yDemandedSpeed = -m_yspeedLimiter.calculate(m_controller.getLeftX()) * maxSpeedPercent;

    final double rot = -m_rotLimiter.calculate(m_controller.getRightX()) * maxRotPercent;

    double mag = Math.sqrt(xDemandedSpeed * xDemandedSpeed + yDemandedSpeed * yDemandedSpeed);
    double dir = Math.atan2(yDemandedSpeed, xDemandedSpeed);

    if (mag > maxSpeedPercent) {
      mag = maxSpeedPercent;
    }

    double xSpeed = Math.cos(dir) * mag;
    double ySpeed = Math.sin(dir) * mag;

    mecanumDrive.driveCartesian(xSpeed, ySpeed, rot, gyro.get());
  }
}
