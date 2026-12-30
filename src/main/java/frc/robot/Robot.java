package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.sharks.RobotContainer;
import org.littletonrobotics.junction.*;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/** Desktop experiment only. Never construct subsystems on a roboRIO. */
public class Robot extends LoggedRobot {
  private final RobotContainer lab;
  private Command auto;

  public Robot() {
    if (RobotBase.isReal()) throw new IllegalStateException("SGL somente em simulação");
    Logger.addDataReceiver(new NT4Publisher());
    Logger.addDataReceiver(new WPILOGWriter());
    Logger.start();
    lab = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    lab.observe();
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    lab.reset();
    auto = lab.autonomous();
    if (auto != null) CommandScheduler.getInstance().schedule(auto);
  }

  @Override
  public void autonomousExit() {
    if (auto != null) auto.cancel();
    lab.stop();
  }

  @Override
  public void disabledInit() {
    CommandScheduler.getInstance().cancelAll();
    lab.stop();
  }

  @Override
  public void testInit() {
    disabledInit();
  }
}
