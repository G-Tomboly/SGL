package frc.robot.sharks.controls;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.sharks.Constants;

/** Single source of the DualSense mapping. Linux/Driver Station axes: X=0, Y=1, RX=3. */
public final class DriverControls {
  private static final int AXIS_STRAFE = 0;
  private static final int AXIS_FORWARD = 1;
  private static final int AXIS_ROTATE = 3;
  private final CommandPS5Controller pad = new CommandPS5Controller(Constants.Controles.PORTA_DRIVER);

  public CommandPS5Controller pad() { return pad; }

  public boolean connected() {
    int port = Constants.Controles.PORTA_DRIVER;
    return DriverStation.isJoystickConnected(port)
        && DriverStation.getStickAxisCount(port) > AXIS_ROTATE
        && DriverStation.getStickButtonCount(port) >= 12;
  }

  // NaN makes the existing SwerveCommands fail closed, instead of continuing a heading hold.
  public double forward() { return connected() ? -pad.getRawAxis(AXIS_FORWARD) : Double.NaN; }
  public double strafe() { return connected() ? -pad.getRawAxis(AXIS_STRAFE) : Double.NaN; }
  public double rotation() { return connected() ? -pad.getRawAxis(AXIS_ROTATE) : Double.NaN; }

  public boolean hasOptionalButton(int button) {
    return connected() && DriverStation.getStickButtonCount(Constants.Controles.PORTA_DRIVER) >= button;
  }

  public boolean neutral() {
    return connected() && Math.hypot(forward(), strafe()) < 0.08
        && Math.abs(rotation()) < 0.08;
  }

  public boolean manualMovementRequested() {
    return connected() && (Math.hypot(forward(), strafe()) >= 0.12
        || Math.abs(rotation()) >= 0.12);
  }
}
