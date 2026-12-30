package frc.robot.sharks.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.sharks.Constants;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.sharks.commands.swerve.DriveToPose;
import frc.robot.sharks.commands.swerve.TrackGamepiece;
import frc.robot.sharks.sgl.GamepieceLocalization;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.vision.Vision;
import java.util.Set;

/** Owns the PathPlanner command catalog and chooser; paths and mechanisms do not live here. */
public final class AutonomousManager {
  private final SendableChooser<Command> chooser;

  public AutonomousManager(Drive drive, Vision vision, GamepieceLocalization localization) {
    for (int i = 1; i <= 4; i++) {
      String name = "Path " + i;
      NamedCommands.registerCommand("Corrigir " + name, new DriveToPose(drive, name));
    }
    NamedCommands.registerCommand("TrackGamepiece", acquisition(drive, vision, localization, true));
    NamedCommands.registerCommand("SGL", acquisition(drive, vision, localization, true));
    NamedCommands.registerCommand("TrackGamepieceCameraOnly",
        acquisition(drive, vision, localization, false));
    // This command requires Drive: place it in a sequential block, never as an overlapping event.
    chooser = buildChooser();
    if (Constants.MODO_ATUAL == Constants.Mode.SIM) {
      chooser.addOption("SGL | Memory", exercise(drive, vision, localization, true, false));
      chooser.addOption("SGL | Camera only", exercise(drive, vision, localization, false, false));
      chooser.addOption("SGL | Piece removed", exercise(drive, vision, localization, true, true));
    }
    SmartDashboard.putData("Autonomo/Seletor", chooser);
  }

  private static Command acquisition(Drive drive, Vision vision, GamepieceLocalization localization,
      boolean memory) {
    return Commands.defer(() -> new TrackGamepiece(drive, vision, localization, true, memory),
        Set.of(drive, vision, localization));
  }

  /** Reproducible A/B exercise; excluded from REAL and REPLAY chooser. */
  private static Command exercise(Drive drive, Vision vision, GamepieceLocalization localization,
      boolean memory, boolean remove) {
    return Commands.sequence(
        Commands.runOnce(() -> {
          drive.setPose(new Pose2d(2, 4, new Rotation2d()));
          localization.resetSimScene();
        }, drive, localization),
        Commands.waitSeconds(0.7),
        Commands.runEnd(() -> drive.rotateInPlace(1.5), drive::stopImmediately, drive)
            .until(() -> drive.getHeading().getDegrees() >= 70).withTimeout(2.0),
        Commands.waitSeconds(0.2),
        Commands.runOnce(() -> { if (remove) localization.removeSimPiece(); }),
        acquisition(drive, vision, localization, memory));
  }

  private static SendableChooser<Command> buildChooser() {
    if (AutoBuilder.isConfigured()) {
      try {
        return AutoBuilder.buildAutoChooser();
      } catch (Exception error) {
        DriverStation.reportError("PathPlanner chooser: " + error.getMessage(), error.getStackTrace());
      }
    }
    var fallback = new SendableChooser<Command>();
    fallback.setDefaultOption("No autonomous", Commands.none());
    return fallback;
  }

  public Command selected() {
    Command command = chooser.getSelected();
    return command != null ? command : Commands.none();
  }
}
