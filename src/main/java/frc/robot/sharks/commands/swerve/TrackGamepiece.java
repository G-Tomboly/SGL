package frc.robot.sharks.commands.swerve;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.sharks.sgl.GamepieceLocalization;
import frc.robot.sharks.sgl.GamepieceSearch;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.vision.Vision;

/**
 * Acquires a visible piece using SGL. The map is only a backup for rotation; it cannot request
 * translation. The command owns the drivetrain, so schedule it BETWEEN autonomous paths.
 */
public final class TrackGamepiece extends Command {
  private final Drive drive;
  private final GamepieceLocalization localization;
  private final GamepieceSearch search = new GamepieceSearch();
  private final boolean autonomous;
  private final boolean useMemory;
  private double start;
  private boolean done;
  private long poseRevision;

  public TrackGamepiece(Drive drive, Vision vision, GamepieceLocalization localization,
      boolean autonomous, boolean useMemory) {
    this.drive = drive;
    this.localization = localization;
    this.autonomous = autonomous;
    this.useMemory = useMemory;
    addRequirements(drive, vision, localization);
    setName(useMemory ? "TrackGamepiece" : "TrackGamepieceCameraOnly");
  }

  @Override
  public void initialize() {
    drive.stopImmediately();
    start = Timer.getFPGATimestamp();
    poseRevision = drive.getPoseRevision();
    done = false;
    localization.beginTracking();
    search.begin(start, useMemory, autonomous);
  }

  @Override
  public void execute() {
    if (drive.isSafetyBlocked() || !drive.isFieldHeadingAvailable()
        || poseRevision != drive.getPoseRevision()) {
      drive.stopImmediately();
      done = true;
      return;
    }
    double now = Timer.getFPGATimestamp();
    var result = search.update(now, localization.captureTimestamp(), localization.live(),
        localization.cameraPose(), localization.memory());
    double yaw = localization.cameraYaw();
    // Camera-facing translation uses its mounting yaw, not the old right-side chassis axis.
    if (result.forward() == 0) {
      drive.rotateInPlace(result.omega());
    } else {
      drive.runVelocity(new ChassisSpeeds(result.forward() * Math.cos(yaw),
          result.forward() * Math.sin(yaw), result.omega()));
    }
    localization.publishSearch(result, now - start);
    done = result.done();
  }

  @Override
  public boolean isFinished() { return done; }

  @Override
  public void end(boolean interrupted) {
    drive.stopImmediately();
    localization.endTracking();
    localization.endSearch(interrupted);
  }
}
