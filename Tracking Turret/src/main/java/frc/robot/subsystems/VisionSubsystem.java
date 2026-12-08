// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import java.util.OptionalDouble;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** Reads AprilTag detections from a PhotonVision camera mounted on the turret. */
public class VisionSubsystem extends SubsystemBase {
  private final PhotonCamera m_camera = new PhotonCamera(VisionConstants.kCameraName);

  private double m_yawDegrees = 0.0;
  private double m_lastSeenSeconds = Double.NEGATIVE_INFINITY;

  /** Time (robot clock) the camera captured the latest frame with the tag, or NaN if none. */
  private double m_captureSeconds = Double.NaN;

  /** How fast the tag's yaw is changing in the image (degrees/second), smoothed. */
  private double m_yawRateDegPerSec = 0.0;

  /** -1 = tag was last off to the left, +1 = to the right. Defaults to left. */
  private double m_searchDirection = -1.0;

  /** Number of camera frames with the tag received so far; goes up by one per new frame. */
  private long m_frameCount = 0;

  @Override
  public void periodic() {
    for (PhotonPipelineResult result : m_camera.getAllUnreadResults()) {
      PhotonTrackedTarget target = selectTarget(result);
      if (target != null) {
        double yaw = target.getYaw();
        double capture = result.getTimestampSeconds();
        double dt = capture - m_captureSeconds;
        // Measure how fast the yaw is changing between back-to-back frames. Skip it after a gap
        // or a big jump (e.g. PhotonVision switched to a different tag).
        if (dt > 0.0 && dt < 0.2 && Math.abs(yaw - m_yawDegrees) < 10.0) {
          double rate = (yaw - m_yawDegrees) / dt;
          m_yawRateDegPerSec = 0.5 * m_yawRateDegPerSec + 0.5 * rate;
        } else {
          m_yawRateDegPerSec = 0.0;
        }
        m_yawDegrees = yaw;
        m_captureSeconds = capture;
        m_frameCount++;
        m_lastSeenSeconds = Timer.getFPGATimestamp();
        // Remember which side of the frame the tag was last on (+ = right, - = left), so if it
        // leaves the frame the turret follows it that way. Only an almost exactly centered tag is
        // too close to call, and keeps the previous side.
        if (Math.abs(m_yawDegrees) >= VisionConstants.kDirectionMinYawDegrees) {
          m_searchDirection = Math.signum(m_yawDegrees);
        }
      }
    }

    SmartDashboard.putBoolean("Vision/HasTarget", getYawDegrees().isPresent());
    SmartDashboard.putNumber("Vision/YawDegrees", m_yawDegrees);
    SmartDashboard.putNumber("Vision/PredictedYawDegrees", getPredictedYawDegrees().orElse(0.0));
    SmartDashboard.putNumber("Vision/YawRate", m_yawRateDegPerSec);
    SmartDashboard.putNumber("Vision/SearchDirection", m_searchDirection);
  }

  /**
   * Best guess of the tag's yaw right now. The camera image is a little old by the time it
   * arrives, and the turret keeps turning meanwhile, so this extends the latest yaw by how fast it
   * was changing times how old the frame is. Empty if the tag hasn't been seen recently.
   */
  public OptionalDouble getPredictedYawDegrees() {
    OptionalDouble yaw = getYawDegrees();
    if (yaw.isEmpty()) {
      return yaw;
    }
    // Clamp the age in case the camera's clock isn't synced with the robot's.
    double age =
        MathUtil.clamp(
            Timer.getFPGATimestamp() - m_captureSeconds, 0.0, VisionConstants.kMaxPredictSeconds);
    return OptionalDouble.of(yaw.getAsDouble() + m_yawRateDegPerSec * age);
  }

  /** Robot time the latest frame with the tag arrived. */
  public double getLastSeenSeconds() {
    return m_lastSeenSeconds;
  }

  /** How fast the tag is sliding across the image (degrees/second), from the latest frames. */
  public double getYawRateDegPerSec() {
    return m_yawRateDegPerSec;
  }

  /** Count of camera frames with the tag so far; changes exactly when a new frame arrives. */
  public long getFrameCount() {
    return m_frameCount;
  }

  private PhotonTrackedTarget selectTarget(PhotonPipelineResult result) {
    if (!result.hasTargets()) {
      return null;
    }
    if (VisionConstants.kTargetTagId < 0) {
      return result.getBestTarget();
    }
    for (PhotonTrackedTarget target : result.getTargets()) {
      if (target.getFiducialId() == VisionConstants.kTargetTagId) {
        return target;
      }
    }
    return null;
  }

  /** Direction to search after losing the tag: +1 = right, -1 = left (the side it left from). */
  public double getSearchDirection() {
    return m_searchDirection;
  }

  /** Overrides the search direction, e.g. to turn the sweep around at a turret limit switch. */
  public void setSearchDirection(double direction) {
    m_searchDirection = Math.signum(direction);
  }

  /**
   * Yaw to the tracked tag in degrees, positive when the tag is to the right of the camera's
   * centerline. Empty if the tag hasn't been seen recently.
   */
  public OptionalDouble getYawDegrees() {
    boolean fresh =
        Timer.getFPGATimestamp() - m_lastSeenSeconds < VisionConstants.kTargetTimeoutSeconds;
    return fresh ? OptionalDouble.of(m_yawDegrees) : OptionalDouble.empty();
  }
}
