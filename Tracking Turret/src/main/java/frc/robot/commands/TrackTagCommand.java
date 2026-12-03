// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.TrackingConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import java.util.OptionalDouble;

/**
 * Rotates the turret to drive the AprilTag's yaw (as seen by the turret-mounted camera) to zero.
 * Because the camera rides on the turret, the yaw reading is directly the pointing error.
 */
public class TrackTagCommand extends Command {
  private final TurretSubsystem m_turret;
  private final VisionSubsystem m_vision;
  private final PIDController m_pid =
      new PIDController(TrackingConstants.kP, TrackingConstants.kI, TrackingConstants.kD);

  /** True while centered and holding still, until the error exceeds the re-engage band. */
  private boolean m_holding = false;

  /** Time the turret last stopped on the tag, for the settle wait. */
  private double m_holdStartSeconds = 0.0;

  /** Yaw error from the last loop the turret was driving toward the tag, or NaN if none. */
  private double m_lastError = Double.NaN;

  /**
   * True while wrapping around: after hitting a limit switch, the turret spins quickly the other
   * way (up to ~360 degrees) to find the tag from the other side, since it can't go past the limit.
   */
  private boolean m_wrapping = false;

  /** Wrap direction: -1 = left (away from the forward switch), +1 = right. */
  private double m_wrapDirection = 0.0;

  /**
   * True once the tag has dropped out of view during the current wrap. The tag is still in view
   * right after leaving the switch, so it only counts as found again after being lost first.
   */
  private boolean m_tagLostDuringWrap = false;

  /**
   * True after a wrap reached the far switch without finding the tag (the whole range was swept).
   * Until a tag is seen again, switches just reverse the slow search instead of wrapping again.
   */
  private boolean m_sweptWithoutTag = false;

  public TrackTagCommand(TurretSubsystem turret, VisionSubsystem vision) {
    m_turret = turret;
    m_vision = vision;
    // Only the turret is required; the vision subsystem is read-only.
    addRequirements(turret);
  }

  @Override
  public void initialize() {
    m_pid.reset();
    m_holding = false;
    m_lastError = Double.NaN;
    m_wrapping = false;
    m_sweptWithoutTag = false;
  }

  @Override
  public void execute() {
    OptionalDouble yaw = m_vision.getYawDegrees();
    // Which way the turret can't go because it's at an end of travel (limit switch or stall).
    double blocked = m_turret.getBlockedDirection();
    if (yaw.isPresent()) {
      m_sweptWithoutTag = false;
    }

    if (m_wrapping) {
      if (yaw.isEmpty()) {
        m_tagLostDuringWrap = true;
      }
      boolean reachedFarSwitch = blocked == m_wrapDirection;
      if (reachedFarSwitch) {
        // Swept the whole range without finding the tag: fall back to a slow search.
        m_wrapping = false;
        m_sweptWithoutTag = yaw.isEmpty();
        m_vision.setSearchDirection(-m_wrapDirection);
      } else if (yaw.isPresent() && m_tagLostDuringWrap) {
        // Found the tag on the other side: resume normal tracking below.
        m_wrapping = false;
      } else {
        m_turret.set(m_wrapDirection * TrackingConstants.kWrapOutput);
        return;
      }
    } else if (blocked != 0.0 && wantedDirection(yaw) == blocked) {
      // At an end of travel and still trying to go further that way.
      double away = -blocked;
      if (m_sweptWithoutTag) {
        // No tag anywhere: just turn the slow search around.
        m_vision.setSearchDirection(away);
      } else {
        // The tag went past the end of travel. Spin the other way to meet it from the far side,
        // so the turret never rotates more than its limit-to-limit range.
        m_wrapping = true;
        m_wrapDirection = away;
        m_tagLostDuringWrap = yaw.isEmpty();
        m_pid.reset();
        m_holding = false;
        m_lastError = Double.NaN;
        m_turret.set(m_wrapDirection * TrackingConstants.kWrapOutput);
        return;
      }
    }

    if (yaw.isEmpty()) {
      // No tag in view: sweep toward the side it was last seen leaving (left if never seen).
      m_pid.reset();
      m_holding = false;
      m_lastError = Double.NaN;
      m_turret.set(m_vision.getSearchDirection() * TrackingConstants.kSearchOutput);
      return;
    }

    double error = yaw.getAsDouble();
    SmartDashboard.putNumber("Tracking/Yaw Error", error);
    double now = Timer.getFPGATimestamp();
    if (m_holding && now - m_holdStartSeconds < TrackingConstants.kSettleSeconds) {
      // Just stopped. The camera image lags behind the turret, so the error it shows right now is
      // from before the turret stopped. Wait for it to catch up before deciding to move again,
      // otherwise the turret chases that stale error and swings back and forth.
      m_turret.stop();
      SmartDashboard.putNumber("Tracking/Output", 0.0);
      return;
    }
    // Hysteresis: once centered, hold still until the error grows past the wider re-engage
    // band, so camera latency and noise near the center can't trigger back-and-forth hunting.
    double threshold =
        m_holding ? TrackingConstants.kReengageDegrees : TrackingConstants.kToleranceDegrees;
    // If the tag switched sides since last loop, the turret just passed center. Stop there instead
    // of reversing, otherwise the minimum speed plus camera lag makes it swing back and forth.
    boolean crossedCenter = !Double.isNaN(m_lastError) && Math.signum(error) != Math.signum(m_lastError);
    if (Math.abs(error) < threshold || (!m_holding && crossedCenter)) {
      if (!m_holding) {
        m_holdStartSeconds = now;
      }
      m_holding = true;
      SmartDashboard.putNumber("Tracking/Output", 0.0);
      m_lastError = Double.NaN;
      m_pid.reset();
      m_turret.stop();
      return;
    }
    m_holding = false;
    m_lastError = error;

    // Measurement is the tag's yaw, setpoint is 0. Negate so a tag to the right (positive yaw)
    // gives a positive output, which turns the turret right.
    double pidOutput = -m_pid.calculate(error, 0.0);
    // Start from the slowest output that still turns the turret, then let the PID add speed on
    // top as the tag gets farther from center. Near center it creeps; far away it speeds up.
    double output = Math.copySign(TurretConstants.kMinMoveOutput, error) + pidOutput;
    output = MathUtil.clamp(output, -TrackingConstants.kMaxOutput, TrackingConstants.kMaxOutput);
    SmartDashboard.putNumber("Tracking/Output", output);
    m_turret.set(output);
  }

  /**
   * Direction the turret would drive this loop: toward the tag if it's off-center, the search
   * direction if there's no tag, or 0 if the tag is centered (holding still).
   */
  private double wantedDirection(OptionalDouble yaw) {
    if (yaw.isEmpty()) {
      return m_vision.getSearchDirection();
    }
    double error = yaw.getAsDouble();
    return Math.abs(error) < TrackingConstants.kToleranceDegrees ? 0.0 : Math.signum(error);
  }

  @Override
  public void end(boolean interrupted) {
    m_turret.stop();
  }
}
