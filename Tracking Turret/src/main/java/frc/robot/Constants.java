// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class TurretConstants {
    /** CAN ID of the Talon SRX driving the turret motor. */
    public static final int kMotorCanId = 12;

    /** Flip if a positive output turns the turret counter-clockwise (viewed from above). */
    public static final boolean kMotorInverted = false;

    /**
     * Smallest steady output that actually turns the turret. Any smaller nonzero request is raised
     * to this. Lower it until the turret stops turning, then go back up one step.
     */
    public static final double kMinMoveOutput = 0.08;

    /** Bag motors stall hard; keep the current limit low. */
    public static final int kCurrentLimitAmps = 20;

    /**
     * CAN ID of the separate Falcon 500 that the limit switches are wired into. The turret motor
     * itself is the Bag motor on the Talon SRX above; the Falcon is only used to read the switches.
     */
    public static final int kLimitSwitchCanId = 11;

    /**
     * Set false to ignore the limit switches entirely (code and Talon). Only for testing: with
     * them off, nothing stops the turret from winding up the camera cable.
     */
    public static final boolean kLimitSwitchesEnabled = true;

    /**
     * Set true if the switches are wired normally closed (C + NC terminals). If both
     * Turret/ForwardLimit and Turret/ReverseLimit read true when neither switch is pressed, the
     * wiring is the opposite of this setting: flip it.
     */
    public static final boolean kLimitSwitchesNormallyClosed = false;

    /**
     * Winding resistance of the Bag motor (ohms): 12 V / 53 A stall current. A motor that isn't
     * turning draws applied volts / this, so it sets what "stalled current" is at any output.
     */
    public static final double kMotorResistanceOhms = 12.0 / 53.0;

    /**
     * Stall check, the same at every speed: measured current / the current a motor that isn't
     * turning would draw at the applied voltage. About 0 = spinning freely, 1 = not turning at all.
     * At or above this, the turret counts as stalled. Watch Turret/StallRatio: set this between its
     * value while turning normally and its value while stuck against the end.
     */
    public static final double kStallCurrentRatio = 0.85;

    /**
     * Number of readings (one per 20 ms loop) averaged for the stall check, after the motor starts
     * or changes direction. Smooths out the noisy current reading and the brief surge when the
     * motor starts moving.
     */
    public static final int kStallSamples = 15;

    /**
     * Set false to turn off stall detection and rely only on the limit switches. A false stall
     * while searching makes the turret turn around and spin away from the tag; the Driver Station
     * shows "Turret stalled" when one is detected. Turn this off if that message appears while
     * the turret isn't actually stuck.
     */
    public static final boolean kStallDetectionEnabled = true;
  }

  public static class TalonConstants {
    /** CAN ID of the Talon SRX. */
    public static final int kMotorCanId = 12;

    /** Set true to spin the Talon at {@link #kEnabledOutput} whenever the robot is enabled. */
    public static final boolean kSpinWhenEnabled = false;

    /** Percent output (-1..1) applied while the robot is enabled. */
    public static final double kEnabledOutput = 0.1;
  }

  public static class VisionConstants {
    /** Camera name exactly as shown in the PhotonVision UI. */
    public static final String kCameraName = "turret-cam";

    /** AprilTag ID to follow. Set to -1 to follow whichever tag PhotonVision picks as best. */
    public static final int kTargetTagId = -1;

    /**
     * Yaw (degrees) beyond which the tag counts as being on the left/right of the frame, which
     * sets the direction to search if it's lost. Kept small so a tag that leaves the frame quickly
     * (before getting far off-center) is still followed the right way.
     */
    public static final double kDirectionMinYawDegrees = 0.5;

    /** Seconds without a fresh detection before we consider the tag lost. */
    public static final double kTargetTimeoutSeconds = 0.25;

    /** Most camera lag (seconds) the tracking will predict ahead to make up for. */
    public static final double kMaxPredictSeconds = 0.3;
  }

  public static class TrackingConstants {
    /**
     * Extra output per degree of yaw error, added on top of TurretConstants.kMinMoveOutput. Raise
     * it to close in on the tag faster; lower it if the turret overshoots. Tune this first.
     */
    public static final double kP = 0.0005;

    /**
     * Integral gain: builds up output while the turret stays off-center. Leave 0 unless the turret
     * stops just short of center and never gets there.
     */
    public static final double kI = 0.0;

    /** Derivative gain: brakes as the turret closes in, reducing overshoot. Leave 0 until kP is tuned. */
    public static final double kD = 0.0;

    /** Yaw error (degrees) inside which the turret holds still. */
    public static final double kToleranceDegrees = 3.0;

    /**
     * Once centered, the turret stays still until yaw error exceeds this (degrees). Must be larger
     * than {@link #kToleranceDegrees}; the gap prevents hunting around the center.
     */
    public static final double kReengageDegrees = 5.0;

    /**
     * Top tracking speed, so the turret doesn't whip around. Must be above
     * TurretConstants.kMinMoveOutput or the PID has no room to change the speed.
     */
    public static final double kMaxOutput = 0.09;

    /**
     * After stopping on the tag, the turret ignores camera frames that arrive sooner than this
     * (seconds), since they were taken while it was still moving. Should be a bit more than the
     * camera lag. Raise it if the turret still swings back and forth; lower it if it's slow to
     * follow a moving tag.
     */
    public static final double kSettleSeconds = 0.25;

    /**
     * Output (0..1) used while searching for a tag. Slightly above TurretConstants.kMinMoveOutput so
     * it has enough force to press the limit switches at the ends; still slow enough for the camera
     * to spot the tag as it sweeps past. If it stalls short of a switch anyway, the stall detection
     * (TurretConstants.kStallCurrentRatio) turns it around.
     */
    public static final double kSearchOutput = 0.09;

    /**
     * Output (0..1) used to spin the turret around to the other side when the tag goes past a
     * limit switch. Lower it if the camera misses the tag while spinning.
     */
    public static final double kWrapOutput = 0.10;

    /**
     * Camera stall check while tracking: when the turret turns, the tag slides across the image.
     * If it slides slower than this (degrees/second, see Vision/YawRate) while the turret is being
     * driven, the turret isn't turning. Lower it if the turret turns around while still moving;
     * raise it if a real stall while tracking isn't caught.
     */
    public static final double kStallYawRateDegPerSec = 1.0;

    /**
     * How many new camera frames in a row must show the tag not sliding before the turret counts
     * as stalled while tracking. Counted in frames, not seconds, so it only judges real
     * measurements. Raise it if the turret turns around right after starting to move.
     */
    public static final int kStallFrames = 10;
  }
}
