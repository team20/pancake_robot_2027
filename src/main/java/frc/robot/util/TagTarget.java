package frc.robot.util;

import org.wpilib.math.geometry.Transform3d;

/**
 * A single AprilTag measurement in the camera frame, produced by the on-board
 * WPILib AprilTag pipeline (USB camera) instead of PhotonVision.
 *
 * @param id          fiducial/tag id reported by the detector
 * @param cameraToTag best 3D pose of the tag relative to the camera
 * @param yawDeg      horizontal angle of the tag in the camera frame (degrees)
 * @param distanceMeters straight-line X/Y distance to the tag (meters)
 * @param ambiguity   pose ambiguity from the orthogonal-iteration solve (0 = unique)
 */
public record TagTarget(int id, Transform3d cameraToTag, double yawDeg, double distanceMeters, double ambiguity) {
}
