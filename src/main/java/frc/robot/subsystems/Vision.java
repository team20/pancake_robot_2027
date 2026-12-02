package frc.robot.subsystems;

import frc.robot.util.CAN;

import frc.robot.util.Convert;
import frc.robot.util.TagTarget;

import static org.wpilib.units.Units.*;

import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;

import org.wpilib.vision.apriltag.AprilTagDetection;
import org.wpilib.vision.apriltag.AprilTagDetector;
import org.wpilib.vision.apriltag.AprilTagPoseEstimate;
import org.wpilib.vision.apriltag.AprilTagPoseEstimator;
import org.wpilib.vision.camera.CvSink;
import org.wpilib.vision.camera.MjpegServer;
import org.wpilib.vision.camera.UsbCamera;
import org.wpilib.vision.camera.VideoProperty;
import org.wpilib.vision.camera.VideoSink;
import org.wpilib.vision.camera.VideoSource;
import org.wpilib.util.PixelFormat;
import org.wpilib.vision.stream.CameraServer;

import java.util.ArrayList;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.Units;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Aim;
import frc.robot.Constants.Subsystems.VisionConstants;
import frc.robot.PoseUtils;

public class Vision extends SubsystemBase {
	private static Vision s_vision;
	private final UsbCamera m_camera;
	private final CvSink m_cvSink;
	private final AprilTagDetector m_detector = new AprilTagDetector();
	private final AprilTagPoseEstimator m_poseEstimator;
	private volatile List<TagTarget> m_targets = List.of();
	private final FieldPoseEstimator m_hubEstimator;
	private final MidpointEstimator m_midpointEstimator;
	private final PowerDistribution m_pdh = new PowerDistribution(CAN.kPort, 62, ModuleType.REV);

	/**
	 * With no PDH on the CAN bus (bench testing, or a CAN adapter with nothing wired to it) the
	 * switchable-channel write throws "CAN: Invalid Buffer" every robot loop. Warn once instead of
	 * flooding the journal; the LED ring works again as soon as a PDH answers.
	 */
	private boolean m_pdhWarned = false;

	public interface AngleDistanceEstimator {
		public double getAngle();

		public Distance getDistance();
	}

	public class FieldPoseEstimator implements AngleDistanceEstimator {
		private Pose2d m_pose;
		private Pose2d m_botPose;
		private double m_distance;
		private double m_angle;
		private LinearFilter m_distanceFilter = LinearFilter.movingAverage(5);
		private LinearFilter m_angleFilter = LinearFilter.movingAverage(5);
		private double m_angleDerivative;
		private double m_distanceDerivative;
		private Map<Integer, Long> m_blacklist = new HashMap<>();

		private boolean m_hasTargets = false;

		private final StructPublisher<Pose2d> m_estimatedPoseTopic = NetworkTableInstance.getDefault()
				.getStructTopic("Telemetry/Vision/FieldPose/Estimated Camera Pose", Pose2d.struct)
				.publish();
		private final StructPublisher<Pose2d> m_estimatedBotPoseTopic = NetworkTableInstance.getDefault()
				.getStructTopic("Telemetry/Vision/FieldPose/Estimated Robot Pose", Pose2d.struct)
				.publish();

		public void update(List<TagTarget> targets) {
			Set<Integer> m_blacklistRemove = new HashSet<>();
			for (Map.Entry<Integer, Long> tag : m_blacklist.entrySet()) {
				if (RobotController.getTime() - tag.getValue().longValue() > 1e6) {
					m_blacklistRemove.add(tag.getKey());
				}
			}
			for (int tag : m_blacklistRemove) {
				m_blacklist.remove(tag);
			}
			for (TagTarget tag : targets) {
				if (tag.ambiguity() > 0.2) {
					m_blacklist.put(tag.id(), RobotController.getTime());
				}
			}
			m_hasTargets = false;
			// Use vision-based pose if April Tags are present
			PoseUtils.estimateCamPoseStdDev(
					targets.stream().filter(
							t -> !m_blacklist.containsKey(t.id()))
							.toList())
					.ifPresentOrElse(pose -> {
						m_hasTargets = true;

						// save the camera's pose
						m_pose = pose.pose();
						// turn camera pose into bot pose
						Rotation2d angle = Rotation2d.fromDegrees(Turret.getTurret().getRobotRelativeAngle());
						Transform2d transform1 = new Transform2d(
								new Pose2d(Convert.inchesToMeters(8.25), 0, Rotation2d.ZERO), new Pose2d(0, 0, angle));
						Transform2d transform2 = new Transform2d(
								new Pose2d(0, 0, Rotation2d.ZERO),
								new Pose2d(Convert.inchesToMeters(5), 0, Rotation2d.ZERO));
						m_botPose = m_pose.transformBy(transform1).transformBy(transform2);

						// Update pose with vision
						Drive.getEstimator().addVisionMeasurement(
								m_botPose, RobotController.getTime() * 1e-6,
								MatBuilder.fill(
										Nat.N3(), Nat.N1(), 2 * pose.xStdDev() + 1, 2 * pose.yStdDev() + 1,
										2 * pose.thetaStdDev() + 1));

						/*
						 * Drive.getEstimator().addVisionMeasurement(
						 * m_botPose, RobotController.getTime() * 1e-6,
						 * MatBuilder
						 * .fill(Nat.N3(), Nat.N1(), pose.xStdDev(), pose.yStdDev(),
						 * pose.thetaStdDev()));
						 */

						// Publish vision pose and values
						m_estimatedPoseTopic.accept(pose.pose());
						Telemetry.log("Vision/FieldPose/Estimate Pose Deviation/x", pose.xStdDev());
						Telemetry.log("Vision/FieldPose/Estimate Pose Deviation/y", pose.yStdDev());
						Telemetry.log(
								"Vision/FieldPose/Estimate Pose Deviation/theta",
								pose.thetaStdDev());
					}, () -> { // Use odometry pose if tags not present
						m_botPose = Drive.getPose();
						m_estimatedBotPoseTopic.accept(m_botPose);
					});

			Telemetry
					.log(
							"Robot Relative Angle from Turret",
							Turret.getTurret().getRobotRelativeAngle());

			// Calculate angle, distance, & derivatives of both from bot to target
			// Filter values to reduce noise
			Translation2d difference = Drive.getAimTarget()
					.minus(m_botPose).getTranslation(); // pose.pose()).getTranslation();
			m_angleFilter.calculate(-difference.getAngle().orElse(Rotation2d.ZERO).getDegrees());
			m_angleDerivative = (m_angleFilter.lastValue() - m_angle) / 0.02;
			m_angle = m_angleFilter.lastValue();
			m_distanceFilter.calculate(difference.getNorm());
			m_distanceDerivative = (m_distanceFilter.lastValue() - m_distance) / 0.02;
			m_distance = m_distanceFilter.lastValue();

			// Publish values
			Telemetry.log(
					"Vision/FieldPose/Estimated Pose Angle",
					m_botPose.getRotation().getDegrees());

			Telemetry.log("Vision/FieldPose/Angle To Hub", m_angle);
			Telemetry.log("Vision/FieldPose/Distance To Hub", Convert.metersToFeet(m_distance));
			Telemetry.log(
					"Vision/FieldPose/Estimated Airtime", Aim.getShotAirtime(Convert.metersToFeet(m_distance)));

		}

		public boolean hasTargets() {
			return m_hasTargets;
		}

		public Pose2d getPose() {
			return m_botPose;
		}

		public double getAngle() {
			return m_angle;
		}

		public Distance getDistance() {
			return Meters.of(m_distance);
		}

		public LinearVelocity getDistanceDerivative() {
			return MetersPerSecond.of(m_distanceDerivative);
		}

		public AngularVelocity getAngleDerivative() {
			return DegreesPerSecond.of(m_angleDerivative);
		}
	}

	public class MidpointEstimator implements AngleDistanceEstimator {
		private double m_midpointAngle = 0;
		private double m_midpointDistance = 0;

		public void updateMidpoint(List<TagTarget> targets) {
			double minAngle = 0;
			double maxAngle = 0;
			double minDistance = 0;
			double maxDistance = 0;
			for (TagTarget target : targets) {
				if (!VisionConstants.kTrackableTags.contains(target.id()))
					continue;
				double distance = target.cameraToTag().getX();
				Telemetry.log("Tag Dist/" + target.id(), distance);
				if (minAngle == 0 && maxAngle == 0 && minDistance == 0 && maxDistance == 0) {
					minAngle = maxAngle = target.yawDeg();
					minDistance = maxDistance = distance;
				} else {
					minAngle = Math.min(target.yawDeg(), minAngle);
					maxAngle = Math.max(target.yawDeg(), maxAngle);
					minDistance = Math.min(distance, minDistance);
					maxDistance = Math.max(distance, maxDistance);
				}
			}
			// Get midpoint distance + offset to center of hub
			m_midpointDistance = (minDistance + maxDistance) / 2 + Convert.inchesToMeters(23.5);
			m_midpointAngle = (minAngle + maxAngle) / 2;

			Telemetry.log("Vision/Midpoint/Angle to Hub", m_midpointAngle);

			Telemetry.log("Vision/Midpoint/Distance to Hub", Convert.metersToFeet(m_midpointDistance));
		}

		public double getAngle() {
			return m_midpointAngle;
		}

		public Distance getDistance() {
			return Meters.of(m_midpointDistance);
		}
	}

	public Vision() {
		m_hubEstimator = new FieldPoseEstimator();
		m_midpointEstimator = new MidpointEstimator();
		if (s_vision == null) {
			s_vision = this;
		} else {
			throw new Error("Vision already instantiated");
		}

		m_camera = CameraServer.startAutomaticCapture(0);
		// MJPEG keeps 30 FPS feasible on USB 2.0; uncompressed YUYV saturates the bus.
		m_camera.setPixelFormat(PixelFormat.MJPEG);
		m_camera.setResolution(640, 480);
		m_camera.setFPS(30);
		m_camera.setConnectionStrategy(VideoSource.ConnectionStrategy.KEEP_OPEN);

		// In dim light the C170 lengthens exposure and silently drops to ~8 FPS
		// (v4l2 exposure_dynamic_framerate defaults to 1). Pin it off so the frame
		// rate stays put and only brightness suffers.
		VideoProperty dynamicFramerate = m_camera.getProperty("exposure_dynamic_framerate");
		if (dynamicFramerate != null && dynamicFramerate.isValid()) {
			dynamicFramerate.set(0);
		}

		m_cvSink = CameraServer.getVideo();

		// Dashboard stream: downscale + compress so it costs ~0.5 Mbps instead of ~4.
		// The AprilTag pipeline still gets full 640x480 from m_cvSink.
		VideoSink autoSink = CameraServer.getServer();
		if (autoSink instanceof MjpegServer streamServer) {
			streamServer.setResolution(VisionConstants.kStreamWidth, VisionConstants.kStreamHeight);
			streamServer.setFPS(VisionConstants.kStreamFPS);
			streamServer.setCompression(VisionConstants.kStreamCompression);
		}

		AprilTagDetector.Config detectorConfig = new AprilTagDetector.Config();
		detectorConfig.numThreads = 2;
		detectorConfig.quadDecimate = 2.0f;
		detectorConfig.quadSigma = 0.0f;
		detectorConfig.refineEdges = true;
		detectorConfig.decodeSharpening = 0.25;
		m_detector.addFamily("tag36h11", 1);
		m_detector.setConfig(detectorConfig);

		m_poseEstimator = new AprilTagPoseEstimator(
				new AprilTagPoseEstimator.Config(
						VisionConstants.kTagSizeMeters,
						VisionConstants.kCameraFx,
						VisionConstants.kCameraFy,
						VisionConstants.kCameraCx,
						VisionConstants.kCameraCy));

		Thread visionThread = new Thread(this::visionLoop, "VisionThread");
		visionThread.setDaemon(true);
		visionThread.start();
	}

	/** Grabs frames from the USB camera and runs AprilTag detection off the main loop. */
	private void visionLoop() {
		Mat frame = new Mat();
		Mat gray = new Mat();
		while (!Thread.currentThread().isInterrupted()) {
			if (m_cvSink.grabFrame(frame) == 0) {
				// no frame within timeout (or camera disconnected); try again
				continue;
			}
			Imgproc.cvtColor(frame, gray, Imgproc.COLOR_BGR2GRAY);
			List<TagTarget> found = new ArrayList<>();
			for (AprilTagDetection detection : m_detector.detect(gray)) {
				if (!VisionConstants.kTrackableTags.contains(detection.getId())) {
					continue;
				}
				AprilTagPoseEstimate estimate = m_poseEstimator.estimateOrthogonalIteration(detection, 50);
				if (estimate == null) {
					continue;
				}
				Transform3d cameraToTag = estimate.pose1;
				double yaw = Math.toDegrees(Math.atan2(cameraToTag.getY(), cameraToTag.getX()));
				double distance = Math.hypot(cameraToTag.getX(), cameraToTag.getY());
				found.add(new TagTarget(detection.getId(), cameraToTag, yaw, distance, estimate.getAmbiguity()));
			}
			m_targets = found;
		}
		frame.release();
		gray.release();
	}

	public static Vision getVision() {
		return s_vision;
	}

	public void periodic() {
		List<TagTarget> targets = m_targets;
		try {
			m_pdh.setSwitchableChannel(!targets.isEmpty());
		} catch (Exception e) {
			if (!m_pdhWarned) {
				m_pdhWarned = true;
				System.err.println(
						"Vision: PDH not on CAN bus, LED ring control disabled: " + e.getMessage());
			}
		}
		if (targets.isEmpty()) {
			return;
		}
		m_hubEstimator.update(targets);
		m_midpointEstimator.updateMidpoint(targets);
		Telemetry.log("Angle Derivative", m_hubEstimator.getAngleDerivative().in(DegreesPerSecond));
		Telemetry.log("Distance Derivative", m_hubEstimator.getDistanceDerivative().in(FeetPerSecond));
	}

	public MidpointEstimator getMidpointEstimator() {
		return m_midpointEstimator;
	}

	public FieldPoseEstimator getFieldPoseEstimator() {
		return m_hubEstimator;
	}
}
