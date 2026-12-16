package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import com.ctre.phoenix6.hardware.ParentDevice;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.util.Pair;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.util.Alert;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.SubsystemChecker;
import frc.robot.subsystems.drive.FastSwerve.Swerve.TxTyObservation;
import frc.robot.subsystems.vision.VisionIO.CameraID;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.TargetObservation;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.CompetitionFieldUtils.Simulation.CompetitionFieldSimulation;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.maths.TimeUtil;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.selfCheck.vision.SelfCheckingLimelight;
import frc.robot.utils.vision.LimelightHelpers;
import frc.robot.utils.vision.VisionConstants;
import frc.robot.utils.vision.VisionConstants.AITargets;

/**
 * Robot-side vision coordinator.
 *
 * <p>This subsystem deliberately supports two kinds of vision producers:
 * PhotonVision-style IO classes that hand us already-parsed target/pose records,
 * and the custom Southmoon coprocessor protocol that publishes compact NT4
 * double arrays. The rest of the robot should talk to this class instead of
 * knowing which camera backend produced a measurement.
 */
public class Vision extends SubsystemChecker {
	private final Supplier<VisionConstants.AprilTagLayoutType> aprilTagLayoutSupplier;
	private final VisionIO[] io;
	private final VisionIOInputsAutoLogged[] inputs;
	private final LoggedNetworkBoolean recordingRequest = new LoggedNetworkBoolean("/SmartDashboard/Enable Recording",
			false);
	// Cached once so periodic can dispatch each camera to the correct parser.
	private final CameraType[] cameraTypes;

	private boolean staleReading = false;
	private Pose2d lastOdomPose = new Pose2d(0, 0, new Rotation2d(0));

	private final double disconnectedTimeout = 0.5;
	private final Timer[] disconnectedTimers;
	private final Alert[] disconnectedAlerts;
	// Object detections can arrive from multiple frames/cameras. These tolerances
	// define when detections are considered the same physical target and how the
	// "preferred" target is chosen for commands.
	private static final double preferredObjectLatestFrameBucketSec = 0.02;
	private static final double preferredObjectMaxTxDeltaRad = Units.degreesToRadians(8.0);
	private static final double preferredObjectMaxTyDeltaRad = Units.degreesToRadians(6.0);
	private static final double preferredObjectMaxDistanceDeltaMeters = 0.75;
	private static final double preferredObjectMinWeightedDistanceMeters = 0.25;
	private static final double simObjectMaxVisibleDistanceMeters = 2.5;
	private static final double simObjectHalfVisibleConeRad = Units.degreesToRadians(40.0);

	public enum CameraType {
		PHOTONVISION,
		Southmoon
	}

	/** single object target plus confidence in that choice. */
	public record PreferredObjDetectObservation(
			VisionIO.ObjDetectTxyObservation observation,
			int clusterCount,
			double clusterScore) {
	}

	/** nearby object detections before one is selected. */
	private record ObjDetectCluster(
			VisionIO.ObjDetectTxyObservation representativeObservation,
			int clusterCount,
			double clusterScore) {
	}

	public Vision(Supplier<VisionConstants.AprilTagLayoutType> aprilTagLayoutSupplier, VisionIO... io) {
		this.aprilTagLayoutSupplier = aprilTagLayoutSupplier;
		this.io = io;
		this.cameraTypes = new CameraType[io.length];

		inputs = new VisionIOInputsAutoLogged[io.length];
		disconnectedTimers = new Timer[io.length];
		disconnectedAlerts = new Alert[io.length];

		for (int i = 0; i < io.length; i++) {
			inputs[i] = new VisionIOInputsAutoLogged();
			disconnectedAlerts[i] = new Alert("cameraDisconnected" + i, "", Alert.Level.HIGH);
			disconnectedTimers[i] = new Timer();
			disconnectedTimers[i].start();

			// Southmoon cameras need custom NT parsing since it IS custom; every other VisionIO is treated
			// as PhotonVision-style parsed inputs (since you better not use anything else).
			cameraTypes[i] = io[i] instanceof VisionIOSouthmoon ? CameraType.Southmoon : CameraType.PHOTONVISION;
		}

		registerSelfCheckHardware();
	}

	@Override
	protected void subsystemPeriodic() {
		long timestampNs = System.nanoTime();

		// Pull the latest IO data into AdvantageKit's loggable input objects. This is
		// the only place camera implementations should touch hardware/NT directly.
		for (int i = 0; i < io.length; i++) {

			io[i].updateInputs(inputs[i]);
			Logger.processInputs("Vision/Camera" + inputs[i].name, inputs[i]);
			Logger.recordOutput("Vision/" + inputs[i].name + "/ObjTxyCount", inputs[i].objDetectTxyObservations.length);
			// Expected field pose of the camera based on current drivetrain pose and
			// robot-to-camera transform. Use this in AdvantageScope when debugging
			// camera mounting measurements. VERY IMPORTANT TO DISABLE WHEN AT COMP, THIS IS EXPENSIVE!
			if (!Constants.isCompetition){
			Logger.recordOutput("Vision/" + inputs[i].name + "/CamPose",
					new Pose3d(RobotContainer.drivetrainS.getPose())
							.plus(GeomUtil.poseToTransform(VisionConstants.cameras[i].getPose().get())));
			}

		if (inputs[i].objDetectTxyObservations.length > 0) {
			Logger.recordOutput("Vision/" + inputs[i].name + "/LatestObjTxy",
					inputs[i].objDetectTxyObservations[inputs[i].objDetectTxyObservations.length - 1]);
		}
			}

			Logger.recordOutput("SystemStatus/Periodic/VisionInputsMS", (System.nanoTime() - timestampNs) / 1.0e6);
			Logger.recordOutput("Vision/ShootingYawTrustReductionActive", RobotContainer.shouldReduceGyroYawTrust());
			Logger.recordOutput("Vision/ShootingGyroYawTrustScale", VisionConstants.shootingGyroYawTrustScale.get());

		// Southmoon handles recording on the coprocessor. Record automatically when
		// matches start/allow manual dashboard recording for practice.
		boolean shouldRecord = RobotState.isFMSAttached() || recordingRequest.get();
		for (int i = 0; i < io.length; i++) {
			if (cameraTypes[i] == CameraType.Southmoon) {
				io[i].setRecording(shouldRecord);
			}
		}

		timestampNs = System.nanoTime();

		// Initialize logging values
		List<Pose3d> allTagPoses = new LinkedList<>();
		List<Pose3d> allRobotPoses = new LinkedList<>();
		List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
		List<Pose3d> allRobotPosesRejected = new LinkedList<>();

		Pose2d currentOdomPose = RobotContainer.drivetrainS.getPose();
		// When an odometry component barely changes, repeated accepted/rejected
		// poses may be the same physical measurement. Stop getting new poses so we don't drift away from the right spot
		staleReading = (Math.abs(currentOdomPose.getX() - lastOdomPose.getX()) < VisionConstants.maxStaleReadingXMeters
				|| Math.abs(currentOdomPose.getY() - lastOdomPose.getY()) < VisionConstants.maxStaleReadingYMeters
				|| Math.abs(currentOdomPose.getRotation().getDegrees()
						- lastOdomPose.getRotation().getDegrees()) < VisionConstants.maxStaleReadingRotation);
		Logger.recordOutput("Vision/Stale", staleReading);

		// Treat "NT connected but no frames" as a different fault than "not connected"
		boolean anyNTDisconnected = false;
		for (int i = 0; i < io.length; i++) {
			boolean hasData = inputs[i].timestamps_april.length > 0
					|| inputs[i].timestamps_obj.length > 0
					|| inputs[i].poseObservations.length > 0;

			if (hasData) {
				disconnectedTimers[i].reset();
			}

			boolean disconnected = disconnectedTimers[i].hasElapsed(disconnectedTimeout)
					|| !inputs[i].connected;

			if (disconnected) {
				String cameraName = cameraTypes[i] == CameraType.Southmoon ? "Southmoon " + i : inputs[i].name;
				disconnectedAlerts[i].setText(
						inputs[i].connected ? cameraName + " connected but not publishing frames"
								: cameraName + " disconnected");
				addFault("NO heartbeat detected from " + cameraName);
			}
			disconnectedAlerts[i].set(disconnected);
			anyNTDisconnected = anyNTDisconnected || !inputs[i].connected;
		}

		// Convert each camera's raw inputs into drivetrain measurements. AprilTag
		// pose estimates update the pose estimator; tx/ty observations are passed
		// through for aiming, object targeting, and obstacle generation.
		Map<String, TxTyObservation> allTxTyObservations = new HashMap<>();

		for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
			if (cameraTypes[cameraIndex] == CameraType.PHOTONVISION) {
				processPhotonVisionCamera(cameraIndex, allTagPoses, allRobotPoses,
						allRobotPosesAccepted, allRobotPosesRejected);
			} else {
				allTxTyObservations = processSouthmoonCamera(cameraIndex, allTagPoses, allRobotPoses,
						allRobotPosesAccepted, allRobotPosesRejected, allTxTyObservations);
			}
		}
		allTxTyObservations.values().stream().forEach((obs) -> RobotContainer.drivetrainS.addTxTyObservation(obs));
		lastOdomPose = currentOdomPose;
		// Convert detected opponent/AI robot poses into axis-aligned obstacle boxes
		// for pathfinding. Only observations with a full field pose can become
		// dynamic obstacles; raw tx/ty-only detections are not enough.
		List<Pair<Translation2d, Translation2d>> dynamicObstacles = new ArrayList<>();
		for (TxTyObservation obs : allTxTyObservations.values()) {
			if ((obs.observationName().startsWith("BLUE_") || obs.observationName().startsWith("RED_")) // only AI bots
					&& obs.objectPose().isPresent()) {

				Pose2d obsPose2d = obs.objectPose().get().toPose2d();
				double theta = obsPose2d.getRotation().getRadians();

				Translation2d center = obsPose2d.getTranslation();

				Translation2d fwd = new Translation2d(Math.cos(theta), Math.sin(theta));
				Translation2d side = new Translation2d(-Math.sin(theta), Math.cos(theta));

				double halfL = DriveConstants.kBumperToBumperLength / 2.0;
				double halfW = DriveConstants.kBumperToBumperWidth / 2.0;

				Translation2d c1 = center.plus(fwd.times(halfL)).plus(side.times(halfW));
				Translation2d c2 = center.plus(fwd.times(halfL)).plus(side.times(-halfW));
				Translation2d c3 = center.plus(fwd.times(-halfL)).plus(side.times(halfW));
				Translation2d c4 = center.plus(fwd.times(-halfL)).plus(side.times(-halfW));

				// Reduce to AABB (min/max corners)
				double minX = Math.min(Math.min(c1.getX(), c2.getX()), Math.min(c3.getX(), c4.getX()));
				double maxX = Math.max(Math.max(c1.getX(), c2.getX()), Math.max(c3.getX(), c4.getX()));
				double minY = Math.min(Math.min(c1.getY(), c2.getY()), Math.min(c3.getY(), c4.getY()));
				double maxY = Math.max(Math.max(c1.getY(), c2.getY()), Math.max(c3.getY(), c4.getY()));

				dynamicObstacles.add(
						new Pair<>(new Translation2d(minX, minY), new Translation2d(maxX, maxY)));

				Logger.recordOutput("Vision/DynamicObstacle/" + obs.observationName() + "/Min",
						new Pose2d(new Translation2d(minX, minY), new Rotation2d()));
				Logger.recordOutput("Vision/DynamicObstacle/" + obs.observationName() + "/Max",
						new Pose2d(new Translation2d(maxX, maxY), new Rotation2d()));
			}
		}
		// System.out.println("Dynamic Obstacles: " + dynamicObstacles.size());
		RobotContainer.pathFinder.setDynamicObstacles(dynamicObstacles, currentOdomPose.getTranslation());

		// Log summary data
		Logger.recordOutput("Vision/Summary/TagPoses",
				allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
		Logger.recordOutput("Vision/Summary/RobotPoses",
				allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
		Logger.recordOutput("Vision/Summary/RobotPosesAccepted",
				allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
		Logger.recordOutput("Vision/Summary/RobotPosesRejected",
				allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));
		Logger.recordOutput("Vision/FieldTrusts", VisionConstants.FieldConstants.aprilTagOffsets);
		Logger.recordOutput("SystemStatus/Periodic/VisionProcessMS",
				(System.nanoTime() - timestampNs) / 1.0e6);
	}

	/**
	 * Handles cameras whose VisionIO implementation has already converted camera
	 * results into PhotonVision-style {@link PoseObservation}s.
	 * @deprecated
	 */
	private void processPhotonVisionCamera(int cameraIndex, List<Pose3d> allTagPoses,
			List<Pose3d> allRobotPoses, List<Pose3d> allRobotPosesAccepted,
			List<Pose3d> allRobotPosesRejected) {

		List<Pose3d> tagPoses = new LinkedList<>();
		List<Pose3d> robotPoses = new LinkedList<>();
		List<Pose3d> robotPosesAccepted = new LinkedList<>();
		List<Pose3d> robotPosesRejected = new LinkedList<>();
		double averageTrust = 0.0;

		// Convert tag IDs into known field poses for logging and calculate the
		// average per-tag trust multiplier used below.
		for (int tagId : inputs[cameraIndex].tagIds) {
			var tagPose = aprilTagLayoutSupplier.get().getLayout().getTagPose(tagId);
			if (tagPose.isPresent()) {
				tagPoses.add(tagPose.get());
			}
			averageTrust += VisionConstants.FieldConstants.aprilTagOffsets[tagId - 1];
		}
		if (inputs[cameraIndex].tagIds.length > 0) {
			averageTrust /= inputs[cameraIndex].tagIds.length;
		}

		// Reject physically impossible or low-quality pose estimates before they can
		// move the drivetrain pose estimator.
		for (var observation : inputs[cameraIndex].poseObservations) {
			boolean rejectPose = shouldRejectPose(observation, averageTrust);

			robotPoses.add(observation.pose());
			if (rejectPose) {
				robotPosesRejected.add(observation.pose());
				if (!staleReading) {
					updateTagTrust(inputs[cameraIndex].tagIds, true);
				}
			} else {
				robotPosesAccepted.add(observation.pose());

				// Measurement standard deviations tell the pose estimator how much to
				// trust this vision sample. Farther tags are noisier; multiple tags are
				// more stable; tag trust raises/lowers the final weight.
				double stdDevFactor = Math.pow(observation.averageTagDistance(), 1.0)
						/ observation.tagCount();
				double linearStdDev = VisionConstants.linearStdDevBaseline * stdDevFactor;
				double angularStdDev = VisionConstants.angularStdDevBaseline * stdDevFactor;
				linearStdDev *= averageTrust;
				angularStdDev *= averageTrust;

				// Timestamp must be the camera-frame timestamp, not "now", so latency
				// compensation in the drivetrain pose estimator can work.
				addVisionMeasurement(observation.pose().toPose2d(), observation.timestamp(),
						VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));

				if (!staleReading) {
					updateTagTrust(inputs[cameraIndex].tagIds, false);
				}
			}
		}

		// Log camera data
		String cameraName = inputs[cameraIndex].name;
		Logger.recordOutput("Vision/" + cameraName + "/TagPoses",
				tagPoses.toArray(new Pose3d[tagPoses.size()]));
		Logger.recordOutput("Vision/" + cameraName + "/RobotPoses",
				robotPoses.toArray(new Pose3d[robotPoses.size()]));
		Logger.recordOutput("Vision/" + cameraName + "/RobotPosesAccepted",
				robotPosesAccepted.toArray(new Pose3d[robotPosesAccepted.size()]));
		Logger.recordOutput("Vision/" + cameraName + "/RobotPosesRejected",
				robotPosesRejected.toArray(new Pose3d[robotPosesRejected.size()]));

		allTagPoses.addAll(tagPoses);
		allRobotPoses.addAll(robotPoses);
		allRobotPosesAccepted.addAll(robotPosesAccepted);
		allRobotPosesRejected.addAll(robotPosesRejected);
	}

	/**
	 * Parses the Southmoon custom NT4 protocol.
	 *
	 * <p>Southmoon publishes compact arrays instead of full Java objects because it
	 * is a separate coprocessor process. Keeping the packet format documented here
	 * matters: the Python publisher and this parser must change together.
	 */
	private Map<String, TxTyObservation> processSouthmoonCamera(
			int cameraIndex,
			List<Pose3d> allTagPoses,
			List<Pose3d> allRobotPoses,
			List<Pose3d> allRobotPosesAccepted,
			List<Pose3d> allRobotPosesRejected, Map<String, TxTyObservation> allTxTyObservations) {

		// === APRILTAG POSE DETECTION ===
		// Packet layout for inputs.frames_april:
		// values[0] = 0 blank, 1 one camera pose, 2 two ambiguous camera poses.
		// Type 1: [1, error0, x, y, z, qw, qx, qy, qz, tag chunks...]
		// Type 2: [2, error0, pose0(7), error1, pose1(7), tag chunks...]
		// Each tag chunk is 10 numbers: tag id, 4 corner tx/ty pairs, distance.
		for (int frameIndex = 0; frameIndex < inputs[cameraIndex].timestamps_april.length; frameIndex++) {
			double timestamp = inputs[cameraIndex].timestamps_april[frameIndex];
			double[] values = inputs[cameraIndex].frames_april[frameIndex];
			// Skip blank frame
			if (values.length == 0 || values[0] == 0)
				continue;
			Pose3d cameraPose = null;
			Pose2d robotPose = null;
			boolean useVisionRotation = false;

				switch ((int) values[0]) {
					case 1 -> {
						// Multi-tag solvePnP result. Since multiple tags constrain heading,
						// this measurement is allowed to correct robot rotation.
						cameraPose = new Pose3d(
							values[2], values[3], values[4],
							new Rotation3d(new org.wpilib.math.geometry.Quaternion(values[5], values[6], values[7],
									values[8])));
					robotPose = cameraPose.toPose2d()
							.transformBy(GeomUtil
									.poseToTransform(VisionConstants.cameras[cameraIndex].getPose().get().toPose2d())
									.inverse());
					useVisionRotation = true;
					}
					case 2 -> {
						// Single-tag solvePnP can return two plausible poses. Use the lower
						// reprojection-error solution only when at least one candidate is
						// below the ambiguity threshold, and do not trust its rotation.
						double error0 = values[1];
					double error1 = values[9];
					Pose3d cameraPose0 = new Pose3d(
							values[2], values[3], values[4],
							new Rotation3d(new org.wpilib.math.geometry.Quaternion(values[5], values[6], values[7],
									values[8])));
					Pose3d cameraPose1 = new Pose3d(
							values[10], values[11], values[12],
							new Rotation3d(new org.wpilib.math.geometry.Quaternion(values[13], values[14],
									values[15], values[16])));
					Transform2d cameraToRobot = GeomUtil
							.poseToTransform(VisionConstants.cameras[cameraIndex].getPose().get().toPose2d()).inverse();
					Pose2d robotPose0 = cameraPose0.toPose2d().transformBy(cameraToRobot);
					Pose2d robotPose1 = cameraPose1.toPose2d().transformBy(cameraToRobot);

					// Select disambiguated pose
					if (error0 < VisionConstants.ambiguityThreshold ||
							error1 < VisionConstants.ambiguityThreshold) {
						if (error0 < error1 / 2) {
							cameraPose = cameraPose0;
							robotPose = robotPose0;
						}
						if (error1 < error0 / 2) {
							cameraPose = cameraPose1;
							robotPose = robotPose1;
						}
						/*
						 * Rotation2d currentRotation =
						 * RobotContainer.drivetrainS.getPose().getRotation();
						 * if (Math.abs(currentRotation.minus(robotPose0.getRotation()).getRadians()) <
						 * Math
						 * .abs(currentRotation.minus(robotPose1.getRotation()).getRadians())) {
						 * cameraPose = cameraPose0;
						 * robotPose = robotPose0;
						 * } else {
						 * cameraPose = cameraPose1;
						 * robotPose = robotPose1;
						 * }
						 */
							// Take the lower-error candidate after passing the threshold gate.
							if (error0 < error1) {
							cameraPose = cameraPose0;
							robotPose = robotPose0;
						} else {
							cameraPose = cameraPose1;
							robotPose = robotPose1;
						}
					}
				}
			}

			if (cameraPose == null || robotPose == null)
				continue;

			// Off-field check is left as a debugging hook. Uncomment the continue if
			// the coprocessor starts producing field poses outside the legal field.
			if (robotPose.getX() < 0
					|| robotPose.getX() > aprilTagLayoutSupplier.get().getLayout().getFieldLength()
					|| robotPose.getY() < 0
					|| robotPose.getY() > aprilTagLayoutSupplier.get().getLayout().getFieldWidth()) {
				// continue;
			}

			// Collect the known field poses for every tag included in this frame.
			// Tag 42 is a demo/special marker and is intentionally not trusted for
			// drivetrain odometry.
			List<Pose3d> tagPoses = new ArrayList<>();
			boolean containsDemo = false;
			for (int i = (values[0] == 1 ? 9 : 17); i < values.length; i += 10) {
				int tagId = (int) values[i];
				if (tagId == 42) {
					containsDemo = true;
					tagPoses.add(new Pose3d()); // assume 0
				} else {
					aprilTagLayoutSupplier.get().getLayout().getTagPose(tagId).ifPresent(tagPoses::add);
				}
			}
			if (tagPoses.isEmpty())
				continue;

			// Average distance to tags
			double totalDist = 0.0;
			for (Pose3d tagPose : tagPoses) {
				totalDist += tagPose.getTranslation().getDistance(cameraPose.getTranslation());
			}
			double avgDistance = totalDist / tagPoses.size();

			// Southmoon uncertainty model: farther targets get less weight, and each
			// additional tag improves confidence quickly. Single-tag ambiguous solves
			// set thetaStdDev to infinity so only x/y are fused.
			double xyStdDev = VisionConstants.linearStdDevBaseline
					* Math.pow(avgDistance, 1.2) / Math.pow(tagPoses.size(), 2.0);
			double thetaStdDev = useVisionRotation
					? VisionConstants.angularStdDevBaseline
							* Math.pow(avgDistance, 1.2) / Math.pow(tagPoses.size(), 2.0)
					: Double.POSITIVE_INFINITY;

			// Demo tags are logged for visualization but skipped for pose correction.
			allRobotPoses.add(new Pose3d(robotPose));
			if (!containsDemo)
				addVisionMeasurement(robotPose, timestamp, VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev));
			allRobotPosesAccepted.add(new Pose3d(robotPose));
			allTagPoses.addAll(tagPoses);

			// Logging
			Logger.recordOutput("Vision/" + inputs[cameraIndex].name + "/stdDev", xyStdDev);
			Logger.recordOutput("Vision/" + inputs[cameraIndex].name + "/thetaStdDev", thetaStdDev);
			Logger.recordOutput("Vision/" + inputs[cameraIndex].name + "/time", timestamp);
			Logger.recordOutput("Vision/" + inputs[cameraIndex].name + "/avgDistance", avgDistance);
			Logger.recordOutput("Vision/" + inputs[cameraIndex].name + "/RobotPose", robotPose);
			Logger.recordOutput("Vision/" + inputs[cameraIndex].name + "/TagPoses", tagPoses.toArray(Pose3d[]::new));
		}
		// === APRILTAG TX/TY DETECTION ===
		// Corner tx/ty data is useful even when the full pose estimate is rejected.
		// The drivetrain keeps only one observation per tag name; across cameras the
		// closest observation wins because it usually has less pixel/angular noise.
		Map<String, TxTyObservation> txTyObservations = new HashMap<>();
		for (int frameIndex = 0; frameIndex < inputs[cameraIndex].timestamps_april.length; frameIndex++) {
			var timestamp = inputs[cameraIndex].timestamps_april[frameIndex];
			var values = inputs[cameraIndex].frames_april[frameIndex];
			int tagEstimationDataEndIndex = switch ((int) values[0]) {
				default -> 0;
				case 1 -> 8;
				case 2 -> 16;
			};

			for (int index = tagEstimationDataEndIndex + 1; index < values.length; index += 10) {
				double[] tx = new double[4];
				double[] ty = new double[4];
				for (int i = 0; i < 4; i++) {
					tx[i] = values[index + 1 + (2 * i)];
					ty[i] = values[index + 1 + (2 * i) + 1];
				}
				int tagId = (int) values[index];
				double distance = values[index + 9];

				txTyObservations.put(
						"A" + String.valueOf(tagId), new TxTyObservation("A" + String.valueOf(tagId), cameraIndex, tx,
								ty, distance, timestamp, Optional.empty()));
			}
		}

		// Save tx ty observation data.
		for (var observation : txTyObservations.values()) {
			if (!allTxTyObservations.containsKey(observation.observationName())
					|| observation.distance() < allTxTyObservations.get(observation.observationName()).distance()) {
				allTxTyObservations.put(observation.observationName(), observation);
			}
		}
		// === OBJECT DETECTION ===
		// Legacy object packet path. The newer objdetect_txy path is parsed in
		// VisionIOSouthmoon and used by getPreferredObjDetectObservation(); this
		// block remains for object pipelines that still publish full pose packets, and handles the ones that don't.

		for (int frameIndex = 0; frameIndex < inputs[cameraIndex].timestamps_obj.length; frameIndex++) {
			double timestamp = inputs[cameraIndex].timestamps_obj[frameIndex];
			double[] frame = inputs[cameraIndex].frames_obj[frameIndex];
			for (int i = 0; i < frame.length; i += 27) {
				int classId = (int) frame[i];
				if (classId == -1) {
					// Sentinel used by the legacy publisher when no class box was found
					// but a pose packet still follows.
					double[] tx = new double[4];
					double[] ty = new double[4];
					Pose3d pose = new Pose3d(
							frame[i + 12], frame[i + 13], frame[i + 14],
							new Rotation3d(
									new org.wpilib.math.geometry.Quaternion(frame[i + 15], frame[i + 16],
											frame[i + 17],
											frame[i + 18])));
					Pose2d drivetrainPose = RobotContainer.drivetrainS.getPose();
					double distanceMag = pose.toPose2d().getTranslation()
							.getDistance(drivetrainPose.getTranslation());
					allTxTyObservations.put(
							AITargets.values()[classId].name(),
							new TxTyObservation(AITargets.values()[classId].name(), cameraIndex, tx,
									ty, distanceMag, timestamp, Optional.of(pose)));
					continue; // done with the obv
				}
				double confidence = frame[i + 1];

				if (confidence < VisionConstants.objDetectConfidenceThreshold)
					continue;

				double[] tx = new double[4];
				double[] ty = new double[4];
				for (int z = 0; z < 4; z++) {
					tx[z] = frame[i + 2 + (2 * z)];
					ty[z] = frame[i + 2 + (2 * z) + 1];
				}
				double error1 = frame[i + 11];
				double error2 = frame[i + 19];
				Pose3d rawFirstPose = new Pose3d(
						frame[i + 12], frame[i + 13], frame[i + 14],
						new Rotation3d(
								new org.wpilib.math.geometry.Quaternion(frame[i + 15], frame[i + 16], frame[i + 17],
										frame[i + 18])));
				Pose3d rawSecondPose = new Pose3d(
						frame[i + 20], frame[i + 21], frame[i + 22],
						new Rotation3d(
								new org.wpilib.math.geometry.Quaternion(frame[i + 23], frame[i + 24], frame[i + 25],
										frame[i + 26])));
				Pose3d objectPoseFirst = rawFirstPose;
				Pose3d objectPoseSecond = rawSecondPose;
				Pose2d drivetrainPose = RobotContainer.drivetrainS.getPose();
				if (VisionConstants.bumperDetection) {
					// Optional correction for detections trained on robot bumpers: shift
					// the pose from the detected bumper face toward an approximate robot
					// center before giving it to pathfinding.
					// THIS IS NOT PRECISE! IT SHOULD ONLY BE USED FOR "ATTACK" OR "AVOID"
					Translation2d separationFirst = rawFirstPose.toPose2d().getTranslation()
							.minus(drivetrainPose.getTranslation());
					double bumperHalfExtent = Units.inchesToMeters(36);
					double xOffsetFirst = Math.abs(separationFirst.getX()) > 1e-3
							? Math.copySign(bumperHalfExtent, separationFirst.getX())
							: 0.0;
					double yOffsetFirst = Math.abs(separationFirst.getY()) > 1e-3
							? Math.copySign(bumperHalfExtent, separationFirst.getY())
							: 0.0;
					Translation2d separationSecond = rawSecondPose.toPose2d().getTranslation()
							.minus(drivetrainPose.getTranslation());
					double xOffsetSecond = Math.abs(separationSecond.getX()) > 1e-3
							? Math.copySign(bumperHalfExtent, separationSecond.getX())
							: 0.0;
					double yOffsetSecond = Math.abs(separationSecond.getY()) > 1e-3
							? Math.copySign(bumperHalfExtent, separationSecond.getY())
							: 0.0;
					objectPoseFirst = rawFirstPose
							.plus(new Transform3d(xOffsetFirst, yOffsetFirst, 0.0, new Rotation3d()));
					objectPoseSecond = rawSecondPose
							.plus(new Transform3d(xOffsetSecond, yOffsetSecond, 0.0, new Rotation3d()));
				}
				double distanceMagOne = objectPoseFirst.toPose2d().getTranslation()
						.getDistance(drivetrainPose.getTranslation());
				double distanceMagTwo = objectPoseSecond.toPose2d().getTranslation()
						.getDistance(drivetrainPose.getTranslation());
				// Resolve the two possible object poses. Some object classes (basically just game pieces) have custom
				// handling; otherwise choose the lower-error pose unless a very close
				// solution needs special treatment.
				Pose3d objectPose = null;
				double distanceMag;
				if (classId == 0) {
					objectPose = objectPoseFirst;
					distanceMag = distanceMagOne;
					if (!objectPose.getTranslation().equals(Translation3d.ZERO))
						allTxTyObservations.put(AITargets.values()[classId].name(),
								new TxTyObservation(AITargets.values()[classId].name(), cameraIndex, tx,
										ty, distanceMag, timestamp, Optional.of(objectPose)));
				} else {
					if (distanceMagOne < 1 || distanceMagTwo < 1) {
						if (distanceMagOne >= distanceMagTwo) {
							objectPose = objectPoseFirst;
							distanceMag = distanceMagOne;
						} else {
							objectPose = objectPoseSecond;
							distanceMag = distanceMagTwo;
						}
					} else {
						if (error1 <= error2) {
							objectPose = objectPoseFirst;
							distanceMag = distanceMagOne;
						} else {
							objectPose = objectPoseSecond;
							distanceMag = distanceMagTwo;
						}
					}
					allTxTyObservations.put(
							AITargets.values()[classId].name(),
							new TxTyObservation(AITargets.values()[classId].name(), cameraIndex, tx,
									ty, distanceMag, timestamp, Optional.of(objectPose)));
				}

			}
		}
		return allTxTyObservations;
	}

	/**
	 * Gate a PhotonVision-style pose before it reaches the drivetrain estimator.
	 *
	 * <p>The goal is to reject measurements that are likely wrong, not just
	 * noisy. Noisy-but-possible measurements should usually be kept with larger
	 * standard deviations instead, since the Kalman filter is VERY good in that s.
	 */
	private boolean shouldRejectPose(PoseObservation observation, double averageTrust) {
		return observation.tagCount() == 0
				|| (observation.tagCount() == 1 && observation.ambiguity() > VisionConstants.ambiguityThreshold)
				|| Math.abs(observation.pose().getZ()) > VisionConstants.maxZError
				|| Math.abs(observation.pose().getRotation().toRotation2d().getDegrees()
						- RobotContainer.drivetrainS.getPose().getRotation().getDegrees()) > VisionConstants.maxYawError
				|| averageTrust < VisionConstants.FieldConstants.kFieldTagMinTrust
				|| observation.pose().getX() < 0.0
				|| observation.pose().getX() > aprilTagLayoutSupplier.get().getLayout().getFieldLength()
				|| observation.pose().getY() < 0.0
				|| observation.pose().getY() > aprilTagLayoutSupplier.get().getLayout().getFieldWidth();
	}

	/**
	 * Update per-tag trust multipliers based on accepted/rejected observations.
	 *
	 * <p>Despite the "trust" name, these values are multiplied into measurement
	 * standard deviations: 1.0 is most trusted, larger values make that tag affect
	 * odometry less.
	 */
	private void updateTagTrust(int[] tagIds, boolean rejected) {
		for (int tag : tagIds) {
			if (rejected) {
				VisionConstants.FieldConstants.aprilTagOffsets[tag - 1] = Math.min(10,
						VisionConstants.FieldConstants.aprilTagOffsets[tag - 1] + .002);
			} else {
				VisionConstants.FieldConstants.aprilTagOffsets[tag - 1] = Math.max(1,
						VisionConstants.FieldConstants.aprilTagOffsets[tag - 1] - .002);
			}
		}
	}

	/**
	 * Adds the vision measurement to the poseEstimator. This is the same as the
	 * default poseEstimator function, we just do it this way to fit our block
	 * template structure
	 */
	public void addVisionMeasurement(Pose2d pose, double timestamp,
			Matrix<N3, N1> estStdDevs) {
		RobotContainer.drivetrainS.newVisionMeasurement(pose, timestamp,
				estStdDevs);
	}

	public boolean objectVisionOkay() {
		return LimelightHelpers.getLatestResults(VisionConstants.limelightName).error == "";
	}

	private void registerSelfCheckHardware() {
		super.registerAllHardware(new ArrayList<SelfChecking>(
				List.of(new SelfCheckingLimelight(VisionConstants.limelightName))));
	}

	/**
	 * Calculates the error from the apriltag translation to the KNOWN translation
	 * of the apriltag.
	 *
	 */
	public void poseErrorApproximation(int apriltagID) {
		TargetObservation[] observations = getLatestTargetObservations();
		Pose3d targetPose = null;
		boolean hasTarget = false;
		for (int i = 0; i < observations.length; i++) {
			if (observations[i].id() == apriltagID
					&& Math.abs(TimeUtil.getLogTimeSeconds() - observations[i].timestamp()) < 1) {
				Pose3d cameraPose = VisionConstants.cameras[i].getPose().get();
				Pose3d fieldToCameraPose = new Pose3d(RobotContainer.drivetrainS.getPose())
						.transformBy(
								new Transform3d(cameraPose.getTranslation().getX(), cameraPose.getTranslation().getY(),
										cameraPose.getTranslation().getZ(), cameraPose.getRotation()));
				Pose3d fieldToTagPose = fieldToCameraPose.transformBy(observations[i].cameraToTarget());
				targetPose = fieldToTagPose;
				hasTarget = true;
				Logger.recordOutput("Vision/poseErrorTagPose" + apriltagID, targetPose);
				break;
			}
		}
		if (!hasTarget) {
			Logger.recordOutput("Vision/poseError" + apriltagID, Double.NaN);
		} else {
			Pose3d knownPose = aprilTagLayoutSupplier.get().getLayout().getTagPose(apriltagID).get();
			double error = knownPose.getTranslation().getDistance(targetPose.getTranslation());
			Logger.recordOutput("Vision/poseError" + apriltagID, error);
		}
	}

	/**
	 * Get the latest target observation from the photon vision camera
	 *
	 * @param cam the camera index, as defined in RobotContainer.java
	 */
	public TargetObservation getLatestTargetObservation(CameraID cam) {
		if (inputs[cam.ordinal()].targetObservations.length == 0) {
			return new TargetObservation(Rotation2d.fromDegrees(0), Rotation2d.fromDegrees(0), 0,
					new Transform3d(), 0.0);
		}
		return new TargetObservation(inputs[cam.ordinal()].targetObservations[0].tx(),
				inputs[cam.ordinal()].targetObservations[0].ty(), inputs[cam.ordinal()].targetObservations[0].id(),
				inputs[cam.ordinal()].targetObservations[0].cameraToTarget(),
				inputs[cam.ordinal()].targetObservations[0].timestamp());
	}

	/** Get the latest objdetect tx/ty-only observations for a Southmoon camera. */
	public VisionIO.ObjDetectTxyObservation[] getLatestObjDetectTxyObservations(CameraID cam) {
		return inputs[cam.ordinal()].objDetectTxyObservations;
	}

	/**
	 * Returns one stable object target from the latest Southmoon tx/ty detections.
	 *
	 * <p>Object models may report several overlapping boxes for the same physical
	 * game piece. This method filters by class/confidence, keeps only the latest
	 * frame bucket, clusters nearby detections, and returns a weighted average for
	 * the best cluster.
	 *
	 * @param cam camera to read
	 * @param desiredClassId class ID to require, or -1 for any class
	 */
	public Optional<PreferredObjDetectObservation> getPreferredObjDetectObservation(CameraID cam, int desiredClassId) {
		if (Constants.currentMode == Mode.SIM) {
			// Simulation creates synthetic tx/ty observations from the known field
			// object poses so commands can be tested without the Mac vision process.
			if (desiredClassId >= 0 && desiredClassId != VisionConstants.AITargets.FUEL.ordinal()) {
				return Optional.empty();
			}

			Pose2d robotPose = RobotContainer.drivetrainS.getPose();
			Pose3d cameraPose = new Pose3d(robotPose)
					.transformBy(GeomUtil.poseToTransform(VisionConstants.cameras[cam.ordinal()].getPose().get()));
			VisionIO.ObjDetectTxyObservation bestObservation = null;
			Pose2d bestFuelPose = null;
			int visibleFuelCount = 0;
			for (var gamePiece : RobotContainer.fieldSimulation.getGamePiecesByType("Fuel")) {
				if (!gamePiece.isVisibleToSimObjectDetection()) {
					continue;
				}
				Pose3d simulatedFuelPose = gamePiece.getPose3d();
				Translation3d toTargetCamera = simulatedFuelPose.getTranslation()
						.minus(cameraPose.getTranslation())
						.rotateBy(cameraPose.getRotation().inverse());
				if (toTargetCamera.getX() <= 0.0) {
					continue;
				}

				double distance = toTargetCamera.getNorm();
				if (distance > simObjectMaxVisibleDistanceMeters) {
					continue;
				}

				double yawCCW = Math.atan2(toTargetCamera.getY(), toTargetCamera.getX());
				if (Math.abs(yawCCW) > simObjectHalfVisibleConeRad) {
					continue;
				}

				double pitchDownRad = Math.atan2(
						-toTargetCamera.getZ(),
						Math.hypot(toTargetCamera.getX(), toTargetCamera.getY()));
				visibleFuelCount++;
				VisionIO.ObjDetectTxyObservation candidateObservation = new VisionIO.ObjDetectTxyObservation(
						VisionConstants.AITargets.FUEL.ordinal(),
						1.0,
						new Rotation2d(-yawCCW),
						new Rotation2d(pitchDownRad),
						distance,
						TimeUtil.getLogTimeSeconds());
				if (bestObservation == null || candidateObservation.distanceMeters() < bestObservation.distanceMeters()) {
					bestObservation = candidateObservation;
					bestFuelPose = simulatedFuelPose.toPose2d();
				}
			}

			Logger.recordOutput("Vision/Simulated/VisibleFuelCount", visibleFuelCount);
			Logger.recordOutput("Vision/Simulated/ObjectMaxDistanceMeters", simObjectMaxVisibleDistanceMeters);
			Logger.recordOutput("Vision/Simulated/ObjectHalfVisibleConeDeg",
					Units.radiansToDegrees(simObjectHalfVisibleConeRad));
			if (bestObservation == null) {
				return Optional.empty();
			}
			Logger.recordOutput("Vision/Simulated/ClosestObjDetect/Tx", bestObservation.tx().getDegrees());
			Logger.recordOutput("Vision/Simulated/ClosestObjDetect/Ty", bestObservation.ty().getDegrees());
			Logger.recordOutput("Vision/Simulated/ClosestObjDetect/Distance", bestObservation.distanceMeters());
			Logger.recordOutput("Vision/Simulated/ClosestObjDetect/TargetPose", bestFuelPose);
			return Optional.of(new PreferredObjDetectObservation(
					bestObservation,
					1,
					getPreferredObjectWeight(bestObservation)));
		}

		VisionIO.ObjDetectTxyObservation[] rawObservations = inputs[cam.ordinal()].objDetectTxyObservations;
		if (rawObservations == null || rawObservations.length == 0) {
			return Optional.empty();
		}

		ArrayList<VisionIO.ObjDetectTxyObservation> candidateObservations = new ArrayList<>();
		double newestTimestamp = Double.NEGATIVE_INFINITY;
		for (VisionIO.ObjDetectTxyObservation observation : rawObservations) {
			// First pass: drop wrong classes and low-confidence boxes.
			boolean classOk = desiredClassId < 0 || observation.classId() == desiredClassId;
			boolean confidenceOk = observation.confidence() >= VisionConstants.objDetectConfidenceThreshold;
			if (!classOk || !confidenceOk) {
				continue;
			}
			candidateObservations.add(observation);
			newestTimestamp = Math.max(newestTimestamp, observation.timestamp());
		}
		if (candidateObservations.isEmpty()) {
			return Optional.empty();
		}

		ArrayList<VisionIO.ObjDetectTxyObservation> latestFrameObservations = new ArrayList<>();
		for (VisionIO.ObjDetectTxyObservation observation : candidateObservations) {
			// NT queue draining can return a few recent frames at once. Only cluster
			// observations from the newest frame bucket so old boxes do not pull the
			// target estimate backward.
			if (newestTimestamp - observation.timestamp() <= preferredObjectLatestFrameBucketSec) {
				latestFrameObservations.add(observation);
			}
		}
		if (latestFrameObservations.isEmpty()) {
			return Optional.empty();
		}

		boolean[] visited = new boolean[latestFrameObservations.size()];
		ObjDetectCluster bestCluster = null;
		for (int i = 0; i < latestFrameObservations.size(); i++) {
			if (visited[i]) {
				continue;
			}

			LinkedList<Integer> openSet = new LinkedList<>();
			ArrayList<VisionIO.ObjDetectTxyObservation> clusterMembers = new ArrayList<>();
			openSet.add(i);
			visited[i] = true;
				while (!openSet.isEmpty()) {
					int currentIndex = openSet.removeFirst();
					VisionIO.ObjDetectTxyObservation currentObservation = latestFrameObservations.get(currentIndex);
					clusterMembers.add(currentObservation);
					for (int j = 0; j < latestFrameObservations.size(); j++) {
					if (visited[j]) {
						continue;
					}
					VisionIO.ObjDetectTxyObservation nextObservation = latestFrameObservations.get(j);
					if (areObservationsInSameCluster(currentObservation, nextObservation)) {
						visited[j] = true;
						openSet.add(j);
					}
				}
			}

			ObjDetectCluster cluster = summarizePreferredObjectCluster(clusterMembers);
			if (bestCluster == null || comparePreferredObjectClusters(cluster, bestCluster) > 0) {
				bestCluster = cluster;
			}
		}

		if (bestCluster == null) {
			return Optional.empty();
		}

		return Optional.of(new PreferredObjDetectObservation(
				bestCluster.representativeObservation(),
				bestCluster.clusterCount(),
				bestCluster.clusterScore()));
	}

	/**
	 * Get the representative observation for the preferred object cluster.
	 */
	public Optional<VisionIO.ObjDetectTxyObservation> getClosestObjDetectTxyObservation(CameraID cam) {
		return getPreferredObjDetectObservation(cam, -1)
				.map(PreferredObjDetectObservation::observation);
	}

	private boolean areObservationsInSameCluster(
			VisionIO.ObjDetectTxyObservation first,
			VisionIO.ObjDetectTxyObservation second) {
		return first.classId() == second.classId()
				&& Math.abs(first.tx().getRadians() - second.tx().getRadians()) <= preferredObjectMaxTxDeltaRad
				&& Math.abs(first.ty().getRadians() - second.ty().getRadians()) <= preferredObjectMaxTyDeltaRad
				&& Math.abs(first.distanceMeters() - second.distanceMeters()) <= preferredObjectMaxDistanceDeltaMeters;
	}

	private ObjDetectCluster summarizePreferredObjectCluster(List<VisionIO.ObjDetectTxyObservation> members) {
		double score = 0.0;
		double weightedConfidence = 0.0;
		double weightedTxRad = 0.0;
		double weightedTyRad = 0.0;
		double weightedDistanceMeters = 0.0;
		double newestTimestamp = Double.NEGATIVE_INFINITY;
		int classId = members.get(0).classId();

		for (VisionIO.ObjDetectTxyObservation member : members) {
			// Close, confident detections should pull the representative target more
			// than distant or weak detections.
			double weight = getPreferredObjectWeight(member);
			score += weight;
			weightedConfidence += weight * member.confidence();
			weightedTxRad += weight * member.tx().getRadians();
			weightedTyRad += weight * member.ty().getRadians();
			weightedDistanceMeters += weight * member.distanceMeters();
			newestTimestamp = Math.max(newestTimestamp, member.timestamp());
		}

		double safeScore = Math.max(score, 1e-9);
		VisionIO.ObjDetectTxyObservation representativeObservation = new VisionIO.ObjDetectTxyObservation(
				classId,
				weightedConfidence / safeScore,
				Rotation2d.fromRadians(weightedTxRad / safeScore),
				Rotation2d.fromRadians(weightedTyRad / safeScore),
				weightedDistanceMeters / safeScore,
				newestTimestamp);
		return new ObjDetectCluster(representativeObservation, members.size(), score);
	}

	private int comparePreferredObjectClusters(ObjDetectCluster first, ObjDetectCluster second) {
		// Higher score wins; ties prefer more detections, then closer targets, then
		// targets nearer the center of the image.
		int scoreComparison = Double.compare(first.clusterScore(), second.clusterScore());
		if (scoreComparison != 0) {
			return scoreComparison;
		}

		int countComparison = Integer.compare(first.clusterCount(), second.clusterCount());
		if (countComparison != 0) {
			return countComparison;
		}

		int distanceComparison = Double.compare(
				second.representativeObservation().distanceMeters(),
				first.representativeObservation().distanceMeters());
		if (distanceComparison != 0) {
			return distanceComparison;
		}

		return Double.compare(
				Math.abs(second.representativeObservation().tx().getRadians()),
				Math.abs(first.representativeObservation().tx().getRadians()));
	}

	private double getPreferredObjectWeight(VisionIO.ObjDetectTxyObservation observation) {
		return observation.confidence() / Math.max(observation.distanceMeters(), preferredObjectMinWeightedDistanceMeters);
	}

	/**
	 * Get all latest target observations from the photon vision cameras
	 *
	 * @return an array of target observations, in the order of the CameraID enum
	 */
	public TargetObservation[] getLatestTargetObservations() {
		TargetObservation[] observations = new TargetObservation[CameraID.values().length];
		for (CameraID cam : CameraID.values()) {
			observations[cam.ordinal()] = getLatestTargetObservation(cam);
		}
		return observations;
	}

	/**
	 * Create a field relative pose3d from a given pose3d
	 *
	 * @param robotRelativePose the pose3d of the object RELATIVE to the robot
	 * @param robotPose         the robot pose
	 * @return field relative pose3d of the object
	 */
	public static Pose3d fieldRelativePose3d(Pose3d robotRelativePose,
			Pose2d robotPose) {
		return new Pose3d(robotPose)
				.transformBy(new Transform3d(robotRelativePose.getTranslation(),
						robotRelativePose.getRotation()));
	}

	@Override
	public List<ParentDevice> getOrchestraDevices() {
		return Collections.emptyList();
	}

	@Override
	protected Command systemCheckCommand() {
		return Commands.none();
	}

	@Override
	public double getCurrent() {
		return 0;
	}

	@Override
	public HashMap<String, Double> getTemps() {
		return new HashMap<>(Map.of("NULL", 0.0));
	}

	@Override
	public void setCurrentLimit(int amps) {
		return;
	}
}
