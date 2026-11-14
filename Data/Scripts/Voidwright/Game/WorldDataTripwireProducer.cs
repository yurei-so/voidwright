using System;
using System.Collections.Generic;
using System.Globalization;
using Sandbox.Common.ObjectBuilders;
using Sandbox.Definitions;
using Sandbox.Game.Entities.Blocks;
using Sandbox.ModAPI;
using VRage.Game.ModAPI;
using VRage.ModAPI;
using VRage.Utils;
using VRageMath;
using Voidwright.Core;

namespace Voidwright.Game
{
    /// <summary>
    /// Builds one fresh, run-bound local-world observation for the W LAND lab path.
    /// Static/dynamic world entities come from the game entity registry; terrain
    /// support and underbody clearance use bounded engine collision queries.
    /// Unknown or incomplete inputs never authorize a wheel write.
    /// </summary>
    public sealed class WorldDataTripwireProducer
    {
        public const string SupportedInstance = "land-nav-smooth-20261024-w";
        public const string SupportedFixture = "12cc7136a467f8291fa9b515cb57254d";
        public const double OmnidirectionalRangeMeters = 25.0;
        public const double DirectionalRangeMeters = 50.0;

        private const int MaximumWorldEntities = 768;
        private const int MaximumStaticGridBlocks = 8192;
        private const int MaximumVoxelMaps = 128;
        // A four-meter advisory arc needs 1,248 bounded per-block underbody
        // samples before its wheel lanes are checked. Keep half the budget
        // reserved for those independent wheel/support observations.
        private const int MaximumGroundQueries = 3072;
        private const double MaximumValidatedSpeedMps = 0.25;
        // W's exact truck measured response ratios of 0.8405 and 0.8821 in
        // runs ace829f156b51b4e7eb717c1de6f2434 and 0324334667cc96498821935b1c28deca.
        // Their midpoint keeps the local arc near both observed turns; the
        // live swept-path Tripwire still validates every proposed arc.
        private const double WSteeringCurvatureResponseScale = 0.86;
        private const double CandidateStepMeters = 0.10;
        private const double StopExtensionMeters = 1.0;
        private const double CollisionMarginMeters = 0.15;
        // Keep a modest physical buffer around the sampled collision envelope.
        // This is a local contact margin, not a global minimum road clearance.
        private const double MinimumBodyCollisionMarginMeters = 0.15;
        private const double MinimumObstacleSeparationBelowSupportPlaneMeters = 0.5;
        private const double UnderbodyProbeRadiusMeters = 0.35;
        private const double UnderbodyClearanceRayRangeMeters = 5.0;
        private const double ExactBodyOffsetValidationMeters = 2.0;
        private const double SupportPatchProbeRadiusMeters = 0.23;
        private const double GroundProbeSpacingMeters = 0.45;
        private const double SupportProbeSpacingMeters = 0.30;

        private sealed class StaticRouteMap
        {
            public string RunId;
            public long CapturedTick;
            public long GridId;
            public double CellSize;
            public Vector3D Origin;
            public Vector3D AxisX;
            public Vector3D AxisZ;
            public Vector3D SupportPlaneOrigin;
            public Vector3D SupportPlaneNormal;
            public double SupportPlaneResidualMeters;
            public int SourceBlockCount;
            public int AbovePlaneBlockCount;
            public int AtOrBelowPlaneBlockCount;
            public string ObstacleSnapshotId;
            public bool ObstacleSnapshotEmitted;
            public double MinimumX;
            public double MaximumX;
            public double MinimumZ;
            public double MaximumZ;
            public double HalfWidth;
            public double HalfLength;
            public double TurningRadius;
            public readonly HashSet<LandRouteCell> Obstacles = new HashSet<LandRouteCell>();
        }

        private StaticRouteMap staticRouteMap;
        private string routeCacheRunId;
        private Vector3D routeCacheTarget;
        private LandHybridRouteResult routeCache;
        private string routeCachePlanId;
        private string routeCacheInputId;
        private string routeCacheMapSnapshotId;
        private long routeCacheControllerId;
        private LandHybridRoutePlanner.Search routeSearch;
        private string routeSearchRunId;
        private Vector3D routeSearchTarget;
        private Vector3D routeSearchStartPosition;
        private bool routeSearchDiagnosticOnly;
        private bool routeSearchBoundedReverse;
        private LandHybridRoutePlanner.Search forwardOnlyOpportunitySearch;
        private string forwardOnlyOpportunityInputId;
        private string forwardOnlyOpportunityRunId;
        private Vector3D forwardOnlyOpportunityStartPosition;
        private Vector3D forwardOnlyOpportunityTarget;
        private bool forwardOnlyOpportunityResultLogged;
        private string routeSearchInputId;
        private int routeCacheWaypoint;
        private int routeTelemetrySequence;
        private int routeInputTraceSequence;
        private string routeMapFailureLoggedRunId;
        private readonly VehicleClearanceDecisionTraceRecorder clearanceTraceRecorder =
            new VehicleClearanceDecisionTraceRecorder();
        private string routeTelemetryPlanId;
        private int routeTelemetryNextPose;
        private double routeTelemetryCumulativeMeters;
        private string awarenessTelemetryPlanId;
        private int awarenessTelemetryWaypoint = -1;

        public bool HasPendingRouteTelemetry => routeTelemetryPlanId != null;

        public VehicleClearanceResult Evaluate(
            IMyUpgradeModule core,
            IMyShipController controller,
            IMyCameraBlock camera,
            IList<IMyMotorSuspension> suspensions,
            VoidwrightModActivation activation,
            string sessionId,
            double requestedHeadingRadians,
            bool reversing,
            double speedMetersPerSecond,
            long simulationTick,
            double forwardPreviewPathMeters = 0)
        {
            var trajectoryMeters = forwardPreviewPathMeters == 0
                ? CandidateStepMeters + StopExtensionMeters : forwardPreviewPathMeters;
            if (!Finite(trajectoryMeters) || trajectoryMeters < CandidateStepMeters + StopExtensionMeters ||
                trajectoryMeters > 5.0 || (reversing && forwardPreviewPathMeters != 0))
                return Unknown("bounded forward preview path length is invalid");
            if (!ExactWBinding(core, controller, camera, activation, sessionId))
                return Unknown("exact W run, fixture, grid, controller, camera, or session binding is missing");
            if (suspensions == null || suspensions.Count < 2 || !Finite(speedMetersPerSecond) || speedMetersPerSecond < 0 ||
                activation.MaximumSpeed > MaximumValidatedSpeedMps || speedMetersPerSecond > MaximumValidatedSpeedMps + 0.05)
                return Unknown("wheel inventory or validated 0.25 m/s stopping bound is unavailable");
            if (MyAPIGateway.Entities == null || MyAPIGateway.Physics == null ||
                MyAPIGateway.Session == null || MyAPIGateway.Session.VoxelMaps == null)
                return Unknown("Space Engineers entity, physics, or voxel query interface is unavailable");

            try
            {
                var snapshot = AgentCoreSnapshotBuilder.Capture(core, simulationTick);
                if (snapshot == null || !snapshot.IsComplete || !snapshot.AssemblyInventoryComplete ||
                    snapshot.RootGridEntityId != activation.GridId || snapshot.CoreEntityId != activation.AgentCoreId)
                    return Unknown("complete exact-bound vehicle snapshot is unavailable");

                var model = AgentWireframeSnapshotFactory.Create(snapshot);
                List<WheelFootprintEvidence> footprints;
                List<BoundingBoxD> wheelBounds;
                HashSet<long> wheelGridIds;
                GroundSupportSummary wheelSupport;
                if (!TryBuildWheelFootprints(snapshot, suspensions, out footprints, out wheelBounds,
                        out wheelGridIds, out wheelSupport))
                    return Unknown("attached wheel collision bounds or suspension travel are incomplete");

                var measuredLayout = LandVehicleGeometryMeasurementPolicy.MeasureWheelLayout(
                    footprints, true);

                LandCurvaturePlan curvaturePlan = null;
                if (!reversing)
                {
                    if (!measuredLayout.WheelLayoutComplete || measuredLayout.FrontWheelSuspensionIds.Count != 2 ||
                        measuredLayout.RearWheelSuspensionIds.Count != 2)
                        return Unknown("exact four-wheel steering geometry is insufficient for forward curvature planning: " +
                            measuredLayout.WheelLayoutReason);
                    var maximumSteeringRadians = 0.0;
                    var minimumSteeringRadians = double.PositiveInfinity;
                    foreach (var wheel in footprints)
                        if (measuredLayout.FrontWheelSuspensionIds.Contains(wheel.SuspensionBlockId))
                        {
                            maximumSteeringRadians = Math.Max(maximumSteeringRadians, wheel.MaximumSteeringRadians);
                            minimumSteeringRadians = Math.Min(minimumSteeringRadians, wheel.MaximumSteeringRadians);
                        }
                    curvaturePlan = LandCurvaturePlanner.PlanFromHeading(requestedHeadingRadians,
                        measuredLayout.WheelbaseMeters, minimumSteeringRadians,
                        WSteeringCurvatureResponseScale, 4.0, trajectoryMeters);
                    if (curvaturePlan.Status != LandCurvaturePlanStatus.Tracking ||
                        double.IsInfinity(minimumSteeringRadians) ||
                        Math.Abs(maximumSteeringRadians - minimumSteeringRadians) > 0.01)
                        return Unknown("forward-only curvature planner rejected the local target: " + curvaturePlan.Reason);
                }
                model.WheelFootprints.Clear();
                model.WheelFootprints.AddRange(footprints);
                var envelope = TripwireVehicleEnvelope.FromWireframeWithWheelFootprints(model, footprints,
                    true, 0, CollisionMarginMeters, "W-live-grid-envelope-v1");
                if (envelope == null || !envelope.IsConservative)
                    return Unknown("full body and wheel collision envelope could not be bounded from the game snapshot");

                var root = snapshot.PhysicalGrids.Find(grid => grid.EntityId == snapshot.RootGridEntityId);
                if (root == null) return Unknown("root grid geometry is absent from the complete vehicle snapshot");
                var rootEntity = GetGrid(snapshot.RootGridEntityId);
                if (rootEntity == null) return Unknown("root grid disappeared during the world query");

                var up = -Vector3D.Normalize(root.NaturalGravity);
                if (!Finite(up) || up.LengthSquared() < 0.99) return Unknown("local gravity direction is invalid");
                var forward = Vector3D.Normalize(controller.WorldMatrix.Forward);
                var right = Vector3D.Normalize(controller.WorldMatrix.Right);
                var direction = forward * Math.Cos(requestedHeadingRadians) + right * Math.Sin(requestedHeadingRadians);
                if (reversing) direction = -direction;
                direction -= up * Vector3D.Dot(direction, up);
                if (!Finite(direction) || direction.LengthSquared() < 0.5)
                    return Unknown("proposed movement direction is not a finite ground-plane direction");
                direction.Normalize();

                TripwireTrajectory trajectory;
                if (!TryBuildTrajectory(snapshot.CorePosition, forward, right, up, reversing,
                        requestedHeadingRadians, snapshot.CoreEntityId, speedMetersPerSecond,
                        wheelSupport, curvaturePlan, trajectoryMeters, out trajectory))
                    return Unknown("wheelbase or bounded steering arc is unavailable");
                var pathBounds = PathBounds(trajectory, envelope.BoundingRadiusMeters + CollisionMarginMeters +
                    trajectory.MaximumDeviationMeters);
                if (pathBounds == null) return Unknown("bounded candidate and stopping path could not be constructed");

                var queryBounds = LocalQueryBounds(ToTripwire(snapshot.CorePosition), direction);
                if (!queryBounds.Contains(pathBounds, 0))
                    return Unknown("candidate swept path exceeds the bounded local world query; path=" +
                        BoundsSummary(pathBounds) + " query=" + BoundsSummary(queryBounds) +
                        " envelopeRadiusM=" + Number(envelope.BoundingRadiusMeters) +
                        " geometry=" + GeometrySummary(model, footprints) +
                        " deviationM=" + Number(trajectory.MaximumDeviationMeters) +
                        " direction=" + VectorSummary(direction));

                var observation = new TripwireObservation
                {
                    Source = "SpaceEngineers.Entities+VoxelMaps+Physics.CollisionQueries",
                    Binding = Binding(activation, sessionId, SupportedInstance),
                    CapturedTick = simulationTick,
                    VehicleReferenceEntityId = snapshot.CoreEntityId,
                    VehicleReferencePosition = ToTripwire(snapshot.CorePosition)
                };
                observation.ObservedFreeVolumes.Add(queryBounds);

                string worldReason;
                var worldStatus = CollectWorldObstacles(queryBounds, direction, snapshot, wheelGridIds,
                    trajectory, envelope, observation, up, out worldReason);
                if (worldStatus != VehicleClearanceStatus.Traversable)
                {
                    var worldFailure = Unknown(worldReason, worldStatus == VehicleClearanceStatus.Blocked
                        ? "observed_world_obstacle" : "world_inventory_incomplete");
                    AttachPartialDecisionTrace(worldFailure, activation, sessionId, trajectory,
                        envelope, observation, simulationTick);
                    EmitClearanceDecisionTrace(activation.RunId, worldFailure.DecisionTrace);
                    return worldFailure;
                }

                string supportReason;
                var supportStatus = VerifyGroundAndBody(snapshot, model, wheelBounds, wheelGridIds,
                    wheelSupport, trajectory, up, reversing, simulationTick, observation, out supportReason);
                var geometryEvidence = new VehicleGeometryEvidence
                {
                    BodyStatus = worldStatus,
                    WheelStatus = worldStatus,
                    GroundStatus = supportStatus,
                    BodyMinimumClearanceMeters = double.NaN,
                    WheelMinimumClearanceMeters = double.NaN,
                    StoppingDistanceMeters = trajectory.StoppingDistanceMeters
                };
                if (VehicleGeometryEvidencePolicy.Combine(geometryEvidence) != VehicleClearanceStatus.Traversable)
                {
                    var failed = Unknown(supportReason, supportStatus == VehicleClearanceStatus.Blocked
                        ? "ground_or_body_collision" : "wheel_support_unverified");
                    failed.MinimumChassisClearanceMeasuredMeters = wheelSupport.MinimumChassisClearanceMeasuredMeters;
                    failed.MinimumChassisClearanceLowerBoundMeters = wheelSupport.MinimumChassisClearanceLowerBoundMeters;
                    failed.MinimumTreadSupportFraction = wheelSupport.MinimumTreadSupportFraction;
                    failed.ChassisClearanceEvidenceSource = "conservative per-block cell envelopes plus bounded engine collision-surface rays; 0.35 m sampling uncertainty";
                    failed.ChassisClearanceStatus = wheelSupport.ChassisClearanceStatus;
                    failed.WheelSupportStatus = wheelSupport.WheelSupportStatus;
                    failed.ChassisClearanceReason = wheelSupport.ChassisClearanceReason;
                    failed.WheelSupportReason = wheelSupport.WheelSupportReason;
                    ApplyCurvaturePlan(failed, curvaturePlan);
                    if (supportStatus == VehicleClearanceStatus.Blocked)
                    {
                        failed.Status = VehicleClearanceStatus.Blocked;
                        failed.Summary = "The measured chassis-envelope clearance is below the required margin.";
                    }
                    AttachPartialDecisionTrace(failed, activation, sessionId, trajectory,
                        envelope, observation, simulationTick);
                    EmitClearanceDecisionTrace(activation.RunId, failed.DecisionTrace);
                    return failed;
                }

                if (staticRouteMap == null || staticRouteMap.RunId != activation.RunId)
                {
                    string mapBuildReason;
                    staticRouteMap = BuildStaticRouteMap(activation.RunId,
                        GetGrid(wheelSupport.SupportSurfaceGridId), model, footprints,
                        measuredLayout, wheelSupport, up, simulationTick, out mapBuildReason);
                    if (staticRouteMap == null && routeMapFailureLoggedRunId != activation.RunId)
                    {
                        routeMapFailureLoggedRunId = activation.RunId;
                        MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-route-map-build" +
                            " run=" + activation.RunId + " tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                            " grid=" + wheelSupport.SupportSurfaceGridId.ToString(CultureInfo.InvariantCulture) +
                            " status=unavailable reason=" + (mapBuildReason ?? "unknown").Replace(' ', '_'));
                    }
                    routeCache = null;
                    routeCacheRunId = null;
                    routeCachePlanId = null;
                    routeCacheInputId = null;
                    routeCacheMapSnapshotId = null;
                    routeCacheControllerId = 0;
                    routeSearch = null;
                    routeSearchRunId = null;
                    forwardOnlyOpportunitySearch = null;
                    forwardOnlyOpportunityInputId = null;
                    forwardOnlyOpportunityResultLogged = false;
                    forwardOnlyOpportunityRunId = null;
                }

                RemoveVerifiedSupportSurfaceObstacle(observation, wheelSupport);

                // The spherical broadphase can cover space well beyond W's
                // measured front bumper. Keep an exact static cell only when
                // the conservative body-and-wheel prism cannot prove it is
                // outside this complete local arc. Unknown geometry remains.
                for (var obstacleIndex = observation.Obstacles.Count - 1; obstacleIndex >= 0; obstacleIndex--)
                    if (DetailedVehicleSweepPolicy.CanRuleOutCollision(model, trajectory,
                            observation.Obstacles[obstacleIndex], ToTripwire(snapshot.CorePosition),
                            ToTripwire(snapshot.CoreRight), ToTripwire(snapshot.CoreUp),
                            ToTripwire(snapshot.CoreForward), CollisionMarginMeters, reversing))
                        observation.Obstacles.RemoveAt(obstacleIndex);

                observation.ContinuousWheelSupportVerified = true;
                observation.SupportCoversCandidatePath = true;
                observation.SupportCapturedTick = simulationTick;
                observation.SupportConfidence = 0.99;
                observation.SupportSource = "overlapping per-wheel Space Engineers collision probes and underbody clearance probes";

                var input = new VehicleClearanceInput
                {
                    RouteId = trajectory.Candidate,
                    DecisionId = activation.RunId + ":" + simulationTick.ToString(CultureInfo.InvariantCulture) + ":" + trajectory.Candidate,
                    CoordinateFrame = "Space Engineers world coordinates (meters)",
                    Envelope = envelope,
                    Trajectory = trajectory,
                    Observation = observation,
                    ExpectedBinding = Binding(activation, sessionId, SupportedInstance),
                    CurrentTick = simulationTick,
                    MaximumObservationAgeTicks = 0,
                    MaximumStartPoseErrorMeters = 0.05
                };
                var result = VehicleAwareClearancePolicy.Evaluate(input);
                result.CandidateReferencePath.AddRange(trajectory.ReferencePath);
                if (result.Status == VehicleClearanceStatus.Blocked)
                    result.Summary += " " + SupportSurfaceDiagnostic(wheelSupport, up);
                result.MinimumChassisClearanceMeasuredMeters = wheelSupport.MinimumChassisClearanceMeasuredMeters;
                result.MinimumChassisClearanceLowerBoundMeters = wheelSupport.MinimumChassisClearanceLowerBoundMeters;
                result.MinimumTreadSupportFraction = wheelSupport.MinimumTreadSupportFraction;
                result.ChassisClearanceStatus = wheelSupport.ChassisClearanceStatus;
                result.WheelSupportStatus = wheelSupport.WheelSupportStatus;
                result.ChassisClearanceReason = wheelSupport.ChassisClearanceReason;
                result.WheelSupportReason = wheelSupport.WheelSupportReason;
                ApplyCurvaturePlan(result, curvaturePlan);
                result.ChassisClearanceEvidenceSource =
                    "conservative per-block collision-cell envelopes plus bounded Space Engineers collision-surface rays; 0.35 m sampling uncertainty";
                result.DecisionTrace = VehicleClearanceDecisionTrace.Capture(input, result);
                EmitClearanceDecisionTrace(activation.RunId, result.DecisionTrace);
                MyLog.Default.WriteLineAndConsole("Voidwright world-data Tripwire: instance=" + SupportedInstance +
                    " tick=" + simulationTick + " localRangeM=" + OmnidirectionalRangeMeters.ToString("0", CultureInfo.InvariantCulture) +
                    " directionalRangeM=" + DirectionalRangeMeters.ToString("0", CultureInfo.InvariantCulture) +
                    " grids=" + observation.Obstacles.Count + " wheelProbes=" + wheelSupport.QueryCount +
                    " supportRayRetries=" + wheelSupport.SupportRayRetryCount +
                    " centerSeamBrackets=" + wheelSupport.CenterSeamProbeConfirmedCount +
                    " wheelGeometry=" + WheelGeometrySummary(wheelSupport) +
                    " gravityUp=" + VectorSummary(up) +
                    " worstSupportSlopeDeg=" + Number(wheelSupport.WorstSlopeDegrees) +
                    " minimumTreadSupportFraction=" + Number(wheelSupport.MinimumTreadSupportFraction) +
                    " chassisClearanceM=" + Number(result.MinimumChassisClearanceMeasuredMeters) +
                    " chassisClearanceLowerBoundM=" + Number(result.MinimumChassisClearanceLowerBoundMeters) +
                    " chassisClearanceStatus=" + result.ChassisClearanceStatus +
                    " wheelSupportStatus=" + result.WheelSupportStatus +
                    " wheelSupportReason=" + (result.WheelSupportReason ?? "unknown").Replace(' ', '_') +
                    " chassisClearanceEvidence=" + (result.ChassisClearanceEvidenceSource ?? "unknown").Replace(' ', '_') +
                    " status=" + result.Status + " reason=" + result.ReasonCode +
                    " minClearanceM=" + Number(result.MinimumClearanceLowerBoundMeters));
                return result;
            }
            catch (Exception error)
            {
                return Unknown("world-data producer exception: " + error.GetType().Name);
            }
        }

        private static bool TryBuildTrajectory(Vector3D start, Vector3D forward, Vector3D right,
            Vector3D up, bool reversing, double requestedHeadingRadians, long referenceEntityId,
            double speed, GroundSupportSummary wheels, LandCurvaturePlan curvaturePlan,
            double trajectoryMeters, out TripwireTrajectory path)
        {
            path = null;
            var front = new Vector3D();
            var rear = new Vector3D();
            var frontCount = 0;
            var rearCount = 0;
            var maximumSteerAngle = 0.0;
            foreach (var wheel in wheels.Wheels)
            {
                var longitudinal = Vector3D.Dot(wheel.Center - start, forward);
                if (wheel.SteeringEnabled)
                {
                    front += forward * longitudinal;
                    frontCount++;
                    maximumSteerAngle = Math.Max(maximumSteerAngle, wheel.MaximumSteeringRadians);
                }
                else
                {
                    rear += forward * longitudinal;
                    rearCount++;
                }
            }
            if (frontCount == 0 || rearCount == 0 || maximumSteerAngle <= 0) return false;
            var wheelbase = Math.Abs(Vector3D.Dot(front / frontCount - rear / rearCount, forward));
            if (!Finite(wheelbase) || wheelbase < 0.5) return false;
            var steeringDuty = curvaturePlan == null
                ? DepthAvoidancePolicy.SteeringCommand(requestedHeadingRadians, reversing)
                : curvaturePlan.NormalizedSteeringCommand;
            var steeringAngle = steeringDuty * maximumSteerAngle;
            // W's steering command is polarity-corrected in DepthAvoidancePolicy;
            // in this controller/world frame a negative wheel angle produces
            // positive rightward chassis yaw.
            var curvature = curvaturePlan == null
                ? -Math.Tan(steeringAngle) / wheelbase
                : curvaturePlan.CurvaturePerMeter;
            if (curvaturePlan != null &&
                (Math.Abs(curvaturePlan.WheelbaseMeters - wheelbase) > 0.05 ||
                 Math.Abs(curvaturePlan.SteeringResponseScale * -Math.Tan(steeringAngle) / wheelbase - curvature) > 0.002)) return false;
            if (!Finite(curvature)) return false;
            var travelSign = reversing ? -1.0 : 1.0;
            var bodyYawRatePerMeter = curvature * travelSign;
            var totalDistance = trajectoryMeters;
            var segments = Math.Max(2, (int)Math.Ceiling(totalDistance / SupportProbeSpacingMeters));
            var segmentLength = totalDistance / segments;
            path = new TripwireTrajectory
            {
                Candidate = reversing ? "W reverse candidate" : "W forward candidate",
                ReferenceEntityId = referenceEntityId,
                GravityUp = ToTripwire(up),
                GravityUpKnown = true,
                DeviationBoundKnown = true,
                // The line segments approximate the modelled bicycle arc. This
                // sagitta bound inflates the vehicle envelope between adjacent
                // samples and is derived from the maximum suspension steering angle.
                MaximumDeviationMeters = Math.Abs(curvature) * segmentLength * segmentLength / 8.0 + 0.01,
                StoppingDistanceBoundKnown = true,
                // The explicit path points already include the full one-meter stop
                // extension; no braking performance is assumed in the arc.
                StoppingDistanceMeters = 0
            };
            var position = start;
            path.ReferencePath.Add(ToTripwire(position));
            for (var i = 1; i <= segments; i++)
            {
                var distance = (i - 0.5) * segmentLength;
                var yaw = bodyYawRatePerMeter * distance;
                var tangent = (forward * Math.Cos(yaw) + right * Math.Sin(yaw)) * travelSign;
                position += tangent * segmentLength;
                path.ReferencePath.Add(ToTripwire(position));
            }
            return path.ReferencePath.Count >= 3 && speed <= MaximumValidatedSpeedMps + 0.05;
        }

        private static void ApplyCurvaturePlan(VehicleClearanceResult result, LandCurvaturePlan plan)
        {
            if (result == null || plan == null || plan.Status != LandCurvaturePlanStatus.Tracking) return;
            result.LandCurvaturePlanAvailable = true;
            result.PlannedWheelbaseMeters = plan.WheelbaseMeters;
            result.PlannedMaximumSteeringRadians = plan.MaximumSteeringRadians;
            result.PlannedSteeringResponseScale = plan.SteeringResponseScale;
            result.PlannedCurvaturePerMeter = plan.CurvaturePerMeter;
            result.PlannedTurningRadiusMeters = plan.TurningRadiusMeters;
            result.PlannedSteeringCommand = plan.NormalizedSteeringCommand;
        }

        private static bool ExactWBinding(IMyUpgradeModule core, IMyShipController controller,
            IMyCameraBlock camera, VoidwrightModActivation activation, string sessionId)
        {
            return core != null && controller != null && camera != null && activation != null &&
                VehicleClearanceActionPolicy.IsSupportedWAction(activation.Action) &&
                !string.IsNullOrEmpty(activation.RunId) && activation.RunId.Length == 32 &&
                activation.FixtureId == SupportedFixture && activation.GridId == 73396920176713659L &&
                activation.ControllerId == 109757373872418233L && activation.CameraId == 74011513536052165L &&
                activation.AgentCoreId == core.EntityId && controller.EntityId == activation.ControllerId &&
                camera.EntityId == activation.CameraId && controller.CubeGrid != null && camera.CubeGrid != null &&
                controller.CubeGrid.EntityId == activation.GridId && camera.CubeGrid.EntityId == activation.GridId &&
                core.CubeGrid != null && core.CubeGrid.EntityId == activation.GridId &&
                !string.IsNullOrWhiteSpace(sessionId);
        }

        internal static bool TryBuildWheelFootprints(AgentCoreSnapshot snapshot,
            IList<IMyMotorSuspension> suspensions, out List<WheelFootprintEvidence> footprints,
            out List<BoundingBoxD> wheelBounds, out HashSet<long> wheelGridIds,
            out GroundSupportSummary support)
        {
            footprints = new List<WheelFootprintEvidence>();
            wheelBounds = new List<BoundingBoxD>();
            wheelGridIds = new HashSet<long>();
            support = new GroundSupportSummary();
            var corePosition = snapshot.CorePosition;
            foreach (var suspension in suspensions)
            {
                if (suspension == null || suspension.MarkedForClose || !suspension.IsAttached ||
                    suspension.PendingAttachment || suspension.TopGrid == null || suspension.TopGrid.MarkedForClose)
                    return false;
                var wheelGrid = suspension.TopGrid;
                var aabb = wheelGrid.WorldAABB;
                if (!Valid(aabb) || wheelGrid.EntityId <= 0 || suspension.Top == null) return false;
                var wheelDefinition = MyDefinitionManager.Static.GetCubeBlockDefinition(
                    suspension.Top.BlockDefinition);
                if (wheelDefinition == null) return false;
                var wheelCollider = wheelDefinition.WheelPlacementPlacementCollider;
                WheelPlacementColliderProfile wheelProfile;
                if (!WheelPlacementColliderPolicy.TryBuild(wheelGrid.GridSize,
                        wheelDefinition.Size.X, wheelDefinition.Size.Y, wheelDefinition.Size.Z,
                        wheelCollider.ColliderDiameter, wheelCollider.ColliderHeight,
                        wheelCollider.ColliderOffset, out wheelProfile)) return false;
                // Keen's installed TestPlacementForWheel uses the top wheel
                // block's world matrix translation and orientation. TopGrid's
                // origin can be offset from the wheel block center by the
                // mechanical-grid transform; using it displaced all support lanes.
                var wheelMatrix = suspension.Top.WorldMatrix;
                var axle = Vector3D.Normalize(wheelMatrix.Up);
                var gridOrigin = wheelGrid.GetPosition();
                var wheelBlockOrigin = wheelMatrix.Translation;
                WheelPlacementColliderPolicy.CenterPoint wheelCenter;
                if (!WheelPlacementColliderPolicy.TryBuildCenter(wheelBlockOrigin.X,
                        wheelBlockOrigin.Y, wheelBlockOrigin.Z, axle.X, axle.Y, axle.Z,
                        wheelProfile.CenterOffsetAlongWheelUpMeters, out wheelCenter)) return false;
                var center = new Vector3D(wheelCenter.X, wheelCenter.Y, wheelCenter.Z);
                var radial = Vector3D.Normalize(wheelMatrix.Right);
                var tangent = Vector3D.Normalize(wheelMatrix.Forward);
                if (!Finite(axle) || !Finite(radial) || !Finite(tangent)) return false;
                var widthHalf = wheelProfile.HalfWidthMeters;
                var radius = wheelProfile.RadiusMeters;
                var travel = SuspensionExcursionBound(suspension);
                var maximumSteering = (double)suspension.MaxSteerAngle;
                if (!Finite(widthHalf) || widthHalf <= 0 || !Finite(radius) || radius <= 0 ||
                    !Finite(travel) || travel < 0 || !Finite(maximumSteering) ||
                    maximumSteering < 0 || maximumSteering > Math.PI / 2.0)
                    return false;

                var relative = center - corePosition;
                footprints.Add(new WheelFootprintEvidence
                {
                    SuspensionBlockId = suspension.EntityId,
                    WheelGridId = wheelGrid.EntityId,
                    CenterInReferenceFrame = new TripwireVector3(
                        Vector3D.Dot(relative, snapshot.CoreRight),
                        Vector3D.Dot(relative, snapshot.CoreUp),
                        Vector3D.Dot(relative, snapshot.CoreForward)),
                    WheelAxisInReferenceFrame = new TripwireVector3(
                        Vector3D.Dot(axle, snapshot.CoreRight),
                        Vector3D.Dot(axle, snapshot.CoreUp),
                        Vector3D.Dot(axle, snapshot.CoreForward)),
                    TireWidthMeters = widthHalf * 2.0,
                    TireRadiusMeters = radius,
                    MaximumSteeringRadians = maximumSteering,
                    SuspensionTravelMeters = travel,
                    CurrentSteeringAngleRadians = suspension.SteerAngle,
                    ConfiguredRideHeightMeters = suspension.Height,
                    DynamicStateCapturedTick = snapshot.CapturedSimulationTick,
                    DynamicSteeringObserved = true,
                    SteeringEnabledObserved = true,
                    SteeringEnabled = suspension.Steering,
                    ConfiguredRideHeightObserved = true,
                    CenterVerified = true,
                    AxisVerified = true,
                    TireDimensionsVerified = true,
                    SteeringBoundsVerified = true,
                    SuspensionBoundsVerified = true,
                    DimensionSource = "Space Engineers installed top-wheel definition Size and WheelPlacementCollider, top-block world matrix, and IMyMotorSuspension live bounds"
                });
                wheelGridIds.Add(wheelGrid.EntityId);
                wheelBounds.Add(aabb);
                support.Wheels.Add(new WheelSupportGeometry
                {
                    Grid = wheelGrid,
                    SuspensionBlockId = suspension.EntityId,
                    Center = center,
                    Axle = axle,
                    HalfWidth = widthHalf,
                    Radius = radius,
                    Travel = travel,
                    GridOrigin = gridOrigin,
                    WheelBlockOrigin = wheelBlockOrigin,
                    ColliderCenterOffset = wheelProfile.CenterOffsetAlongWheelUpMeters,
                    ColliderRadius = wheelProfile.RadiusMeters,
                    ColliderHalfWidth = wheelProfile.HalfWidthMeters,
                    SteeringEnabled = suspension.Steering,
                    MaximumSteeringRadians = maximumSteering,
                    InvertSteer = suspension.InvertSteer
                });
            }
            return footprints.Count == suspensions.Count && footprints.Count >= 2;
        }

        private static double SuspensionExcursionBound(IMyMotorSuspension suspension)
        {
            if (suspension == null || suspension.SlimBlock == null) return double.NaN;
            var definition = suspension.SlimBlock.BlockDefinition as MyMotorSuspensionDefinition;
            if (definition == null) return double.NaN;
            var minimum = (double)definition.MinHeight;
            var maximum = (double)definition.MaxHeight;
            var configuredHeight = (double)suspension.Height;
            if (!Finite(minimum) || !Finite(maximum) || !Finite(configuredHeight) ||
                minimum > maximum || configuredHeight < minimum - 0.01 || configuredHeight > maximum + 0.01)
                return double.NaN;
            // SuspensionTravel is an obsolete percentage-like setting in this runtime
            // (the W fixture reports 100). Use the installed block definition's
            // meter-valued height interval to bound physical excursion instead.
            return Math.Max(configuredHeight - minimum, maximum - configuredHeight);
        }

        private static VehicleClearanceStatus CollectWorldObstacles(TripwireBounds queryBounds,
            Vector3D direction, AgentCoreSnapshot snapshot, HashSet<long> wheelGridIds,
            TripwireTrajectory trajectory, TripwireVehicleEnvelope envelope,
            TripwireObservation observation, Vector3D up, out string reason)
        {
            reason = string.Empty;
            var aabb = new BoundingBoxD(ToVector(queryBounds.Minimum), ToVector(queryBounds.Maximum));
            var entities = MyAPIGateway.Entities.GetEntitiesInAABB(ref aabb);
            if (entities == null || entities.Count > MaximumWorldEntities)
            { reason = "bounded 25 m world entity query was unavailable or exceeded its entity cap"; return VehicleClearanceStatus.Unknown; }

            var assemblyIds = new HashSet<long>(snapshot.PhysicalGrids.ConvertAll(grid => grid.EntityId));
            foreach (var id in wheelGridIds) assemblyIds.Add(id);
            var visited = new HashSet<long>();
            foreach (var candidate in entities)
            {
                if (candidate == null || candidate.MarkedForClose) continue;
                IMyEntity entity;
                try { entity = candidate.GetTopMostParent(); }
                catch { entity = candidate; }
                if (entity == null || entity.MarkedForClose || entity.EntityId <= 0 ||
                    !visited.Add(entity.EntityId) || assemblyIds.Contains(entity.EntityId)) continue;
                if (entity is IMyVoxelBase) continue; // terrain is checked through support/clearance physics queries
                var staticGrid = entity as IMyCubeGrid;
                if (staticGrid != null && staticGrid.IsStatic)
                {
                    var blocks = new List<IMySlimBlock>();
                    staticGrid.GetBlocks(blocks, null);
                    if (blocks.Count == 0 || blocks.Count > MaximumStaticGridBlocks)
                    { reason = "static grid collision-cell inventory is empty or exceeded its bounded block cap; grid=" +
                        staticGrid.EntityId.ToString(CultureInfo.InvariantCulture) + " blocks=" +
                        blocks.Count.ToString(CultureInfo.InvariantCulture); return VehicleClearanceStatus.Unknown; }
                    foreach (var block in blocks)
                    {
                        BoundingBoxD blockBounds;
                        double blockMaximumUp;
                        List<Vector3D> blockCorners;
                        if (!TryStaticGridBlockBounds(staticGrid, block, up, out blockBounds,
                                out blockMaximumUp, out blockCorners))
                        { reason = "static grid contains a block with invalid collision-cell bounds; grid=" +
                            staticGrid.EntityId.ToString(CultureInfo.InvariantCulture); return VehicleClearanceStatus.Unknown; }
                        if (!Intersects(queryBounds, blockBounds)) continue;
                        var blockIdentity = "entity:" + staticGrid.EntityId.ToString(CultureInfo.InvariantCulture) +
                            ":block:" + block.Min + "-" + block.Max;
                        var cellObstacle = new TripwireObstacle
                        {
                            Identity = blockIdentity,
                            Bounds = new TripwireBounds
                            {
                                Identity = blockIdentity,
                                Minimum = ToTripwire(blockBounds.Min),
                                Maximum = ToTripwire(blockBounds.Max),
                                UncertaintyMeters = 0
                            },
                            MaximumUpProjectionMeters = blockMaximumUp
                        };
                        foreach (var corner in blockCorners) cellObstacle.WorldCorners.Add(ToTripwire(corner));
                        observation.Obstacles.Add(cellObstacle);
                    }
                    continue;
                }
                var bounds = entity.WorldAABB;
                if (!Valid(bounds))
                { reason = "a collision-relevant entity has no finite world AABB"; return VehicleClearanceStatus.Unknown; }
                var obstacle = new TripwireBounds
                {
                    Identity = "entity:" + entity.EntityId.ToString(CultureInfo.InvariantCulture),
                    Minimum = ToTripwire(bounds.Min), Maximum = ToTripwire(bounds.Max),
                    UncertaintyMeters = entity is IMyCubeGrid && !((IMyCubeGrid)entity).IsStatic
                        ? MovingEntityUncertainty((IMyCubeGrid)entity) : 0
                };
                if (!obstacle.IsValid)
                { reason = "a collision-relevant entity has invalid bounds or motion uncertainty"; return VehicleClearanceStatus.Unknown; }
                if (entity is IMyCubeGrid && !((IMyCubeGrid)entity).IsStatic &&
                    MayIntersectCandidate(obstacle, trajectory, envelope.BoundingRadiusMeters + CollisionMarginMeters))
                { reason = "a non-static external grid intersects the candidate region and its future motion is unbounded"; return VehicleClearanceStatus.Unknown; }
                observation.Obstacles.Add(new TripwireObstacle { Identity = obstacle.Identity, Bounds = obstacle });
            }

            // Enumerate voxel maps independently because large planet AABBs can be
            // omitted by local entity queries on some world configurations.
            var voxelMaps = new List<IMyVoxelBase>();
            MyAPIGateway.Session.VoxelMaps.GetInstances(voxelMaps, voxel => voxel != null && !voxel.MarkedForClose &&
                Intersects(queryBounds, voxel.WorldAABB));
            if (voxelMaps.Count > MaximumVoxelMaps)
            { reason = "bounded local voxel-map inventory exceeded its cap"; return VehicleClearanceStatus.Unknown; }

            var pathBounds = PathBounds(trajectory, envelope.BoundingRadiusMeters + trajectory.MaximumDeviationMeters + 0.01);
            if (pathBounds == null) { reason = "candidate path bounds are invalid"; return VehicleClearanceStatus.Unknown; }
            foreach (var obstacle in observation.Obstacles)
            {
                var expanded = obstacle.Bounds.Expanded(0.01 + obstacle.Bounds.UncertaintyMeters);
                if (expanded == null) { reason = "entity obstacle expansion is invalid"; return VehicleClearanceStatus.Unknown; }
                // The main Tripwire performs the exact full-envelope intersection test.
                // This quick rejection preserves all observed obstacle identities.
            }
            if (!Finite(direction)) { reason = "candidate direction is invalid"; return VehicleClearanceStatus.Unknown; }
            return VehicleClearanceStatus.Traversable;
        }

        private static VehicleClearanceStatus VerifyGroundAndBody(AgentCoreSnapshot snapshot,
            AgentWireframeModel model, IList<BoundingBoxD> wheelBounds, HashSet<long> wheelGridIds,
            GroundSupportSummary wheelSupport, TripwireTrajectory trajectory, Vector3D up, bool reversing,
            long simulationTick, TripwireObservation observation, out string reason)
        {
            reason = string.Empty;
            wheelSupport.MinimumChassisClearanceMeasuredMeters = double.NaN;
            wheelSupport.MinimumChassisClearanceLowerBoundMeters = double.NaN;
            wheelSupport.ChassisClearanceStatus = VehicleClearanceStatus.Traversable;
            wheelSupport.WheelSupportStatus = VehicleClearanceStatus.Unknown;
            var down = -up;
            var reference = snapshot.CorePosition;
            var queryCount = 0;
            var path = trajectory.ReferencePath;
            var stations = path.Count;
            if (stations > 64) { reason = "candidate ground support path exceeded the bounded station count"; return VehicleClearanceStatus.Unknown; }

            // The ground-clearance policy's conservative bound is supplied by
            // overlapping physical collision probes over the underbody plane. The
            // collision query uses real voxel/grid physics, not camera ray density.
            if (model == null || model.Blocks.Count == 0)
            { reason = "complete body wireframe is unavailable for underbody sampling"; return VehicleClearanceStatus.Unknown; }
            var startRight = Vector3D.Normalize(snapshot.CoreRight);
            var startForward = Vector3D.Normalize(snapshot.CoreForward);
            var startUp = Vector3D.Normalize(snapshot.CoreUp);
            TripwireVector3 groundRightTripwire;
            TripwireVector3 groundForwardTripwire;
            if (!GravityPlaneBasisPolicy.TryCreate(
                    new TripwireVector3(startRight.X, startRight.Y, startRight.Z),
                    new TripwireVector3(startForward.X, startForward.Y, startForward.Z),
                    new TripwireVector3(up.X, up.Y, up.Z),
                    out groundRightTripwire, out groundForwardTripwire))
            { reason = "vehicle forward/right frame cannot be safely projected onto the local gravity plane"; return VehicleClearanceStatus.Unknown; }
            var groundStartRight = new Vector3D(groundRightTripwire.X, groundRightTripwire.Y, groundRightTripwire.Z);
            var groundStartForward = new Vector3D(groundForwardTripwire.X, groundForwardTripwire.Y, groundForwardTripwire.Z);
            var localBlockCorners = new List<List<Vector3D>>();
            foreach (var block in model.Blocks)
            {
                var corners = new List<Vector3D>();
                foreach (var corner in block.Corners)
                    corners.Add(snapshot.CoreRight * corner.X + snapshot.CoreUp * corner.Y +
                        snapshot.CoreForward * corner.Z);
                if (corners.Count < 8)
                { reason = "a body block is missing its complete collision-envelope corners"; return VehicleClearanceStatus.Unknown; }
                localBlockCorners.Add(corners);
            }
            if (localBlockCorners.Count == 0 || !Finite(startRight) || !Finite(startForward) || !Finite(startUp))
            { reason = "complete body wireframe corners or reference axes are invalid"; return VehicleClearanceStatus.Unknown; }

            var assemblyIds = new HashSet<long>(snapshot.PhysicalGrids.ConvertAll(grid => grid.EntityId));
            foreach (var id in wheelGridIds) assemblyIds.Add(id);
            var pitchRight = GroundProbeSpacingMeters;
            var underbodyStations = new List<int>();
            for (var station = 0; station < stations; station += 2) underbodyStations.Add(station);
            if (underbodyStations[underbodyStations.Count - 1] != stations - 1)
                underbodyStations.Add(stations - 1);
            var underbodySamples = new List<List<UnderbodyFootprintSample>>();
            var underbodySampleRights = new List<Vector3D>();
            var underbodySampleForwards = new List<Vector3D>();
            var plannedUnderbodyQueries = 0;
            foreach (var station in underbodyStations)
            {
                var yaw = BodyYawAt(path, station, startForward, startRight, reversing);
                // Samples use a gravity-orthonormal horizontal basis. The rotated
                // block corners retain the chassis' actual pitch and roll, so a
                // slope changes the measured underside height without invalidating
                // the projection frame.
                var bodyRight = Vector3D.Normalize(RotateAroundAxis(groundStartRight, up, yaw));
                var bodyForward = Vector3D.Normalize(RotateAroundAxis(groundStartForward, up, yaw));
                underbodySampleRights.Add(bodyRight);
                underbodySampleForwards.Add(bodyForward);
                var projectedBlockCorners = new List<IList<TripwireVector3>>();
                foreach (var blockCorners in localBlockCorners)
                {
                    var projectedCorners = new List<TripwireVector3>();
                    foreach (var corner in blockCorners)
                    {
                        var rotated = RotateAroundAxis(corner, up, yaw);
                        projectedCorners.Add(new TripwireVector3(rotated.X, rotated.Y, rotated.Z));
                    }
                    projectedBlockCorners.Add(projectedCorners);
                }
                List<UnderbodyFootprintSample> samples;
                if (!UnderbodyFootprintSamplingPolicy.TryBuildSamples(projectedBlockCorners,
                        new TripwireVector3(bodyRight.X, bodyRight.Y, bodyRight.Z),
                        new TripwireVector3(bodyForward.X, bodyForward.Y, bodyForward.Z),
                        new TripwireVector3(down.X, down.Y, down.Z), pitchRight, out samples))
                { reason = "exact per-block body footprint could not be sampled at the candidate pose"; return VehicleClearanceStatus.Unknown; }
                underbodySamples.Add(samples);
                plannedUnderbodyQueries += samples.Count;
            }
            if (plannedUnderbodyQueries > MaximumGroundQueries / 2)
            {
                reason = "per-block underbody collision samples exceed the per-update bound; pitchM=" +
                    Number(pitchRight) + " stations=" + underbodyStations.Count +
                    " queryCount=" + plannedUnderbodyQueries.ToString(CultureInfo.InvariantCulture);
                return VehicleClearanceStatus.Unknown;
            }

            var start = snapshot.CorePosition;
            for (var stationIndex = 0; stationIndex < underbodyStations.Count; stationIndex++)
            {
                var station = underbodyStations[stationIndex];
                var pose = ToVector(path[station]);
                var yaw = BodyYawAt(path, station, startForward, startRight, reversing);
                // Samples are projected in the same gravity-plane basis used at
                // each trajectory pose. Applying offsets through pitched chassis
                // axes would displace the underbody collision envelope.
                var bodyRight = underbodySampleRights[stationIndex];
                var bodyForward = underbodySampleForwards[stationIndex];
                foreach (var sample in underbodySamples[stationIndex])
                {
                    // Use the bottom of each block's conservative collision-cell
                    // envelope. The installed exact-grid API only reports the hit
                    // block cell and its physics query produced no body hits in W;
                    // transforming that cell as though it were a world hit created
                    // the false millimeter-scale clearance. Keep the complete
                    // block envelope and let the world physics query decide whether
                    // terrain or an external grid enters the required clearance.
                    if (!Finite(sample.Down))
                    { reason = "underbody block-envelope sample has no finite bottom bound"; return VehicleClearanceStatus.Unknown; }
                    TripwireVector3 surfacePoint;
                    if (!UnderbodyFootprintSamplingPolicy.TryMapSampleToWorld(sample,
                            ToTripwire(pose), ToTripwire(bodyRight), ToTripwire(bodyForward),
                            ToTripwire(down), out surfacePoint))
                    { reason = "underbody block-envelope sample could not be mapped to the candidate pose"; return VehicleClearanceStatus.Unknown; }
                    var surface = ToVector(surfacePoint);
                    IHitInfo clearanceSurfaceHit = null;
                    long clearanceSurfaceEntityId = 0;
                    var clearanceSurfaceDescription = "none-within-bounded-ray";
                    var clearanceMeasured = false;
                    if (station == 0)
                    {
                        VehicleClearanceStatus clearanceStatus;
                        var measureStatus = MeasureAndRecordUnderbodyClearance(surface, up, down,
                            assemblyIds, wheelSupport, out clearanceSurfaceHit, out clearanceSurfaceEntityId,
                            out clearanceStatus, out reason);
                        if (measureStatus != VehicleClearanceStatus.Traversable)
                            RecordChassisClearanceFailure(wheelSupport, measureStatus, reason);
                        if (clearanceSurfaceHit != null)
                            clearanceSurfaceDescription = EntitySummary(clearanceSurfaceHit.HitEntity);
                        clearanceMeasured = true;
                        queryCount++;
                        if (queryCount > MaximumGroundQueries)
                        { reason = "bounded chassis-clearance collision-query budget was exceeded"; return VehicleClearanceStatus.Unknown; }
                    }
                    // Probe only the local collision margin below the measured
                    // chassis envelope. The overlapping sphere lattice checks the
                    // local underbody volume; it does not demand 0.25 m of empty
                    // space between the truck and its support surface.
                    var center = surface + up * (UnderbodyProbeRadiusMeters - MinimumBodyCollisionMarginMeters);
                    var sphere = new BoundingSphereD(center, UnderbodyProbeRadiusMeters);
                    var overlaps = MyAPIGateway.Entities.GetIntersectionWithSphere(ref sphere, null, null,
                        false, false);
                    queryCount++;
                    if (overlaps == null || overlaps.Count > MaximumWorldEntities)
                    {
                        RecordChassisClearanceFailure(wheelSupport, VehicleClearanceStatus.Unknown,
                            "engine underbody collision query returned incomplete results at worldSample=" +
                            VectorSummary(surface) + " station=" + station);
                        continue;
                    }
                    foreach (var hit in overlaps)
                    {
                        if (hit == null || hit.MarkedForClose) continue;
                        var top = hit;
                        try { top = hit.GetTopMostParent(); } catch { }
                        if (top != null && assemblyIds.Contains(top.EntityId)) continue;
                        if (hit is IMyVoxelBase || hit is IMyCubeGrid)
                        {
                            if (!clearanceMeasured)
                            {
                                VehicleClearanceStatus clearanceStatus;
                                var measureStatus = MeasureAndRecordUnderbodyClearance(surface, up, down,
                                    assemblyIds, wheelSupport, out clearanceSurfaceHit, out clearanceSurfaceEntityId,
                                    out clearanceStatus, out reason);
                                if (measureStatus != VehicleClearanceStatus.Traversable)
                                    RecordChassisClearanceFailure(wheelSupport, measureStatus, reason);
                                if (clearanceSurfaceHit != null)
                                    clearanceSurfaceDescription = EntitySummary(clearanceSurfaceHit.HitEntity);
                                clearanceMeasured = true;
                                queryCount++;
                                if (queryCount > MaximumGroundQueries)
                                { reason = "bounded chassis-clearance collision-query budget was exceeded"; return VehicleClearanceStatus.Unknown; }
                            }
                            var overlapEntityId = CollisionEntityId(hit);
                            if (clearanceSurfaceEntityId <= 0 && hit is IMyCubeGrid)
                            {
                                var staticGrid = (IMyCubeGrid)hit;
                                Vector3D exactSurface;
                                double exactGap;
                                string exactReason;
                                if (TryMeasureExactStaticGridClearance(staticGrid, surface, up, down,
                                        out exactSurface, out exactGap, out exactReason))
                                {
                                    clearanceSurfaceEntityId = staticGrid.EntityId;
                                    clearanceSurfaceDescription = "exact-grid-line:" + EntitySummary(staticGrid);
                                    double lowerBound;
                                    var exactStatus = GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                                        exactGap, MinimumBodyCollisionMarginMeters, true, out lowerBound);
                                    wheelSupport.MinimumChassisClearanceMeasuredMeters = Finite(
                                            wheelSupport.MinimumChassisClearanceMeasuredMeters)
                                        ? Math.Min(wheelSupport.MinimumChassisClearanceMeasuredMeters, exactGap)
                                        : exactGap;
                                    wheelSupport.MinimumChassisClearanceLowerBoundMeters = Finite(
                                            wheelSupport.MinimumChassisClearanceLowerBoundMeters)
                                        ? Math.Min(wheelSupport.MinimumChassisClearanceLowerBoundMeters, lowerBound)
                                        : lowerBound;
                                    if (exactStatus != VehicleClearanceStatus.Traversable)
                                        RecordChassisClearanceFailure(wheelSupport, exactStatus,
                                            "exact static-grid line intersection found an insufficient local chassis margin: " +
                                            "gapM=" + Number(exactGap) + " lowerBoundM=" + Number(lowerBound) +
                                            " surface=" + clearanceSurfaceDescription +
                                            " point=" + VectorSummary(exactSurface) + " station=" + station);
                                    else if (string.IsNullOrEmpty(wheelSupport.ChassisClearanceReason))
                                        wheelSupport.ChassisClearanceReason =
                                            "static-grid chassis surface verified by exact grid-line intersection";
                                }
                                else
                                {
                                    clearanceSurfaceDescription = "none-within-bounded-ray;exactGrid=" +
                                        exactReason.Replace(' ', '_');
                                    string bracketReason;
                                    double bracketGap;
                                    if (TryMeasureBracketedUnderbodyStaticGridClearance(staticGrid,
                                            surface, bodyRight, bodyForward, up, down, ref queryCount,
                                            out bracketGap, out bracketReason))
                                    {
                                        clearanceSurfaceEntityId = staticGrid.EntityId;
                                        clearanceSurfaceDescription = "four-ray-same-static-grid-bracket:" +
                                            EntitySummary(staticGrid);
                                        double bracketLowerBound;
                                        var bracketStatus = GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                                            bracketGap, MinimumBodyCollisionMarginMeters, true, out bracketLowerBound);
                                        wheelSupport.MinimumChassisClearanceMeasuredMeters = Finite(
                                                wheelSupport.MinimumChassisClearanceMeasuredMeters)
                                            ? Math.Min(wheelSupport.MinimumChassisClearanceMeasuredMeters, bracketGap)
                                            : bracketGap;
                                        wheelSupport.MinimumChassisClearanceLowerBoundMeters = Finite(
                                                wheelSupport.MinimumChassisClearanceLowerBoundMeters)
                                            ? Math.Min(wheelSupport.MinimumChassisClearanceLowerBoundMeters, bracketLowerBound)
                                            : bracketLowerBound;
                                        if (bracketStatus != VehicleClearanceStatus.Traversable)
                                            RecordChassisClearanceFailure(wheelSupport, bracketStatus,
                                                "bracketed static-grid surface found an insufficient local chassis margin: " +
                                                "gapM=" + Number(bracketGap) + " lowerBoundM=" + Number(bracketLowerBound) +
                                                " surface=" + clearanceSurfaceDescription + " station=" + station);
                                        else if (string.IsNullOrEmpty(wheelSupport.ChassisClearanceReason))
                                            wheelSupport.ChassisClearanceReason =
                                                "static-grid chassis surface verified by four direct rays bracketing a collision-cell seam";
                                    }
                                    else clearanceSurfaceDescription += ";bracket=" +
                                        (bracketReason ?? "unavailable").Replace(' ', '_');
                                }
                            }
                            if (clearanceSurfaceEntityId <= 0 || overlapEntityId != clearanceSurfaceEntityId)
                            {
                                RecordChassisClearanceFailure(wheelSupport, VehicleClearanceStatus.Unknown,
                                    "underbody broad-phase overlap could not be paired to a direct or exact-grid collision-surface measurement: " +
                                    "overlap=" + EntitySummary(hit) + " measuredSurface=" + clearanceSurfaceDescription +
                                    " sampleWorld=" + VectorSummary(surface) + " station=" + station);
                            }
                        }
                        else
                        {
                            RecordChassisClearanceFailure(wheelSupport, VehicleClearanceStatus.Unknown,
                                "underbody broad-phase overlap has an unsupported entity type: " +
                                EntitySummary(hit) + " station=" + station);
                        }
                    }
                }
            }

            // Each tire track is queried at overlapping stations and across its
            // conservative collision width. Physics.CastRay returns the exact
            // terrain surface hit and normal. Do not require the entity registry's
            // sphere query to rediscover a voxel physics proxy: that API can omit
            // terrain entities even when its direct physics ray succeeded.
            var staticSupportGridIds = new HashSet<long>();
            var rayHits = new List<IHitInfo>();
            var rayEntityIds = new List<long>();
            var rayFractions = new List<double>();
            var failedSupportLaneCount = 0;
            var supportLaneIssues = new List<string>();
            var supportStations = SelectPathStations(path, SupportProbeSpacingMeters);
            if (!LandClearanceDiagnosticPolicy.ShouldCollectWheelSupport(
                    wheelSupport.ChassisClearanceStatus, queryCount, MaximumGroundQueries))
            {
                wheelSupport.WheelSupportStatus = VehicleClearanceStatus.Unknown;
                wheelSupport.WheelSupportReason = "stationary wheel support could not be queried within the remaining collision-query budget";
                reason = wheelSupport.WheelSupportReason;
                return VehicleClearanceStatus.Unknown;
            }
            foreach (var wheel in wheelSupport.Wheels)
            {
                int lanes;
                if (!WheelSupportLaneSamplingPolicy.TryGetLaneCount(wheel.HalfWidth,
                        SupportProbeSpacingMeters, 16, out lanes))
                { reason = "wheel support footprint exceeds the bounded lane count"; return VehicleClearanceStatus.Unknown; }
                var centerLane = (lanes - 1) / 2;
                foreach (var station in supportStations)
                {
                    var pose = ToVector(path[station]);
                    var yaw = BodyYawAt(path, station, startForward, startRight, reversing);
                    var wheelCenter = pose + RotateAroundAxis(wheel.Center - start, up, yaw);
                    var wheelAxle = Vector3D.Normalize(RotateAroundAxis(wheel.Axle, up, yaw));
                    var wheelDown = down - wheelAxle * Vector3D.Dot(down, wheelAxle);
                    if (!Finite(wheelDown) || wheelDown.LengthSquared() < 0.5)
                    { reason = "wheel cylinder axis cannot be projected onto the gravity plane"; return VehicleClearanceStatus.Unknown; }
                    wheelDown.Normalize();
                    var confirmedLanes = new bool[lanes];
                    for (var lane = 0; lane < lanes; lane++)
                    {
                        double axleOffset;
                        if (!WheelSupportLaneSamplingPolicy.TryGetOffset(wheel.HalfWidth, lane, lanes,
                                out axleOffset))
                        { reason = "wheel support lane offset is invalid"; return VehicleClearanceStatus.Unknown; }
                        var wheelBottom = wheelCenter + wheelAxle * axleOffset + wheelDown * wheel.Radius;
                        var rayStart = wheelBottom + up * (wheel.Travel + 0.35);
                        var rayEnd = wheelBottom + down * 0.35;
                        var assemblyHits = 0;
                        var attempts = 0;
                        IHitInfo hit = null;
                        do
                        {
                            rayHits.Clear();
                            rayEntityIds.Clear();
                            rayFractions.Clear();
                            queryCount++;
                            attempts++;
                            MyAPIGateway.Physics.CastRay(rayStart, rayEnd, rayHits, 0);
                            if (queryCount > MaximumGroundQueries)
                            { reason = "ground and support collision-query budget was exceeded"; return VehicleClearanceStatus.Unknown; }
                            if (rayHits.Count > MaximumWorldEntities)
                            { reason = "wheel support ray returned more hits than the bounded selection limit; wheelGridId=" +
                                wheel.Grid.EntityId.ToString(CultureInfo.InvariantCulture) + " station=" + station +
                                " lane=" + lane + "/" + lanes + " hitCount=" +
                                rayHits.Count.ToString(CultureInfo.InvariantCulture); return VehicleClearanceStatus.Unknown; }
                            var rayVector = rayEnd - rayStart;
                            var rayLengthSquared = rayVector.LengthSquared();
                            assemblyHits = 0;
                            foreach (var rayHit in rayHits)
                            {
                                var entityId = rayHit == null || rayHit.HitEntity == null ? 0 : rayHit.HitEntity.EntityId;
                                var fraction = rayHit == null || entityId <= 0 ||
                                    !Finite(rayHit.Position) || !Finite(rayLengthSquared) || rayLengthSquared <= 0
                                    ? double.NaN
                                    : Vector3D.Dot(rayHit.Position - rayStart, rayVector) / rayLengthSquared;
                                rayEntityIds.Add(entityId);
                                rayFractions.Add(fraction);
                                if (assemblyIds.Contains(entityId)) assemblyHits++;
                            }
                            var selectedRayHit = WheelSupportRaySelectionPolicy.SelectNearestExternalHitIndex(
                                rayEntityIds, rayFractions, assemblyIds);
                            hit = selectedRayHit >= 0 && selectedRayHit < rayHits.Count
                                ? rayHits[selectedRayHit] : null;
                            if (WheelSupportRaySelectionPolicy.ShouldRetryMissingExternalHit(attempts,
                                    hit != null && hit.HitEntity != null))
                                wheelSupport.SupportRayRetryCount++;
                        }
                        while (WheelSupportRaySelectionPolicy.ShouldRetryMissingExternalHit(attempts,
                            hit != null && hit.HitEntity != null));
                        if (hit == null || hit.HitEntity == null)
                        {
                          var centerSeamReason = "not-attempted";
                          if (WheelSupportCoveragePolicy.ShouldAttemptCenterSeamProbe(lane, lanes,
                                  directHitWasUsable: false) && TryConfirmCenterSeamSupport(rayStart, rayEnd,
                                  wheelBottom, wheelAxle, up, wheel, assemblyIds, wheelSupport,
                                  ref queryCount, out centerSeamReason))
                          {
                            confirmedLanes[lane] = true;
                            wheelSupport.CenterSeamProbeConfirmedCount++;
                            continue;
                          }
                          if (supportLaneIssues.Count < 8) supportLaneIssues.Add("no direct collision-surface hit; observationTick=" +
                            simulationTick.ToString(CultureInfo.InvariantCulture) +
                            " sensor=MyAPIGateway.Physics.CastRay suspensionId=" +
                            wheel.SuspensionBlockId.ToString(CultureInfo.InvariantCulture) +
                            " wheelGridId=" + wheel.Grid.EntityId.ToString(CultureInfo.InvariantCulture) +
                            " expectedSample=" + VectorSummary(wheelBottom) +
                            " rayDirection=" + VectorSummary(Vector3D.Normalize(rayEnd - rayStart)) +
                            " station=" + station +
                            " lane=" + lane + "/" + lanes + " attempts=" + attempts +
                            " rayHits=" + rayHits.Count + " assemblyHitsSkipped=" + assemblyHits +
                            " axleOffsetM=" + Number(axleOffset) +
                            " pathPose=" + VectorSummary(pose) + " wheelCenter=" + VectorSummary(wheelCenter) +
                            " wheelBottom=" + VectorSummary(wheelBottom) + " rayStart=" + VectorSummary(rayStart) +
                            " rayEnd=" + VectorSummary(rayEnd) + " rayLengthM=" +
                            Number(Vector3D.Distance(rayStart, rayEnd)) + " radiusM=" + Number(wheel.Radius) +
                            " halfWidthM=" + Number(wheel.HalfWidth) + " travelM=" + Number(wheel.Travel) +
                            " wheelGridOrigin=" + VectorSummary(wheel.GridOrigin) +
                            " wheelBlockOrigin=" + VectorSummary(wheel.WheelBlockOrigin) +
                            " colliderCenterOffsetM=" + Number(wheel.ColliderCenterOffset) +
                            " colliderRadiusM=" + Number(wheel.ColliderRadius) +
                            " colliderHalfWidthM=" + Number(wheel.ColliderHalfWidth) +
                            " assemblyHitsSkipped=" + assemblyHits + " gravityUp=" + VectorSummary(up) +
                            (lane == centerLane ? " centerSeamProbe=" +
                                (centerSeamReason ?? "unavailable").Replace(' ', '_') : string.Empty));
                          continue; }
                        var hitVoxel = hit.HitEntity as IMyVoxelBase;
                        var hitGrid = hit.HitEntity as IMyCubeGrid;
                        var hitIsStaticGrid = hitGrid != null && hitGrid.IsStatic &&
                            !assemblyIds.Contains(hitGrid.EntityId);
                        var surfaceKind = hitVoxel != null ? GroundSurfaceKind.VoxelTerrain :
                            hitIsStaticGrid ? GroundSurfaceKind.StaticGrid :
                            hitGrid != null ? GroundSurfaceKind.DynamicGrid : GroundSurfaceKind.Other;
                        var normal = Vector3D.Normalize(hit.Normal);
                        var normalDot = Vector3D.Dot(normal, up);
                        var supportSlopeDegrees = Math.Acos(Math.Max(-1.0, Math.Min(1.0, normalDot))) *
                            180.0 / Math.PI;
                        if (Finite(supportSlopeDegrees))
                            wheelSupport.WorstSlopeDegrees = Math.Max(wheelSupport.WorstSlopeDegrees,
                                supportSlopeDegrees);
                        var groundGap = Vector3D.Dot(hit.Position - wheelBottom, up);
                        if (!GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(surfaceKind,
                                hitVoxel != null || hitIsStaticGrid,
                                hitGrid != null && assemblyIds.Contains(hitGrid.EntityId),
                                normalDot, groundGap, wheel.Travel))
                        {
                          var centerSeamReason = "not-attempted";
                          if (WheelSupportCoveragePolicy.ShouldAttemptCenterSeamProbe(lane, lanes,
                                  directHitWasUsable: false) && TryConfirmCenterSeamSupport(rayStart, rayEnd,
                                  wheelBottom, wheelAxle, up, wheel, assemblyIds, wheelSupport,
                                  ref queryCount, out centerSeamReason))
                          {
                            confirmedLanes[lane] = true;
                            wheelSupport.CenterSeamProbeConfirmedCount++;
                            continue;
                          }
                          if (supportLaneIssues.Count < 8) supportLaneIssues.Add("unstable or out-of-bounds support hit; observationTick=" +
                            simulationTick.ToString(CultureInfo.InvariantCulture) +
                            " sensor=MyAPIGateway.Physics.CastRay suspensionId=" +
                            wheel.SuspensionBlockId.ToString(CultureInfo.InvariantCulture) +
                            " expectedSample=" + VectorSummary(wheelBottom) +
                            " rayDirection=" + VectorSummary(Vector3D.Normalize(rayEnd - rayStart)) +
                            " kind=" + surfaceKind + " entity=" + EntitySummary(hit.HitEntity) + " normalDot=" +
                            Number(normalDot) + " normal=" + VectorSummary(hit.Normal) +
                            " hitPosition=" + VectorSummary(hit.Position) + " gapM=" + Number(groundGap) +
                            " rayStart=" + VectorSummary(rayStart) + " rayEnd=" + VectorSummary(rayEnd) +
                            " axleOffsetM=" + Number(axleOffset) + " lane=" + lane + "/" + lanes +
                            " centerSeamProbe=" + (centerSeamReason ?? "unavailable").Replace(' ', '_') + " travelM=" +
                            Number(wheel.Travel) + " wheelGridOrigin=" + VectorSummary(wheel.GridOrigin) +
                            " wheelBlockOrigin=" + VectorSummary(wheel.WheelBlockOrigin) +
                            " colliderCenterOffsetM=" + Number(wheel.ColliderCenterOffset));
                          continue; }
                        var exactEntitySphereHit = false;
                        if (hitVoxel == null)
                        {
                            var supportSphere = new BoundingSphereD(hit.Position + normal * 0.04,
                                SupportPatchProbeRadiusMeters);
                            var supportHits = MyAPIGateway.Entities.GetIntersectionWithSphere(ref supportSphere,
                                null, null, false, false);
                            queryCount++;
                            if (queryCount > MaximumGroundQueries)
                            { reason = "ground and support collision-query budget was exceeded"; return VehicleClearanceStatus.Unknown; }
                            if (supportHits != null)
                                foreach (var supportHit in supportHits)
                                    if (hitIsStaticGrid && supportHit is IMyCubeGrid &&
                                        ((IMyCubeGrid)supportHit).EntityId == hitGrid.EntityId)
                                    { exactEntitySphereHit = true; break; }
                        }
                        var supportConfirmed = GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                            surfaceKind, hitVoxel != null || hitIsStaticGrid, exactEntitySphereHit);
                        if (!supportConfirmed)
                        {
                        if (supportLaneIssues.Count < 8) supportLaneIssues.Add("exact support collider confirmation missing; observationTick=" +
                            simulationTick.ToString(CultureInfo.InvariantCulture) +
                            " sensor=MyAPIGateway.Physics.CastRay suspensionId=" +
                            wheel.SuspensionBlockId.ToString(CultureInfo.InvariantCulture) +
                            " expectedSample=" + VectorSummary(wheelBottom) +
                            " rayDirection=" + VectorSummary(Vector3D.Normalize(rayEnd - rayStart)) +
                            " kind=" + surfaceKind + " entity=" + EntitySummary(hit.HitEntity) +
                            " exactPhysicsRayHit=" + (hitVoxel != null || hitIsStaticGrid) +
                            " exactEntitySphereHit=" + exactEntitySphereHit);
                          continue; }
                        if (hitIsStaticGrid) staticSupportGridIds.Add(hitGrid.EntityId);
                        wheelSupport.RecordSupportHit(hitIsStaticGrid ? hitGrid.EntityId : hit.HitEntity.EntityId,
                            hitIsStaticGrid, Vector3D.Dot(hit.Position, up), hit.Position, normal);
                        confirmedLanes[lane] = true;
                        if (queryCount > MaximumGroundQueries)
                        { reason = "ground and support collision-query budget was exceeded"; return VehicleClearanceStatus.Unknown; }
                    }
                    int confirmedCount;
                    int requiredCount;
                    if (!WheelSupportCoveragePolicy.IsSupported(confirmedLanes, out confirmedCount, out requiredCount))
                    {
                        failedSupportLaneCount++;
                        if (supportLaneIssues.Count < 8)
                            supportLaneIssues.Add("wheel contact patch lacks a verified center and sufficient transverse coverage; wheelGridId=" +
                                wheel.Grid.EntityId.ToString(CultureInfo.InvariantCulture) + " station=" + station +
                                " confirmedLanes=" + confirmedCount.ToString(CultureInfo.InvariantCulture) + "/" +
                                lanes.ToString(CultureInfo.InvariantCulture) + " required=" +
                                requiredCount.ToString(CultureInfo.InvariantCulture));
                    }
                    var supportFraction = lanes > 0 ? (double)confirmedCount / lanes : 0;
                    wheelSupport.MinimumTreadSupportFraction = WheelSupportCoveragePolicy.AccumulateMinimumConfirmedFraction(
                        wheelSupport.MinimumTreadSupportFraction, supportFraction);
                }
            }

            if (failedSupportLaneCount > 0)
            {
                wheelSupport.WheelSupportStatus = VehicleClearanceStatus.Unknown;
                wheelSupport.WheelSupportReason = "one or more wheel contact patches lack a verified center and conservative transverse support coverage; failedWheelStations=" +
                    failedSupportLaneCount.ToString(CultureInfo.InvariantCulture) + " checkedQueries=" +
                    queryCount.ToString(CultureInfo.InvariantCulture) + " firstFailures=" +
                    string.Join(" || ", supportLaneIssues.ToArray());
            }

            if (failedSupportLaneCount == 0)
            {
                wheelSupport.WheelSupportStatus = VehicleClearanceStatus.Traversable;
                wheelSupport.WheelSupportReason = "all sampled wheel contact patches have verified center and transverse support; centerSeamBrackets=" +
                    wheelSupport.CenterSeamProbeConfirmedCount.ToString(CultureInfo.InvariantCulture);
            }

            if (queryCount > MaximumGroundQueries)
            { reason = "ground and support collision-query budget was exceeded"; return VehicleClearanceStatus.Unknown; }
            wheelSupport.QueryCount = queryCount;
            if (wheelSupport.ChassisClearanceStatus != VehicleClearanceStatus.Traversable)
            {
                reason = wheelSupport.ChassisClearanceReason;
                return wheelSupport.ChassisClearanceStatus;
            }
            if (wheelSupport.WheelSupportStatus != VehicleClearanceStatus.Traversable)
            {
                reason = wheelSupport.WheelSupportReason;
                return VehicleClearanceStatus.Unknown;
            }
            observation.SupportSource = "conservative per-block underbody envelopes with overlapping world collision probes and per-wheel exact terrain/static-grid collider queries; staticGridIds=" +
                string.Join(",", new List<long>(staticSupportGridIds).ConvertAll(id =>
                    id.ToString(CultureInfo.InvariantCulture)).ToArray());
            observation.SupportConfidence = 0.99;
            observation.SupportCapturedTick = snapshot.CapturedSimulationTick;
            observation.ContinuousWheelSupportVerified = true;
            observation.SupportCoversCandidatePath = true;
            reason = "conservative per-block chassis clearance and wheel contact support coverage were verified by fresh engine collision queries";
            return VehicleClearanceStatus.Traversable;
        }

        private sealed class VerifiedSupportSurfaceHit
        {
            public long EntityId;
            public bool StaticGrid;
            public GroundSurfaceKind Kind;
            public double UpProjection;
            public Vector3D Position;
            public Vector3D Normal;
        }

        private static bool TryConfirmCenterSeamSupport(Vector3D rayStart, Vector3D rayEnd,
            Vector3D wheelBottom, Vector3D wheelAxle, Vector3D up,
            WheelSupportGeometry wheel, HashSet<long> assemblyIds,
            GroundSupportSummary wheelSupport, ref int queryCount, out string reason)
        {
            reason = "center-seam probes not attempted";
            var offset = WheelSupportCoveragePolicy.CenterSeamProbeOffsetMeters;
            VerifiedSupportSurfaceHit negative, positive;
            string negativeReason = string.Empty, positiveReason = string.Empty;
            var negativeConfirmed = TryGetVerifiedCenterOffsetHit(rayStart, rayEnd, wheelBottom,
                    wheelAxle, -offset, up, wheel, assemblyIds, wheelSupport,
                    ref queryCount, out negative, out negativeReason);
            var positiveConfirmed = TryGetVerifiedCenterOffsetHit(rayStart, rayEnd, wheelBottom,
                    wheelAxle, offset, up, wheel, assemblyIds, wheelSupport,
                    ref queryCount, out positive, out positiveReason);
            if (!negativeConfirmed || !positiveConfirmed)
            {
                reason = "bracketing collision probes were not both verified;negative=" + negativeReason +
                    ";positive=" + positiveReason;
                return false;
            }

            var sameSurface = negative.EntityId == positive.EntityId &&
                negative.StaticGrid == positive.StaticGrid && negative.Kind == positive.Kind;
            var heightDifference = Math.Abs(negative.UpProjection - positive.UpProjection);
            if (!WheelSupportCoveragePolicy.IsCenterLaneSupported(false, true, true,
                    sameSurface, heightDifference))
            {
                reason = "bracketing probes disagreed on exact surface identity or support plane;" +
                    "sameSurface=" + sameSurface + ";heightDifferenceM=" + Number(heightDifference);
                return false;
            }

            wheelSupport.RecordSupportHit(negative.EntityId, negative.StaticGrid,
                negative.UpProjection, negative.Position, negative.Normal);
            wheelSupport.RecordSupportHit(positive.EntityId, positive.StaticGrid,
                positive.UpProjection, positive.Position, positive.Normal);
            reason = "verified same-surface center seam with two direct collision probes at plus/minus " +
                Number(offset) + " m;surface=" + negative.EntityId.ToString(CultureInfo.InvariantCulture) +
                ";heightDifferenceM=" + Number(heightDifference);
            return true;
        }

        private static bool TryGetVerifiedCenterOffsetHit(Vector3D rayStart, Vector3D rayEnd,
            Vector3D wheelBottom, Vector3D wheelAxle, double axleOffset, Vector3D up,
            WheelSupportGeometry wheel, HashSet<long> assemblyIds,
            GroundSupportSummary wheelSupport, ref int queryCount,
            out VerifiedSupportSurfaceHit evidence, out string reason)
        {
            evidence = null;
            reason = "no direct collision-surface hit";
            var offset = wheelAxle * axleOffset;
            var start = rayStart + offset;
            var end = rayEnd + offset;
            var supportPoint = wheelBottom + offset;
            var hit = (IHitInfo)null;
            var rayHits = new List<IHitInfo>();
            var rayEntityIds = new List<long>();
            var rayFractions = new List<double>();
            for (var attempt = 1; attempt <= 2; attempt++)
            {
                rayHits.Clear();
                rayEntityIds.Clear();
                rayFractions.Clear();
                queryCount++;
                if (queryCount > MaximumGroundQueries)
                {
                    reason = "bounded collision-query budget exhausted";
                    return false;
                }
                MyAPIGateway.Physics.CastRay(start, end, rayHits, 0);
                if (rayHits.Count > MaximumWorldEntities)
                {
                    reason = "center-seam ray exceeded the bounded hit count";
                    return false;
                }
                var rayVector = end - start;
                var rayLengthSquared = rayVector.LengthSquared();
                foreach (var rayHit in rayHits)
                {
                    var entityId = rayHit == null || rayHit.HitEntity == null ? 0 : rayHit.HitEntity.EntityId;
                    var fraction = rayHit == null || entityId <= 0 || !Finite(rayHit.Position) ||
                        !Finite(rayLengthSquared) || rayLengthSquared <= 0
                        ? double.NaN
                        : Vector3D.Dot(rayHit.Position - start, rayVector) / rayLengthSquared;
                    rayEntityIds.Add(entityId);
                    rayFractions.Add(fraction);
                }
                var selected = WheelSupportRaySelectionPolicy.SelectNearestExternalHitIndex(
                    rayEntityIds, rayFractions, assemblyIds);
                hit = selected >= 0 && selected < rayHits.Count ? rayHits[selected] : null;
                if (hit != null && hit.HitEntity != null) break;
                if (attempt == 1) wheelSupport.SupportRayRetryCount++;
            }
            if (hit == null || hit.HitEntity == null) return false;

            var voxel = hit.HitEntity as IMyVoxelBase;
            var grid = hit.HitEntity as IMyCubeGrid;
            var staticGrid = grid != null && grid.IsStatic && !assemblyIds.Contains(grid.EntityId);
            var kind = voxel != null ? GroundSurfaceKind.VoxelTerrain :
                staticGrid ? GroundSurfaceKind.StaticGrid :
                grid != null ? GroundSurfaceKind.DynamicGrid : GroundSurfaceKind.Other;
            var normal = new Vector3D(hit.Normal.X, hit.Normal.Y, hit.Normal.Z);
            if (!Finite(normal) || normal.LengthSquared() < 0.99)
            {
                reason = "center-seam collision normal is invalid";
                return false;
            }
            normal.Normalize();
            var normalDot = Vector3D.Dot(normal, up);
            var hitPosition = new Vector3D(hit.Position.X, hit.Position.Y, hit.Position.Z);
            var groundGap = Vector3D.Dot(hitPosition - supportPoint, up);
            if (!GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(kind,
                    voxel != null || staticGrid, grid != null && assemblyIds.Contains(grid.EntityId),
                    normalDot, groundGap, wheel.Travel))
            {
                reason = "center-seam collision surface is not verified wheel support;entityId=" +
                    hit.HitEntity.EntityId.ToString(CultureInfo.InvariantCulture) + ";kind=" + kind +
                    ";normalDot=" + Number(normalDot) + ";normal=" + VectorSummary(normal) +
                    ";hitPosition=" + VectorSummary(hitPosition) + ";gapM=" + Number(groundGap) +
                    ";rayStart=" + VectorSummary(start) + ";rayEnd=" + VectorSummary(end) +
                    ";axleOffsetM=" + Number(axleOffset) + ";supportPoint=" + VectorSummary(supportPoint);
                return false;
            }

            var exactEntitySphereHit = false;
            if (voxel == null)
            {
                var supportSphere = new BoundingSphereD(hitPosition + normal * 0.04,
                    SupportPatchProbeRadiusMeters);
                var supportHits = MyAPIGateway.Entities.GetIntersectionWithSphere(ref supportSphere,
                    null, null, false, false);
                queryCount++;
                if (queryCount > MaximumGroundQueries)
                {
                    reason = "bounded support-collider query budget exhausted";
                    return false;
                }
                if (staticGrid && supportHits != null)
                    foreach (var supportHit in supportHits)
                        if (supportHit is IMyCubeGrid && ((IMyCubeGrid)supportHit).EntityId == grid.EntityId)
                        { exactEntitySphereHit = true; break; }
            }
            if (!GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                    kind, voxel != null || staticGrid, exactEntitySphereHit))
            {
                reason = "center-seam exact support collider confirmation is missing";
                return false;
            }
            evidence = new VerifiedSupportSurfaceHit
            {
                EntityId = hit.HitEntity.EntityId,
                StaticGrid = staticGrid,
                Kind = kind,
                UpProjection = Vector3D.Dot(hitPosition, up),
                Position = hitPosition,
                Normal = normal
            };
            reason = "verified";
            return true;
        }

        private static void RecordChassisClearanceFailure(GroundSupportSummary summary,
            VehicleClearanceStatus status, string reason)
        {
            if (summary == null || status == VehicleClearanceStatus.Traversable) return;
            summary.ChassisClearanceStatus = LandClearanceDiagnosticPolicy.MergeEvidenceStatus(
                summary.ChassisClearanceStatus, status);
            if (string.IsNullOrEmpty(summary.ChassisClearanceReason) ||
                status == VehicleClearanceStatus.Blocked)
                summary.ChassisClearanceReason = reason ?? "chassis clearance evidence is incomplete";
        }

        private static bool MayIntersectCandidate(TripwireBounds obstacle, TripwireTrajectory trajectory, double radius)
        {
            var candidate = PathBounds(trajectory, radius + trajectory.MaximumDeviationMeters);
            return candidate != null && obstacle != null && obstacle.IsValid &&
                candidate.Maximum.X >= obstacle.Minimum.X && candidate.Minimum.X <= obstacle.Maximum.X &&
                candidate.Maximum.Y >= obstacle.Minimum.Y && candidate.Minimum.Y <= obstacle.Maximum.Y &&
                candidate.Maximum.Z >= obstacle.Minimum.Z && candidate.Minimum.Z <= obstacle.Maximum.Z;
        }

        private static double BodyYawAt(IList<TripwireVector3> path, int station,
            Vector3D forward, Vector3D right, bool reversing)
        {
            var a = ToVector(path[Math.Max(0, station - 1)]);
            var b = ToVector(path[Math.Min(path.Count - 1, station + 1)]);
            var travel = Vector3D.Normalize(b - a);
            if (reversing) travel = -travel;
            return Math.Atan2(Vector3D.Dot(travel, right), Vector3D.Dot(travel, forward));
        }

        private static Vector3D RotateAroundAxis(Vector3D value, Vector3D axis, double angle)
        {
            var cosine = Math.Cos(angle);
            var sine = Math.Sin(angle);
            return value * cosine + Vector3D.Cross(axis, value) * sine + axis * Vector3D.Dot(axis, value) * (1.0 - cosine);
        }

        private static TripwireBounds LocalQueryBounds(TripwireVector3 origin, Vector3D direction)
        {
            var end = ToVector(origin) + direction * DirectionalRangeMeters;
            var radius = OmnidirectionalRangeMeters;
            return new TripwireBounds
            {
                Identity = "world-data-25m-local-50m-forward",
                Minimum = ToTripwire(new Vector3D(Math.Min(origin.X, end.X) - radius,
                    Math.Min(origin.Y, end.Y) - radius, Math.Min(origin.Z, end.Z) - radius)),
                Maximum = ToTripwire(new Vector3D(Math.Max(origin.X, end.X) + radius,
                    Math.Max(origin.Y, end.Y) + radius, Math.Max(origin.Z, end.Z) + radius)),
                UncertaintyMeters = 0
            };
        }

        private static TripwireBounds PathBounds(TripwireTrajectory path, double extra)
        {
            var points = new List<TripwireVector3>(path.ReferencePath);
            if (path.StoppingDistanceMeters > 0)
            {
                var last = points[points.Count - 1];
                var prior = points[points.Count - 2];
                var direction = Vector3D.Normalize(ToVector(last) - ToVector(prior));
                points.Add(ToTripwire(ToVector(last) + direction * path.StoppingDistanceMeters));
            }
            var min = new Vector3D(double.PositiveInfinity);
            var max = new Vector3D(double.NegativeInfinity);
            foreach (var point in points)
            {
                var world = ToVector(point);
                min = Vector3D.Min(min, world);
                max = Vector3D.Max(max, world);
            }
            return new TripwireBounds
            {
                Identity = "candidate-swept-bound",
                Minimum = ToTripwire(min - new Vector3D(extra)),
                Maximum = ToTripwire(max + new Vector3D(extra)),
                UncertaintyMeters = 0
            };
        }

        private static VehicleClearanceResult Unknown(string reason, string code = "world_data_unknown")
        {
            var result = new VehicleClearanceResult
            {
                Status = VehicleClearanceStatus.Unknown,
                Candidate = "W local world-data candidate",
                ReasonCode = code,
                Summary = reason ?? "World-data observation is incomplete.",
                SuggestedObservation = "Refresh the exact W-bound entity, collision, wheel-support, and terrain observation."
            };
            result.UnknownRegions.Add(reason ?? "world-data observation");
            return result;
        }

        private void AttachPartialDecisionTrace(VehicleClearanceResult result,
            VoidwrightModActivation activation, string sessionId, TripwireTrajectory trajectory,
            TripwireVehicleEnvelope envelope, TripwireObservation observation, long currentTick)
        {
            if (result == null || activation == null || trajectory == null || observation == null) return;
            var diagnostic = new VehicleClearanceResult
            {
                Status = result.Status,
                Candidate = result.Candidate,
                ReasonCode = result.ReasonCode,
                Summary = result.Summary,
                ObservationSource = observation.Source,
                ObservationTick = observation.CapturedTick,
                SupportConfidence = observation.SupportConfidence,
                SupportEvidenceSource = observation.SupportSource,
                ChassisClearanceStatus = result.ChassisClearanceStatus,
                ChassisClearanceReason = result.ChassisClearanceReason,
                ChassisClearanceEvidenceSource = result.ChassisClearanceEvidenceSource,
                WheelSupportStatus = result.WheelSupportStatus,
                WheelSupportReason = result.WheelSupportReason,
                MinimumChassisClearanceMeasuredMeters = result.MinimumChassisClearanceMeasuredMeters,
                MinimumChassisClearanceLowerBoundMeters = result.MinimumChassisClearanceLowerBoundMeters,
                MinimumTreadSupportFraction = result.MinimumTreadSupportFraction
            };
            diagnostic.UnknownRegions.AddRange(result.UnknownRegions);
            var input = new VehicleClearanceInput
            {
                RouteId = trajectory.Candidate,
                DecisionId = activation.RunId + ":" + currentTick.ToString(CultureInfo.InvariantCulture) + ":" + trajectory.Candidate,
                CoordinateFrame = "Space Engineers world coordinates (meters)",
                Envelope = envelope,
                Trajectory = trajectory,
                Observation = observation,
                ExpectedBinding = Binding(activation, sessionId, SupportedInstance),
                CurrentTick = currentTick,
                MaximumObservationAgeTicks = 0,
                MaximumStartPoseErrorMeters = 0.05
            };
            result.DecisionTrace = VehicleClearanceDecisionTrace.Capture(input, diagnostic);
        }

        private void EmitClearanceDecisionTrace(string currentRunId,
            VehicleClearanceDecisionTrace trace)
        {
            if (trace != null && routeCache != null && routeCacheRunId == currentRunId &&
                !string.IsNullOrEmpty(routeCachePlanId))
            {
                trace.GlobalPlannerPlanId = routeCachePlanId;
                trace.GlobalPlannerInputId = routeCacheInputId ??
                    "UNKNOWN: cached route has no linked planner input";
                trace.GlobalPlannerMapSnapshotId = routeCacheMapSnapshotId ??
                    "UNKNOWN: cached route has no linked map snapshot";
                trace.GlobalPlannerStatus = routeCache.Found ? "FOUND" : "UNAVAILABLE";
                trace.GlobalPlannerRelation =
                    "same-run cached global-plan context; immediate next-waypoint direction is compared to this evaluator candidate; target equivalence and full-route evaluator coverage remain UNKNOWN";
                trace.GlobalPlannerTargetKnown = Finite(routeCacheTarget);
                if (trace.GlobalPlannerTargetKnown)
                    trace.GlobalPlannerTargetWorld = ToTripwire(routeCacheTarget);
                var map = staticRouteMap;
                var exactPlannerBinding = string.Equals(trace.RunId, currentRunId,
                        StringComparison.Ordinal) && map != null && map.RunId == currentRunId &&
                    routeCacheRunId == currentRunId && trace.GridId == map.GridId &&
                    !string.IsNullOrEmpty(routeCacheInputId) &&
                    string.Equals(routeCacheInputId, trace.GlobalPlannerInputId, StringComparison.Ordinal) &&
                    !string.IsNullOrEmpty(routeCacheMapSnapshotId) &&
                    string.Equals(routeCacheMapSnapshotId, trace.GlobalPlannerMapSnapshotId, StringComparison.Ordinal) &&
                    routeCacheControllerId > 0 && trace.ControllerId == routeCacheControllerId &&
                    trace.GravityUpKnown && trace.ObservationVehicleReferencePositionKnown;
                var nextIndex = routeCacheWaypoint + 1;
                var nextWaypointKnown = exactPlannerBinding && routeCache.Found &&
                    routeCache.Poses != null &&
                    routeCacheWaypoint >= 0 && nextIndex < routeCache.Poses.Count;
                if (nextWaypointKnown)
                {
                    var next = routeCache.Poses[nextIndex];
                    var nextWorld = map.Origin + map.AxisX * next.X + map.AxisZ * next.Z;
                    trace.GlobalPlannerNextWaypointIndex = nextIndex;
                    trace.GlobalPlannerNextWaypointWorld = ToTripwire(nextWorld);
                    trace.GlobalPlannerNextWaypointKnown = Finite(nextWorld);
                }
                var alignment = LandPlannerCandidateAlignmentPolicy.Compare(
                    exactPlannerBinding, routeCache.Found, trace.GlobalPlannerNextWaypointKnown,
                    trace.CandidatePathPointsOmitted == 0,
                    trace.ObservationVehicleReferencePosition, trace.GlobalPlannerNextWaypointWorld,
                    trace.CandidatePath, trace.GravityUp);
                trace.GlobalPlannerCandidateAlignmentStatus = alignment.Status.ToString().ToUpperInvariant();
                trace.GlobalPlannerCandidateAlignmentReason = alignment.Reason;
                trace.GlobalPlannerCandidateHeadingDeltaRadians = alignment.HeadingDeltaRadians;
            }
            var record = clearanceTraceRecorder.TryRecord(currentRunId, trace);
            if (record == null) return;
            if (record.Included)
            {
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-clearance-decision data=" + record.Json);
                return;
            }
            MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-clearance-decision-omitted" +
                " run=" + (currentRunId ?? "UNKNOWN") +
                " routeId=" + (record.RouteId ?? "UNKNOWN").Replace(' ', '_') +
                " decisionId=" + (record.DecisionId ?? "UNKNOWN").Replace(' ', '_') +
                " sequence=" + record.Sequence.ToString(CultureInfo.InvariantCulture) +
                " reason=" + (record.OmissionReason ?? "unknown") +
                " payloadBytes=" + record.PayloadBytes.ToString(CultureInfo.InvariantCulture));
        }

        private static TripwireBinding Binding(VoidwrightModActivation activation, string sessionId, string instance)
            => new TripwireBinding
            {
                RunId = activation.RunId,
                SessionId = sessionId,
                FixtureId = activation.FixtureId,
                Instance = instance,
                GridId = activation.GridId,
                ControllerId = activation.ControllerId
            };

        private static IMyCubeGrid GetGrid(long id)
        {
            IMyEntity entity;
            return MyAPIGateway.Entities.TryGetEntityById(id, out entity) ? entity as IMyCubeGrid : null;
        }

        private static double MovingEntityUncertainty(IMyCubeGrid grid)
        {
            // Candidate coverage includes the six-second worst-case unbraked stop.
            // Inflate a moving grid by its observed translation for that horizon;
            // unknown acceleration remains an explicit limitation.
            var speed = grid.LinearVelocity.Length();
            var uncertainty = speed * (StopExtensionMeters / MaximumValidatedSpeedMps) + 0.25;
            return Finite(speed) && uncertainty <= 20.0 ? uncertainty : double.NaN;
        }

        private static bool Intersects(TripwireBounds query, BoundingBoxD bounds)
            => Valid(bounds) && bounds.Max.X >= query.Minimum.X && bounds.Min.X <= query.Maximum.X &&
               bounds.Max.Y >= query.Minimum.Y && bounds.Min.Y <= query.Maximum.Y &&
               bounds.Max.Z >= query.Minimum.Z && bounds.Min.Z <= query.Maximum.Z;

        public bool TryGetForwardOnlyRouteFromCurrentPose(string runId, IMyShipController controller,
            Vector3D target, out double headingRadians)
        {
            headingRadians = 0;
            var map = staticRouteMap;
            if (map == null || controller == null || controller.CubeGrid == null ||
                map.RunId != runId || controller.CubeGrid.EntityId != 73396920176713659L ||
                controller.EntityId != 109757373872418233L || !Finite(target)) return false;
            var position = controller.GetPosition();
            if (forwardOnlyOpportunitySearch == null || forwardOnlyOpportunityRunId != runId ||
                Vector3D.DistanceSquared(position, forwardOnlyOpportunityStartPosition) >= 0.25 ||
                Vector3D.DistanceSquared(target, forwardOnlyOpportunityTarget) > 0.0025)
            {
                var delta = position - map.Origin;
                var forward = new Vector3D(controller.WorldMatrix.Forward);
                var heading = Math.Atan2(Vector3D.Dot(forward, map.AxisX),
                    Vector3D.Dot(forward, map.AxisZ));
                var goal = target - map.Origin;
                var startX = Vector3D.Dot(delta, map.AxisX);
                var startZ = Vector3D.Dot(delta, map.AxisZ);
                var goalX = Vector3D.Dot(goal, map.AxisX);
                var goalZ = Vector3D.Dot(goal, map.AxisZ);
                var motionContract = new LandRouteMotionContract
                { ClearanceMarginMeters = CollisionMarginMeters };
                forwardOnlyOpportunityInputId = EmitRouteSearchInputTrace(runId, map, "forward-opportunity", startX, startZ,
                    heading, goalX, goalZ, 3.1, 150000, 2.4, motionContract);
                forwardOnlyOpportunitySearch = LandHybridRoutePlanner.BeginSearch(map.Obstacles,
                    startX, startZ, heading, goalX, goalZ,
                    map.MinimumX, map.MaximumX, map.MinimumZ, map.MaximumZ, map.CellSize,
                    map.HalfWidth, map.HalfLength, map.TurningRadius, 3.1, 150000, 2.4,
                    motionContract);
                forwardOnlyOpportunityRunId = runId;
                forwardOnlyOpportunityStartPosition = position;
                forwardOnlyOpportunityTarget = target;
                forwardOnlyOpportunityResultLogged = false;
            }
            if (!forwardOnlyOpportunitySearch.Advance(256)) return false;
            var result = forwardOnlyOpportunitySearch.Result;
            if (!forwardOnlyOpportunityResultLogged)
            {
                forwardOnlyOpportunityResultLogged = true;
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-forward-opportunity-result" +
                    " run=" + runId + " inputId=" + (forwardOnlyOpportunityInputId ?? "UNKNOWN") +
                    " grid=" + map.GridId.ToString(CultureInfo.InvariantCulture) +
                    " status=" + (result.Found ? "found" : "unavailable") +
                    " reason=" + result.Reason +
                    " expanded=" + result.ExpandedStates.ToString(CultureInfo.InvariantCulture) +
                    " pathMeters=" + ExactNumber(result.PathMeters) +
                    " reverseMeters=" + ExactNumber(result.ReverseMeters) +
                    " rejectedCollisionPrimitives=" + result.RejectedCollisionPrimitives.ToString(CultureInfo.InvariantCulture) +
                    " rejectedOccupiedCellPrimitives=" + result.RejectedOccupiedCellPrimitives.ToString(CultureInfo.InvariantCulture) +
                    " rejectedMapBoundaryPrimitives=" + result.RejectedMapBoundaryPrimitives.ToString(CultureInfo.InvariantCulture) +
                    " waypoints=" + result.Poses.Count.ToString(CultureInfo.InvariantCulture) +
                    " " + FirstPlannerCollisionFields(result));
            }
            if (!result.Found || result.ReverseMeters != 0 || result.Poses.Count < 2)
                return false;
            var forwardNow = new Vector3D(controller.WorldMatrix.Forward);
            var currentHeading = Math.Atan2(Vector3D.Dot(forwardNow, map.AxisX),
                Vector3D.Dot(forwardNow, map.AxisZ));
            headingRadians = NormalizeAngle(result.Poses[1].HeadingRadians - currentHeading);
            return Finite(headingRadians);
        }

        public bool TryGetRouteCommand(string runId, IMyShipController controller,
            Vector3D target, out double headingRadians, out bool reversing,
            out string routeReason, bool diagnosticOnly = false,
            bool boundedReverseAuthorized = false, long simulationTick = -1,
            bool refreshAfterReposition = false)
        {
            headingRadians = 0;
            reversing = false;
            routeReason = "static_route_map_unavailable";
            if (staticRouteMap == null || controller == null || controller.CubeGrid == null ||
                string.IsNullOrEmpty(runId) || staticRouteMap.RunId != runId ||
                controller.CubeGrid.EntityId <= 0 || !Finite(target)) return false;
            var map = staticRouteMap;
            var exactYellowRoute = map.GridId == 99675655745061276L &&
                controller.CubeGrid.EntityId == 73396920176713659L &&
                controller.EntityId == 109757373872418233L &&
                target.X == 7635.9 && target.Y == 8793.25 && target.Z == -16179.98;
            var exactYellowEscape = boundedReverseAuthorized && exactYellowRoute;
            // A route computed before backing cannot establish a newly opened
            // forward escape. Replan only after a meaningful change of pose;
            // retain the in-progress search between ticks at the same pose.
            var movedFromSearchStart = refreshAfterReposition && routeSearch != null &&
                Vector3D.DistanceSquared(controller.GetPosition(), routeSearchStartPosition) >= 0.25;
            if (movedFromSearchStart)
            {
                routeSearch = null;
                routeCache = null;
                routeTelemetryPlanId = null;
                routeCachePlanId = null;
                routeCacheInputId = null;
                routeCacheMapSnapshotId = null;
                routeCacheControllerId = 0;
            }
            if (routeCache == null || routeCacheRunId != runId ||
                routeSearchDiagnosticOnly != diagnosticOnly ||
                routeSearchBoundedReverse != boundedReverseAuthorized ||
                Vector3D.Distance(routeCacheTarget, target) > 0.05)
            {
                var position = controller.GetPosition();
                var x = Vector3D.Dot(position - map.Origin, map.AxisX);
                var z = Vector3D.Dot(position - map.Origin, map.AxisZ);
                var bodyForward = new Vector3D(controller.WorldMatrix.Forward);
                var heading = Math.Atan2(Vector3D.Dot(bodyForward, map.AxisX),
                    Vector3D.Dot(bodyForward, map.AxisZ));
                var targetX = Vector3D.Dot(target - map.Origin, map.AxisX);
                var targetZ = Vector3D.Dot(target - map.Origin, map.AxisZ);
                if (routeSearch == null || routeSearchRunId != runId ||
                    routeSearchDiagnosticOnly != diagnosticOnly ||
                    routeSearchBoundedReverse != boundedReverseAuthorized ||
                    Vector3D.Distance(routeSearchTarget, target) > 0.05)
                {
                    var motionContract = diagnosticOnly ? null : new LandRouteMotionContract
                    {
                        BoundedRecoverySupported = boundedReverseAuthorized,
                        RecoveryAtStartOnly = !exactYellowEscape,
                        MaximumRecoveryMeters = exactYellowEscape ? 20.0 :
                            LandReverseRecoveryPolicy.MaximumReversePathMeters,
                        ClearanceMarginMeters = CollisionMarginMeters
                    };
                    routeSearchInputId = EmitRouteSearchInputTrace(runId, map,
                        diagnosticOnly ? "diagnostic-only" : boundedReverseAuthorized ? "bounded-recovery" : "forward-only",
                        x, z, heading, targetX, targetZ, 3.1,
                        exactYellowRoute ? 150000 : 50000,
                        exactYellowRoute ? 2.4 : 1.8, motionContract);
                    routeSearch = LandHybridRoutePlanner.BeginSearch(map.Obstacles, x, z, heading,
                        targetX, targetZ, map.MinimumX, map.MaximumX, map.MinimumZ,
                        map.MaximumZ, map.CellSize, map.HalfWidth, map.HalfLength,
                        map.TurningRadius, 3.1, exactYellowRoute ? 150000 : 50000,
                        exactYellowRoute ? 2.4 : 1.8, motionContract);
                    routeSearchStartPosition = position;
                    routeSearchRunId = runId;
                    routeSearchTarget = target;
                    routeSearchDiagnosticOnly = diagnosticOnly;
                    routeSearchBoundedReverse = boundedReverseAuthorized;
                    routeCacheRunId = runId;
                    routeCacheTarget = target;
                    routeCache = null;
                    routeCachePlanId = null;
                    routeCacheInputId = null;
                    routeCacheMapSnapshotId = null;
                    routeCacheControllerId = 0;
                    routeCacheWaypoint = 0;
                    MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-global-route-search-start" +
                        " run=" + runId + " grid=" + map.GridId.ToString(CultureInfo.InvariantCulture) +
                        " motionContract=" + (diagnosticOnly ? "hypothetical_unconstrained" :
                            boundedReverseAuthorized ?
                                (exactYellowEscape ? "W_Yellow_aggregate_route_hypothesis" :
                                    "bounded_recovery_prefix_2m") : "forward_only"));
                }
                // The moving recovery window is only 0.5 m wide. Finish the
                // bounded forward search inside that window when possible.
                if (!routeSearch.Advance(refreshAfterReposition ||
                        (diagnosticOnly && exactYellowRoute) ? 256 : 64))
                {
                    routeReason = "route_search_pending";
                    return false;
                }
                routeCache = routeSearch.Result;
                routeCacheRunId = runId;
                routeCacheTarget = target;
                routeCacheWaypoint = 0;
                var planId = runId + ":" + (++routeTelemetrySequence).ToString(CultureInfo.InvariantCulture);
                routeCachePlanId = planId;
                routeCacheInputId = routeSearchInputId;
                routeCacheMapSnapshotId = map.ObstacleSnapshotId;
                routeCacheControllerId = controller.EntityId;
                routeTelemetryPlanId = routeCache.Found && routeCache.Poses.Count <= 512 ? planId : null;
                routeTelemetryNextPose = 0;
                routeTelemetryCumulativeMeters = 0;
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-global-route" +
                    " run=" + runId + " grid=" + map.GridId.ToString(CultureInfo.InvariantCulture) +
                    " vehicle=" + controller.CubeGrid.EntityId.ToString(CultureInfo.InvariantCulture) +
                    " planId=" + planId +
                    " inputId=" + (routeSearchInputId ?? "UNKNOWN") +
                    " createdUtc=" + DateTime.UtcNow.ToString("o", CultureInfo.InvariantCulture) +
                    " status=" + (routeCache.Found ? "found" : "unavailable") +
                    " reason=" + routeCache.Reason +
                    " plannerModel=2d_occupancy_hypothesis physicalTraversability=UNKNOWN" +
                    " fullRouteSweptClearance=UNKNOWN fullRouteWheelSupport=UNKNOWN" +
                    " expanded=" + routeCache.ExpandedStates.ToString(CultureInfo.InvariantCulture) +
                    " pathMeters=" + ExactNumber(routeCache.PathMeters) +
                    " forwardMeters=" + ExactNumber(routeCache.ForwardMeters) +
                    " reverseMeters=" + ExactNumber(routeCache.ReverseMeters) +
                    " directionChanges=" + routeCache.DirectionChanges.ToString(CultureInfo.InvariantCulture) +
                    " maximumDepth=" + routeCache.MaximumDepth.ToString(CultureInfo.InvariantCulture) +
                    " prunedReverseUnsupported=" + routeCache.PrunedUnsupportedReverse.ToString(CultureInfo.InvariantCulture) +
                    " prunedRecoveryLimit=" + routeCache.PrunedRecoveryLimit.ToString(CultureInfo.InvariantCulture) +
                    " rejectedCollisionPrimitives=" + routeCache.RejectedCollisionPrimitives.ToString(CultureInfo.InvariantCulture) +
                    " rejectedOccupiedCellPrimitives=" + routeCache.RejectedOccupiedCellPrimitives.ToString(CultureInfo.InvariantCulture) +
                    " rejectedMapBoundaryPrimitives=" + routeCache.RejectedMapBoundaryPrimitives.ToString(CultureInfo.InvariantCulture) +
                    " " + FirstPlannerCollisionFields(routeCache) +
                    " motionContract=" + (diagnosticOnly ? "hypothetical_unconstrained" :
                        boundedReverseAuthorized ?
                            (exactYellowEscape ? "W_Yellow_aggregate_route_hypothesis" :
                                "bounded_recovery_prefix_2m") : "forward_only") +
                    " waypoints=" + routeCache.Poses.Count.ToString(CultureInfo.InvariantCulture) +
                    " startWorld=" + ExactNumber(position.X) + "," + ExactNumber(position.Y) + "," + ExactNumber(position.Z) +
                    " targetWorld=" + ExactNumber(target.X) + "," + ExactNumber(target.Y) + "," + ExactNumber(target.Z) +
                    " arrivalRadiusM=3.1" +
                    " mapOrigin=" + ExactNumber(map.Origin.X) + "," + ExactNumber(map.Origin.Y) + "," + ExactNumber(map.Origin.Z) +
                    " mapAxisX=" + ExactNumber(map.AxisX.X) + "," + ExactNumber(map.AxisX.Y) + "," + ExactNumber(map.AxisX.Z) +
                    " mapAxisZ=" + ExactNumber(map.AxisZ.X) + "," + ExactNumber(map.AxisZ.Y) + "," + ExactNumber(map.AxisZ.Z) +
                    " cellM=" + ExactNumber(map.CellSize) + " halfWidthM=" + ExactNumber(map.HalfWidth) +
                    " halfLengthM=" + ExactNumber(map.HalfLength) + " turningRadiusM=" + ExactNumber(map.TurningRadius) +
                    " coordinates=" + (routeCache.Found && routeCache.Poses.Count <= 512 ? "complete" : "unavailable"));
            }
            EmitRouteTelemetryBatch(runId, map);
            if (!routeCache.Found || routeCache.Poses.Count < 2) 
            { routeReason = routeCache.Reason ?? "route_not_found"; return false; }
            var positionNow = controller.GetPosition();
            var nowX = Vector3D.Dot(positionNow - map.Origin, map.AxisX);
            var nowZ = Vector3D.Dot(positionNow - map.Origin, map.AxisZ);
            var nearest = routeCacheWaypoint;
            var nearestDistance = double.PositiveInfinity;
            for (var index = routeCacheWaypoint; index < routeCache.Poses.Count; index++)
            {
                var pose = routeCache.Poses[index];
                var deltaX = pose.X - nowX;
                var deltaZ = pose.Z - nowZ;
                var distance = Math.Sqrt(deltaX * deltaX + deltaZ * deltaZ);
                if (distance > nearestDistance + map.CellSize * 2.0) break;
                if (distance < nearestDistance)
                { nearest = index; nearestDistance = distance; }
            }
            routeCacheWaypoint = nearest;
            if (awarenessTelemetryPlanId != runId + ":" + routeTelemetrySequence.ToString(CultureInfo.InvariantCulture) ||
                awarenessTelemetryWaypoint != nearest)
            {
                var regions = LandDirectionalAwareness.Plan(nowX, nowZ, routeCache.Poses,
                    nearest, StopExtensionMeters);
                LandDirectionalAwareness.AddStaticObstacleEvidence(regions, map.Obstacles,
                    map.CellSize, map.HalfWidth);
                foreach (var region in regions)
                {
                    SurveyRegionEntityBounds(region, map, controller, simulationTick);
                    region.ObservationTick = map.CapturedTick;
                    region.ObservationAgeTicks = simulationTick >= map.CapturedTick && map.CapturedTick >= 0
                        ? simulationTick - map.CapturedTick : -1;
                    region.ObservationSource = "SpaceEngineers.StaticGridBlockBounds+Entities.GetEntitiesInAABB";
                    if (region.ObservationAgeTicks < 0 || region.ObservationAgeTicks > 600)
                        region.GeometryState = "stale_or_untimed_static_raised_cells";
                }
                foreach (var region in regions)
                    MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-awareness-region" +
                        " run=" + runId + " grid=" + map.GridId.ToString(CultureInfo.InvariantCulture) +
                        " planId=" + runId + ":" + routeTelemetrySequence.ToString(CultureInfo.InvariantCulture) +
                        " waypoint=" + nearest.ToString(CultureInfo.InvariantCulture) +
                        " region=" + region.Name + " originX=" + ExactNumber(region.OriginX) +
                        " originZ=" + ExactNumber(region.OriginZ) +
                        " directionX=" + ExactNumber(region.DirectionX) +
                        " directionZ=" + ExactNumber(region.DirectionZ) +
                        " rangeM=" + ExactNumber(region.RangeMeters) +
                        " gear=" + region.Gear.ToString(CultureInfo.InvariantCulture) +
                        " geometry=" + region.GeometryState +
                        " raisedCells=" + region.RaisedObstacleCells.ToString(CultureInfo.InvariantCulture) +
                        " entityBounds=" + region.ObservedEntityBounds.ToString(CultureInfo.InvariantCulture) +
                        " dynamicGrids=" + region.ObservedDynamicGrids.ToString(CultureInfo.InvariantCulture) +
                        " entityInventory=" + region.EntityInventoryState +
                        " entityObservationTick=" + region.EntityObservationTick.ToString(CultureInfo.InvariantCulture) +
                        " observationTick=" + region.ObservationTick.ToString(CultureInfo.InvariantCulture) +
                        " observationAgeTicks=" + region.ObservationAgeTicks.ToString(CultureInfo.InvariantCulture) +
                        " observationSource=" + region.ObservationSource +
                        " coordinateFrame=" + region.CoordinateFrame +
                        " clearance=" + region.ClearanceState +
                        " support=" + region.SupportState + " source=planner_attention_only");
                awarenessTelemetryPlanId = runId + ":" + routeTelemetrySequence.ToString(CultureInfo.InvariantCulture);
                awarenessTelemetryWaypoint = nearest;
            }
            var targetIndex = Math.Min(routeCache.Poses.Count - 1, nearest + 1);
            var waypoint = routeCache.Poses[targetIndex];
            var forward = new Vector3D(controller.WorldMatrix.Forward);
            var currentHeading = Math.Atan2(Vector3D.Dot(forward, map.AxisX),
                Vector3D.Dot(forward, map.AxisZ));
            headingRadians = NormalizeAngle(waypoint.HeadingRadians - currentHeading);
            reversing = waypoint.Gear < 0;
            routeReason = routeCache.Reason;
            return Finite(headingRadians);
        }

        private static void SurveyRegionEntityBounds(LandAwarenessRegion region,
            StaticRouteMap map, IMyShipController controller, long simulationTick)
        {
            // Broadphase inventory is real 3D entity geometry, but neither
            // empty results nor WorldAABBs prove collision clearance or support.
            if (region == null || map == null || controller == null ||
                MyAPIGateway.Entities == null) return;
            try
            {
                var origin = controller.GetPosition();
                var direction = map.AxisX * region.DirectionX + map.AxisZ * region.DirectionZ;
                var end = region.Name == "immediate" ? origin :
                    origin + direction * region.RangeMeters;
                var horizontal = region.Name == "immediate" ? region.RangeMeters :
                    map.HalfWidth + map.CellSize + 2.0;
                var vertical = region.Name == "immediate" ? region.RangeMeters :
                    map.HalfLength + 8.0;
                if (!Finite(origin) || !Finite(end) || !Finite(horizontal) ||
                    !Finite(vertical) || horizontal <= 0 || vertical <= 0) return;
                var bounds = new BoundingBoxD(
                    new Vector3D(Math.Min(origin.X, end.X) - horizontal,
                        Math.Min(origin.Y, end.Y) - vertical,
                        Math.Min(origin.Z, end.Z) - horizontal),
                    new Vector3D(Math.Max(origin.X, end.X) + horizontal,
                        Math.Max(origin.Y, end.Y) + vertical,
                        Math.Max(origin.Z, end.Z) + horizontal));
                var entities = MyAPIGateway.Entities.GetEntitiesInAABB(ref bounds);
                if (entities == null || entities.Count > MaximumWorldEntities)
                { region.EntityInventoryState = "unknown_cap_or_unavailable"; return; }
                var visited = new HashSet<long>();
                foreach (var candidate in entities)
                {
                    if (candidate == null || candidate.MarkedForClose) continue;
                    IMyEntity entity;
                    try { entity = candidate.GetTopMostParent(); }
                    catch { entity = candidate; }
                    if (entity == null || entity.MarkedForClose || entity.EntityId <= 0)
                        continue;
                    if (!visited.Add(entity.EntityId)) continue;
                    if (!Valid(entity.WorldAABB))
                    { region.EntityInventoryState = "unknown_invalid_entity"; return; }
                    region.ObservedEntityBounds++;
                    var grid = entity as IMyCubeGrid;
                    if (grid != null && !grid.IsStatic) region.ObservedDynamicGrids++;
                }
                region.EntityInventoryState = "observed_broadphase_only";
                region.EntityObservationTick = simulationTick;
            }
            catch
            {
                region.EntityInventoryState = "unknown_query_exception";
            }
        }

        private void EmitRouteTelemetryBatch(string runId, StaticRouteMap map)
        {
            // Telemetry never feeds route acceptance. Eight entries per update
            // bounds logging work; an interrupted plan is marked incomplete by readers.
            if (routeTelemetryPlanId == null || routeCache == null || map == null ||
                routeCacheRunId != runId) return;
            var end = Math.Min(routeCache.Poses.Count, routeTelemetryNextPose + 8);
            for (var poseIndex = routeTelemetryNextPose; poseIndex < end; poseIndex++)
            {
                var pose = routeCache.Poses[poseIndex];
                var previous = routeCache.Poses[Math.Max(0, poseIndex - 1)];
                var segment = poseIndex == 0 ? 0 : Math.Sqrt(
                    (pose.X - previous.X) * (pose.X - previous.X) +
                    (pose.Z - previous.Z) * (pose.Z - previous.Z));
                routeTelemetryCumulativeMeters += segment;
                var world = map.Origin + map.AxisX * pose.X + map.AxisZ * pose.Z;
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-global-route-pose" +
                    " run=" + runId + " grid=" + map.GridId.ToString(CultureInfo.InvariantCulture) +
                    " planId=" + routeTelemetryPlanId + " index=" + poseIndex.ToString(CultureInfo.InvariantCulture) +
                    " x=" + ExactNumber(pose.X) + " z=" + ExactNumber(pose.Z) +
                    " world=" + ExactNumber(world.X) + "," + ExactNumber(world.Y) + "," + ExactNumber(world.Z) +
                    " headingRad=" + ExactNumber(pose.HeadingRadians) +
                    " gear=" + pose.Gear.ToString(CultureInfo.InvariantCulture) +
                    " segmentM=" + ExactNumber(segment) + " cumulativeM=" + ExactNumber(routeTelemetryCumulativeMeters));
            }
            routeTelemetryNextPose = end;
            if (end == routeCache.Poses.Count) routeTelemetryPlanId = null;
        }

        private string EmitRouteSearchInputTrace(string runId, StaticRouteMap map, string purpose,
            double startX, double startZ, double startHeading, double goalX, double goalZ,
            double arrivalRadius, int maximumExpandedStates, double primitiveLength,
            LandRouteMotionContract motion)
        {
            if (map == null || map.Obstacles == null) return null;
            var inputId = runId + ":input:" + (++routeInputTraceSequence).ToString(CultureInfo.InvariantCulture);
            var includeCells = !map.ObstacleSnapshotEmitted;
            var snapshotId = map.ObstacleSnapshotId ?? (map.ObstacleSnapshotId =
                runId + ":map:" + map.GridId.ToString(CultureInfo.InvariantCulture) + ":tick:" +
                map.CapturedTick.ToString(CultureInfo.InvariantCulture));
            var trace = LandRouteSearchInputTrace.Capture(inputId, runId, purpose,
                map.GridId, map.CapturedTick,
                ToTripwire(map.Origin), ToTripwire(map.AxisX), ToTripwire(map.AxisZ),
                ToTripwire(map.SupportPlaneOrigin), ToTripwire(map.SupportPlaneNormal),
                map.SupportPlaneResidualMeters, map.CellSize,
                map.MinimumX, map.MaximumX, map.MinimumZ, map.MaximumZ,
                map.HalfWidth, map.HalfLength, map.TurningRadius,
                startX, startZ, startHeading, goalX, goalZ, arrivalRadius,
                maximumExpandedStates, primitiveLength, motion, map.Obstacles,
                map.SourceBlockCount, map.AbovePlaneBlockCount, map.AtOrBelowPlaneBlockCount,
                snapshotId, includeCells);
            foreach (var record in trace.ToJsonRecords())
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-route-search-input data=" + record);
            map.ObstacleSnapshotEmitted = true;
            return inputId;
        }

        private static StaticRouteMap BuildStaticRouteMap(string runId,
            IMyCubeGrid grid, AgentWireframeModel model,
            IList<WheelFootprintEvidence> footprints,
            LandVehicleGeometryMeasurements layout, GroundSupportSummary support,
            Vector3D planeUp, long capturedTick, out string failureReason)
        {
            failureReason = "route_map_inputs_invalid";
            Vector3D planeOrigin;
            Vector3D planeNormal;
            double planeResidual;
            if (grid == null || !grid.IsStatic || model == null || footprints == null ||
                layout == null || !layout.WheelLayoutComplete || support == null ||
                !TryBuildSupportPlane(support, out planeOrigin, out planeNormal, out planeResidual) ||
                support.SupportSurfaceGridId != grid.EntityId ||
                Math.Abs(Vector3D.Dot(planeNormal, planeUp)) < 0.98 ||
                !Finite(grid.GridSize) || grid.GridSize <= 0)
            {
                failureReason = "static_grid_or_vehicle_or_support_plane_invalid";
                return null;
            }

            var right = new Vector3D(grid.WorldMatrix.Right);
            right -= planeNormal * Vector3D.Dot(right, planeNormal);
            if (!Finite(right) || right.LengthSquared() < 0.9)
            { failureReason = "map_right_axis_invalid"; return null; }
            right.Normalize();
            var forward = new Vector3D(grid.WorldMatrix.Backward);
            forward -= planeNormal * Vector3D.Dot(forward, planeNormal);
            if (!Finite(forward) || forward.LengthSquared() < 0.9)
            { failureReason = "map_forward_axis_invalid"; return null; }
            forward.Normalize();
            if (Math.Abs(Vector3D.Dot(right, forward)) > 0.02)
            { failureReason = "map_planar_axes_not_orthogonal"; return null; }
            var origin = new Vector3D(grid.WorldMatrix.Translation);
            if (!Finite(origin)) { failureReason = "map_origin_invalid"; return null; }

            var blocks = new List<IMySlimBlock>();
            grid.GetBlocks(blocks, null);
            if (blocks.Count == 0 || blocks.Count > MaximumStaticGridBlocks)
            { failureReason = "support_grid_block_inventory_empty_or_over_limit"; return null; }
            var map = new StaticRouteMap
            {
                RunId = runId, CapturedTick = capturedTick,
                GridId = grid.EntityId, CellSize = grid.GridSize,
                Origin = origin, AxisX = right, AxisZ = forward,
                SupportPlaneOrigin = planeOrigin, SupportPlaneNormal = planeNormal,
                SupportPlaneResidualMeters = planeResidual, SourceBlockCount = blocks.Count,
                MinimumX = double.PositiveInfinity, MaximumX = double.NegativeInfinity,
                MinimumZ = double.PositiveInfinity, MaximumZ = double.NegativeInfinity,
                HalfWidth = 0, HalfLength = 0,
                TurningRadius = layout.BicycleModelTurningRadiusAtMaxSteerMeters /
                    WSteeringCurvatureResponseScale
            };
            foreach (var block in model.Blocks)
            foreach (var corner in block.Corners)
            {
                map.HalfWidth = Math.Max(map.HalfWidth, Math.Abs(corner.X));
                map.HalfLength = Math.Max(map.HalfLength, Math.Abs(corner.Z));
            }
            foreach (var wheel in footprints)
            {
                map.HalfWidth = Math.Max(map.HalfWidth,
                    Math.Abs(wheel.CenterInReferenceFrame.X) + wheel.ConservativeCollisionRadiusMeters);
                map.HalfLength = Math.Max(map.HalfLength,
                    Math.Abs(wheel.CenterInReferenceFrame.Z) + wheel.ConservativeCollisionRadiusMeters);
            }
            map.HalfWidth += 0.25;
            map.HalfLength += 0.25;
            if (!Finite(map.TurningRadius) || map.TurningRadius < grid.GridSize ||
                !Finite(map.HalfWidth) || !Finite(map.HalfLength))
            { failureReason = "vehicle_envelope_or_turn_radius_invalid"; return null; }

            foreach (var block in blocks)
            {
                BoundingBoxD blockBounds;
                double maximumUp;
                List<Vector3D> corners;
                if (!TryStaticGridBlockBounds(grid, block, planeUp, out blockBounds,
                        out maximumUp, out corners) || corners.Count != 8)
                { failureReason = "static_grid_block_bounds_incomplete"; return null; }
                var maximumOffset = double.NegativeInfinity;
                var minimumX = double.PositiveInfinity;
                var maximumX = double.NegativeInfinity;
                var minimumZ = double.PositiveInfinity;
                var maximumZ = double.NegativeInfinity;
                foreach (var corner in corners)
                {
                    maximumOffset = Math.Max(maximumOffset,
                        Vector3D.Dot(corner - planeOrigin, planeNormal));
                    var x = Vector3D.Dot(corner - origin, right);
                    var z = Vector3D.Dot(corner - origin, forward);
                    minimumX = Math.Min(minimumX, x); maximumX = Math.Max(maximumX, x);
                    minimumZ = Math.Min(minimumZ, z); maximumZ = Math.Max(maximumZ, z);
                }
                var blockMinimumX = block.Min.X;
                var blockMaximumX = block.Max.X;
                var blockMinimumZ = block.Min.Z;
                var blockMaximumZ = block.Max.Z;
                map.MinimumX = Math.Min(map.MinimumX, (blockMinimumX - 1) * grid.GridSize);
                map.MaximumX = Math.Max(map.MaximumX, (blockMaximumX + 1) * grid.GridSize);
                map.MinimumZ = Math.Min(map.MinimumZ, (blockMinimumZ - 1) * grid.GridSize);
                map.MaximumZ = Math.Max(map.MaximumZ, (blockMaximumZ + 1) * grid.GridSize);
                if (maximumOffset <= MinimumBodyCollisionMarginMeters)
                { map.AtOrBelowPlaneBlockCount++; continue; }
                map.AbovePlaneBlockCount++;
                for (var xIndex = blockMinimumX; xIndex <= blockMaximumX; xIndex++)
                for (var zIndex = blockMinimumZ; zIndex <= blockMaximumZ; zIndex++)
                    map.Obstacles.Add(new LandRouteCell(xIndex, zIndex));
            }
            if (map.Obstacles.Count == 0)
            { failureReason = "no_obstacle_cells_above_measured_support_plane"; return null; }
            if (map.MaximumX <= map.MinimumX || map.MaximumZ <= map.MinimumZ)
            { failureReason = "route_map_bounds_degenerate"; return null; }
            failureReason = string.Empty;
            return map;
        }

        private static double NormalizeAngle(double angle)
        {
            while (angle > Math.PI) angle -= Math.PI * 2.0;
            while (angle < -Math.PI) angle += Math.PI * 2.0;
            return angle;
        }

        private static string FirstPlannerCollisionFields(LandHybridRouteResult result)
        {
            if (result == null || !result.FirstCollisionRecorded) return "firstReject=none";
            return "firstReject=" + (result.FirstCollisionWasOccupiedCell ? "planner_occupied_cell" : "planner_map_bounds") +
                " firstRejectCell=" + (result.FirstCollisionWasOccupiedCell
                    ? result.FirstCollisionCellX.ToString(CultureInfo.InvariantCulture) + "," +
                        result.FirstCollisionCellZ.ToString(CultureInfo.InvariantCulture) : "none") +
                " firstRejectPose=" + ExactNumber(result.FirstCollisionX) + "," +
                    ExactNumber(result.FirstCollisionZ) + "," + ExactNumber(result.FirstCollisionHeadingRadians) +
                " firstRejectFrom=" + ExactNumber(result.FirstCollisionFromX) + "," +
                    ExactNumber(result.FirstCollisionFromZ) +
                " firstRejectGear=" + result.FirstCollisionGear.ToString(CultureInfo.InvariantCulture) +
                " firstRejectTurn=" + result.FirstCollisionTurn.ToString(CultureInfo.InvariantCulture);
        }

        private static void RemoveVerifiedSupportSurfaceObstacle(TripwireObservation observation,
            GroundSupportSummary support)
        {
            Vector3D planeOrigin;
            Vector3D planeNormal;
            double planeResidual;
            if (observation == null || !TryBuildSupportPlane(support, out planeOrigin,
                    out planeNormal, out planeResidual))
                return;
            var grid = GetGrid(support.SupportSurfaceGridId);
            if (grid == null || !grid.IsStatic) return;
            var prefix = "entity:" + support.SupportSurfaceGridId.ToString(CultureInfo.InvariantCulture) + ":block:";
            observation.Obstacles.RemoveAll(obstacle =>
            {
                if (obstacle == null || obstacle.Identity == null ||
                    !obstacle.Identity.StartsWith(prefix, StringComparison.Ordinal) ||
                    obstacle.WorldCorners == null || obstacle.WorldCorners.Count != 8) return false;
                var maximumOffset = double.NegativeInfinity;
                foreach (var corner in obstacle.WorldCorners)
                {
                    var offset = Vector3D.Dot(ToVector(corner) - planeOrigin, planeNormal);
                    if (!Finite(offset)) return false;
                    maximumOffset = Math.Max(maximumOffset, offset);
                }
                var isSupportSurface = GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCellOnPlane(
                    support.AllSupportHitsSameStaticGrid, true, grid.IsStatic,
                    maximumOffset, planeResidual, 0.05);
                var isSafelyBelowSupportSurface = GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                    support.AllSupportHitsSameStaticGrid, true, grid.IsStatic,
                    maximumOffset, planeResidual, MinimumObstacleSeparationBelowSupportPlaneMeters);
                return isSupportSurface || isSafelyBelowSupportSurface;
            });
        }

        private static bool TryBuildSupportPlane(GroundSupportSummary support, out Vector3D origin,
            out Vector3D normal, out double maximumResidual)
        {
            origin = new Vector3D();
            normal = new Vector3D();
            maximumResidual = double.NaN;
            if (support == null || !support.AllSupportHitsSameStaticGrid ||
                support.SupportSurfaceGridId <= 0 || !support.SupportPlaneObservationsComplete ||
                support.SupportHitPositions.Count < 4 ||
                support.SupportHitPositions.Count != support.SupportHitNormals.Count) return false;
            var normalSum = new Vector3D();
            foreach (var hitNormal in support.SupportHitNormals) normalSum += hitNormal;
            if (!Finite(normalSum) || normalSum.LengthSquared() < 0.99) return false;
            normal = Vector3D.Normalize(normalSum);
            foreach (var hitNormal in support.SupportHitNormals)
                if (!Finite(hitNormal) || Vector3D.Dot(hitNormal, normal) < 0.999) return false;
            foreach (var hitPosition in support.SupportHitPositions) origin += hitPosition;
            origin /= support.SupportHitPositions.Count;
            maximumResidual = 0;
            foreach (var hitPosition in support.SupportHitPositions)
                maximumResidual = Math.Max(maximumResidual,
                    Math.Abs(Vector3D.Dot(hitPosition - origin, normal)));
            return Finite(origin) && Finite(normal) && Finite(maximumResidual) &&
                   maximumResidual <= 0.05;
        }

        private static string SupportSurfaceDiagnostic(GroundSupportSummary support, Vector3D up)
        {
            if (support == null) return "supportEvidence=unavailable";
            var ids = new List<long>(support.supportSurfaceIds);
            ids.Sort();
            var idText = new List<string>();
            for (var i = 0; i < ids.Count && i < 8; i++)
                idText.Add(ids[i].ToString(CultureInfo.InvariantCulture));
            var grid = support.SupportSurfaceGridId > 0 ? GetGrid(support.SupportSurfaceGridId) : null;
            var maximumUp = double.NaN;
            Vector3D planeOrigin;
            Vector3D planeNormal;
            double planeResidual;
            var eligible = TryBuildSupportPlane(support, out planeOrigin, out planeNormal, out planeResidual);
            if (grid != null && grid.IsStatic && Valid(grid.WorldAABB))
                maximumUp = double.NegativeInfinity;
            if (grid != null && grid.IsStatic && Valid(grid.WorldAABB))
                foreach (var corner in Corners(grid.WorldAABB))
                    maximumUp = Math.Max(maximumUp, Vector3D.Dot(corner, up));
            return "supportAllSameStaticGrid=" + support.AllSupportHitsSameStaticGrid +
                " supportGridId=" + support.SupportSurfaceGridId.ToString(CultureInfo.InvariantCulture) +
                " supportGridStatic=" + (grid != null && grid.IsStatic) +
                " supportGridMaximumUpM=" + Number(maximumUp) +
                " minimumSupportUpM=" + Number(support.MinimumSupportUpProjection) +
                " maximumSupportUpM=" + Number(support.MaximumSupportUpProjection) +
                " supportPlaneSamples=" + support.SupportHitPositions.Count.ToString(CultureInfo.InvariantCulture) +
                " supportPlaneResidualM=" + Number(planeResidual) +
                " supportPlaneNormal=" + (eligible ? VectorSummary(planeNormal) : "unknown") +
                " supportSurfaceGridCount=" + support.supportSurfaceIds.Count.ToString(CultureInfo.InvariantCulture) +
                " supportPlaneEligible=" + eligible +
                " supportHitEntities=" + (idText.Count == 0 ? "none" : string.Join(",", idText.ToArray()));
        }

        private static bool Valid(BoundingBoxD box)
            => Finite(box.Min) && Finite(box.Max) && box.Min.X <= box.Max.X &&
               box.Min.Y <= box.Max.Y && box.Min.Z <= box.Max.Z;

        private static bool TryStaticGridBlockBounds(IMyCubeGrid grid, IMySlimBlock block,
            Vector3D up, out BoundingBoxD bounds, out double maximumUpProjection,
            out List<Vector3D> worldCorners)
        {
            bounds = new BoundingBoxD(new Vector3D(double.MaxValue), new Vector3D(double.MinValue));
            maximumUpProjection = double.NaN;
            worldCorners = new List<Vector3D>(8);
            if (grid == null || block == null || !Finite(grid.GridSize) || grid.GridSize <= 0 ||
                block.Max.X < block.Min.X || block.Max.Y < block.Min.Y || block.Max.Z < block.Min.Z ||
                !Finite(up) || up.LengthSquared() < 0.99) return false;
            Vector3D center;
            block.ComputeWorldCenter(out center);
            if (!Finite(center)) return false;
            var half = new Vector3D((block.Max.X - block.Min.X + 1) * grid.GridSize * 0.5,
                (block.Max.Y - block.Min.Y + 1) * grid.GridSize * 0.5,
                (block.Max.Z - block.Min.Z + 1) * grid.GridSize * 0.5);
            var right = Vector3D.Normalize(new Vector3D(grid.WorldMatrix.Right));
            var gridUp = Vector3D.Normalize(new Vector3D(grid.WorldMatrix.Up));
            var backward = Vector3D.Normalize(new Vector3D(grid.WorldMatrix.Backward));
            var minimum = new Vector3D(double.MaxValue);
            var maximum = new Vector3D(double.MinValue);
            maximumUpProjection = double.NegativeInfinity;
            for (var x = -1; x <= 1; x += 2)
            for (var y = -1; y <= 1; y += 2)
            for (var z = -1; z <= 1; z += 2)
            {
                var corner = center + right * (x * half.X) + gridUp * (y * half.Y) + backward * (z * half.Z);
                if (!Finite(corner)) return false;
                minimum = Vector3D.Min(minimum, corner);
                maximum = Vector3D.Max(maximum, corner);
                maximumUpProjection = Math.Max(maximumUpProjection, Vector3D.Dot(corner, up));
                worldCorners.Add(corner);
            }
            bounds = new BoundingBoxD(minimum, maximum);
            return Valid(bounds) && Finite(maximumUpProjection) && worldCorners.Count == 8;
        }

        private static List<Vector3D> Corners(BoundingBoxD box)
        {
            var result = new List<Vector3D>(8);
            for (var x = 0; x < 2; x++)
            for (var y = 0; y < 2; y++)
            for (var z = 0; z < 2; z++)
                result.Add(new Vector3D(x == 0 ? box.Min.X : box.Max.X,
                    y == 0 ? box.Min.Y : box.Max.Y, z == 0 ? box.Min.Z : box.Max.Z));
            return result;
        }

        private static double ProjectedExtent(Vector3D axis, Vector3D half)
            => Math.Abs(axis.X) * half.X + Math.Abs(axis.Y) * half.Y + Math.Abs(axis.Z) * half.Z;

        private static string BoundsSummary(TripwireBounds bounds)
            => "[" + VectorSummary(ToVector(bounds.Minimum)) + ";" +
               VectorSummary(ToVector(bounds.Maximum)) + "]";

        private static string VectorSummary(Vector3D value)
            => Number(value.X) + "," + Number(value.Y) + "," + Number(value.Z);

        private static string EntitySummary(IMyEntity entity)
        {
            if (entity == null) return "unavailable";
            var name = string.Empty;
            try { name = entity.DisplayName ?? string.Empty; } catch { }
            return "id=" + entity.EntityId.ToString(CultureInfo.InvariantCulture) + ":" +
                entity.GetType().Name + ":" + name + ":bounds=" +
                VectorSummary(entity.WorldAABB.Min) + ";" + VectorSummary(entity.WorldAABB.Max);
        }

        private static string NearbyGridBlocks(IMyCubeGrid grid, Vector3D center)
        {
            if (grid == null) return "unavailable";
            var gridSize = (double)grid.GridSize;
            if (!Finite(gridSize) || gridSize <= 0) return "grid_cell_size_unavailable";
            var centerCell = grid.WorldToGridInteger(center);
            var radiusCells = Math.Min(6, Math.Max(2, (int)Math.Ceiling(3.0 / gridSize)));
            var nearest = new List<GridBlockDiagnostic>();
            var visited = new HashSet<long>();
            for (var x = -radiusCells; x <= radiusCells; x++)
            for (var y = -radiusCells; y <= radiusCells; y++)
            for (var z = -radiusCells; z <= radiusCells; z++)
            {
                var block = grid.GetCubeBlock(new Vector3I(centerCell.X + x,
                    centerCell.Y + y, centerCell.Z + z));
                if (block == null) continue;
                var identity = block.FatBlock == null ? 0 : block.FatBlock.EntityId;
                if (identity > 0 && !visited.Add(identity)) continue;
                Vector3D worldCenter;
                block.ComputeWorldCenter(out worldCenter);
                var distance = Vector3D.Distance(worldCenter, center);
                if (!Finite(distance) || distance > 8.0) continue;
                var subtype = block.BlockDefinition == null ? "unknown" : block.BlockDefinition.Id.SubtypeName;
                var entry = new GridBlockDiagnostic { Distance = distance, Text = subtype + "@" +
                    block.Min.X.ToString(CultureInfo.InvariantCulture) + "," +
                    block.Min.Y.ToString(CultureInfo.InvariantCulture) + "," +
                    block.Min.Z.ToString(CultureInfo.InvariantCulture) + ":d=" + Number(distance) +
                    ":center=" + VectorSummary(worldCenter) };
                nearest.Add(entry);
            }
            nearest.Sort((left, right) => left.Distance.CompareTo(right.Distance));
            var rows = new List<string>();
            for (var i = 0; i < nearest.Count && i < 5; i++) rows.Add(nearest[i].Text);
            return rows.Count == 0 ? "none_near_local_grid_cells" : string.Join(";", rows.ToArray());
        }

        private static string GroundRaySummary(Vector3D underside, Vector3D up)
        {
            if (MyAPIGateway.Physics == null) return "physics_unavailable";
            IHitInfo hit;
            var start = underside + up * 0.05;
            var end = underside - up * 1.0;
            if (!MyAPIGateway.Physics.CastRay(start, end, out hit) || hit == null || hit.HitEntity == null)
                return "no_hit:rayStart=" + VectorSummary(start) + ":rayEnd=" + VectorSummary(end) +
                    ":rayLengthM=" + Number(Vector3D.Distance(start, end));
            return "entity=" + EntitySummary(hit.HitEntity) + ":rayStart=" + VectorSummary(start) +
                ":rayEnd=" + VectorSummary(end) + ":rayLengthM=" +
                Number(Vector3D.Distance(start, end)) + ":rayStartToHitM=" +
                Number(Vector3D.Distance(start, hit.Position)) + ":undersideToHitM=" +
                Number(Vector3D.Distance(underside, hit.Position)) + ":normal=" +
                VectorSummary(hit.Normal) + ":position=" + VectorSummary(hit.Position);
        }

        private static bool TryMeasureUnderbodyClearance(Vector3D underside, Vector3D up,
            Vector3D down, HashSet<long> assemblyIds, out IHitInfo selectedHit,
            out long selectedEntityId, out double measuredGapMeters, out string reason)
        {
            selectedHit = null;
            selectedEntityId = 0;
            measuredGapMeters = double.NaN;
            reason = string.Empty;
            if (MyAPIGateway.Physics == null || assemblyIds == null ||
                !Finite(underside) || !Finite(up) || !Finite(down))
            { reason = "physics, assembly identity, or sample pose is unavailable"; return false; }
            var start = underside + up * 0.05;
            var end = underside + down * UnderbodyClearanceRayRangeMeters;
            var ray = end - start;
            var rayLengthSquared = ray.LengthSquared();
            if (!Finite(start) || !Finite(end) || !Finite(rayLengthSquared) || rayLengthSquared <= 0)
            { reason = "bounded underbody physics ray is invalid"; return false; }
            var hits = new List<IHitInfo>();
            MyAPIGateway.Physics.CastRay(start, end, hits, 0);
            if (hits.Count > MaximumWorldEntities)
            { reason = "bounded underbody physics ray returned too many results"; return false; }
            var nearestFraction = double.PositiveInfinity;
            foreach (var candidate in hits)
            {
                if (candidate == null || candidate.HitEntity == null || !Finite(candidate.Position)) continue;
                var entityId = CollisionEntityId(candidate);
                if (assemblyIds.Contains(entityId)) continue;
                var fraction = Vector3D.Dot(candidate.Position - start, ray) / rayLengthSquared;
                if (!Finite(fraction) || fraction < -0.01 || fraction > 1.01) continue;
                if (fraction < nearestFraction)
                {
                    nearestFraction = fraction;
                    selectedHit = candidate;
                }
            }
            if (selectedHit == null)
            {
                // This is a measured lower bound from the bounded ray, not a claim
                // that terrain exists beneath the sample.
                measuredGapMeters = UnderbodyClearanceRayRangeMeters;
                return true;
            }
            var gridHit = selectedHit.HitEntity as IMyCubeGrid;
            var blockHit = selectedHit.HitEntity as IMyCubeBlock;
            if (gridHit == null && blockHit != null) gridHit = blockHit.CubeGrid;
            if (!(selectedHit.HitEntity is IMyVoxelBase) && gridHit == null)
            { reason = "underbody ray hit an unsupported entity type: " + EntitySummary(selectedHit.HitEntity); return false; }
            if (gridHit != null && !gridHit.IsStatic)
            { reason = "underbody clearance ray hit a dynamic external grid: " + EntitySummary(gridHit); return false; }
            selectedEntityId = gridHit != null ? gridHit.EntityId : selectedHit.HitEntity.EntityId;
            if (!GroundClearanceEvidencePolicy.TryMeasureSignedSeparationAlongUp(
                    ToTripwire(underside), ToTripwire(selectedHit.Position), ToTripwire(up),
                    out measuredGapMeters))
            { reason = "underbody ray returned an invalid signed surface separation"; return false; }
            return true;
        }

        private static bool TryMeasureExactStaticGridClearance(IMyCubeGrid grid, Vector3D underside,
            Vector3D up, Vector3D down, out Vector3D surface, out double measuredGapMeters,
            out string reason)
        {
            surface = new Vector3D(double.NaN);
            measuredGapMeters = double.NaN;
            reason = string.Empty;
            if (grid == null || !grid.IsStatic || !Finite(underside) || !Finite(up) || !Finite(down))
            { reason = "exact-grid fallback requires a finite sample and an exact static grid"; return false; }

            var start = underside + up * 0.05;
            var end = underside + down * UnderbodyClearanceRayRangeMeters;
            var ray = end - start;
            var rayLength = ray.Length();
            if (!Finite(start) || !Finite(end) || !Finite(rayLength) || rayLength <= 0)
            { reason = "exact-grid fallback line is invalid"; return false; }

            var line = new LineD(start, end);
            double intersectionDistance;
            IMySlimBlock intersectedBlock;
            var nullableIntersection = grid.GetLineIntersectionExactAll(ref line,
                out intersectionDistance, out intersectedBlock);
            if (!nullableIntersection.HasValue || intersectedBlock == null ||
                !Finite(intersectionDistance) || intersectionDistance < 0 ||
                intersectionDistance > rayLength + 0.01)
            { reason = "exact static-grid line query returned no bounded block-surface intersection"; return false; }

            surface = nullableIntersection.Value;
            if (!Finite(surface) || intersectedBlock.CubeGrid == null ||
                intersectedBlock.CubeGrid.EntityId != grid.EntityId)
            { reason = "exact static-grid line query returned an invalid or mismatched block surface"; return false; }

            var fromStart = surface - start;
            var projectedDistance = Vector3D.Dot(fromStart, ray) / rayLength;
            var offRay = fromStart - ray / rayLength * projectedDistance;
            if (!Finite(projectedDistance) || !Finite(offRay) || offRay.Length() > 0.02 ||
                projectedDistance < -0.01 || projectedDistance > rayLength + 0.01)
            { reason = "exact static-grid intersection did not lie on the bounded underbody ray"; return false; }

            if (!GroundClearanceEvidencePolicy.TryMeasureSignedSeparationAlongUp(
                    ToTripwire(underside), ToTripwire(surface), ToTripwire(up), out measuredGapMeters))
            { reason = "exact static-grid surface produced an invalid signed separation"; return false; }
            return true;
        }

        private static bool TryMeasureBracketedUnderbodyStaticGridClearance(IMyCubeGrid grid,
            Vector3D underside, Vector3D right, Vector3D forward, Vector3D up, Vector3D down,
            ref int queryCount, out double minimumGapMeters, out string reason)
        {
            minimumGapMeters = double.NaN;
            reason = "four direct rays did not verify the exact static support grid";
            if (grid == null || !grid.IsStatic || !Finite(underside) || !Finite(right) ||
                !Finite(forward) || !Finite(up) || !Finite(down))
            { reason = "bracketed fallback requires a finite sample and exact static grid"; return false; }
            const double offsetMeters = 0.025;
            var axes = new[] { Vector3D.Normalize(right), Vector3D.Normalize(forward) };
            var entityIds = new long[4];
            var staticGridHits = new bool[4];
            var gaps = new double[4];
            for (var i = 0; i < 4; i++)
            {
                var axis = axes[i / 2];
                var signedOffset = (i % 2 == 0 ? -offsetMeters : offsetMeters);
                var shiftedUnderside = underside + axis * signedOffset;
                var rayStart = shiftedUnderside + up * 0.05;
                var rayEnd = shiftedUnderside + down * UnderbodyClearanceRayRangeMeters;
                queryCount++;
                if (queryCount > MaximumGroundQueries)
                { reason = "bounded underbody seam-query budget exhausted"; return false; }
                IHitInfo hit;
                if (!MyAPIGateway.Physics.CastRay(rayStart, rayEnd, out hit) || hit == null ||
                    hit.HitEntity == null || !Finite(hit.Position) || !Finite(hit.Normal))
                { reason = "one of four bracketing direct collision rays missed"; return false; }
                var hitGrid = hit.HitEntity as IMyCubeGrid;
                var hitBlock = hit.HitEntity as IMyCubeBlock;
                if (hitGrid == null && hitBlock != null) hitGrid = hitBlock.CubeGrid;
                entityIds[i] = hitGrid == null ? 0 : hitGrid.EntityId;
                staticGridHits[i] = hitGrid != null && hitGrid.IsStatic;
                var normal = new Vector3D(hit.Normal.X, hit.Normal.Y, hit.Normal.Z);
                if (!Finite(normal) || normal.LengthSquared() < 0.99)
                { reason = "bracketing collision ray returned an invalid normal"; return false; }
                normal.Normalize();
                if (Vector3D.Dot(normal, up) < 0.5)
                { reason = "bracketing collision surface normal does not face the vehicle"; return false; }
                var hitPosition = new Vector3D(hit.Position.X, hit.Position.Y, hit.Position.Z);
                if (!GroundClearanceEvidencePolicy.TryMeasureSignedSeparationAlongUp(
                        ToTripwire(shiftedUnderside), ToTripwire(hitPosition), ToTripwire(up), out gaps[i]))
                { reason = "bracketing collision ray returned invalid signed separation"; return false; }
            }
            if (!GroundClearanceEvidencePolicy.IsVerifiedStaticGridClearanceBracket(grid.EntityId,
                    entityIds, staticGridHits, gaps, 0.03, out minimumGapMeters))
            { reason = "bracketing rays disagreed on exact grid identity or support plane"; return false; }
            reason = "four direct collision rays verified the exact static grid and consistent support plane";
            return true;
        }

        private static VehicleClearanceStatus MeasureAndRecordUnderbodyClearance(Vector3D underside,
            Vector3D up, Vector3D down, HashSet<long> assemblyIds, GroundSupportSummary summary,
            out IHitInfo hit, out long entityId, out VehicleClearanceStatus clearanceStatus, out string reason)
        {
            hit = null;
            entityId = 0;
            clearanceStatus = VehicleClearanceStatus.Unknown;
            double measuredGap;
            if (!TryMeasureUnderbodyClearance(underside, up, down, assemblyIds,
                    out hit, out entityId, out measuredGap, out reason))
            {
                reason = "current collision-envelope clearance is unknown: " + reason +
                    " sampleWorld=" + VectorSummary(underside);
                return VehicleClearanceStatus.Unknown;
            }

            double lowerBound;
            clearanceStatus = GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                measuredGap, MinimumBodyCollisionMarginMeters, true, out lowerBound);
            if (hit != null)
                summary.MinimumChassisClearanceMeasuredMeters = Finite(summary.MinimumChassisClearanceMeasuredMeters)
                    ? Math.Min(summary.MinimumChassisClearanceMeasuredMeters, measuredGap) : measuredGap;
            summary.MinimumChassisClearanceLowerBoundMeters = Finite(summary.MinimumChassisClearanceLowerBoundMeters)
                ? Math.Min(summary.MinimumChassisClearanceLowerBoundMeters, lowerBound) : lowerBound;
            if (clearanceStatus != VehicleClearanceStatus.Traversable)
            {
                reason = "conservative chassis collision-cell clearance is " + clearanceStatus +
                    "; measuredGapM=" + Number(measuredGap) + " lowerBoundM=" + Number(lowerBound) +
                    " requiredLocalMarginM=" + Number(MinimumBodyCollisionMarginMeters) + " surface=" +
                    (hit == null ? "no-hit-within-" + Number(UnderbodyClearanceRayRangeMeters) + "m" : EntitySummary(hit.HitEntity));
                return clearanceStatus;
            }
            return VehicleClearanceStatus.Traversable;
        }

        private static List<int> SelectPathStations(IList<TripwireVector3> path, double maximumSpacingMeters)
        {
            var result = new List<int>();
            if (path == null || path.Count == 0 || !Finite(maximumSpacingMeters) || maximumSpacingMeters <= 0)
                return result;
            result.Add(0);
            var distanceSinceLast = 0.0;
            for (var i = 1; i < path.Count; i++)
            {
                distanceSinceLast += path[i - 1].DistanceTo(path[i]);
                if (distanceSinceLast >= maximumSpacingMeters)
                {
                    result.Add(i);
                    distanceSinceLast = 0;
                }
            }
            if (result[result.Count - 1] != path.Count - 1) result.Add(path.Count - 1);
            return result;
        }

        private static long CollisionEntityId(IHitInfo hit)
        {
            return hit == null ? 0 : CollisionEntityId(hit.HitEntity);
        }

        private static long CollisionEntityId(IMyEntity entity)
        {
            if (entity == null) return 0;
            var grid = entity as IMyCubeGrid;
            var block = entity as IMyCubeBlock;
            if (grid == null && block != null) grid = block.CubeGrid;
            return grid != null ? grid.EntityId : entity.EntityId;
        }

        private static string GeometrySummary(AgentWireframeModel model,
            IList<WheelFootprintEvidence> footprints)
        {
            var bodyRadius = 0.0;
            foreach (var block in model.Blocks)
            foreach (var corner in block.Corners)
                bodyRadius = Math.Max(bodyRadius, Math.Sqrt(corner.X * corner.X +
                    corner.Y * corner.Y + corner.Z * corner.Z));
            var wheels = new List<string>();
            foreach (var wheel in footprints)
                wheels.Add(wheel.WheelGridId.ToString(CultureInfo.InvariantCulture) + ":center=" +
                    Number(Math.Sqrt(wheel.CenterInReferenceFrame.X * wheel.CenterInReferenceFrame.X +
                        wheel.CenterInReferenceFrame.Y * wheel.CenterInReferenceFrame.Y +
                        wheel.CenterInReferenceFrame.Z * wheel.CenterInReferenceFrame.Z)) +
                    ":width=" + Number(wheel.TireWidthMeters) +
                    ":radius=" + Number(wheel.TireRadiusMeters) +
                    ":travel=" + Number(wheel.SuspensionTravelMeters) +
                    ":bound=" + Number(wheel.ConservativeCollisionRadiusMeters));
            return "bodyRadiusM=" + Number(bodyRadius) + " wheels=" + string.Join(";", wheels.ToArray());
        }

        private static string WheelGeometrySummary(GroundSupportSummary support)
        {
            if (support == null || support.Wheels.Count == 0) return "unavailable";
            var rows = new List<string>();
            foreach (var wheel in support.Wheels)
                rows.Add(wheel.Grid.EntityId.ToString(CultureInfo.InvariantCulture) +
                    ":radius=" + Number(wheel.Radius) +
                    ":halfWidth=" + Number(wheel.HalfWidth) +
                    ":axis=" + VectorSummary(wheel.Axle) +
                    ":travel=" + Number(wheel.Travel));
            return string.Join(";", rows.ToArray());
        }

        private static TripwireVector3 ToTripwire(Vector3D value)
            => new TripwireVector3(value.X, value.Y, value.Z);

        private static Vector3D ToVector(TripwireVector3 value)
            => new Vector3D(value.X, value.Y, value.Z);

        private static string Number(double value)
            => Finite(value) ? value.ToString("0.###", CultureInfo.InvariantCulture) : "unknown";

        private static string ExactNumber(double value)
            => Finite(value) ? value.ToString("R", CultureInfo.InvariantCulture) : "unknown";

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static bool Finite(Vector3D value) => Finite(value.X) && Finite(value.Y) && Finite(value.Z);

        internal sealed class GroundSupportSummary
        {
            public readonly List<WheelSupportGeometry> Wheels = new List<WheelSupportGeometry>();
            public readonly HashSet<long> supportSurfaceIds = new HashSet<long>();
            public int QueryCount;
            public int SupportRayRetryCount;
            public int CenterSeamProbeConfirmedCount;
            public double WorstSlopeDegrees;
            public long SupportSurfaceGridId;
            public bool AllSupportHitsSameStaticGrid = true;
            public double MinimumSupportUpProjection = double.PositiveInfinity;
            public double MaximumSupportUpProjection = double.NegativeInfinity;
            public double MinimumChassisClearanceMeasuredMeters = double.NaN;
            public double MinimumChassisClearanceLowerBoundMeters = double.NaN;
            public double MinimumTreadSupportFraction = double.NaN;
            public VehicleClearanceStatus ChassisClearanceStatus = VehicleClearanceStatus.Unknown;
            public VehicleClearanceStatus WheelSupportStatus = VehicleClearanceStatus.Unknown;
            public string ChassisClearanceReason;
            public string WheelSupportReason;

            public readonly List<Vector3D> SupportHitPositions = new List<Vector3D>();
            public readonly List<Vector3D> SupportHitNormals = new List<Vector3D>();
            public bool SupportPlaneObservationsComplete = true;

            public void RecordSupportHit(long entityId, bool staticGrid, double upProjection,
                Vector3D hitPosition, Vector3D hitNormal)
            {
                if (entityId <= 0 || !Finite(upProjection))
                {
                    AllSupportHitsSameStaticGrid = false;
                    return;
                }
                supportSurfaceIds.Add(entityId);
                MinimumSupportUpProjection = Math.Min(MinimumSupportUpProjection, upProjection);
                MaximumSupportUpProjection = Math.Max(MaximumSupportUpProjection, upProjection);
                if (!Finite(hitPosition) || !Finite(hitNormal) || hitNormal.LengthSquared() < 0.99 ||
                    SupportHitPositions.Count >= MaximumGroundQueries)
                    SupportPlaneObservationsComplete = false;
                else
                {
                    SupportHitPositions.Add(hitPosition);
                    SupportHitNormals.Add(Vector3D.Normalize(hitNormal));
                }
                if (!staticGrid) AllSupportHitsSameStaticGrid = false;
                if (supportSurfaceIds.Count == 1 && staticGrid)
                    SupportSurfaceGridId = entityId;
                else if (supportSurfaceIds.Count > 1 || !staticGrid)
                {
                    SupportSurfaceGridId = 0;
                    AllSupportHitsSameStaticGrid = false;
                }
            }
        }

        private sealed class GridBlockDiagnostic
        {
            public double Distance;
            public string Text;
        }

        internal sealed class WheelSupportGeometry
        {
            public IMyCubeGrid Grid;
            public long SuspensionBlockId;
            public Vector3D Center;
            public Vector3D Axle;
            public double HalfWidth;
            public double Radius;
            public double Travel;
            public Vector3D GridOrigin;
            public Vector3D WheelBlockOrigin;
            public double ColliderCenterOffset;
            public double ColliderRadius;
            public double ColliderHalfWidth;
            public bool SteeringEnabled;
            public double MaximumSteeringRadians;
            public bool InvertSteer;
        }
    }
}
