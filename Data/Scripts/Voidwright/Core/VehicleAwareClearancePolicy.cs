using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace Voidwright.Core
{
    public enum VehicleClearanceStatus
    {
        Traversable,
        Blocked,
        Unknown
    }

    public static class VehicleClearanceActionPolicy
    {
        public static bool IsSupportedWAction(string action)
            => string.Equals(action, "preflight-only", StringComparison.Ordinal) ||
               string.Equals(action, "drive-to-coordinate-depth", StringComparison.Ordinal);
    }

    public struct TripwireVector3
    {
        public readonly double X;
        public readonly double Y;
        public readonly double Z;

        public TripwireVector3(double x, double y, double z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        public bool IsFinite
            => Finite(X) && Finite(Y) && Finite(Z);

        public double DistanceTo(TripwireVector3 other)
        {
            var x = X - other.X;
            var y = Y - other.Y;
            var z = Z - other.Z;
            return Math.Sqrt(x * x + y * y + z * z);
        }

        public static TripwireVector3 operator +(TripwireVector3 left, TripwireVector3 right)
            => new TripwireVector3(left.X + right.X, left.Y + right.Y, left.Z + right.Z);

        public static TripwireVector3 operator -(TripwireVector3 left, TripwireVector3 right)
            => new TripwireVector3(left.X - right.X, left.Y - right.Y, left.Z - right.Z);

        public static TripwireVector3 operator *(TripwireVector3 value, double scale)
            => new TripwireVector3(value.X * scale, value.Y * scale, value.Z * scale);

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public sealed class TripwireBounds
    {
        public string Identity;
        public TripwireVector3 Minimum;
        public TripwireVector3 Maximum;
        public double UncertaintyMeters;

        public bool IsValid
            => Minimum.IsFinite && Maximum.IsFinite &&
               Minimum.X <= Maximum.X && Minimum.Y <= Maximum.Y && Minimum.Z <= Maximum.Z &&
               Finite(UncertaintyMeters) && UncertaintyMeters >= 0;

        public bool Contains(TripwireBounds other, double insetMeters)
        {
            if (!IsValid || other == null || !other.IsValid || !Finite(insetMeters) || insetMeters < 0)
                return false;
            return other.Minimum.X >= Minimum.X + insetMeters &&
                   other.Minimum.Y >= Minimum.Y + insetMeters &&
                   other.Minimum.Z >= Minimum.Z + insetMeters &&
                   other.Maximum.X <= Maximum.X - insetMeters &&
                   other.Maximum.Y <= Maximum.Y - insetMeters &&
                   other.Maximum.Z <= Maximum.Z - insetMeters;
        }

        public TripwireBounds Expanded(double amountMeters)
        {
            if (!IsValid || !Finite(amountMeters) || amountMeters < 0) return null;
            return new TripwireBounds
            {
                Identity = Identity,
                Minimum = new TripwireVector3(Minimum.X - amountMeters, Minimum.Y - amountMeters,
                    Minimum.Z - amountMeters),
                Maximum = new TripwireVector3(Maximum.X + amountMeters, Maximum.Y + amountMeters,
                    Maximum.Z + amountMeters),
                UncertaintyMeters = 0
            };
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    /// <summary>
    /// A sphere about the vehicle reference point that encloses every physical grid,
    /// wheel, suspension, articulation excursion, and declared collision margin.
    /// The caller must supply defensible extension bounds; block cells alone are not enough.
    /// </summary>
    public sealed class TripwireVehicleEnvelope
    {
        public string Version;
        public long ReferenceEntityId;
        public double BoundingRadiusMeters;
        public bool AssemblyInventoryComplete;
        public bool WheelCollisionExtentBounded;
        public bool ArticulationAndSuspensionBounded;
        public double CollisionMarginMeters;

        public bool IsConservative
            => !string.IsNullOrWhiteSpace(Version) && ReferenceEntityId > 0 && Finite(BoundingRadiusMeters) &&
               BoundingRadiusMeters > 0 && AssemblyInventoryComplete &&
               WheelCollisionExtentBounded && ArticulationAndSuspensionBounded &&
               Finite(CollisionMarginMeters) && CollisionMarginMeters >= 0;

        /// <summary>Build a conservative sphere from the existing Agent Core block wireframe.</summary>
        public static TripwireVehicleEnvelope FromWireframe(
            AgentWireframeModel model,
            bool assemblyInventoryComplete,
            bool wheelCollisionExtentBounded,
            double wheelAndSuspensionExtensionMeters,
            bool articulationAndSuspensionBounded,
            double articulationExtensionMeters,
            double collisionMarginMeters,
            string version)
        {
            if (model == null) throw new ArgumentNullException("model");
            if (model.ReferenceEntityId <= 0 || !model.SourceSnapshotComplete ||
                !model.AssemblyInventoryComplete || !assemblyInventoryComplete ||
                !wheelCollisionExtentBounded || !articulationAndSuspensionBounded ||
                !Finite(wheelAndSuspensionExtensionMeters) || wheelAndSuspensionExtensionMeters < 0 ||
                !Finite(articulationExtensionMeters) || articulationExtensionMeters < 0 ||
                !Finite(collisionMarginMeters) || collisionMarginMeters < 0 ||
                string.IsNullOrWhiteSpace(version)) return null;

            var maximumCornerRadius = 0.0;
            var foundCorner = false;
            foreach (var block in model.Blocks)
            {
                if (block == null || block.Corners == null || block.Corners.Count != 8) return null;
                foreach (var corner in block.Corners)
                {
                    if (!Finite(corner.X) || !Finite(corner.Y) || !Finite(corner.Z)) return null;
                    var cornerRadius = Math.Sqrt(corner.X * corner.X + corner.Y * corner.Y + corner.Z * corner.Z);
                    if (!Finite(cornerRadius)) return null;
                    maximumCornerRadius = Math.Max(maximumCornerRadius, cornerRadius);
                    foundCorner = true;
                }
            }
            if (!foundCorner) return null;
            var radius = maximumCornerRadius + wheelAndSuspensionExtensionMeters +
                         articulationExtensionMeters;
            if (!Finite(radius) || radius <= 0) return null;
            return new TripwireVehicleEnvelope
            {
                Version = version,
                ReferenceEntityId = model.ReferenceEntityId,
                BoundingRadiusMeters = radius,
                AssemblyInventoryComplete = true,
                WheelCollisionExtentBounded = true,
                ArticulationAndSuspensionBounded = true,
                CollisionMarginMeters = collisionMarginMeters
            };
        }

        public static TripwireVehicleEnvelope FromWireframeWithWheelFootprints(
            AgentWireframeModel model,
            IList<WheelFootprintEvidence> wheelFootprints,
            bool articulationAndSuspensionBounded,
            double articulationExtensionMeters,
            double collisionMarginMeters,
            string version)
        {
            if (model == null || wheelFootprints == null || wheelFootprints.Count == 0 ||
                !model.AssemblyInventoryComplete || !model.SourceSnapshotComplete) return null;
            var bodyRadius = 0.0;
            var hasBodyCorner = false;
            foreach (var block in model.Blocks)
            {
                if (block == null || block.Corners == null || block.Corners.Count != 8) return null;
                foreach (var corner in block.Corners)
                {
                    if (!Finite(corner.X) || !Finite(corner.Y) || !Finite(corner.Z)) return null;
                    bodyRadius = Math.Max(bodyRadius, Math.Sqrt(corner.X * corner.X +
                        corner.Y * corner.Y + corner.Z * corner.Z));
                    hasBodyCorner = true;
                }
            }
            if (!hasBodyCorner) return null;
            var wheelExtent = 0.0;
            foreach (var wheel in wheelFootprints)
            {
                if (wheel == null || !wheel.IsCollisionBounded) return null;
                wheelExtent = Math.Max(wheelExtent,
                    Math.Sqrt(wheel.CenterInReferenceFrame.X * wheel.CenterInReferenceFrame.X +
                              wheel.CenterInReferenceFrame.Y * wheel.CenterInReferenceFrame.Y +
                              wheel.CenterInReferenceFrame.Z * wheel.CenterInReferenceFrame.Z) +
                    wheel.ConservativeCollisionRadiusMeters);
            }
            return FromWireframe(model, model.AssemblyInventoryComplete, true,
                Math.Max(0, wheelExtent - bodyRadius), articulationAndSuspensionBounded,
                articulationExtensionMeters, collisionMarginMeters, version);
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public sealed class TripwireTrajectory
    {
        public string Candidate;
        public long ReferenceEntityId;
        public TripwireVector3 GravityUp;
        public bool GravityUpKnown;
        public readonly List<TripwireVector3> ReferencePath = new List<TripwireVector3>();
        public bool DeviationBoundKnown;
        public double MaximumDeviationMeters;
        public bool StoppingDistanceBoundKnown;
        public double StoppingDistanceMeters;
    }

    /// <summary>All IDs must match exactly; this is freshness binding, not authorization.</summary>
    public sealed class TripwireBinding
    {
        public string RunId;
        public string SessionId;
        public string FixtureId;
        public string Instance;
        public long GridId;
        public long ControllerId;

        public bool Matches(TripwireBinding other)
            => other != null && Exact(RunId, other.RunId) && Exact(SessionId, other.SessionId) &&
               Exact(FixtureId, other.FixtureId) && Exact(Instance, other.Instance) &&
               GridId > 0 && GridId == other.GridId && ControllerId > 0 &&
               ControllerId == other.ControllerId;

        private static bool Exact(string left, string right)
            => !string.IsNullOrWhiteSpace(left) && string.Equals(left, right, StringComparison.Ordinal);
    }

    public sealed class TripwireObstacle
    {
        public string Identity;
        public TripwireBounds Bounds;
        // Exact gravity-up projection of a sampled collision cell's highest
        // corner. NaN for obstacles without block-level support geometry.
        public double MaximumUpProjectionMeters = double.NaN;
        public readonly List<TripwireVector3> WorldCorners = new List<TripwireVector3>();
    }

    public sealed class TripwireObservation
    {
        public string Source;
        public TripwireBinding Binding;
        public long CapturedTick;
        public long VehicleReferenceEntityId;
        public TripwireVector3 VehicleReferencePosition;
        public readonly List<TripwireBounds> ObservedFreeVolumes = new List<TripwireBounds>();
        public readonly List<TripwireObstacle> Obstacles = new List<TripwireObstacle>();
        public bool ContinuousWheelSupportVerified;
        public bool SupportCoversCandidatePath;
        public long SupportCapturedTick;
        public double SupportConfidence;
        public string SupportSource;
    }

    public sealed class VehicleClearanceResult
    {
        // Snapshot of the exact evaluator inputs/result. Consumers must render this
        // record; they must not recalculate collision geometry for presentation.
        public VehicleClearanceDecisionTrace DecisionTrace;
        public VehicleClearanceStatus Status;
        public string Candidate;
        public string ReasonCode;
        public string Summary;
        public string EnvelopeVersion;
        public string ObservationSource;
        public long ObservationTick;
        public double SupportConfidence = double.NaN;
        public string SupportEvidenceSource;
        public int EvaluatedSegments;
        public int ConflictSegment = -1;
        public string ObstacleIdentity;
        public double MinimumClearanceLowerBoundMeters = double.NaN;
        public double MinimumChassisClearanceMeasuredMeters = double.NaN;
        public double MinimumChassisClearanceLowerBoundMeters = double.NaN;
        public string ChassisClearanceEvidenceSource;
        public VehicleClearanceStatus ChassisClearanceStatus = VehicleClearanceStatus.Unknown;
        public VehicleClearanceStatus WheelSupportStatus = VehicleClearanceStatus.Unknown;
        public string ChassisClearanceReason;
        public string WheelSupportReason;
        public double MinimumTreadSupportFraction = double.NaN;
        public bool LandCurvaturePlanAvailable;
        public double PlannedWheelbaseMeters = double.NaN;
        public double PlannedMaximumSteeringRadians = double.NaN;
        public double PlannedSteeringResponseScale = double.NaN;
        public double PlannedCurvaturePerMeter = double.NaN;
        public double PlannedTurningRadiusMeters = double.NaN;
        public double PlannedSteeringCommand = double.NaN;
        // Local, freshly evaluated reference trajectory. Consumers may use
        // it to reject a previously executed corridor; its presence alone
        // never grants clearance or support.
        public readonly List<TripwireVector3> CandidateReferencePath = new List<TripwireVector3>();
        public readonly List<string> UnknownRegions = new List<string>();
        public readonly List<VehicleClearanceSegmentEvidence> SegmentEvidence = new List<VehicleClearanceSegmentEvidence>();
        public string SuggestedObservation;
    }

    public sealed class VehicleClearanceSegmentEvidence
    {
        public int Index;
        public double StationStartMeters = double.NaN, StationEndMeters = double.NaN;
        public TripwireVector3 Start, End;
        public TripwireBounds EvaluatedSweptBounds;
        public string Status = "UNKNOWN";
        public string ProfileClass = "UNKNOWN";
        public string ClearanceBasis = "UNKNOWN";
        public string ObstacleIdentity;
        public TripwireBounds ObstacleBounds;
        public double ClearanceLowerBoundMeters = double.NaN;
        // Diagnostic only: Euclidean centerline distance to uncertainty-expanded obstacle bounds,
        // and the residual after subtracting the conservative spherical vehicle envelope.
        public double CenterlineToObstacleDistanceMeters = double.NaN;
        public double CenterlineToEnvelopeClearanceMeters = double.NaN;
        public double RequiredHalfWidthMeters = double.NaN;
        public double AvailableWidthLowerBoundMeters = double.NaN;
        public double AvailableLeftMeters = double.NaN, AvailableRightMeters = double.NaN;
        public double LeftMarginMeters = double.NaN, RightMarginMeters = double.NaN;
    }

    /// <summary>
    /// Fail-closed continuous segment check. A bounding sphere encloses body orientation changes;
    /// the sphere is conservatively represented by an expanded AABB. Each linear path segment is
    /// checked continuously by a slab intersection test, and an explicit deviation bound inflates
    /// the sphere for curved/interpolated motion. Rays never create observed-free volumes.
    /// </summary>
    public static class VehicleAwareClearancePolicy
    {
        public const double MinimumSupportConfidence = 0.99;

        public static VehicleClearanceResult Evaluate(VehicleClearanceInput input)
        {
            var result = EvaluateCore(input);
            result.DecisionTrace = VehicleClearanceDecisionTrace.Capture(input, result);
            return result;
        }

        private static VehicleClearanceResult EvaluateCore(VehicleClearanceInput input)
        {
            var result = new VehicleClearanceResult
            {
                Status = VehicleClearanceStatus.Unknown,
                Candidate = input == null || input.Trajectory == null ? string.Empty : input.Trajectory.Candidate,
                ReasonCode = "evidence_incomplete",
                Summary = "Candidate maneuver cannot be established as traversable.",
                SuggestedObservation = "Capture a fresh, run-bound vehicle envelope, clearance volume, obstacle bounds, and continuous support evidence."
            };
            if (input == null || input.Trajectory == null)
            {
                result.ReasonCode = "candidate_missing";
                result.UnknownRegions.Add("trajectory");
                return result;
            }

            var path = input.Trajectory;
            if (path.ReferencePath.Count < 2 || string.IsNullOrWhiteSpace(path.Candidate))
                result.UnknownRegions.Add("candidate trajectory is missing or has fewer than two poses");
            if (!path.DeviationBoundKnown || !Finite(path.MaximumDeviationMeters) || path.MaximumDeviationMeters < 0)
                result.UnknownRegions.Add("between-sample trajectory deviation bound");
            if (!path.StoppingDistanceBoundKnown || !Finite(path.StoppingDistanceMeters) || path.StoppingDistanceMeters < 0)
                result.UnknownRegions.Add("bounded stopping trajectory");
            if (!ValidPath(path)) result.UnknownRegions.Add("finite candidate path coordinates");

            if (input.Envelope == null || !input.Envelope.IsConservative)
                result.UnknownRegions.Add("conservative full-assembly collision envelope, including wheels and articulation");
            else result.EnvelopeVersion = input.Envelope.Version;

            var observation = input.Observation;
            if (observation == null)
                result.UnknownRegions.Add("run-bound spatial observation");
            else
            {
                result.ObservationSource = observation.Source;
                result.ObservationTick = observation.CapturedTick;
                result.SupportConfidence = observation.SupportConfidence;
                result.SupportEvidenceSource = observation.SupportSource;
                if (string.IsNullOrWhiteSpace(observation.Source))
                    result.UnknownRegions.Add("observation source identity");
                if (input.ExpectedBinding == null || !input.ExpectedBinding.Matches(observation.Binding))
                    result.UnknownRegions.Add("exact run/session/fixture/instance/grid/controller binding");
                if (input.Envelope != null && path.ReferenceEntityId > 0 &&
                    (input.Envelope.ReferenceEntityId != path.ReferenceEntityId ||
                     observation.VehicleReferenceEntityId != path.ReferenceEntityId))
                    result.UnknownRegions.Add("envelope, observation pose, and trajectory reference entity mismatch");
                if (observation.CapturedTick <= 0 || input.CurrentTick < observation.CapturedTick ||
                    input.MaximumObservationAgeTicks < 0 ||
                    input.CurrentTick - observation.CapturedTick > input.MaximumObservationAgeTicks)
                    result.UnknownRegions.Add("fresh observation tick");
                if (path.ReferencePath.Count > 0 &&
                    (!observation.VehicleReferencePosition.IsFinite ||
                     !Finite(input.MaximumStartPoseErrorMeters) || input.MaximumStartPoseErrorMeters < 0 ||
                     observation.VehicleReferencePosition.DistanceTo(path.ReferencePath[0]) > input.MaximumStartPoseErrorMeters))
                    result.UnknownRegions.Add("observation pose does not match candidate start pose");
            }

            if (result.UnknownRegions.Count > 0)
            {
                result.ReasonCode = "required_geometry_or_binding_missing";
                result.Summary = "Clearance is UNKNOWN; missing or unverified: " +
                    string.Join("; ", result.UnknownRegions) + ".";
                result.SuggestedObservation = "Refresh the exact run-bound snapshot and provide a conservative articulated-body envelope plus bounded trajectory and stop profile.";
                return result;
            }

            var support = observation.ContinuousWheelSupportVerified &&
                          observation.SupportCoversCandidatePath &&
                          observation.SupportCapturedTick == observation.CapturedTick &&
                          Finite(observation.SupportConfidence) &&
                          observation.SupportConfidence >= MinimumSupportConfidence &&
                          !string.IsNullOrWhiteSpace(observation.SupportSource);
            result.WheelSupportStatus = support ? VehicleClearanceStatus.Traversable : VehicleClearanceStatus.Unknown;
            result.WheelSupportReason = support ? "continuous_support_verified" : "wheel_support_unverified";
            var effectiveRadius = input.Envelope.BoundingRadiusMeters + input.Envelope.CollisionMarginMeters +
                                  path.MaximumDeviationMeters;
            if (!Finite(effectiveRadius) || effectiveRadius <= 0)
            {
                result.ReasonCode = "invalid_envelope";
                result.UnknownRegions.Add("effective swept-envelope radius");
                return result;
            }

            var points = BuildStoppingPath(path);
            if (points == null)
            {
                result.ReasonCode = "stopping_path_invalid";
                result.UnknownRegions.Add("bounded stopping trajectory direction");
                return result;
            }

            var allSegmentsCovered = true;
            var minimumClearance = double.PositiveInfinity;
            var routeStation = 0.0;
            for (var segment = 0; segment < points.Count - 1; segment++)
            {
                var sweptBounds = SegmentBounds(points[segment], points[segment + 1], effectiveRadius);
                if (sweptBounds == null)
                {
                    result.ReasonCode = "invalid_swept_bounds";
                    result.UnknownRegions.Add("segment " + segment + " swept bounds");
                    return result;
                }
                result.EvaluatedSegments++;
                var segmentEvidence = new VehicleClearanceSegmentEvidence
                {
                    Index = segment, Start = points[segment], End = points[segment + 1],
                    EvaluatedSweptBounds = sweptBounds, StationStartMeters = routeStation,
                    StationEndMeters = routeStation + points[segment].DistanceTo(points[segment + 1]),
                    RequiredHalfWidthMeters = effectiveRadius
                };
                result.SegmentEvidence.Add(segmentEvidence);
                var segmentBlocked = false;
                TripwireObstacle firstBlockingObstacle = null;
                TripwireBounds firstBlockingBounds = null;
                var obstacleGeometryComplete = true;
                foreach (var obstacle in observation.Obstacles)
                {
                    if (obstacle == null || obstacle.Bounds == null || !obstacle.Bounds.IsValid)
                    {
                        allSegmentsCovered = false;
                        obstacleGeometryComplete = false;
                        result.UnknownRegions.Add("invalid obstacle geometry");
                        continue;
                    }
                    TripwireVector3 obstacleStart, obstacleEnd;
                    TripwireBounds orientedObstacle;
                    var hasOrientedBounds = TryProjectOrientedObstacle(obstacle, points[segment],
                        points[segment + 1], out obstacleStart, out obstacleEnd, out orientedObstacle);
                    var obstacleBounds = hasOrientedBounds ? orientedObstacle : obstacle.Bounds;
                    var expandedObstacle = obstacleBounds.Expanded(obstacle.Bounds.UncertaintyMeters);
                    if (expandedObstacle == null)
                    {
                        allSegmentsCovered = false;
                        obstacleGeometryComplete = false;
                        result.UnknownRegions.Add("obstacle uncertainty bounds");
                        continue;
                    }
                    var centerlineStart = hasOrientedBounds ? obstacleStart : points[segment];
                    var centerlineEnd = hasOrientedBounds ? obstacleEnd : points[segment + 1];
                    var centerlineDistance = SegmentToBoundsDistance(centerlineStart, centerlineEnd,
                        expandedObstacle);
                    if (Finite(centerlineDistance) &&
                        (!Finite(segmentEvidence.CenterlineToObstacleDistanceMeters) ||
                         centerlineDistance < segmentEvidence.CenterlineToObstacleDistanceMeters))
                    {
                        segmentEvidence.CenterlineToObstacleDistanceMeters = centerlineDistance;
                        segmentEvidence.CenterlineToEnvelopeClearanceMeters = centerlineDistance - effectiveRadius;
                    }
                    var intersects = hasOrientedBounds
                        ? SegmentIntersectsBounds(obstacleStart, obstacleEnd,
                            expandedObstacle.Expanded(effectiveRadius))
                        : SegmentIntersectsBounds(points[segment], points[segment + 1],
                            expandedObstacle.Expanded(effectiveRadius));
                    if (intersects)
                    {
                        if (!segmentBlocked)
                        {
                            segmentBlocked = true;
                            firstBlockingObstacle = obstacle;
                            firstBlockingBounds = expandedObstacle;
                        }
                    }
                    var obstacleSweepBounds = hasOrientedBounds
                        ? SegmentBounds(obstacleStart, obstacleEnd, effectiveRadius)
                        : sweptBounds;
                    minimumClearance = Math.Min(minimumClearance,
                        BoundsGapLowerBound(obstacleSweepBounds, expandedObstacle));
                }
                if (!obstacleGeometryComplete)
                {
                    // Do not present a nearest-obstacle diagnostic as complete when any member
                    // of the observed obstacle inventory lacks usable geometry.
                    segmentEvidence.CenterlineToObstacleDistanceMeters = double.NaN;
                    segmentEvidence.CenterlineToEnvelopeClearanceMeters = double.NaN;
                }

                var covered = false;
                var segmentBoundaryClearance = double.NegativeInfinity;
                var bestSideMargin = double.NegativeInfinity;
                var lateralKnown = path.GravityUpKnown && path.GravityUp.IsFinite;
                var direction = points[segment + 1] - points[segment];
                var lateral = lateralKnown ? Cross(path.GravityUp, direction) : new TripwireVector3(0,0,0);
                var lateralLength = Math.Sqrt(lateral.X*lateral.X + lateral.Y*lateral.Y + lateral.Z*lateral.Z);
                lateralKnown = lateralKnown && Finite(lateralLength) && lateralLength > 1e-9;
                if (lateralKnown) lateral = lateral * (1.0 / lateralLength);
                foreach (var freeVolume in observation.ObservedFreeVolumes)
                {
                    if (freeVolume != null && freeVolume.IsValid &&
                        freeVolume.Contains(sweptBounds, freeVolume.UncertaintyMeters))
                    {
                        covered = true;
                        segmentBoundaryClearance = Math.Max(segmentBoundaryClearance,
                            BoundsBoundaryGap(sweptBounds, freeVolume, freeVolume.UncertaintyMeters));
                        if (lateralKnown)
                        {
                            var center = (points[segment] + points[segment + 1]) * 0.5;
                            double left, right;
                            if (RayBoundsDistances(center, lateral, freeVolume, freeVolume.UncertaintyMeters, out left, out right) &&
                                Math.Min(left, right) - effectiveRadius > bestSideMargin)
                            {
                                bestSideMargin = Math.Min(left, right) - effectiveRadius;
                                segmentEvidence.AvailableLeftMeters = left;
                                segmentEvidence.AvailableRightMeters = right;
                                segmentEvidence.LeftMarginMeters = left - effectiveRadius;
                                segmentEvidence.RightMarginMeters = right - effectiveRadius;
                            }
                        }
                    }
                }
                if (!covered)
                {
                    allSegmentsCovered = false;
                    result.UnknownRegions.Add("segment " + segment + " swept volume outside observed-clear space");
                }
                else
                {
                    if (obstacleGeometryComplete && lateralKnown && Finite(segmentEvidence.AvailableLeftMeters) &&
                        Finite(segmentEvidence.AvailableRightMeters))
                    {
                        var lateralObstacleGeometryComplete = true;
                        foreach (var obstacle in observation.Obstacles)
                        {
                            double obstacleLeft, obstacleRight;
                            if (!TryGetLateralObstacleClearance(obstacle, points[segment], points[segment + 1],
                                    lateral, path.GravityUp, effectiveRadius, out obstacleLeft, out obstacleRight))
                            { lateralObstacleGeometryComplete = false; break; }
                            if (Finite(obstacleLeft))
                                segmentEvidence.AvailableLeftMeters = Math.Min(segmentEvidence.AvailableLeftMeters, obstacleLeft);
                            if (Finite(obstacleRight))
                                segmentEvidence.AvailableRightMeters = Math.Min(segmentEvidence.AvailableRightMeters, obstacleRight);
                        }
                        if (lateralObstacleGeometryComplete)
                        {
                            segmentEvidence.LeftMarginMeters = segmentEvidence.AvailableLeftMeters - effectiveRadius;
                            segmentEvidence.RightMarginMeters = segmentEvidence.AvailableRightMeters - effectiveRadius;
                            segmentEvidence.AvailableWidthLowerBoundMeters =
                                segmentEvidence.AvailableLeftMeters + segmentEvidence.AvailableRightMeters;
                            segmentEvidence.ClearanceBasis = "observed-free-volume and conservative projected obstacle bounds";
                        }
                        else
                        {
                            segmentEvidence.AvailableLeftMeters = double.NaN;
                            segmentEvidence.AvailableRightMeters = double.NaN;
                            segmentEvidence.LeftMarginMeters = double.NaN;
                            segmentEvidence.RightMarginMeters = double.NaN;
                            segmentEvidence.AvailableWidthLowerBoundMeters = double.NaN;
                            segmentEvidence.ClearanceBasis = "UNKNOWN: obstacle geometry could not be conservatively projected";
                        }
                    }
                    else if (!obstacleGeometryComplete)
                    {
                        segmentEvidence.AvailableLeftMeters = double.NaN;
                        segmentEvidence.AvailableRightMeters = double.NaN;
                        segmentEvidence.LeftMarginMeters = double.NaN;
                        segmentEvidence.RightMarginMeters = double.NaN;
                        segmentEvidence.AvailableWidthLowerBoundMeters = double.NaN;
                        segmentEvidence.ClearanceBasis = "UNKNOWN: obstacle inventory contains invalid geometry";
                    }
                    segmentEvidence.Status = segmentBlocked ? "BLOCKED" : "TRAVERSABLE";
                    segmentEvidence.ClearanceLowerBoundMeters = segmentBoundaryClearance;
                    if (segmentBlocked)
                    {
                        segmentEvidence.ProfileClass = "BLOCKED";
                        segmentEvidence.ClearanceLowerBoundMeters = 0;
                    }
                    else if (lateralKnown && !double.IsNaN(segmentEvidence.LeftMarginMeters) &&
                        !double.IsNaN(segmentEvidence.RightMarginMeters))
                        segmentEvidence.ProfileClass = Math.Min(segmentEvidence.LeftMarginMeters,
                            segmentEvidence.RightMarginMeters) <= input.Envelope.CollisionMarginMeters
                            ? "NARROW" : "TRAVERSABLE";
                    minimumClearance = Math.Min(minimumClearance, segmentBoundaryClearance);
                }
                routeStation = segmentEvidence.StationEndMeters;
                if (segmentBlocked)
                {
                    var obstacle = firstBlockingObstacle;
                    var obstacleBounds = firstBlockingBounds;
                    segmentEvidence.Status = "BLOCKED";
                    segmentEvidence.ProfileClass = "BLOCKED";
                    segmentEvidence.ObstacleIdentity = obstacle == null
                        ? "UNKNOWN" : obstacle.Identity ?? obstacle.Bounds.Identity;
                    segmentEvidence.ObstacleBounds = obstacleBounds == null ? null : CloneBounds(obstacleBounds);
                    result.Status = VehicleClearanceStatus.Blocked;
                    result.ReasonCode = "swept_envelope_intersects_obstacle";
                    result.Summary = "The conservative vehicle envelope intersects observed obstacle geometry; obstacle=" +
                        (obstacle == null ? "unknown" : obstacle.Identity ?? obstacle.Bounds.Identity ?? "unknown") +
                        " bounds=" + (obstacle == null ? "unknown" : BoundsSummary(obstacle.Bounds)) +
                        " maximumUpProjectionM=" + (obstacle != null && Finite(obstacle.MaximumUpProjectionMeters)
                            ? obstacle.MaximumUpProjectionMeters.ToString("R", CultureInfo.InvariantCulture)
                            : "unknown") + ".";
                    result.ConflictSegment = segment;
                    result.ObstacleIdentity = segmentEvidence.ObstacleIdentity;
                    result.MinimumClearanceLowerBoundMeters = 0;
                    result.UnknownRegions.Clear();
                    result.SuggestedObservation = "Choose a different candidate path or obtain finer geometry if the conservative envelope is too broad.";
                    return result;
                }
            }

            result.MinimumClearanceLowerBoundMeters = Finite(minimumClearance) ? minimumClearance : double.NaN;
            if (!support)
            {
                result.UnknownRegions.Add("verified wheel contact support through the candidate maneuver");
                if (string.IsNullOrWhiteSpace(observation.SupportSource))
                    result.UnknownRegions.Add("authoritative support measurement source");
            }
            if (!allSegmentsCovered || !support)
            {
                result.Status = VehicleClearanceStatus.Unknown;
                result.ReasonCode = !support ? "wheel_support_unverified" : "swept_volume_not_fully_observed";
                result.Summary = !support
                    ? "Obstacle clearance is insufficient without verified wheel contact support across the maneuver."
                    : "No observed obstacle conflict was found, but the entire swept volume is not known clear.";
                result.SuggestedObservation = !support
                    ? "Verify a bounded central contact patch and adequate surrounding tread support for each wheel along the candidate path, or report support as unknown."
                    : "Observe the uncovered swept-volume regions with a source that reports bounded 3D geometry.";
                return result;
            }

            result.Status = VehicleClearanceStatus.Traversable;
            result.ReasonCode = "swept_volume_and_support_verified";
            result.Summary = "The conservative swept volume is inside observed-clear space and continuous wheel support is verified.";
            result.SuggestedObservation = string.Empty;
            return result;
        }

        public static VehicleClearanceResult RayOnlyEvidenceIsUnknown(string candidate, string source,
            long capturedTick, string reason)
        {
            var result = new VehicleClearanceResult
            {
                Status = VehicleClearanceStatus.Unknown,
                Candidate = candidate ?? string.Empty,
                ReasonCode = "ray_samples_do_not_establish_swept_volume",
                Summary = reason ?? "Point-ray observations do not establish a vehicle-sized swept volume.",
                ObservationSource = source ?? string.Empty,
                ObservationTick = capturedTick,
                SuggestedObservation = "Acquire bounded 3D obstacle geometry and support evidence for the complete candidate maneuver."
            };
            result.UnknownRegions.Add("full physical vehicle envelope through steering and suspension articulation");
            result.UnknownRegions.Add("observed-clear 3D volumes covering every trajectory segment and stopping distance");
            result.UnknownRegions.Add("verified wheel contact support through the maneuver");
            result.UnknownRegions.Add("bounded steering-arc and stopping trajectory");
            return result;
        }

        public static bool IsMotionPermitted(VehicleClearanceResult result)
            => result != null && result.Status == VehicleClearanceStatus.Traversable;

        private static List<TripwireVector3> BuildStoppingPath(TripwireTrajectory path)
        {
            if (path == null || !ValidPath(path) || !path.StoppingDistanceBoundKnown ||
                !Finite(path.StoppingDistanceMeters) || path.StoppingDistanceMeters < 0) return null;
            var points = new List<TripwireVector3>(path.ReferencePath);
            if (path.StoppingDistanceMeters <= 0) return points;
            var start = points[points.Count - 2];
            var end = points[points.Count - 1];
            var dx = end.X - start.X;
            var dy = end.Y - start.Y;
            var dz = end.Z - start.Z;
            var length = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            if (!Finite(length) || length <= 0) return null;
            points.Add(new TripwireVector3(end.X + dx / length * path.StoppingDistanceMeters,
                end.Y + dy / length * path.StoppingDistanceMeters,
                end.Z + dz / length * path.StoppingDistanceMeters));
            return points;
        }

        private static bool ValidPath(TripwireTrajectory path)
        {
            if (path == null || path.ReferencePath == null || path.ReferencePath.Count < 2) return false;
            foreach (var point in path.ReferencePath)
                if (!point.IsFinite) return false;
            return true;
        }

        /// <summary>
        /// Static-grid collision cells carry their eight exact world corners. Projecting
        /// a candidate segment into that cell's orthogonal grid frame avoids treating
        /// the larger world-axis-aligned bounds of a rotated cell as solid. The caller
        /// still expands the cell on all three local axes by the conservative vehicle
        /// radius and any observation uncertainty.
        /// </summary>
        private static bool TryProjectOrientedObstacle(TripwireObstacle obstacle,
            TripwireVector3 start, TripwireVector3 end, out TripwireVector3 projectedStart,
            out TripwireVector3 projectedEnd, out TripwireBounds localBounds)
        {
            projectedStart = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            projectedEnd = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            localBounds = null;
            if (obstacle == null || obstacle.WorldCorners == null || obstacle.WorldCorners.Count != 8 ||
                !start.IsFinite || !end.IsFinite) return false;

            var corner0 = obstacle.WorldCorners[0];
            var edgeX = obstacle.WorldCorners[4] - corner0;
            var edgeY = obstacle.WorldCorners[2] - corner0;
            var edgeZ = obstacle.WorldCorners[1] - corner0;
            var lengthX = Length(edgeX);
            var lengthY = Length(edgeY);
            var lengthZ = Length(edgeZ);
            if (!Finite(lengthX) || !Finite(lengthY) || !Finite(lengthZ) ||
                lengthX <= 1e-6 || lengthY <= 1e-6 || lengthZ <= 1e-6) return false;

            var axisX = edgeX * (1.0 / lengthX);
            var axisY = edgeY * (1.0 / lengthY);
            var axisZ = edgeZ * (1.0 / lengthZ);
            if (Math.Abs(Dot(axisX, axisY)) > 1e-4 || Math.Abs(Dot(axisX, axisZ)) > 1e-4 ||
                Math.Abs(Dot(axisY, axisZ)) > 1e-4) return false;

            var tolerance = Math.Max(1e-4, Math.Max(lengthX, Math.Max(lengthY, lengthZ)) * 1e-5);
            for (var x = 0; x < 2; x++)
            for (var y = 0; y < 2; y++)
            for (var z = 0; z < 2; z++)
            {
                var index = x * 4 + y * 2 + z;
                var expected = corner0 + (x == 0 ? new TripwireVector3(0, 0, 0) : edgeX) +
                    (y == 0 ? new TripwireVector3(0, 0, 0) : edgeY) +
                    (z == 0 ? new TripwireVector3(0, 0, 0) : edgeZ);
                if (!obstacle.WorldCorners[index].IsFinite ||
                    Length(obstacle.WorldCorners[index] - expected) > tolerance) return false;
            }

            var center = corner0 + edgeX * 0.5 + edgeY * 0.5 + edgeZ * 0.5;
            var startOffset = start - center;
            var endOffset = end - center;
            projectedStart = new TripwireVector3(Dot(startOffset, axisX), Dot(startOffset, axisY), Dot(startOffset, axisZ));
            projectedEnd = new TripwireVector3(Dot(endOffset, axisX), Dot(endOffset, axisY), Dot(endOffset, axisZ));
            if (!projectedStart.IsFinite || !projectedEnd.IsFinite) return false;

            localBounds = new TripwireBounds
            {
                Identity = obstacle.Identity ?? obstacle.Bounds.Identity,
                Minimum = new TripwireVector3(-lengthX * 0.5, -lengthY * 0.5, -lengthZ * 0.5),
                Maximum = new TripwireVector3(lengthX * 0.5, lengthY * 0.5, lengthZ * 0.5),
                UncertaintyMeters = 0
            };
            return localBounds.IsValid;
        }

        private static double Dot(TripwireVector3 left, TripwireVector3 right)
            => left.X * right.X + left.Y * right.Y + left.Z * right.Z;

        private static double Length(TripwireVector3 value)
            => Math.Sqrt(Dot(value, value));

        private static TripwireBounds SegmentBounds(TripwireVector3 start, TripwireVector3 end, double radius)
        {
            if (!start.IsFinite || !end.IsFinite || !Finite(radius) || radius <= 0) return null;
            return new TripwireBounds
            {
                Minimum = new TripwireVector3(Math.Min(start.X, end.X) - radius,
                    Math.Min(start.Y, end.Y) - radius, Math.Min(start.Z, end.Z) - radius),
                Maximum = new TripwireVector3(Math.Max(start.X, end.X) + radius,
                    Math.Max(start.Y, end.Y) + radius, Math.Max(start.Z, end.Z) + radius)
            };
        }

        private static bool SegmentIntersectsBounds(TripwireVector3 start, TripwireVector3 end, TripwireBounds bounds)
        {
            if (bounds == null || !bounds.IsValid || !start.IsFinite || !end.IsFinite) return false;
            var tMinimum = 0.0;
            var tMaximum = 1.0;
            return ClipAxis(start.X, end.X - start.X, bounds.Minimum.X, bounds.Maximum.X, ref tMinimum, ref tMaximum) &&
                   ClipAxis(start.Y, end.Y - start.Y, bounds.Minimum.Y, bounds.Maximum.Y, ref tMinimum, ref tMaximum) &&
                   ClipAxis(start.Z, end.Z - start.Z, bounds.Minimum.Z, bounds.Maximum.Z, ref tMinimum, ref tMaximum);
        }

        // Diagnostic only. Find the Euclidean minimum between a line segment and an AABB by
        // splitting the segment where each coordinate crosses a box face. Distance is quadratic
        // on each interval, so its interval minimum is either an endpoint or the quadratic vertex.
        private static double SegmentToBoundsDistance(TripwireVector3 start, TripwireVector3 end,
            TripwireBounds bounds)
        {
            if (bounds == null || !bounds.IsValid || !start.IsFinite || !end.IsFinite) return double.NaN;
            var direction = end - start;
            var breaks = new List<double> { 0.0, 1.0 };
            AddAxisBreaks(breaks, start.X, direction.X, bounds.Minimum.X, bounds.Maximum.X);
            AddAxisBreaks(breaks, start.Y, direction.Y, bounds.Minimum.Y, bounds.Maximum.Y);
            AddAxisBreaks(breaks, start.Z, direction.Z, bounds.Minimum.Z, bounds.Maximum.Z);
            breaks.Sort();

            var bestSquared = double.PositiveInfinity;
            for (var i = 0; i < breaks.Count - 1; i++)
            {
                var low = breaks[i];
                var high = breaks[i + 1];
                bestSquared = Math.Min(bestSquared, PointBoundsDistanceSquared(start + direction * low, bounds));
                bestSquared = Math.Min(bestSquared, PointBoundsDistanceSquared(start + direction * high, bounds));
                if (high - low <= 1e-12) continue;

                var middle = (low + high) * 0.5;
                var quadratic = 0.0;
                var linear = 0.0;
                AccumulateDistanceQuadratic(start.X, direction.X, middle, bounds.Minimum.X, bounds.Maximum.X,
                    ref quadratic, ref linear);
                AccumulateDistanceQuadratic(start.Y, direction.Y, middle, bounds.Minimum.Y, bounds.Maximum.Y,
                    ref quadratic, ref linear);
                AccumulateDistanceQuadratic(start.Z, direction.Z, middle, bounds.Minimum.Z, bounds.Maximum.Z,
                    ref quadratic, ref linear);
                if (quadratic > 1e-18)
                {
                    var vertex = Math.Max(low, Math.Min(high, -linear / quadratic));
                    bestSquared = Math.Min(bestSquared,
                        PointBoundsDistanceSquared(start + direction * vertex, bounds));
                }
            }
            if (breaks.Count == 1)
                bestSquared = PointBoundsDistanceSquared(start + direction * breaks[0], bounds);
            return Finite(bestSquared) && bestSquared >= 0 ? Math.Sqrt(bestSquared) : double.NaN;
        }

        private static void AddAxisBreaks(List<double> breaks, double origin, double delta,
            double minimum, double maximum)
        {
            if (Math.Abs(delta) < 1e-12) return;
            var toMinimum = (minimum - origin) / delta;
            var toMaximum = (maximum - origin) / delta;
            if (toMinimum > 0 && toMinimum < 1) breaks.Add(toMinimum);
            if (toMaximum > 0 && toMaximum < 1) breaks.Add(toMaximum);
        }

        private static void AccumulateDistanceQuadratic(double origin, double delta, double t,
            double minimum, double maximum, ref double quadratic, ref double linear)
        {
            var coordinate = origin + delta * t;
            double offset;
            if (coordinate < minimum) offset = origin - minimum;
            else if (coordinate > maximum) offset = origin - maximum;
            else return;
            quadratic += delta * delta;
            linear += delta * offset;
        }

        private static double PointBoundsDistanceSquared(TripwireVector3 point, TripwireBounds bounds)
        {
            var dx = Math.Max(0, Math.Max(bounds.Minimum.X - point.X, point.X - bounds.Maximum.X));
            var dy = Math.Max(0, Math.Max(bounds.Minimum.Y - point.Y, point.Y - bounds.Maximum.Y));
            var dz = Math.Max(0, Math.Max(bounds.Minimum.Z - point.Z, point.Z - bounds.Maximum.Z));
            return dx * dx + dy * dy + dz * dz;
        }

        private static bool ClipAxis(double origin, double delta, double minimum, double maximum,
            ref double tMinimum, ref double tMaximum)
        {
            if (Math.Abs(delta) < 1e-12) return origin >= minimum && origin <= maximum;
            var first = (minimum - origin) / delta;
            var second = (maximum - origin) / delta;
            if (first > second) { var swap = first; first = second; second = swap; }
            tMinimum = Math.Max(tMinimum, first);
            tMaximum = Math.Min(tMaximum, second);
            return tMinimum <= tMaximum;
        }

        private static double BoundsGapLowerBound(TripwireBounds left, TripwireBounds right)
        {
            var dx = Math.Max(0, Math.Max(left.Minimum.X - right.Maximum.X, right.Minimum.X - left.Maximum.X));
            var dy = Math.Max(0, Math.Max(left.Minimum.Y - right.Maximum.Y, right.Minimum.Y - left.Maximum.Y));
            var dz = Math.Max(0, Math.Max(left.Minimum.Z - right.Maximum.Z, right.Minimum.Z - left.Maximum.Z));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        private static double BoundsBoundaryGap(TripwireBounds inner, TripwireBounds outer, double uncertainty)
        {
            return Math.Max(0, Math.Min(
                Math.Min(Math.Min(inner.Minimum.X - outer.Minimum.X, outer.Maximum.X - inner.Maximum.X),
                    Math.Min(inner.Minimum.Y - outer.Minimum.Y, outer.Maximum.Y - inner.Maximum.Y)),
                Math.Min(inner.Minimum.Z - outer.Minimum.Z, outer.Maximum.Z - inner.Maximum.Z)) - uncertainty);
        }

        private static string BoundsSummary(TripwireBounds bounds)
        {
            if (bounds == null || !bounds.IsValid) return "unknown";
            return "[" + VectorSummary(bounds.Minimum) + ";" + VectorSummary(bounds.Maximum) + "]";
        }

        private static string VectorSummary(TripwireVector3 value)
        {
            return value.X.ToString("R", CultureInfo.InvariantCulture) + "," +
                   value.Y.ToString("R", CultureInfo.InvariantCulture) + "," +
                   value.Z.ToString("R", CultureInfo.InvariantCulture);
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);

        private static TripwireVector3 Cross(TripwireVector3 a, TripwireVector3 b)
            => new TripwireVector3(a.Y*b.Z-a.Z*b.Y, a.Z*b.X-a.X*b.Z, a.X*b.Y-a.Y*b.X);

        private static bool RayBoundsDistances(TripwireVector3 origin, TripwireVector3 axis,
            TripwireBounds bounds, double uncertainty, out double negative, out double positive)
        {
            negative = positive = double.NaN;
            if (bounds == null || !bounds.IsValid || !Finite(uncertainty) || uncertainty < 0) return false;
            var min = new TripwireVector3(bounds.Minimum.X+uncertainty,bounds.Minimum.Y+uncertainty,bounds.Minimum.Z+uncertainty);
            var max = new TripwireVector3(bounds.Maximum.X-uncertainty,bounds.Maximum.Y-uncertainty,bounds.Maximum.Z-uncertainty);
            var n = double.PositiveInfinity; var p = double.PositiveInfinity;
            var o = new[] {origin.X,origin.Y,origin.Z}; var d = new[] {axis.X,axis.Y,axis.Z};
            var lo = new[] {min.X,min.Y,min.Z}; var hi = new[] {max.X,max.Y,max.Z};
            for (var i=0;i<3;i++)
            {
                if (Math.Abs(d[i]) < 1e-12) { if (o[i] < lo[i] || o[i] > hi[i]) return false; continue; }
                var a=(lo[i]-o[i])/d[i]; var b=(hi[i]-o[i])/d[i];
                if (d[i] > 0) { p=Math.Min(p,b); n=Math.Min(n,-a); }
                else { p=Math.Min(p,a); n=Math.Min(n,-b); }
            }
            if (!Finite(n) || !Finite(p) || n < 0 || p < 0) return false;
            negative=n; positive=p; return true;
        }

        private static bool TryGetLateralObstacleClearance(TripwireObstacle obstacle,
            TripwireVector3 start, TripwireVector3 end, TripwireVector3 lateral,
            TripwireVector3 up, double radius, out double negative, out double positive)
        {
            negative = positive = double.NaN;
            if (obstacle == null || obstacle.Bounds == null || !obstacle.Bounds.IsValid ||
                !start.IsFinite || !end.IsFinite || !lateral.IsFinite || !up.IsFinite ||
                !Finite(radius) || radius <= 0) return false;
            var delta = end - start;
            var length = Length(delta);
            if (!Finite(length) || length <= 1e-9) return false;
            var along = delta * (1.0 / length);
            var center = (start + end) * 0.5;
            var minAlong = double.PositiveInfinity; var maxAlong = double.NegativeInfinity;
            var minSide = double.PositiveInfinity; var maxSide = double.NegativeInfinity;
            var minUp = double.PositiveInfinity; var maxUp = double.NegativeInfinity;
            // Use the evaluator's conservative world AABB even when collision
            // validation can use a tighter oriented static-grid cell.
            var corners = BoundsCorners(obstacle.Bounds);
            foreach (var corner in corners)
            {
                if (!corner.IsFinite) return false;
                var offset = corner - start;
                var station = Dot(offset, along);
                var relative = corner - center;
                var side = Dot(relative, lateral);
                var height = Dot(relative, up);
                minAlong = Math.Min(minAlong, station); maxAlong = Math.Max(maxAlong, station);
                minSide = Math.Min(minSide, side); maxSide = Math.Max(maxSide, side);
                minUp = Math.Min(minUp, height); maxUp = Math.Max(maxUp, height);
            }
            var uncertainty = obstacle.Bounds.UncertaintyMeters;
            if (!Finite(uncertainty) || uncertainty < 0) return false;
            if (maxAlong + uncertainty < -radius || minAlong - uncertainty > length + radius ||
                maxUp + uncertainty < -radius || minUp - uncertainty > radius) return true;
            minSide -= uncertainty; maxSide += uncertainty;
            if (minSide > 0) positive = minSide;
            else if (maxSide < 0) negative = -maxSide;
            else negative = positive = 0;
            return true;
        }

        private static List<TripwireVector3> BoundsCorners(TripwireBounds bounds)
        {
            var result = new List<TripwireVector3>(8);
            for (var x = 0; x < 2; x++)
            for (var y = 0; y < 2; y++)
            for (var z = 0; z < 2; z++)
                result.Add(new TripwireVector3(
                    x == 0 ? bounds.Minimum.X : bounds.Maximum.X,
                    y == 0 ? bounds.Minimum.Y : bounds.Maximum.Y,
                    z == 0 ? bounds.Minimum.Z : bounds.Maximum.Z));
            return result;
        }

        private static TripwireBounds CloneBounds(TripwireBounds value) => value == null ? null : new TripwireBounds
        {
            Identity = value.Identity, Minimum = value.Minimum, Maximum = value.Maximum,
            UncertaintyMeters = value.UncertaintyMeters
        };
    }

    public sealed class VehicleClearanceInput
    {
        public string RouteId, DecisionId, CoordinateFrame, SourceBuildHash, SourceArtifactHash;
        public TripwireVehicleEnvelope Envelope;
        public TripwireTrajectory Trajectory;
        public TripwireObservation Observation;
        public TripwireBinding ExpectedBinding;
        public long CurrentTick;
        public long MaximumObservationAgeTicks = 20;
        public double MaximumStartPoseErrorMeters = 0.15;
    }

    /// <summary>
    /// Immutable-at-capture projection of the evaluator's actual inputs and output.
    /// Width profiles are evaluator-computed lower bounds from observed free volumes
    /// and conservative projected obstacle bounds; they are not physical wall locations.
    /// </summary>
    public sealed class VehicleClearanceDecisionTrace
    {
        public const string Schema = "voidwright.clearance-decision-trace.v1";
        public const int MaximumCandidatePathPoints = 64;
        public const int MaximumFreeVolumeRecords = 8;
        public const int MaximumObservedObstacleRecords = 16;
        public const int MaximumSegmentRecords = 64;
        public const int MaximumUnknownRegionRecords = 32;
        public string SchemaVersion = Schema;
        public string RunId, SessionId, FixtureId, Instance;
        public long GridId, ControllerId, DecisionTick, ObservationTick;
        public long? ObservationAgeTicks, MaximumObservationAgeTicks;
        public long? TrajectoryReferenceEntityId, ObservationVehicleReferenceEntityId;
        public double MaximumStartPoseErrorMeters = double.NaN;
        public bool TrajectoryDeviationBoundKnown, StoppingDistanceBoundKnown;
        public double TrajectoryMaximumDeviationMeters = double.NaN;
        public double TrajectoryStoppingDistanceMeters = double.NaN;
        public TripwireVector3 ObservationVehicleReferencePosition;
        public bool ObservationVehicleReferencePositionKnown;
        public string CoordinateFrame = "UNKNOWN: coordinate frame not supplied";
        public string Units = "meters";
        public string Candidate, Status, ReasonCode, Summary, ObservationSource;
        public string EnvelopeVersion, ObstacleIdentity;
        public double VehicleBoundingRadiusMeters = double.NaN;
        public double CollisionMarginMeters = double.NaN;
        public long? EnvelopeReferenceEntityId;
        public bool EnvelopeKnown;
        public bool EnvelopeAssemblyInventoryComplete;
        public bool EnvelopeWheelCollisionExtentBounded;
        public bool EnvelopeArticulationAndSuspensionBounded;
        public double MinimumClearanceLowerBoundMeters = double.NaN;
        public double SupportConfidence = double.NaN;
        public bool SupportVerified;
        public long SupportCapturedTick;
        public string SupportEvidenceSource;
        public string WheelSupportStatus = "UNKNOWN";
        public string WheelSupportReason;
        public string ChassisClearanceStatus = "UNKNOWN";
        public string ChassisClearanceReason;
        public string ChassisClearanceEvidenceSource;
        public double MinimumChassisClearanceMeasuredMeters = double.NaN;
        public double MinimumChassisClearanceLowerBoundMeters = double.NaN;
        public double MinimumTreadSupportFraction = double.NaN;
        public int ConflictSegment = -1;
        public int CandidatePathPointsOmitted;
        public int FreeVolumeRecordsOmitted;
        public int ObservedObstacleRecordsOmitted;
        public int SegmentRecordsOmitted;
        public int UnknownRegionRecordsOmitted;
        public readonly List<TripwireVector3> CandidatePath = new List<TripwireVector3>();
        public readonly List<TripwireBounds> ObservedFreeVolumes = new List<TripwireBounds>();
        public readonly List<TripwireObstacle> ObservedObstacles = new List<TripwireObstacle>();
        public readonly List<VehicleClearanceSegmentEvidence> Segments = new List<VehicleClearanceSegmentEvidence>();
        public readonly List<string> UnknownRegions = new List<string>();
        public string LateralWidthProfileStatus = "UNKNOWN";
        public string LateralWidthProfile = "No complete evaluator-bound lateral profile was recorded.";
        public int LateralWidthProfileMeasuredSegments;
        public string RouteId = "UNKNOWN: route identity not supplied";
        public string DecisionId = "UNKNOWN: decision identity not supplied";
        public string GlobalPlannerPlanId = "UNKNOWN: no same-run global plan context was attached";
        public string GlobalPlannerInputId = "UNKNOWN: no same-run global planner input was attached";
        public string GlobalPlannerMapSnapshotId = "UNKNOWN: no global planner map snapshot was attached";
        public string GlobalPlannerStatus = "UNKNOWN";
        public string GlobalPlannerRelation = "UNKNOWN: plan-to-candidate relationship was not recorded";
        public string GlobalPlannerCandidateAlignmentStatus = "UNKNOWN";
        public string GlobalPlannerCandidateAlignmentReason =
            "UNKNOWN: planner-to-candidate directional comparison was not recorded";
        public double GlobalPlannerCandidateHeadingDeltaRadians = double.NaN;
        public int GlobalPlannerNextWaypointIndex = -1;
        public TripwireVector3 GlobalPlannerNextWaypointWorld;
        public bool GlobalPlannerNextWaypointKnown;
        public TripwireVector3 GlobalPlannerTargetWorld;
        public bool GlobalPlannerTargetKnown;
        public TripwireVector3 GravityUp;
        public bool GravityUpKnown;
        public string SourceBuildHash = "UNKNOWN: build provenance not supplied at evaluator boundary";
        public string SourceArtifactHash = "UNKNOWN: source artifact hash not supplied at evaluator boundary";

        public static VehicleClearanceDecisionTrace Capture(VehicleClearanceInput input,
            VehicleClearanceResult decision)
        {
            if (decision == null) throw new ArgumentNullException("decision");
            var trace = new VehicleClearanceDecisionTrace
            {
                DecisionTick = input == null ? 0 : input.CurrentTick,
                RouteId = input == null || string.IsNullOrWhiteSpace(input.RouteId) ? "UNKNOWN: route identity not supplied" : input.RouteId,
                DecisionId = input == null || string.IsNullOrWhiteSpace(input.DecisionId) ? "UNKNOWN: decision identity not supplied" : input.DecisionId,
                Candidate = decision.Candidate,
                GravityUp = input != null && input.Trajectory != null ? input.Trajectory.GravityUp : new TripwireVector3(0,0,0),
                GravityUpKnown = input != null && input.Trajectory != null && input.Trajectory.GravityUpKnown,
                Status = decision.Status.ToString().ToUpperInvariant(),
                ReasonCode = decision.ReasonCode,
                Summary = decision.Summary,
                ObservationSource = decision.ObservationSource,
                CoordinateFrame = input == null || string.IsNullOrWhiteSpace(input.CoordinateFrame) ? "UNKNOWN: coordinate frame not supplied" : input.CoordinateFrame,
                SourceBuildHash = input == null || string.IsNullOrWhiteSpace(input.SourceBuildHash)
                    ? VehicleClearanceBuildInfo.SourceBuildHash : input.SourceBuildHash,
                SourceArtifactHash = input == null || string.IsNullOrWhiteSpace(input.SourceArtifactHash)
                    ? VehicleClearanceBuildInfo.SourceArtifactHash : input.SourceArtifactHash,
                ObservationTick = decision.ObservationTick,
                ObservationAgeTicks = input != null && decision.ObservationTick > 0 &&
                    decision.ObservationTick <= input.CurrentTick
                    ? (long?)(input.CurrentTick - decision.ObservationTick) : null,
                MaximumObservationAgeTicks = input == null ? (long?)null : input.MaximumObservationAgeTicks,
                MaximumStartPoseErrorMeters = input == null ? double.NaN : input.MaximumStartPoseErrorMeters,
                EnvelopeVersion = decision.EnvelopeVersion,
                ObstacleIdentity = decision.ObstacleIdentity,
                ConflictSegment = decision.ConflictSegment,
                MinimumClearanceLowerBoundMeters = decision.MinimumClearanceLowerBoundMeters,
                SupportConfidence = decision.SupportConfidence,
                SupportVerified = decision.WheelSupportStatus == VehicleClearanceStatus.Traversable,
                SupportEvidenceSource = decision.SupportEvidenceSource,
                WheelSupportStatus = decision.WheelSupportStatus.ToString().ToUpperInvariant(),
                WheelSupportReason = decision.WheelSupportReason,
                ChassisClearanceStatus = decision.ChassisClearanceStatus.ToString().ToUpperInvariant(),
                ChassisClearanceReason = decision.ChassisClearanceReason,
                ChassisClearanceEvidenceSource = decision.ChassisClearanceEvidenceSource,
                MinimumChassisClearanceMeasuredMeters = decision.MinimumChassisClearanceMeasuredMeters,
                MinimumChassisClearanceLowerBoundMeters = decision.MinimumChassisClearanceLowerBoundMeters,
                MinimumTreadSupportFraction = decision.MinimumTreadSupportFraction
            };
            if (input != null)
            {
                var binding = input.ExpectedBinding;
                if (binding != null)
                {
                    trace.RunId = binding.RunId; trace.SessionId = binding.SessionId;
                    trace.FixtureId = binding.FixtureId; trace.Instance = binding.Instance;
                    trace.GridId = binding.GridId; trace.ControllerId = binding.ControllerId;
                }
                if (input.Envelope != null)
                {
                    trace.EnvelopeKnown = true;
                    trace.EnvelopeReferenceEntityId = input.Envelope.ReferenceEntityId;
                    trace.EnvelopeAssemblyInventoryComplete = input.Envelope.AssemblyInventoryComplete;
                    trace.EnvelopeWheelCollisionExtentBounded = input.Envelope.WheelCollisionExtentBounded;
                    trace.EnvelopeArticulationAndSuspensionBounded = input.Envelope.ArticulationAndSuspensionBounded;
                    trace.EnvelopeVersion = input.Envelope.Version;
                    trace.VehicleBoundingRadiusMeters = input.Envelope.BoundingRadiusMeters;
                    trace.CollisionMarginMeters = input.Envelope.CollisionMarginMeters;
                }
                if (input.Trajectory != null)
                {
                    trace.TrajectoryReferenceEntityId = input.Trajectory.ReferenceEntityId;
                    trace.TrajectoryDeviationBoundKnown = input.Trajectory.DeviationBoundKnown;
                    trace.TrajectoryMaximumDeviationMeters = input.Trajectory.MaximumDeviationMeters;
                    trace.StoppingDistanceBoundKnown = input.Trajectory.StoppingDistanceBoundKnown;
                    trace.TrajectoryStoppingDistanceMeters = input.Trajectory.StoppingDistanceMeters;
                    var pathCount = Math.Min(input.Trajectory.ReferencePath.Count, MaximumCandidatePathPoints);
                    for (var i = 0; i < pathCount; i++) trace.CandidatePath.Add(input.Trajectory.ReferencePath[i]);
                    trace.CandidatePathPointsOmitted = input.Trajectory.ReferencePath.Count - pathCount;
                    if (!input.Trajectory.GravityUpKnown) trace.UnknownRegions.Add("gravity-up axis for lateral profile");
                }
                if (input.Observation != null)
                {
                    trace.ObservationVehicleReferenceEntityId = input.Observation.VehicleReferenceEntityId;
                    trace.ObservationVehicleReferencePosition = input.Observation.VehicleReferencePosition;
                    trace.ObservationVehicleReferencePositionKnown = input.Observation.VehicleReferenceEntityId > 0 &&
                        input.Observation.VehicleReferencePosition.IsFinite;
                    trace.SupportCapturedTick = input.Observation.SupportCapturedTick;
                    var volumeCount = Math.Min(input.Observation.ObservedFreeVolumes.Count, MaximumFreeVolumeRecords);
                    for (var i = 0; i < volumeCount; i++)
                    {
                        var volume = input.Observation.ObservedFreeVolumes[i];
                        if (volume != null) trace.ObservedFreeVolumes.Add(Clone(volume));
                    }
                    trace.FreeVolumeRecordsOmitted = input.Observation.ObservedFreeVolumes.Count - volumeCount;
                    var obstacleCount = Math.Min(input.Observation.Obstacles.Count, MaximumObservedObstacleRecords);
                    for (var i = 0; i < obstacleCount; i++)
                    {
                        var obstacle = input.Observation.Obstacles[i];
                        if (obstacle != null) trace.ObservedObstacles.Add(Clone(obstacle));
                    }
                    trace.ObservedObstacleRecordsOmitted = input.Observation.Obstacles.Count - obstacleCount;
                }
            }
            var unknownCount = Math.Min(decision.UnknownRegions.Count, MaximumUnknownRegionRecords - trace.UnknownRegions.Count);
            for (var i = 0; i < unknownCount; i++) trace.UnknownRegions.Add(decision.UnknownRegions[i]);
            trace.UnknownRegionRecordsOmitted = decision.UnknownRegions.Count - unknownCount;
            var segmentCount = Math.Min(decision.SegmentEvidence.Count, MaximumSegmentRecords);
            for (var segmentIndex = 0; segmentIndex < segmentCount; segmentIndex++)
            {
                var segment = decision.SegmentEvidence[segmentIndex];
                trace.Segments.Add(new VehicleClearanceSegmentEvidence
                {
                    Index = segment.Index, Start = segment.Start, End = segment.End,
                    StationStartMeters = segment.StationStartMeters, StationEndMeters = segment.StationEndMeters,
                    EvaluatedSweptBounds = segment.EvaluatedSweptBounds == null ? null : Clone(segment.EvaluatedSweptBounds),
                    Status = segment.Status, ProfileClass = segment.ProfileClass, ClearanceBasis = segment.ClearanceBasis,
                    ObstacleIdentity = segment.ObstacleIdentity,
                    ObstacleBounds = segment.ObstacleBounds == null ? null : Clone(segment.ObstacleBounds),
                    ClearanceLowerBoundMeters = segment.ClearanceLowerBoundMeters,
                    CenterlineToObstacleDistanceMeters = segment.CenterlineToObstacleDistanceMeters,
                    CenterlineToEnvelopeClearanceMeters = segment.CenterlineToEnvelopeClearanceMeters,
                    RequiredHalfWidthMeters = segment.RequiredHalfWidthMeters,
                    AvailableWidthLowerBoundMeters = segment.AvailableWidthLowerBoundMeters,
                    AvailableLeftMeters = segment.AvailableLeftMeters, AvailableRightMeters = segment.AvailableRightMeters,
                    LeftMarginMeters = segment.LeftMarginMeters, RightMarginMeters = segment.RightMarginMeters
                });
            }
            trace.SegmentRecordsOmitted = decision.SegmentEvidence.Count - segmentCount;
            foreach (var segment in trace.Segments)
                if (FiniteNumber(segment.AvailableLeftMeters) && FiniteNumber(segment.AvailableRightMeters) &&
                    FiniteNumber(segment.RequiredHalfWidthMeters) &&
                    FiniteNumber(segment.AvailableWidthLowerBoundMeters))
                    trace.LateralWidthProfileMeasuredSegments++;
            if (trace.LateralWidthProfileMeasuredSegments == trace.Segments.Count &&
                trace.Segments.Count > 0 && trace.SegmentRecordsOmitted == 0)
            {
                trace.LateralWidthProfileStatus = "LOWER_BOUND";
                trace.LateralWidthProfile = "Per-segment distances to evaluator-observed-free-volume bounds, further limited by conservative projected obstacle bounds. These are lower bounds within the captured query volume, not physical corridor-wall locations.";
            }
            else if (trace.LateralWidthProfileMeasuredSegments > 0)
            {
                trace.LateralWidthProfileStatus = "PARTIAL";
                trace.LateralWidthProfile = "Some stations have bounded observed-free-volume and obstacle-projection measurements; missing stations remain UNKNOWN. Bounds do not identify physical corridor walls.";
            }
            return trace;
        }

        public string ToJson()
        {
            var b = new StringBuilder();
            b.Append("{\"schema\":").Append(Q(SchemaVersion));
            Add(b, "runId", RunId); Add(b, "sessionId", SessionId); Add(b, "fixtureId", FixtureId);
            Add(b, "instance", Instance); b.Append(",\"gridId\":").Append(GridId.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"controllerId\":").Append(ControllerId.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"decisionTick\":").Append(DecisionTick.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"observationTick\":").Append(ObservationTick.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"observationAgeTicks\":").Append(ObservationAgeTicks.HasValue
                ? ObservationAgeTicks.Value.ToString(CultureInfo.InvariantCulture) : "null");
            b.Append(",\"maximumObservationAgeTicks\":").Append(MaximumObservationAgeTicks.HasValue
                ? MaximumObservationAgeTicks.Value.ToString(CultureInfo.InvariantCulture) : "null");
            Number(b, "maximumStartPoseErrorMeters", MaximumStartPoseErrorMeters);
            Add(b, "trajectoryReferenceEntityId", TrajectoryReferenceEntityId.HasValue
                ? TrajectoryReferenceEntityId.Value.ToString(CultureInfo.InvariantCulture) : null);
            b.Append(",\"trajectoryDeviationBoundKnown\":").Append(TrajectoryDeviationBoundKnown ? "true" : "false");
            Number(b, "trajectoryMaximumDeviationMeters", TrajectoryMaximumDeviationMeters);
            b.Append(",\"stoppingDistanceBoundKnown\":").Append(StoppingDistanceBoundKnown ? "true" : "false");
            Number(b, "trajectoryStoppingDistanceMeters", TrajectoryStoppingDistanceMeters);
            Add(b, "observationVehicleReferenceEntityId", ObservationVehicleReferenceEntityId.HasValue
                ? ObservationVehicleReferenceEntityId.Value.ToString(CultureInfo.InvariantCulture) : null);
            b.Append(",\"observationVehicleReferencePositionKnown\":").Append(ObservationVehicleReferencePositionKnown ? "true" : "false");
            b.Append(",\"observationVehicleReferencePosition\":");
            if (ObservationVehicleReferencePositionKnown) Vector(b, ObservationVehicleReferencePosition);
            else b.Append("null");
            Add(b, "coordinateFrame", CoordinateFrame); Add(b, "units", Units);
            b.Append(",\"gravityUpKnown\":").Append(GravityUpKnown ? "true" : "false").Append(",\"gravityUp\":"); Vector(b,GravityUp);
            Add(b, "routeId", RouteId); Add(b, "decisionId", DecisionId);
            Add(b, "globalPlannerPlanId", GlobalPlannerPlanId);
            Add(b, "globalPlannerInputId", GlobalPlannerInputId);
            Add(b, "globalPlannerMapSnapshotId", GlobalPlannerMapSnapshotId);
            Add(b, "globalPlannerStatus", GlobalPlannerStatus);
            Add(b, "globalPlannerRelation", GlobalPlannerRelation);
            Add(b, "globalPlannerCandidateAlignmentStatus", GlobalPlannerCandidateAlignmentStatus);
            Add(b, "globalPlannerCandidateAlignmentReason", GlobalPlannerCandidateAlignmentReason);
            Number(b, "globalPlannerCandidateHeadingDeltaRadians", GlobalPlannerCandidateHeadingDeltaRadians);
            b.Append(",\"globalPlannerNextWaypointIndex\":").Append(GlobalPlannerNextWaypointIndex.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"globalPlannerNextWaypointKnown\":").Append(GlobalPlannerNextWaypointKnown ? "true" : "false");
            b.Append(",\"globalPlannerNextWaypointWorld\":");
            if (GlobalPlannerNextWaypointKnown) Vector(b, GlobalPlannerNextWaypointWorld);
            else b.Append("null");
            b.Append(",\"globalPlannerTargetKnown\":").Append(GlobalPlannerTargetKnown ? "true" : "false");
            b.Append(",\"globalPlannerTargetWorld\":");
            if (GlobalPlannerTargetKnown) Vector(b, GlobalPlannerTargetWorld);
            else b.Append("null");
            Add(b, "candidate", Candidate); Add(b, "status", Status); Add(b, "reasonCode", ReasonCode);
            Add(b, "summary", Summary); Add(b, "observationSource", ObservationSource);
            Add(b, "envelopeVersion", EnvelopeVersion); Add(b, "obstacleIdentity", ObstacleIdentity);
            b.Append(",\"envelopeKnown\":").Append(EnvelopeKnown ? "true" : "false");
            b.Append(",\"envelopeReferenceEntityId\":").Append(EnvelopeReferenceEntityId.HasValue
                ? EnvelopeReferenceEntityId.Value.ToString(CultureInfo.InvariantCulture) : "null");
            b.Append(",\"envelopeAssemblyInventoryComplete\":").Append(EnvelopeAssemblyInventoryComplete ? "true" : "false");
            b.Append(",\"envelopeWheelCollisionExtentBounded\":").Append(EnvelopeWheelCollisionExtentBounded ? "true" : "false");
            b.Append(",\"envelopeArticulationAndSuspensionBounded\":").Append(EnvelopeArticulationAndSuspensionBounded ? "true" : "false");
            Number(b, "vehicleBoundingRadiusMeters", VehicleBoundingRadiusMeters);
            Number(b, "collisionMarginMeters", CollisionMarginMeters);
            Number(b, "minimumClearanceLowerBoundMeters", MinimumClearanceLowerBoundMeters);
            Number(b, "supportConfidence", SupportConfidence);
            b.Append(",\"supportVerified\":").Append(SupportVerified ? "true" : "false");
            b.Append(",\"supportCapturedTick\":").Append(SupportCapturedTick.ToString(CultureInfo.InvariantCulture));
            Add(b,"supportEvidenceSource",SupportEvidenceSource);
            Add(b,"wheelSupportStatus",WheelSupportStatus); Add(b,"wheelSupportReason",WheelSupportReason);
            Add(b,"chassisClearanceStatus",ChassisClearanceStatus); Add(b,"chassisClearanceReason",ChassisClearanceReason);
            Add(b,"chassisClearanceEvidenceSource",ChassisClearanceEvidenceSource);
            Number(b,"minimumChassisClearanceMeasuredMeters",MinimumChassisClearanceMeasuredMeters);
            Number(b,"minimumChassisClearanceLowerBoundMeters",MinimumChassisClearanceLowerBoundMeters);
            Number(b,"minimumTreadSupportFraction",MinimumTreadSupportFraction);
            b.Append(",\"conflictSegment\":").Append(ConflictSegment.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"candidatePathPointsOmitted\":").Append(CandidatePathPointsOmitted.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"freeVolumeRecordsOmitted\":").Append(FreeVolumeRecordsOmitted.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"observedObstacleRecordsOmitted\":").Append(ObservedObstacleRecordsOmitted.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"segmentRecordsOmitted\":").Append(SegmentRecordsOmitted.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"unknownRegionRecordsOmitted\":").Append(UnknownRegionRecordsOmitted.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"candidatePath\":[");
            for (var i = 0; i < CandidatePath.Count; i++) { if (i > 0) b.Append(','); Vector(b, CandidatePath[i]); }
            b.Append("],\"observedFreeVolumes\":[");
            for (var i = 0; i < ObservedFreeVolumes.Count; i++) { if (i > 0) b.Append(','); Bounds(b, ObservedFreeVolumes[i]); }
            b.Append("],\"observedObstacles\":[");
            for (var i = 0; i < ObservedObstacles.Count; i++)
            {
                if (i > 0) b.Append(','); var o = ObservedObstacles[i]; b.Append("{\"identity\":").Append(Q(o.Identity));
                b.Append(",\"bounds\":"); if (o.Bounds == null) b.Append("null"); else Bounds(b, o.Bounds);
                Number(b,"maximumUpProjectionMeters",o.MaximumUpProjectionMeters);
                b.Append(",\"worldCorners\":[");
                for (var j = 0; j < o.WorldCorners.Count; j++) { if (j > 0) b.Append(','); Vector(b, o.WorldCorners[j]); }
                b.Append("]}");
            }
            b.Append("],\"unknownRegions\":[");
            for (var i = 0; i < UnknownRegions.Count; i++) { if (i > 0) b.Append(','); b.Append(Q(UnknownRegions[i])); }
            b.Append("],\"segments\":[");
            for (var i = 0; i < Segments.Count; i++)
            {
                if (i > 0) b.Append(','); var s = Segments[i];
                b.Append("{\"index\":").Append(s.Index.ToString(CultureInfo.InvariantCulture));
                Number(b,"stationStartMeters",s.StationStartMeters); Number(b,"stationEndMeters",s.StationEndMeters);
                b.Append(",\"start\":"); Vector(b,s.Start);
                b.Append(",\"end\":"); Vector(b,s.End); b.Append(",\"sweptBounds\":");
                if (s.EvaluatedSweptBounds == null) b.Append("null"); else Bounds(b,s.EvaluatedSweptBounds);
                Add(b,"status",s.Status); Add(b,"profileClass",s.ProfileClass); Add(b,"clearanceBasis",s.ClearanceBasis);
                Add(b,"obstacleIdentity",s.ObstacleIdentity);
                b.Append(",\"obstacleBounds\":"); if (s.ObstacleBounds == null) b.Append("null"); else Bounds(b,s.ObstacleBounds);
                Number(b,"clearanceLowerBoundMeters",s.ClearanceLowerBoundMeters);
                Number(b,"centerlineToObstacleDistanceMeters",s.CenterlineToObstacleDistanceMeters);
                Number(b,"centerlineToEnvelopeClearanceMeters",s.CenterlineToEnvelopeClearanceMeters);
                Number(b,"requiredHalfWidthMeters",s.RequiredHalfWidthMeters);
                Number(b,"availableWidthLowerBoundMeters",s.AvailableWidthLowerBoundMeters);
                Number(b,"availableLeftMeters",s.AvailableLeftMeters); Number(b,"availableRightMeters",s.AvailableRightMeters);
                Number(b,"leftMarginMeters",s.LeftMarginMeters); Number(b,"rightMarginMeters",s.RightMarginMeters);
                b.Append('}');
            }
            b.Append("],\"lateralWidthProfile\":{\"status\":").Append(Q(LateralWidthProfileStatus));
            b.Append(",\"measuredSegments\":").Append(LateralWidthProfileMeasuredSegments.ToString(CultureInfo.InvariantCulture));
            b.Append(",\"totalSegments\":").Append((Segments.Count + SegmentRecordsOmitted).ToString(CultureInfo.InvariantCulture));
            b.Append(",\"reason\":").Append(Q(LateralWidthProfile)).Append('}');
            Add(b, "sourceBuildHash", SourceBuildHash); Add(b, "sourceArtifactHash", SourceArtifactHash);
            b.Append('}'); return b.ToString();
        }

        private static bool FiniteNumber(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

        private static void Add(StringBuilder b, string key, string value) => b.Append(',').Append(Q(key)).Append(':').Append(Q(value));
        private static string Q(string value)
        {
            if (value == null) return "null";
            var b = new StringBuilder("\"");
            foreach (var c in value) { if (c == '"' || c == '\\') b.Append('\\').Append(c); else if (c == '\n') b.Append("\\n"); else if (c == '\r') b.Append("\\r"); else if (c == '\t') b.Append("\\t"); else if (c < 32) b.Append("\\u").Append(((int)c).ToString("x4")); else b.Append(c); }
            return b.Append('"').ToString();
        }
        private static void Number(StringBuilder b, string key, double value) => b.Append(',').Append(Q(key)).Append(':').Append(double.IsNaN(value) || double.IsInfinity(value) ? "null" : value.ToString("R", CultureInfo.InvariantCulture));
        private static void Vector(StringBuilder b, TripwireVector3 v) { b.Append("{\"x\":").Append(v.X.ToString("R", CultureInfo.InvariantCulture)).Append(",\"y\":").Append(v.Y.ToString("R", CultureInfo.InvariantCulture)).Append(",\"z\":").Append(v.Z.ToString("R", CultureInfo.InvariantCulture)).Append('}'); }
        private static void Bounds(StringBuilder b, TripwireBounds x) { b.Append("{\"identity\":").Append(Q(x.Identity)).Append(",\"min\":"); Vector(b,x.Minimum); b.Append(",\"max\":"); Vector(b,x.Maximum); Number(b,"uncertaintyMeters",x.UncertaintyMeters); b.Append('}'); }

        private static TripwireBounds Clone(TripwireBounds b) => new TripwireBounds
        {
            Identity = b.Identity, Minimum = b.Minimum, Maximum = b.Maximum,
            UncertaintyMeters = b.UncertaintyMeters
        };

        private static TripwireObstacle Clone(TripwireObstacle o)
        {
            var clone = new TripwireObstacle { Identity = o.Identity,
                Bounds = o.Bounds == null ? null : Clone(o.Bounds),
                MaximumUpProjectionMeters = o.MaximumUpProjectionMeters };
            clone.WorldCorners.AddRange(o.WorldCorners);
            return clone;
        }
    }
}
