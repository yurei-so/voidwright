using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum GroundSurfaceKind
    {
        VoxelTerrain,
        StaticGrid,
        DynamicGrid,
        Other,
        Unknown
    }

    public enum GroundClearanceEvidenceClass
    {
        MeasuredLocalSeparation,
        ConservativeBound,
        Unknown
    }

    /// <summary>A read-only point query paired to one body underside sample at one pose.</summary>
    public sealed class GroundClearanceSample
    {
        public string SampleId;
        public TripwireVector3 BodyPointWorld;
        public TripwireVector3 SupportDirectionTowardGround;
        public TripwireVector3 HitPointWorld;
        public TripwireVector3 SurfaceNormal;
        public GroundSurfaceKind SurfaceKind;
        public long HitEntityId;
        public double RayRangeMeters;
        public double MaximumAcceptedSeparationMeters;
        public bool Hit;
        public bool NormalVerified;
    }

    /// <summary>
    /// Snapshot-bound point samples. BodySamples are a required set from the caller's
    /// collision-relevant underside model; they are not inferred from wireframe imagery.
    /// </summary>
    public sealed class GroundClearanceObservation
    {
        public string Source;
        public TripwireBinding Binding;
        public long GeometryRevision;
        public long ReferenceEntityId;
        public TripwireVector3 ReferencePosition;
        public TripwireVector3 ReferenceForward;
        public TripwireVector3 ReferenceUp;
        public TripwireVector3 SupportDirectionTowardGround;
        public long CapturedTick;
        public IList<GroundClearanceSample> BodySamples = new List<GroundClearanceSample>();
        public bool UndersideSampleSetComplete;
        public bool PhysicalCollisionEnvelopeVerified;
        public bool ContinuousBetweenSamplesBounded;
        public double BetweenSampleUncertaintyMeters = double.NaN;
        public string ContinuousBoundSource;
        public double RequiredClearanceMeters;
    }

    public sealed class GroundClearanceResult
    {
        public VehicleClearanceStatus Status = VehicleClearanceStatus.Unknown;
        public GroundClearanceEvidenceClass EvidenceClass = GroundClearanceEvidenceClass.Unknown;
        public double MinimumMeasuredSeparationMeters = double.NaN;
        public string Reason;
        public int ValidTerrainSamples;
        public int RequiredSamples;
    }

    public sealed class GroundClearanceTrajectoryPose
    {
        public GroundClearanceObservation Observation;
        public TripwireVector3 ReferencePosition;
        public TripwireVector3 ReferenceForward;
        public TripwireVector3 ReferenceUp;
    }

    public sealed class GroundClearanceTrajectoryInput
    {
        public TripwireBinding Binding;
        public long GeometryRevision;
        public long ReferenceEntityId;
        public long CurrentTick;
        public long MaximumAgeTicks;
        public double RequiredClearanceMeters;
        public IList<GroundClearanceTrajectoryPose> Poses = new List<GroundClearanceTrajectoryPose>();
        public bool IntermediateConfigurationsIncluded;
        public bool StoppingExtensionIncluded;
        public bool BetweenPoseClearanceLossBounded;
        public double MaximumBetweenPoseClearanceLossMeters = double.NaN;
        public string BetweenPoseBoundSource;
    }

    public sealed class GroundClearanceTrajectoryResult
    {
        public VehicleClearanceStatus Status = VehicleClearanceStatus.Unknown;
        public GroundClearanceEvidenceClass EvidenceClass = GroundClearanceEvidenceClass.Unknown;
        public double MinimumClearanceBoundMeters = double.NaN;
        public int EvaluatedPoseCount;
        public string Reason;
    }

    /// <summary>
    /// Evaluates only point-to-surface separations. It does not promote sparse rays to
    /// continuous clearance; positive clearance stays UNKNOWN unless a separately
    /// validated between-sample bound is explicitly supplied.
    /// </summary>
    public static class GroundClearanceEvidencePolicy
    {
        /// <summary>
        /// Resolves a single vertical underbody-ray miss at a static-grid cell
        /// seam only when four nearby direct collision rays bracket the sample
        /// on the exact same static grid and one consistent height plane.
        /// </summary>
        public static bool IsVerifiedStaticGridClearanceBracket(long expectedEntityId,
            long[] hitEntityIds, bool[] staticGridHits, double[] gapMeters,
            double maximumHeightSpreadMeters, out double minimumGapMeters)
        {
            minimumGapMeters = double.NaN;
            if (expectedEntityId <= 0 || hitEntityIds == null || staticGridHits == null ||
                gapMeters == null || hitEntityIds.Length != 4 || staticGridHits.Length != 4 ||
                gapMeters.Length != 4 || !FiniteNonNegative(maximumHeightSpreadMeters)) return false;
            var minimum = double.PositiveInfinity;
            var maximum = double.NegativeInfinity;
            for (var i = 0; i < hitEntityIds.Length; i++)
            {
                if (hitEntityIds[i] != expectedEntityId || !staticGridHits[i] ||
                    !Finite(gapMeters[i]) || gapMeters[i] <= 0) return false;
                minimum = Math.Min(minimum, gapMeters[i]);
                maximum = Math.Max(maximum, gapMeters[i]);
            }
            if (!Finite(minimum) || !Finite(maximum) || maximum - minimum > maximumHeightSpreadMeters)
                return false;
            minimumGapMeters = minimum;
            return true;
        }

        /// <summary>
        /// Classifies a local underbody probe after the caller has checked its
        /// overlapping physics-probe coverage. A positive gap inside the desired
        /// margin is UNKNOWN (close, but not proven to collide); only a measured
        /// non-positive gap is a known collision.
        /// </summary>
        public static VehicleClearanceStatus ClassifyLocalCollisionMargin(
            double measuredGapMeters, double requiredMarginMeters,
            bool sweptProbeCoverageVerified, out double remainingMarginMeters)
        {
            remainingMarginMeters = double.NaN;
            if (!Finite(measuredGapMeters) || !FiniteNonNegative(requiredMarginMeters) ||
                !sweptProbeCoverageVerified)
                return VehicleClearanceStatus.Unknown;
            remainingMarginMeters = measuredGapMeters - requiredMarginMeters;
            if (measuredGapMeters <= 0) return VehicleClearanceStatus.Blocked;
            return remainingMarginMeters > 0
                ? VehicleClearanceStatus.Traversable : VehicleClearanceStatus.Unknown;
        }

        /// <summary>
        /// A static grid may be treated as the verified ground surface only when
        /// every wheel-support lane hit that exact grid and its highest world
        /// extent agrees with the lowest measured support height. A taller or
        /// mixed grid remains an ordinary obstacle.
        /// </summary>
        public static bool IsVerifiedFlatStaticSupportGrid(bool allSupportLanesSameGrid,
            bool staticGrid, double gridMaximumUpProjectionMeters,
            double minimumSupportUpProjectionMeters, double maximumPlaneDeviationMeters)
        {
            if (!allSupportLanesSameGrid || !staticGrid ||
                !Finite(gridMaximumUpProjectionMeters) || !Finite(minimumSupportUpProjectionMeters) ||
                !FiniteNonNegative(maximumPlaneDeviationMeters)) return false;
            return Math.Abs(gridMaximumUpProjectionMeters - minimumSupportUpProjectionMeters) <=
                   maximumPlaneDeviationMeters;
        }

        /// <summary>
        /// Allows omission of only a static-grid collision cell whose top face
        /// matches the freshly measured, path-wide wheel support plane. Taller
        /// cells, mixed support, and non-static grids remain obstacles.
        /// </summary>
        public static bool IsVerifiedStaticSupportCell(bool allSupportLanesSameGrid,
            bool exactSupportGrid, bool staticGrid, double cellMaximumUpProjectionMeters,
            double minimumSupportUpProjectionMeters, double maximumSupportUpProjectionMeters,
            double maximumPlaneDeviationMeters)
        {
            if (!allSupportLanesSameGrid || !exactSupportGrid || !staticGrid ||
                !Finite(cellMaximumUpProjectionMeters) ||
                !Finite(minimumSupportUpProjectionMeters) ||
                !Finite(maximumSupportUpProjectionMeters) ||
                !Finite(maximumPlaneDeviationMeters) || maximumPlaneDeviationMeters < 0 ||
                maximumSupportUpProjectionMeters < minimumSupportUpProjectionMeters)
                return false;
            return maximumSupportUpProjectionMeters - minimumSupportUpProjectionMeters <= maximumPlaneDeviationMeters &&
                   Math.Abs(cellMaximumUpProjectionMeters - minimumSupportUpProjectionMeters) <= maximumPlaneDeviationMeters &&
                   Math.Abs(cellMaximumUpProjectionMeters - maximumSupportUpProjectionMeters) <= maximumPlaneDeviationMeters;
        }

        /// <summary>
        /// Allows omission of a static collision cell only when its highest
        /// collision-envelope point lies on a freshly observed, single support
        /// plane. Signed distance is measured along the observed surface normal,
        /// so a gently tilted platform is not mistaken for stacked geometry.
        /// </summary>
        public static bool IsVerifiedStaticSupportCellOnPlane(bool allSupportLanesSameGrid,
            bool exactSupportGrid, bool staticGrid, double cellMaximumPlaneOffsetMeters,
            double supportPlaneResidualMeters, double maximumPlaneDeviationMeters)
        {
            if (!allSupportLanesSameGrid || !exactSupportGrid || !staticGrid ||
                !Finite(cellMaximumPlaneOffsetMeters) || !Finite(supportPlaneResidualMeters) ||
                !FiniteNonNegative(maximumPlaneDeviationMeters) || supportPlaneResidualMeters < 0)
                return false;
            return Math.Abs(cellMaximumPlaneOffsetMeters) <= maximumPlaneDeviationMeters &&
                   supportPlaneResidualMeters <= maximumPlaneDeviationMeters;
        }

        /// <summary>
        /// Allows a collision cell below the vehicle's verified static support plane
        /// to be omitted from the above-surface swept-obstacle set. The caller must
        /// already have verified continuous support and underbody clearance for the
        /// candidate path. Mixed, dynamic, stale, or near-plane geometry stays present.
        /// </summary>
        public static bool IsVerifiedStaticCellBelowSupportPlane(bool allSupportLanesSameGrid,
            bool exactSupportGrid, bool staticGrid, double cellMaximumPlaneOffsetMeters,
            double supportPlaneResidualMeters, double minimumSeparationMeters)
        {
            if (!allSupportLanesSameGrid || !exactSupportGrid || !staticGrid ||
                !Finite(cellMaximumPlaneOffsetMeters) || !Finite(supportPlaneResidualMeters) ||
                !FiniteNonNegative(minimumSeparationMeters) || minimumSeparationMeters <= 0 ||
                supportPlaneResidualMeters < 0 || supportPlaneResidualMeters > 0.05)
                return false;
            return cellMaximumPlaneOffsetMeters <= -minimumSeparationMeters;
        }

        /// <summary>
        /// Measures a body sample's signed separation from a surface along the
        /// upward axis. Positive values mean the body sample is above the surface.
        /// </summary>
        public static bool TryMeasureSignedSeparationAlongUp(TripwireVector3 bodyPoint,
            TripwireVector3 surfacePoint, TripwireVector3 up, out double separationMeters)
        {
            separationMeters = double.NaN;
            if (!bodyPoint.IsFinite || !surfacePoint.IsFinite || !up.IsFinite) return false;
            var upLengthSquared = up.X * up.X + up.Y * up.Y + up.Z * up.Z;
            if (!Finite(upLengthSquared) || Math.Abs(upLengthSquared - 1.0) > 0.02) return false;
            var delta = bodyPoint - surfacePoint;
            separationMeters = delta.X * up.X + delta.Y * up.Y + delta.Z * up.Z;
            return Finite(separationMeters);
        }

        /// <summary>
        /// Classifies one exact body-to-ground physics measurement after
        /// subtracting the proven spatial coverage radius. A measured gap above
        /// the configured margin is still UNKNOWN if the sample lattice could
        /// conceal a closer point between probes.
        /// </summary>
        public static VehicleClearanceStatus ClassifyExactUnderbodyClearance(
            double measuredGapMeters, double requiredClearanceMeters,
            double spatialUncertaintyMeters, out double conservativeBoundMeters)
        {
            conservativeBoundMeters = double.NaN;
            if (!Finite(measuredGapMeters) || !FiniteNonNegative(requiredClearanceMeters) ||
                !FiniteNonNegative(spatialUncertaintyMeters))
                return VehicleClearanceStatus.Unknown;
            if (measuredGapMeters <= requiredClearanceMeters)
            {
                conservativeBoundMeters = measuredGapMeters;
                return VehicleClearanceStatus.Blocked;
            }
            conservativeBoundMeters = measuredGapMeters - spatialUncertaintyMeters;
            return conservativeBoundMeters > requiredClearanceMeters
                ? VehicleClearanceStatus.Traversable : VehicleClearanceStatus.Unknown;
        }

        /// <summary>
        /// With a direction pointing toward the ground, larger projections are
        /// lower. The runtime sampler uses this comparison when selecting the
        /// underside corners of a block envelope.
        /// </summary>
        public static bool IsMoreDownwardProjection(double candidateProjection,
            double currentProjection)
        {
            return Finite(candidateProjection) &&
                   (double.IsNegativeInfinity(currentProjection) ||
                    (Finite(currentProjection) && candidateProjection > currentProjection));
        }

        /// <summary>
        /// A successful engine physics ray is already an exact surface-collider
        /// observation. Voxel maps are represented by terrain physics, while the
        /// entity-sphere registry query may omit their physics proxy. Keep the
        /// secondary exact-entity check for static grids, where the entity ID can
        /// be checked independently.
        /// </summary>
        public static bool IsWheelSupportColliderConfirmed(GroundSurfaceKind surfaceKind,
            bool exactStablePhysicsRayHit, bool exactEntitySphereHit)
        {
            if (!exactStablePhysicsRayHit) return false;
            if (surfaceKind == GroundSurfaceKind.VoxelTerrain) return true;
            return surfaceKind == GroundSurfaceKind.StaticGrid && exactEntitySphereHit;
        }

        public static bool IsVerifiedWheelSupportSurface(GroundSurfaceKind surfaceKind,
            bool exactEntityVerified, bool belongsToVehicleAssembly, double surfaceNormalAlignment,
            double wheelGroundGapMeters, double maximumSuspensionTravelMeters)
        {
            if (!exactEntityVerified || belongsToVehicleAssembly ||
                (surfaceKind != GroundSurfaceKind.VoxelTerrain && surfaceKind != GroundSurfaceKind.StaticGrid) ||
                !Finite(surfaceNormalAlignment) || surfaceNormalAlignment < 0.5 ||
                !Finite(wheelGroundGapMeters) || wheelGroundGapMeters < -0.20 ||
                !FiniteNonNegative(maximumSuspensionTravelMeters))
                return false;
            return wheelGroundGapMeters <= maximumSuspensionTravelMeters + 0.35;
        }

        public static GroundClearanceTrajectoryResult EvaluateTrajectory(GroundClearanceTrajectoryInput input)
        {
            var result = new GroundClearanceTrajectoryResult();
            if (input == null || input.Poses == null || input.Poses.Count < 3 || input.Binding == null ||
                input.GeometryRevision <= 0 || input.ReferenceEntityId <= 0 ||
                !FiniteNonNegative(input.RequiredClearanceMeters))
            {
                result.Reason = "trajectory, exact identity, or required clearance is missing";
                return result;
            }
            if (!input.IntermediateConfigurationsIncluded || !input.StoppingExtensionIncluded)
            {
                result.Reason = "intermediate configurations or stopping extension are absent";
                return result;
            }
            var minimum = double.PositiveInfinity;
            foreach (var pose in input.Poses)
            {
                if (pose == null)
                {
                    result.Reason = "a candidate pose is missing";
                    return result;
                }
                var pointResult = Evaluate(pose.Observation, input.Binding, input.GeometryRevision,
                    input.ReferenceEntityId, pose.ReferencePosition, pose.ReferenceForward, pose.ReferenceUp,
                    input.CurrentTick, input.MaximumAgeTicks);
                result.EvaluatedPoseCount++;
                if (pointResult.Status == VehicleClearanceStatus.Blocked)
                {
                    result.Status = VehicleClearanceStatus.Blocked;
                    result.EvidenceClass = pointResult.EvidenceClass;
                    result.MinimumClearanceBoundMeters = pointResult.MinimumMeasuredSeparationMeters;
                    result.Reason = "candidate pose is blocked: " + pointResult.Reason;
                    return result;
                }
                if (pointResult.Status != VehicleClearanceStatus.Traversable ||
                    pointResult.EvidenceClass != GroundClearanceEvidenceClass.ConservativeBound)
                {
                    result.Reason = "candidate pose lacks a conservative body-terrain bound: " + pointResult.Reason;
                    return result;
                }
                minimum = Math.Min(minimum, pointResult.MinimumMeasuredSeparationMeters);
            }
            if (!input.BetweenPoseClearanceLossBounded ||
                !FiniteNonNegative(input.MaximumBetweenPoseClearanceLossMeters) ||
                string.IsNullOrWhiteSpace(input.BetweenPoseBoundSource) ||
                minimum - input.MaximumBetweenPoseClearanceLossMeters <= input.RequiredClearanceMeters)
            {
                result.Reason = "between-pose terrain clearance loss is not bounded above the required margin";
                return result;
            }
            result.MinimumClearanceBoundMeters = minimum - input.MaximumBetweenPoseClearanceLossMeters;
            result.Status = VehicleClearanceStatus.Traversable;
            result.EvidenceClass = GroundClearanceEvidenceClass.ConservativeBound;
            result.Reason = "all candidate and stopping poses have sourced continuous clearance bounds";
            return result;
        }

        public static VehicleGeometryEvidence ApplyToTripwire(
            VehicleGeometryEvidence evidence, GroundClearanceResult ground)
        {
            if (evidence == null) evidence = new VehicleGeometryEvidence();
            evidence.GroundStatus = ground == null ? VehicleClearanceStatus.Unknown : ground.Status;
            return evidence;
        }

        public static GroundClearanceResult Evaluate(
            GroundClearanceObservation observation,
            TripwireBinding expectedBinding,
            long expectedGeometryRevision,
            long expectedReferenceEntityId,
            TripwireVector3 expectedPosition,
            TripwireVector3 expectedForward,
            TripwireVector3 expectedUp,
            long currentTick,
            long maximumAgeTicks)
        {
            var result = new GroundClearanceResult();
            if (observation == null || string.IsNullOrWhiteSpace(observation.Source) ||
                expectedBinding == null || !expectedBinding.Matches(observation.Binding))
                return Fail(result, "missing or mismatched observation binding");
            if (observation.GeometryRevision <= 0 || observation.GeometryRevision != expectedGeometryRevision ||
                observation.ReferenceEntityId <= 0 || observation.ReferenceEntityId != expectedReferenceEntityId)
                return Fail(result, "geometry revision or reference entity mismatch");
            if (observation.CapturedTick <= 0 || currentTick < observation.CapturedTick || maximumAgeTicks < 0 ||
                currentTick - observation.CapturedTick > maximumAgeTicks)
                return Fail(result, "observation is stale or has an invalid tick");
            if (!Near(observation.ReferencePosition, expectedPosition, 0.05) ||
                !SameDirection(observation.ReferenceForward, expectedForward) ||
                !SameDirection(observation.ReferenceUp, expectedUp))
                return Fail(result, "vehicle pose differs from the queried pose");
            if (!Unit(observation.SupportDirectionTowardGround) || observation.BodySamples == null ||
                observation.BodySamples.Count == 0 || !FiniteNonNegative(observation.RequiredClearanceMeters))
                return Fail(result, "support direction, sample set, or required clearance is invalid");

            result.RequiredSamples = observation.BodySamples.Count;
            var minimum = double.PositiveInfinity;
            var terrainCount = 0;
            foreach (var sample in observation.BodySamples)
            {
                if (!ValidSample(sample, observation.SupportDirectionTowardGround)) continue;
                if (sample.SurfaceKind != GroundSurfaceKind.VoxelTerrain) continue;
                var delta = sample.HitPointWorld - sample.BodyPointWorld;
                var separation = Dot(delta, observation.SupportDirectionTowardGround);
                if (!Finite(separation) || separation < -0.02) continue;
                minimum = Math.Min(minimum, separation);
                terrainCount++;
            }
            result.ValidTerrainSamples = terrainCount;
            if (terrainCount == 0) return Fail(result, "no classified terrain hits match underside samples");
            result.MinimumMeasuredSeparationMeters = minimum;
            result.EvidenceClass = GroundClearanceEvidenceClass.MeasuredLocalSeparation;
            if (minimum <= observation.RequiredClearanceMeters)
            {
                result.Status = VehicleClearanceStatus.Blocked;
                result.Reason = "measured local separation is at or below required clearance";
                return result;
            }

            if (!observation.UndersideSampleSetComplete || !observation.PhysicalCollisionEnvelopeVerified ||
                !observation.ContinuousBetweenSamplesBounded || terrainCount != result.RequiredSamples ||
                !FiniteNonNegative(observation.BetweenSampleUncertaintyMeters) ||
                string.IsNullOrWhiteSpace(observation.ContinuousBoundSource) ||
                minimum - observation.BetweenSampleUncertaintyMeters <= observation.RequiredClearanceMeters)
            {
                result.Status = VehicleClearanceStatus.Unknown;
                result.Reason = "positive point measurements do not provide a sourced continuous bound above required clearance";
                return result;
            }

            // This branch is intentionally unreachable until a producer can supply a
            // documented, validated continuous bound. Rays themselves never satisfy it.
            result.EvidenceClass = GroundClearanceEvidenceClass.ConservativeBound;
            result.MinimumMeasuredSeparationMeters = minimum - observation.BetweenSampleUncertaintyMeters;
            result.Status = VehicleClearanceStatus.Traversable;
            result.Reason = "complete underside and between-sample bound verified";
            return result;
        }

        private static bool ValidSample(GroundClearanceSample sample, TripwireVector3 support)
        {
            if (sample == null || string.IsNullOrWhiteSpace(sample.SampleId) || !sample.Hit ||
                sample.SurfaceKind == GroundSurfaceKind.Unknown || sample.SurfaceKind == GroundSurfaceKind.Other ||
                !sample.BodyPointWorld.IsFinite || !sample.HitPointWorld.IsFinite ||
                !Unit(sample.SupportDirectionTowardGround) || !SameDirection(sample.SupportDirectionTowardGround, support) ||
                !FiniteNonNegative(sample.RayRangeMeters) || !FiniteNonNegative(sample.MaximumAcceptedSeparationMeters) ||
                !sample.SurfaceNormal.IsFinite || !Unit(sample.SurfaceNormal) || !sample.NormalVerified) return false;
            var delta = sample.HitPointWorld - sample.BodyPointWorld;
            var distance = delta.DistanceTo(new TripwireVector3(0, 0, 0));
            return Finite(distance) && distance <= sample.RayRangeMeters + 0.01 &&
                   distance <= sample.MaximumAcceptedSeparationMeters + 0.01 &&
                   Dot(sample.SurfaceNormal, support * -1) > 0.05;
        }

        private static GroundClearanceResult Fail(GroundClearanceResult result, string reason)
        {
            result.Status = VehicleClearanceStatus.Unknown;
            result.EvidenceClass = GroundClearanceEvidenceClass.Unknown;
            result.Reason = reason;
            return result;
        }

        private static bool Near(TripwireVector3 a, TripwireVector3 b, double tolerance)
            => a.IsFinite && b.IsFinite && a.DistanceTo(b) <= tolerance;

        private static bool SameDirection(TripwireVector3 a, TripwireVector3 b)
            => Unit(a) && Unit(b) && Dot(a, b) >= 0.999;

        private static bool Unit(TripwireVector3 value)
        {
            if (!value.IsFinite) return false;
            var length = value.DistanceTo(new TripwireVector3(0, 0, 0));
            return Finite(length) && Math.Abs(length - 1.0) <= 0.01;
        }

        private static double Dot(TripwireVector3 a, TripwireVector3 b)
            => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        private static bool FiniteNonNegative(double value) => Finite(value) && value >= 0;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
