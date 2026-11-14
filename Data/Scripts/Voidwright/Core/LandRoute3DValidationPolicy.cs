using System.Collections.Generic;

namespace Voidwright.Core
{
    public sealed class LandRoute3DValidationResult
    {
        public VehicleClearanceStatus Status = VehicleClearanceStatus.Unknown;
        public int FirstUnverifiedSegment;
        public int VerifiedSegments;
        public string Reason = "segment_evidence_unavailable";
        public readonly List<VehicleClearanceResult> SegmentResults = new List<VehicleClearanceResult>();
    }

    /// <summary>
    /// Read-only full-route evidence aggregation. Each input must be an exact
    /// segment's authoritative 3D sweep, including stop and support; a planar
    /// waypoint pair or an unobserved gap cannot satisfy this contract.
    /// </summary>
    public static class LandRoute3DValidationPolicy
    {
        public const int MaximumSegments = 512;
        public const double MaximumSegmentJoinGapMeters = 0.01;

        public static LandRoute3DValidationResult Evaluate(int segmentCount,
            IList<VehicleClearanceInput> exactSegmentInputs)
        {
            var result = new LandRoute3DValidationResult();
            if (segmentCount < 1 || segmentCount > MaximumSegments)
            { result.Reason = "segment_count_invalid"; return result; }
            if (exactSegmentInputs == null || exactSegmentInputs.Count != segmentCount)
            { result.Reason = "full_route_segment_evidence_missing"; return result; }

            var first = exactSegmentInputs[0];
            if (first == null)
            { result.FirstUnverifiedSegment = 0; result.Reason = "segment_evidence_missing"; return result; }
            if (!HasRouteIdentity(first))
            { result.Reason = "route_identity_or_first_segment_evidence_invalid"; return result; }
            var binding = first.ExpectedBinding;
            var routeId = first.RouteId;
            var coordinateFrame = first.CoordinateFrame;
            var previousObservationTick = first.Observation.CapturedTick;
            var previousCurrentTick = first.CurrentTick;
            var envelopeReference = first.Envelope.ReferenceEntityId;
            var envelopeVersion = first.Envelope.Version;
            var envelopeRadius = first.Envelope.BoundingRadiusMeters;
            var envelopeMargin = first.Envelope.CollisionMarginMeters;
            var envelopeAssemblyComplete = first.Envelope.AssemblyInventoryComplete;
            var envelopeWheelExtentBounded = first.Envelope.WheelCollisionExtentBounded;
            var envelopeArticulationBounded = first.Envelope.ArticulationAndSuspensionBounded;
            var observationSource = first.Observation.Source;
            var trajectoryReference = first.Trajectory.ReferenceEntityId;
            var gravityUpKnown = first.Trajectory.GravityUpKnown;
            var gravityUp = first.Trajectory.GravityUp;

            for (var index = 0; index < segmentCount; index++)
            {
                var input = exactSegmentInputs[index];
                if (input == null)
                { result.FirstUnverifiedSegment = index; result.Reason = "segment_evidence_missing"; return result; }
                if (!HasRouteIdentity(input))
                { result.FirstUnverifiedSegment = index; result.Reason = "segment_evidence_or_route_identity_invalid"; return result; }
                if (!binding.Matches(input.ExpectedBinding) ||
                    !Exact(routeId, input.RouteId) || !Exact(coordinateFrame, input.CoordinateFrame) ||
                    input.Envelope.ReferenceEntityId != envelopeReference ||
                    !Exact(envelopeVersion, input.Envelope.Version) ||
                    input.Envelope.BoundingRadiusMeters != envelopeRadius ||
                    input.Envelope.CollisionMarginMeters != envelopeMargin ||
                    input.Envelope.AssemblyInventoryComplete != envelopeAssemblyComplete ||
                    input.Envelope.WheelCollisionExtentBounded != envelopeWheelExtentBounded ||
                    input.Envelope.ArticulationAndSuspensionBounded != envelopeArticulationBounded ||
                    !Exact(observationSource, input.Observation.Source) ||
                    input.Trajectory.ReferenceEntityId != trajectoryReference ||
                    input.Trajectory.GravityUpKnown != gravityUpKnown ||
                    (gravityUpKnown && gravityUp.DistanceTo(input.Trajectory.GravityUp) > 0.000001))
                {
                    result.FirstUnverifiedSegment = index;
                    result.Reason = "segment_binding_route_observation_or_envelope_mismatch";
                    return result;
                }
                if (index > 0 && (input.Observation.CapturedTick < previousObservationTick ||
                    input.CurrentTick < previousCurrentTick))
                {
                    result.FirstUnverifiedSegment = index;
                    result.Reason = "segment_observation_order_regressed";
                    return result;
                }
                previousObservationTick = input.Observation.CapturedTick;
                previousCurrentTick = input.CurrentTick;
                if (index > 0)
                {
                    var previous = exactSegmentInputs[index - 1].Trajectory.ReferencePath;
                    var current = input.Trajectory.ReferencePath;
                    if (previous[previous.Count - 1].DistanceTo(current[0]) >
                        MaximumSegmentJoinGapMeters)
                    {
                        result.FirstUnverifiedSegment = index;
                        result.Reason = "segment_path_discontinuous";
                        return result;
                    }
                }
                var segment = VehicleAwareClearancePolicy.Evaluate(input);
                result.SegmentResults.Add(segment);
                if (segment.Status != VehicleClearanceStatus.Traversable)
                {
                    result.FirstUnverifiedSegment = index;
                    result.Status = segment.Status;
                    result.Reason = segment.ReasonCode ?? "segment_clearance_or_support_unknown";
                    return result;
                }
                result.VerifiedSegments++;
            }
            result.Status = VehicleClearanceStatus.Traversable;
            result.FirstUnverifiedSegment = -1;
            result.Reason = "all_segments_verified_by_exact_3d_sweeps";
            return result;
        }

        private static bool HasRouteIdentity(VehicleClearanceInput input)
        {
            if (input == null || string.IsNullOrWhiteSpace(input.RouteId) ||
                string.IsNullOrWhiteSpace(input.CoordinateFrame) || input.ExpectedBinding == null ||
                input.Observation == null || input.Envelope == null || input.Trajectory == null ||
                input.Trajectory.ReferencePath == null || input.Trajectory.ReferencePath.Count < 2 ||
                input.Envelope.ReferenceEntityId <= 0 || string.IsNullOrWhiteSpace(input.Envelope.Version) ||
                input.Trajectory.ReferenceEntityId <= 0 || input.Observation.CapturedTick < 0 ||
                input.CurrentTick < input.Observation.CapturedTick)
                return false;

            foreach (var point in input.Trajectory.ReferencePath)
                if (!point.IsFinite) return false;
            return true;
        }

        private static bool Exact(string left, string right)
            => !string.IsNullOrWhiteSpace(left) && string.Equals(left, right, System.StringComparison.Ordinal);
    }
}
