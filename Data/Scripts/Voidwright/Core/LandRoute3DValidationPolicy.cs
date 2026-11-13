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

        public static LandRoute3DValidationResult Evaluate(int segmentCount,
            IList<VehicleClearanceInput> exactSegmentInputs)
        {
            var result = new LandRoute3DValidationResult();
            if (segmentCount < 1 || segmentCount > MaximumSegments)
            { result.Reason = "segment_count_invalid"; return result; }
            if (exactSegmentInputs == null || exactSegmentInputs.Count != segmentCount)
            { result.Reason = "full_route_segment_evidence_missing"; return result; }
            for (var index = 0; index < segmentCount; index++)
            {
                var input = exactSegmentInputs[index];
                if (input == null)
                { result.FirstUnverifiedSegment = index; result.Reason = "segment_evidence_missing"; return result; }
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
    }
}
