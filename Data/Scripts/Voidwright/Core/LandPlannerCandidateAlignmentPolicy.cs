using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum LandPlannerCandidateAlignmentStatus
    {
        Unknown,
        Aligned,
        Divergent
    }

    public sealed class LandPlannerCandidateAlignmentResult
    {
        public LandPlannerCandidateAlignmentStatus Status =
            LandPlannerCandidateAlignmentStatus.Unknown;
        public double HeadingDeltaRadians = double.NaN;
        public string Reason = "planner-to-candidate alignment evidence is unavailable";
    }

    /// <summary>
    /// Compares the evaluator's immediate candidate direction with the next
    /// same-run planner waypoint. This is diagnostic only; it does not classify
    /// clearance, support, or permission to move.
    /// </summary>
    public static class LandPlannerCandidateAlignmentPolicy
    {
        public const double DefaultMaximumStartPoseErrorMeters = 0.25;
        public const double DefaultMaximumHeadingDeltaRadians = Math.PI / 12.0;
        public const double MinimumDirectionLengthMeters = 0.05;

        public static LandPlannerCandidateAlignmentResult Compare(
            bool exactPlannerBinding, bool plannerFound, bool nextWaypointKnown,
            bool candidatePathComplete, TripwireVector3 currentPosition,
            TripwireVector3 nextPlannerWaypoint, IList<TripwireVector3> candidatePath,
            TripwireVector3 gravityUp, double maximumStartPoseErrorMeters =
                DefaultMaximumStartPoseErrorMeters, double maximumHeadingDeltaRadians =
                DefaultMaximumHeadingDeltaRadians)
        {
            var result = new LandPlannerCandidateAlignmentResult();
            if (!exactPlannerBinding)
            { result.Reason = "planner run or grid binding does not match evaluator decision"; return result; }
            if (!plannerFound || !nextWaypointKnown)
            { result.Reason = "same-run global planner next waypoint is unavailable"; return result; }
            if (!candidatePathComplete || candidatePath == null || candidatePath.Count < 2)
            { result.Reason = "evaluator candidate path is incomplete or has fewer than two points"; return result; }
            if (!currentPosition.IsFinite || !nextPlannerWaypoint.IsFinite ||
                !FiniteNonNegative(maximumStartPoseErrorMeters) ||
                !FiniteNonNegative(maximumHeadingDeltaRadians) ||
                maximumHeadingDeltaRadians > Math.PI)
            { result.Reason = "planner comparison bounds or positions are invalid"; return result; }
            if (!Unit(gravityUp))
            { result.Reason = "gravity-up basis is unavailable or invalid"; return result; }
            if (!candidatePath[0].IsFinite || !candidatePath[1].IsFinite ||
                candidatePath[0].DistanceTo(currentPosition) > maximumStartPoseErrorMeters)
            { result.Reason = "evaluator candidate start does not match the current planner pose"; return result; }

            var plannedDirection = ProjectToPlane(nextPlannerWaypoint - currentPosition, gravityUp);
            var candidateDirection = ProjectToPlane(candidatePath[1] - candidatePath[0], gravityUp);
            var plannedLength = Length(plannedDirection);
            var candidateLength = Length(candidateDirection);
            if (!Finite(plannedLength) || !Finite(candidateLength) ||
                plannedLength < MinimumDirectionLengthMeters || candidateLength < MinimumDirectionLengthMeters)
            { result.Reason = "planner waypoint or evaluator candidate has no measurable planar direction"; return result; }

            var cosine = Dot(plannedDirection, candidateDirection) / (plannedLength * candidateLength);
            if (!Finite(cosine))
            { result.Reason = "planner-to-candidate direction comparison is non-finite"; return result; }
            cosine = Math.Max(-1.0, Math.Min(1.0, cosine));
            result.HeadingDeltaRadians = Math.Acos(cosine);
            if (result.HeadingDeltaRadians <= maximumHeadingDeltaRadians)
            {
                result.Status = LandPlannerCandidateAlignmentStatus.Aligned;
                result.Reason = "evaluator candidate direction aligns with the next planner waypoint within the configured diagnostic tolerance";
            }
            else
            {
                result.Status = LandPlannerCandidateAlignmentStatus.Divergent;
                result.Reason = "evaluator candidate direction diverges from the next planner waypoint beyond the configured diagnostic tolerance";
            }
            return result;
        }

        private static TripwireVector3 ProjectToPlane(TripwireVector3 value, TripwireVector3 unitNormal)
            => value - unitNormal * Dot(value, unitNormal);

        private static double Dot(TripwireVector3 left, TripwireVector3 right)
            => left.X * right.X + left.Y * right.Y + left.Z * right.Z;

        private static double Length(TripwireVector3 value)
            => Math.Sqrt(Dot(value, value));

        private static bool Unit(TripwireVector3 value)
            => value.IsFinite && Math.Abs(Length(value) - 1.0) <= 0.01;

        private static bool FiniteNonNegative(double value)
            => Finite(value) && value >= 0;

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
