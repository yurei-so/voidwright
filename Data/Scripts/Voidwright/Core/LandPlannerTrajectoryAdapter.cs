using System;

namespace Voidwright.Core
{
    public sealed class LandPlannerTrajectoryBuildResult
    {
        public bool Available;
        public string Reason = "planner_trajectory_unavailable";
        public TripwireTrajectory Trajectory;
    }

    /// <summary>
    /// Converts an exact LAND planner result into the world-space trajectory
    /// consumed by the authoritative clearance evaluator. It validates the
    /// recorded planar basis and verifies that the transformed length still
    /// matches the planner result; it does not infer clearance or support.
    /// </summary>
    public static class LandPlannerTrajectoryAdapter
    {
        public const double MaximumBasisUnitError = 0.0001;
        public const double MaximumBasisDot = 0.0001;
        public const double MaximumPathLengthErrorMeters = 0.01;

        public static LandPlannerTrajectoryBuildResult Build(
            LandHybridRouteResult plan,
            TripwireVector3 mapOrigin,
            TripwireVector3 mapAxisX,
            TripwireVector3 mapAxisZ,
            TripwireVector3 gravityUp,
            long referenceEntityId,
            double maximumDeviationMeters,
            double stoppingDistanceMeters)
        {
            var result = new LandPlannerTrajectoryBuildResult();
            if (plan == null || !plan.Found || plan.Poses == null || plan.Poses.Count < 2)
            { result.Reason = "planner_route_missing_or_incomplete"; return result; }
            if (referenceEntityId <= 0 || !mapOrigin.IsFinite || !mapAxisX.IsFinite ||
                !mapAxisZ.IsFinite || !gravityUp.IsFinite ||
                !Finite(maximumDeviationMeters) || maximumDeviationMeters < 0 ||
                !Finite(stoppingDistanceMeters) || stoppingDistanceMeters < 0)
            { result.Reason = "trajectory_binding_or_bounds_invalid"; return result; }
            if (!Unit(mapAxisX) || !Unit(mapAxisZ) || !Unit(gravityUp) ||
                Math.Abs(Dot(mapAxisX, mapAxisZ)) > MaximumBasisDot ||
                Math.Abs(Dot(mapAxisX, gravityUp)) > MaximumBasisDot ||
                Math.Abs(Dot(mapAxisZ, gravityUp)) > MaximumBasisDot)
            { result.Reason = "planner_map_basis_invalid"; return result; }
            if (!Finite(plan.PathMeters) || plan.PathMeters <= 0)
            { result.Reason = "planner_route_length_invalid"; return result; }

            var trajectory = new TripwireTrajectory
            {
                Candidate = "land-global-plan",
                ReferenceEntityId = referenceEntityId,
                GravityUp = gravityUp,
                GravityUpKnown = true,
                DeviationBoundKnown = true,
                MaximumDeviationMeters = maximumDeviationMeters,
                StoppingDistanceBoundKnown = true,
                StoppingDistanceMeters = stoppingDistanceMeters
            };
            var planarLength = 0.0;
            for (var index = 0; index < plan.Poses.Count; index++)
            {
                var pose = plan.Poses[index];
                if (!Finite(pose.X) || !Finite(pose.Z) || !Finite(pose.HeadingRadians))
                { result.Reason = "planner_pose_non_finite"; return result; }
                if (index > 0)
                {
                    var previous = plan.Poses[index - 1];
                    planarLength += Distance(previous.X, previous.Z, pose.X, pose.Z);
                }
                trajectory.ReferencePath.Add(mapOrigin + mapAxisX * pose.X + mapAxisZ * pose.Z);
            }
            if (!Finite(planarLength) || planarLength <= 0 ||
                Math.Abs(planarLength - plan.PathMeters) > MaximumPathLengthErrorMeters)
            { result.Reason = "planner_pose_length_mismatch"; return result; }
            result.Available = true;
            result.Reason = "planner_world_trajectory_built";
            result.Trajectory = trajectory;
            return result;
        }

        private static bool Unit(TripwireVector3 vector)
            => Math.Abs(Dot(vector, vector) - 1.0) <= MaximumBasisUnitError;

        private static double Dot(TripwireVector3 left, TripwireVector3 right)
            => left.X * right.X + left.Y * right.Y + left.Z * right.Z;

        private static double Distance(double x1, double z1, double x2, double z2)
        {
            var dx = x2 - x1;
            var dz = z2 - z1;
            return Math.Sqrt(dx * dx + dz * dz);
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
