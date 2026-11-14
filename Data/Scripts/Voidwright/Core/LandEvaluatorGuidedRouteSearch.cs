using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>
    /// Bounded planner/evaluator loop. A known evaluator obstacle can be added to
    /// the planar hypothesis and searched around; UNKNOWN evidence always stops
    /// the loop. A returned traversable result is still only as authoritative as
    /// the supplied clearance input and is not a movement grant.
    /// </summary>
    public sealed class LandEvaluatorGuidedRouteSearchInput
    {
        public ISet<LandRouteCell> ObservedObstacleCells;
        public TripwireVector3 MapOrigin, MapAxisX, MapAxisZ, GravityUp;
        public long ReferenceEntityId;
        public double StartX, StartZ, StartHeadingRadians, GoalX, GoalZ;
        public double MinimumX, MaximumX, MinimumZ, MaximumZ;
        public double CellSizeMeters, HalfWidthMeters, HalfLengthMeters;
        public double MinimumTurningRadiusMeters, ArrivalRadiusMeters, PrimitiveLengthMeters;
        public int MaximumExpandedStates;
        public int MaximumReplanAttempts = 3;
        public double MaximumDeviationMeters, StoppingDistanceMeters;
        public LandRouteMotionContract MotionContract;
        public Func<LandHybridRouteResult, VehicleClearanceInput> BuildClearanceInput;
    }

    public sealed class LandEvaluatorGuidedRouteAttempt
    {
        public LandHybridRouteResult Plan;
        public VehicleClearanceResult Clearance;
        public int AddedObstacleCells;
    }

    public sealed class LandEvaluatorGuidedRouteSearchResult
    {
        public VehicleClearanceStatus Status = VehicleClearanceStatus.Unknown;
        public string Reason = "planner_evaluator_loop_input_invalid";
        public readonly List<LandEvaluatorGuidedRouteAttempt> Attempts =
            new List<LandEvaluatorGuidedRouteAttempt>();
        public LandHybridRouteResult Plan;
        public VehicleClearanceResult Clearance;
        public int AddedObstacleCells;
    }

    public static class LandEvaluatorGuidedRouteSearch
    {
        public const int MaximumAttempts = 4;
        public const int MaximumRasterCellsPerObstacle = 4096;

        public static LandEvaluatorGuidedRouteSearchResult Evaluate(
            LandEvaluatorGuidedRouteSearchInput input)
        {
            var result = new LandEvaluatorGuidedRouteSearchResult();
            if (!Valid(input)) return result;

            var obstacles = new HashSet<LandRouteCell>(input.ObservedObstacleCells);
            for (var attemptIndex = 0; attemptIndex < input.MaximumReplanAttempts; attemptIndex++)
            {
                result.Clearance = null;
                var plan = LandHybridRoutePlanner.Plan(obstacles,
                    input.StartX, input.StartZ, input.StartHeadingRadians,
                    input.GoalX, input.GoalZ, input.MinimumX, input.MaximumX,
                    input.MinimumZ, input.MaximumZ, input.CellSizeMeters,
                    input.HalfWidthMeters, input.HalfLengthMeters,
                    input.MinimumTurningRadiusMeters, input.ArrivalRadiusMeters,
                    input.MaximumExpandedStates, input.PrimitiveLengthMeters,
                    input.MotionContract);
                var attempt = new LandEvaluatorGuidedRouteAttempt { Plan = plan };
                result.Attempts.Add(attempt);
                result.Plan = plan;
                if (plan == null || !plan.Found)
                {
                    result.Reason = "planner_route_unavailable:" +
                        (plan == null || string.IsNullOrWhiteSpace(plan.Reason) ? "unknown" : plan.Reason);
                    return result;
                }

                var clearanceInput = input.BuildClearanceInput(plan);
                if (clearanceInput == null || clearanceInput.Trajectory == null)
                {
                    result.Reason = "authoritative_clearance_input_unavailable";
                    return result;
                }
                var trajectory = LandPlannerTrajectoryAdapter.Build(plan,
                    input.MapOrigin, input.MapAxisX, input.MapAxisZ, input.GravityUp,
                    input.ReferenceEntityId, input.MaximumDeviationMeters,
                    input.StoppingDistanceMeters);
                if (!trajectory.Available)
                {
                    result.Reason = "planner_world_trajectory_unavailable:" + trajectory.Reason;
                    return result;
                }
                clearanceInput.Trajectory = trajectory.Trajectory;
                var clearance = VehicleAwareClearancePolicy.Evaluate(clearanceInput);
                attempt.Clearance = clearance;
                result.Clearance = clearance;
                if (clearance.Status == VehicleClearanceStatus.Traversable)
                {
                    result.Status = VehicleClearanceStatus.Traversable;
                    result.Reason = "planner_route_passed_authoritative_clearance_evaluation";
                    return result;
                }
                if (clearance.Status != VehicleClearanceStatus.Blocked)
                {
                    result.Reason = "clearance_unknown_fail_closed:" +
                        (clearance.ReasonCode ?? "reason_unavailable");
                    return result;
                }
                if (clearance.ReasonCode != "swept_envelope_intersects_obstacle" ||
                    string.IsNullOrWhiteSpace(clearance.ObstacleIdentity) ||
                    clearanceInput.Observation == null)
                {
                    result.Reason = "blocked_candidate_lacks_reroutable_obstacle_geometry";
                    result.Status = VehicleClearanceStatus.Unknown;
                    return result;
                }

                TripwireObstacle obstacle;
                if (!TryFindObstacle(clearanceInput.Observation.Obstacles,
                        clearance.ObstacleIdentity, out obstacle))
                {
                    result.Reason = "blocked_candidate_obstacle_geometry_unavailable";
                    result.Status = VehicleClearanceStatus.Unknown;
                    return result;
                }
                int added;
                if (!TryRasterizeObstacle(obstacle, input, obstacles, out added))
                {
                    result.Reason = "blocked_obstacle_cannot_be_bounded_in_planner_map";
                    result.Status = VehicleClearanceStatus.Unknown;
                    return result;
                }
                attempt.AddedObstacleCells = added;
                result.AddedObstacleCells += added;
                if (added == 0)
                {
                    result.Reason = "blocked_candidate_added_no_new_planner_occupancy";
                    result.Status = VehicleClearanceStatus.Unknown;
                    return result;
                }
            }

            result.Reason = "bounded_replan_attempts_exhausted_after_known_obstacle";
            result.Status = VehicleClearanceStatus.Unknown;
            return result;
        }

        private static bool Valid(LandEvaluatorGuidedRouteSearchInput input)
        {
            if (input == null || input.ObservedObstacleCells == null || input.MotionContract == null ||
                input.BuildClearanceInput == null || input.ReferenceEntityId <= 0 ||
                input.MaximumReplanAttempts < 1 || input.MaximumReplanAttempts > MaximumAttempts ||
                input.MaximumExpandedStates < 1 || input.MaximumExpandedStates > 1000000 ||
                !Finite(input.CellSizeMeters) || input.CellSizeMeters <= 0 ||
                !Finite(input.MaximumDeviationMeters) || input.MaximumDeviationMeters < 0 ||
                !Finite(input.StoppingDistanceMeters) || input.StoppingDistanceMeters < 0 ||
                !Finite(input.MinimumX) || !Finite(input.MaximumX) || input.MaximumX <= input.MinimumX ||
                !Finite(input.MinimumZ) || !Finite(input.MaximumZ) || input.MaximumZ <= input.MinimumZ)
                return false;
            foreach (var cell in input.ObservedObstacleCells)
                if (cell.X == int.MinValue || cell.X == int.MaxValue ||
                    cell.Z == int.MinValue || cell.Z == int.MaxValue) return false;
            return true;
        }

        private static bool TryFindObstacle(IList<TripwireObstacle> obstacles,
            string identity, out TripwireObstacle selected)
        {
            selected = null;
            if (obstacles == null || string.IsNullOrWhiteSpace(identity)) return false;
            foreach (var obstacle in obstacles)
            {
                if (obstacle == null || obstacle.Bounds == null) continue;
                var obstacleIdentity = !string.IsNullOrWhiteSpace(obstacle.Identity)
                    ? obstacle.Identity : obstacle.Bounds.Identity;
                if (!string.Equals(obstacleIdentity, identity, StringComparison.Ordinal)) continue;
                if (selected != null) return false;
                selected = obstacle;
            }
            return selected != null;
        }

        private static bool TryRasterizeObstacle(TripwireObstacle obstacle,
            LandEvaluatorGuidedRouteSearchInput input, ISet<LandRouteCell> map,
            out int added)
        {
            added = 0;
            if (obstacle == null || obstacle.Bounds == null || !obstacle.Bounds.IsValid ||
                !input.MapOrigin.IsFinite || !Unit(input.MapAxisX) || !Unit(input.MapAxisZ) ||
                Math.Abs(Dot(input.MapAxisX, input.MapAxisZ)) > 0.0001) return false;
            var bounds = obstacle.Bounds.Expanded(obstacle.Bounds.UncertaintyMeters);
            if (bounds == null) return false;
            var minimumX = double.PositiveInfinity;
            var maximumX = double.NegativeInfinity;
            var minimumZ = double.PositiveInfinity;
            var maximumZ = double.NegativeInfinity;
            for (var cornerIndex = 0; cornerIndex < 8; cornerIndex++)
            {
                var corner = new TripwireVector3(
                    (cornerIndex & 1) == 0 ? bounds.Minimum.X : bounds.Maximum.X,
                    (cornerIndex & 2) == 0 ? bounds.Minimum.Y : bounds.Maximum.Y,
                    (cornerIndex & 4) == 0 ? bounds.Minimum.Z : bounds.Maximum.Z);
                var offset = corner - input.MapOrigin;
                var x = Dot(offset, input.MapAxisX);
                var z = Dot(offset, input.MapAxisZ);
                if (!Finite(x) || !Finite(z)) return false;
                minimumX = Math.Min(minimumX, x); maximumX = Math.Max(maximumX, x);
                minimumZ = Math.Min(minimumZ, z); maximumZ = Math.Max(maximumZ, z);
            }
            int minCellX, maxCellX, minCellZ, maxCellZ;
            if (!CellRange(minimumX, maximumX, input.CellSizeMeters, out minCellX, out maxCellX) ||
                !CellRange(minimumZ, maximumZ, input.CellSizeMeters, out minCellZ, out maxCellZ))
                return false;
            var countX = (long)maxCellX - minCellX + 1;
            var countZ = (long)maxCellZ - minCellZ + 1;
            if (countX <= 0 || countZ <= 0 || countX > MaximumRasterCellsPerObstacle ||
                countZ > MaximumRasterCellsPerObstacle ||
                countX > MaximumRasterCellsPerObstacle / countZ)
                return false;
            for (var x = minCellX; x <= maxCellX; x++)
            for (var z = minCellZ; z <= maxCellZ; z++)
                if (map.Add(new LandRouteCell(x, z))) added++;
            return true;
        }

        private static bool CellRange(double minimum, double maximum, double cellSize,
            out int minimumCell, out int maximumCell)
        {
            minimumCell = maximumCell = 0;
            if (!Finite(minimum) || !Finite(maximum) || maximum < minimum ||
                !Finite(cellSize) || cellSize <= 0) return false;
            // LandRouteCell occupies a square one cell wide around its integer
            // center. Rasterize every such square that overlaps the observed
            // obstacle projection; do not pad by whole cells here because the
            // planner separately expands each cell by the vehicle footprint.
            const double boundaryEpsilon = 1e-9;
            var low = Math.Ceiling(minimum / cellSize - 0.5 + boundaryEpsilon);
            var high = Math.Floor(maximum / cellSize + 0.5 - boundaryEpsilon);
            if (!Finite(low) || !Finite(high) || low < int.MinValue + 1.0 ||
                high > int.MaxValue - 1.0) return false;
            minimumCell = (int)low;
            maximumCell = (int)high;
            return maximumCell >= minimumCell;
        }

        private static bool Unit(TripwireVector3 value)
            => value.IsFinite && Math.Abs(Dot(value, value) - 1.0) <= 0.0001;

        private static double Dot(TripwireVector3 left, TripwireVector3 right)
            => left.X * right.X + left.Y * right.Y + left.Z * right.Z;

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
