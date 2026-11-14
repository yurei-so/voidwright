using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public struct LandRouteCell : IEquatable<LandRouteCell>
    {
        public readonly int X;
        public readonly int Z;

        public LandRouteCell(int x, int z) { X = x; Z = z; }
        public bool Equals(LandRouteCell other) => X == other.X && Z == other.Z;
        public override bool Equals(object value) => value is LandRouteCell && Equals((LandRouteCell)value);
        public override int GetHashCode() => (X * 397) ^ Z;
    }

    public struct LandRoutePose
    {
        public readonly double X;
        public readonly double Z;
        public readonly double HeadingRadians;
        public readonly int Gear;

        public LandRoutePose(double x, double z, double headingRadians, int gear)
        { X = x; Z = z; HeadingRadians = headingRadians; Gear = gear; }
    }

    public sealed class LandHybridRouteResult
    {
        public bool Found;
        public string Reason;
        public int ExpandedStates;
        public double PathMeters;
        public readonly List<LandRoutePose> Poses = new List<LandRoutePose>();
        public double ReverseMeters;
        public double ForwardMeters;
        public int DirectionChanges;
        public int MaximumDepth;
        public int PrunedUnsupportedReverse;
        public int PrunedRecoveryLimit;
        public int PrunedRouteBudget;
        public int RejectedCollisionPrimitives;
        public int RejectedOccupiedCellPrimitives;
        public int RejectedMapBoundaryPrimitives;
        public bool FirstCollisionRecorded;
        public bool FirstCollisionWasOccupiedCell;
        public int FirstCollisionCellX, FirstCollisionCellZ;
        public double FirstCollisionX, FirstCollisionZ, FirstCollisionHeadingRadians;
        public double FirstCollisionFromX, FirstCollisionFromZ;
        public int FirstCollisionGear, FirstCollisionTurn;
    }

    public sealed class LandRouteMotionContract
    {
        // This is planner capability, not a movement grant or safety result.
        public bool ForwardSupported = true;
        public bool OrdinaryReverseSupported;
        public bool BoundedRecoverySupported;
        public bool RecoveryAtStartOnly;
        public double MaximumRecoveryMeters;
        public double MaximumRouteMeters = double.PositiveInfinity;
        public double ReverseStepPenaltyFactor = 0.35;
        // Additional planar clearance around the measured vehicle footprint.
        // This only makes the map search more conservative; 3D clearance and
        // wheel support still require the authoritative evaluator.
        public double ClearanceMarginMeters;
    }

    /// <summary>
    /// Bounded hybrid A* over an observed planar obstacle map. It proposes a
    /// finite-radius forward/reverse route; callers must still validate each
    /// local swept body, wheel footprint, and support path before motion.
    /// Coordinates and dimensions use meters in the supplied ground plane.
    /// </summary>
    public static class LandHybridRoutePlanner
    {
        public const int DefaultHeadingBins = 32;
        public const int DefaultMaximumExpandedStates = 100000;
        private const double HalfCellQuantization = 2.0;

        private struct StateKey : IEquatable<StateKey>
        {
            public int X;
            public int Z;
            public int Heading;
            public int Gear;
            public int ReverseSteps;
            public int PathSteps;
            public bool Equals(StateKey other) => X == other.X && Z == other.Z &&
                Heading == other.Heading && Gear == other.Gear &&
                ReverseSteps == other.ReverseSteps && PathSteps == other.PathSteps;
            public override bool Equals(object value) => value is StateKey && Equals((StateKey)value);
            public override int GetHashCode() => (((((X * 397) ^ Z) * 397 ^ Heading) * 397 ^ Gear) * 397 ^ ReverseSteps) * 397 ^ PathSteps;
        }

        private sealed class Node
        {
            public StateKey Key;
            public double X;
            public double Z;
            public double Heading;
            public double Cost;
            public double Priority;
            public long Order;
            public double ReverseMeters;
            public double PathMeters;
            public int Depth;
        }

        private sealed class NodeComparer : IComparer<Node>
        {
            public int Compare(Node left, Node right)
            {
                var value = left.Priority.CompareTo(right.Priority);
                if (value != 0) return value;
                value = left.Cost.CompareTo(right.Cost);
                return value != 0 ? value : left.Order.CompareTo(right.Order);
            }
        }

        /// <summary>
        /// Resumable bounded A* search. Runtime callers should advance a small
        /// expansion batch per game update so route planning never stalls the
        /// live heartbeat or movement-safety loop.
        /// </summary>
        public sealed class Search
        {
            private readonly ISet<LandRouteCell> obstacles;
            private readonly double startX, startZ, goalX, goalZ;
            private readonly double minimumX, maximumX, minimumZ, maximumZ;
            private readonly double cellSize, halfWidth, halfLength, arrivalRadius;
            private readonly int maximumExpandedStates;
            private readonly LandRouteMotionContract motion;
            private readonly int headingBins = DefaultHeadingBins;
            private readonly double step, substep, curvature;
            private readonly StateKey startKey;
            private readonly LandHybridRouteResult result = new LandHybridRouteResult();
            private readonly SortedSet<Node> open = new SortedSet<Node>(new NodeComparer());
            private readonly Dictionary<StateKey, double> best = new Dictionary<StateKey, double>();
            private readonly Dictionary<StateKey, Node> parents = new Dictionary<StateKey, Node>();
            private long order;
            private Node reached;
            private bool complete;

            public LandHybridRouteResult Result { get { return result; } }
            public bool IsComplete { get { return complete; } }

            internal Search(ISet<LandRouteCell> obstacles,
                double startX, double startZ, double startHeadingRadians,
                double goalX, double goalZ, double minimumX, double maximumX,
                double minimumZ, double maximumZ, double cellSizeMeters,
                double halfWidthMeters, double halfLengthMeters,
                double minimumTurningRadiusMeters, double arrivalRadiusMeters,
                int maximumExpandedStates, double primitiveLengthMeters,
                LandRouteMotionContract motionContract)
            {
                this.obstacles = obstacles;
                motion = motionContract;
                this.startX = startX; this.startZ = startZ;
                this.goalX = goalX; this.goalZ = goalZ;
                this.minimumX = minimumX; this.maximumX = maximumX;
                this.minimumZ = minimumZ; this.maximumZ = maximumZ;
                cellSize = cellSizeMeters; halfWidth = halfWidthMeters;
                halfLength = halfLengthMeters; arrivalRadius = arrivalRadiusMeters;
                this.maximumExpandedStates = maximumExpandedStates;
                if (obstacles == null || !Finite(startX) || !Finite(startZ) ||
                    !Finite(startHeadingRadians) || !Finite(goalX) || !Finite(goalZ) ||
                    !Finite(minimumX) || !Finite(maximumX) || !Finite(minimumZ) ||
                    !Finite(maximumZ) || !Finite(cellSizeMeters) || cellSizeMeters <= 0 ||
                    maximumX <= minimumX || maximumZ <= minimumZ ||
                    !Finite(halfWidthMeters) || halfWidthMeters <= 0 ||
                    !Finite(halfLengthMeters) || halfLengthMeters <= 0 ||
                    !Finite(minimumTurningRadiusMeters) || minimumTurningRadiusMeters < cellSizeMeters ||
                    !Finite(arrivalRadiusMeters) || arrivalRadiusMeters <= 0 ||
                    maximumExpandedStates < 1 || maximumExpandedStates > 1000000 ||
                    !Finite(primitiveLengthMeters) || primitiveLengthMeters < 0 ||
                    (motion != null && (!motion.ForwardSupported ||
                        (motion.BoundedRecoverySupported &&
                         (!Finite(motion.MaximumRecoveryMeters) || motion.MaximumRecoveryMeters < 0)) ||
                        (!Finite(motion.ReverseStepPenaltyFactor) || motion.ReverseStepPenaltyFactor < 0 ||
                         motion.ReverseStepPenaltyFactor > 20 ||
                         !Finite(motion.ClearanceMarginMeters) || motion.ClearanceMarginMeters < 0 ||
                         (motion.MaximumRouteMeters != double.PositiveInfinity &&
                         (!Finite(motion.MaximumRouteMeters) || motion.MaximumRouteMeters <= 0))))))
                { result.Reason = "route_geometry_or_bounds_invalid"; complete = true; return; }

                var start = new LandRoutePose(startX, startZ, Normalize(startHeadingRadians), 1);
                startKey = MakeKey(start, 1, minimumX, minimumZ, cellSize, headingBins);
                LandRouteCell startCollisionCell;
                bool startCollisionWasOccupiedCell;
                if (Collides(obstacles, startX, startZ, start.HeadingRadians,
                        minimumX, maximumX, minimumZ, maximumZ, cellSize,
                        halfWidth, halfLength, motion == null ? 0 : motion.ClearanceMarginMeters,
                        out startCollisionCell, out startCollisionWasOccupiedCell))
                {
                    RecordFirstCollision(startX, startZ, start.HeadingRadians, startX, startZ,
                        1, 0, startCollisionCell, startCollisionWasOccupiedCell);
                    result.Reason = "start_pose_intersects_observed_obstacle_or_map_edge";
                    complete = true;
                    return;
                }

                var first = new Node { Key = startKey, X = startX, Z = startZ,
                    Heading = start.HeadingRadians, Cost = 0,
                    Priority = Distance(startX, startZ, goalX, goalZ), Order = order++ };
                open.Add(first);
                best[startKey] = 0;
                step = primitiveLengthMeters > 0
                    ? Math.Min(cellSize, primitiveLengthMeters) : cellSize;
                var substeps = Math.Max(2, (int)Math.Ceiling(step / (cellSize * 0.2)));
                substep = step / substeps;
                curvature = 1.0 / minimumTurningRadiusMeters;
            }

            public bool Advance(int maximumStatesThisCall)
            {
                if (complete) return true;
                if (maximumStatesThisCall < 1)
                { result.Reason = "route_search_batch_invalid"; complete = true; return true; }
                var processed = 0;
                while (open.Count > 0 && result.ExpandedStates < maximumExpandedStates &&
                       processed < maximumStatesThisCall)
                {
                    var current = open.Min;
                    open.Remove(current);
                    processed++;
                    double knownCost;
                    if (!best.TryGetValue(current.Key, out knownCost) ||
                        Math.Abs(knownCost - current.Cost) > 1e-8) continue;
                    result.ExpandedStates++;
                    if (Distance(current.X, current.Z, goalX, goalZ) <= arrivalRadius)
                    { reached = current; break; }

                    foreach (var gear in new[] { 1, -1 })
                    foreach (var turn in new[] { -1, 0, 1 })
                    {
                        if (gear < 0 && motion != null &&
                            !motion.OrdinaryReverseSupported && !motion.BoundedRecoverySupported)
                        { result.PrunedUnsupportedReverse++; continue; }
                        var nextPathMeters = current.PathMeters + step;
                        var nextReverseMeters = current.ReverseMeters + (gear < 0 ? step : 0);
                        if (motion != null && nextPathMeters > motion.MaximumRouteMeters + 1e-9)
                        { result.PrunedRouteBudget++; continue; }
                        if (motion != null && gear < 0 && !motion.OrdinaryReverseSupported &&
                            nextReverseMeters > motion.MaximumRecoveryMeters + 1e-9)
                        { result.PrunedRecoveryLimit++; continue; }
                        if (motion != null && gear < 0 && !motion.OrdinaryReverseSupported &&
                            motion.RecoveryAtStartOnly &&
                            current.PathMeters - current.ReverseMeters > 1e-9)
                        { result.PrunedRecoveryLimit++; continue; }
                        var x = current.X;
                        var z = current.Z;
                        var heading = current.Heading;
                        var valid = true;
                        var rejectedByOccupiedCell = false;
                        for (var sample = 0; sample < Math.Max(2, (int)Math.Ceiling(step / (cellSize * 0.2))); sample++)
                        {
                            var yawRate = gear * turn * curvature;
                            var middle = heading + yawRate * substep * 0.5;
                            x += gear * Math.Sin(middle) * substep;
                            z += gear * Math.Cos(middle) * substep;
                            heading = Normalize(heading + yawRate * substep);
                            LandRouteCell collisionCell;
                            bool collisionWasOccupiedCell;
                            if (Collides(obstacles, x, z, heading, minimumX, maximumX,
                                    minimumZ, maximumZ, cellSize, halfWidth, halfLength,
                                    motion == null ? 0 : motion.ClearanceMarginMeters,
                                    out collisionCell, out collisionWasOccupiedCell))
                            {
                                RecordFirstCollision(x, z, heading, current.X, current.Z,
                                    gear, turn, collisionCell, collisionWasOccupiedCell);
                                rejectedByOccupiedCell = collisionWasOccupiedCell;
                                valid = false;
                                break;
                            }
                        }
                        if (!valid)
                        {
                            result.RejectedCollisionPrimitives++;
                            if (rejectedByOccupiedCell) result.RejectedOccupiedCellPrimitives++;
                            else result.RejectedMapBoundaryPrimitives++;
                            continue;
                        }
                        var pose = new LandRoutePose(x, z, heading, gear);
                        var key = MakeKey(pose, gear, minimumX, minimumZ, cellSize, headingBins);
                        if (motion != null)
                        {
                            key.ReverseSteps = !motion.OrdinaryReverseSupported && (gear < 0 || current.ReverseMeters > 0)
                                ? (int)Math.Round(nextReverseMeters / step) : 0;
                            key.PathSteps = motion.MaximumRouteMeters < double.PositiveInfinity
                                ? (int)Math.Round(nextPathMeters / step) : 0;
                        }
                        var stepCost = step + (gear < 0 ? step *
                            (motion == null ? 0.35 : motion.ReverseStepPenaltyFactor) : 0) +
                            (gear == current.Key.Gear ? 0 : step * 1.5) +
                            (turn == 0 ? 0 : step * 0.02);
                        var nextCost = current.Cost + stepCost;
                        if (best.TryGetValue(key, out knownCost) && nextCost >= knownCost) continue;
                        best[key] = nextCost;
                        var node = new Node { Key = key, X = x, Z = z,
                            Heading = heading, Cost = nextCost,
                            Priority = nextCost + Distance(x, z, goalX, goalZ), Order = order++,
                            ReverseMeters = nextReverseMeters, PathMeters = nextPathMeters,
                            Depth = current.Depth + 1 };
                        parents[key] = current;
                        open.Add(node);
                    }
                }

                if (reached != null)
                {
                    CompleteWithPath();
                    complete = true;
                }
                else if (open.Count == 0 || result.ExpandedStates >= maximumExpandedStates)
                {
                    result.Reason = result.ExpandedStates >= maximumExpandedStates
                        ? "route_search_expansion_limit" : motion == null
                            ? "no_collision_free_route_in_observed_map"
                            : "no_route_within_motion_contract_or_observed_map";
                    complete = true;
                }
                return complete;
            }

            private void CompleteWithPath()
            {
                var reverse = new List<Node> { reached };
                var cursor = reached;
                while (!cursor.Key.Equals(startKey))
                {
                    Node parent;
                    if (!parents.TryGetValue(cursor.Key, out parent))
                    { result.Reason = "route_parent_chain_incomplete"; return; }
                    reverse.Add(parent);
                    cursor = parent;
                }
                reverse.Reverse();
                for (var index = 0; index < reverse.Count; index++)
                {
                    var node = reverse[index];
                    result.Poses.Add(new LandRoutePose(node.X, node.Z, node.Heading,
                        index == 0 ? 1 : node.Key.Gear));
                    if (index > 0)
                    {
                        var length = Distance(reverse[index - 1].X,
                            reverse[index - 1].Z, node.X, node.Z);
                        result.PathMeters += length;
                        if (node.Key.Gear < 0) result.ReverseMeters += length;
                        else result.ForwardMeters += length;
                        if (index > 1 && node.Key.Gear != reverse[index - 1].Key.Gear)
                            result.DirectionChanges++;
                    }
                    result.MaximumDepth = Math.Max(result.MaximumDepth, node.Depth);
                }
                result.Found = true;
                result.Reason = "finite_radius_route_found_in_observed_map";
            }

            private void RecordFirstCollision(double x, double z, double heading,
                double fromX, double fromZ, int gear, int turn, LandRouteCell cell,
                bool wasOccupiedCell)
            {
                if (result.FirstCollisionRecorded) return;
                result.FirstCollisionRecorded = true;
                result.FirstCollisionWasOccupiedCell = wasOccupiedCell;
                result.FirstCollisionCellX = cell.X;
                result.FirstCollisionCellZ = cell.Z;
                result.FirstCollisionX = x;
                result.FirstCollisionZ = z;
                result.FirstCollisionHeadingRadians = heading;
                result.FirstCollisionFromX = fromX;
                result.FirstCollisionFromZ = fromZ;
                result.FirstCollisionGear = gear;
                result.FirstCollisionTurn = turn;
            }
        }

        public static Search BeginSearch(ISet<LandRouteCell> obstacles,
            double startX, double startZ, double startHeadingRadians,
            double goalX, double goalZ, double minimumX, double maximumX,
            double minimumZ, double maximumZ, double cellSizeMeters,
            double halfWidthMeters, double halfLengthMeters,
            double minimumTurningRadiusMeters, double arrivalRadiusMeters,
            int maximumExpandedStates, double primitiveLengthMeters = 0,
            LandRouteMotionContract motionContract = null)
            => new Search(obstacles, startX, startZ, startHeadingRadians,
                goalX, goalZ, minimumX, maximumX, minimumZ, maximumZ,
                cellSizeMeters, halfWidthMeters, halfLengthMeters,
                minimumTurningRadiusMeters, arrivalRadiusMeters,
                maximumExpandedStates, primitiveLengthMeters, motionContract);

        public static LandHybridRouteResult Plan(ISet<LandRouteCell> obstacles,
            double startX, double startZ, double startHeadingRadians,
            double goalX, double goalZ, double minimumX, double maximumX,
            double minimumZ, double maximumZ, double cellSizeMeters,
            double halfWidthMeters, double halfLengthMeters,
            double minimumTurningRadiusMeters, double arrivalRadiusMeters,
            int maximumExpandedStates, double primitiveLengthMeters = 0,
            LandRouteMotionContract motionContract = null)
        {
            var search = BeginSearch(obstacles, startX, startZ, startHeadingRadians,
                goalX, goalZ, minimumX, maximumX, minimumZ, maximumZ, cellSizeMeters,
                halfWidthMeters, halfLengthMeters, minimumTurningRadiusMeters,
                arrivalRadiusMeters, maximumExpandedStates, primitiveLengthMeters, motionContract);
            while (!search.Advance(2048)) { }
            return search.Result;
        }

        private static StateKey MakeKey(LandRoutePose pose, int gear,
            double minimumX, double minimumZ, double cellSize, int headingBins)
        {
            var heading = (int)Math.Round(Normalize(pose.HeadingRadians) * headingBins /
                (Math.PI * 2.0)) % headingBins;
            if (heading < 0) heading += headingBins;
            return new StateKey
            {
                X = (int)Math.Round((pose.X - minimumX) / cellSize * HalfCellQuantization),
                Z = (int)Math.Round((pose.Z - minimumZ) / cellSize * HalfCellQuantization),
                Heading = heading, Gear = gear
            };
        }

        private static bool Collides(ISet<LandRouteCell> obstacles,
            double x, double z, double heading, double minimumX, double maximumX,
            double minimumZ, double maximumZ, double cellSize,
            double halfWidth, double halfLength, double clearanceMargin,
            out LandRouteCell collisionCell, out bool collisionWasOccupiedCell)
        {
            collisionCell = new LandRouteCell(0, 0);
            collisionWasOccupiedCell = false;
            halfWidth += clearanceMargin;
            halfLength += clearanceMargin;
            var rightX = Math.Cos(heading);
            var rightZ = -Math.Sin(heading);
            var forwardX = Math.Sin(heading);
            var forwardZ = Math.Cos(heading);
            var extentX = halfWidth * Math.Abs(rightX) + halfLength * Math.Abs(forwardX);
            var extentZ = halfWidth * Math.Abs(rightZ) + halfLength * Math.Abs(forwardZ);
            if (x - extentX < minimumX || x + extentX > maximumX ||
                z - extentZ < minimumZ || z + extentZ > maximumZ) return true;
            var minCellX = (int)Math.Floor((x - extentX - cellSize) / cellSize);
            var maxCellX = (int)Math.Ceiling((x + extentX + cellSize) / cellSize);
            var minCellZ = (int)Math.Floor((z - extentZ - cellSize) / cellSize);
            var maxCellZ = (int)Math.Ceiling((z + extentZ + cellSize) / cellSize);
            for (var cx = minCellX; cx <= maxCellX; cx++)
            for (var cz = minCellZ; cz <= maxCellZ; cz++)
            {
                var candidateCell = new LandRouteCell(cx, cz);
                if (!obstacles.Contains(candidateCell)) continue;
                var dx = cx * cellSize - x;
                var dz = cz * cellSize - z;
                var cellHalf = cellSize * 0.5;
                if (Math.Abs(dx * rightX + dz * rightZ) > halfWidth +
                    cellHalf * (Math.Abs(rightX) + Math.Abs(rightZ))) continue;
                if (Math.Abs(dx * forwardX + dz * forwardZ) > halfLength +
                    cellHalf * (Math.Abs(forwardX) + Math.Abs(forwardZ))) continue;
                if (Math.Abs(dx) > halfWidth * Math.Abs(rightX) +
                    halfLength * Math.Abs(forwardX) + cellHalf) continue;
                if (Math.Abs(dz) > halfWidth * Math.Abs(rightZ) +
                    halfLength * Math.Abs(forwardZ) + cellHalf) continue;
                collisionCell = candidateCell;
                collisionWasOccupiedCell = true;
                return true;
            }
            return false;
        }

        private static double Distance(double x1, double z1, double x2, double z2)
        { var x = x2 - x1; var z = z2 - z1; return Math.Sqrt(x * x + z * z); }

        private static double Normalize(double value)
        {
            while (value > Math.PI) value -= 2 * Math.PI;
            while (value < -Math.PI) value += 2 * Math.PI;
            return value;
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
