using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>
    /// Bounded heading-aware planner for a car-like ground vehicle. Motion edges
    /// are bicycle-model arcs, and every edge is checked against observed occupancy
    /// before it enters the search frontier.
    /// </summary>
    public sealed class LandKinematicPlanner
    {
        private const int HeadingBins = 24;
        private const double FrontierGoalWeight = 16.0;
        // For a known, occupiable destination, use the Euclidean lower bound so
        // the search balances route cost against remaining distance. The much
        // stronger frontier weight is useful only while choosing where to map.
        private const double DirectGoalHeuristicWeight = 1.0;
        private const double ReverseMotionCostMultiplier = 8.0;
        private const double SteeringCostPerEdge = 0.35;
        // Penalize avoidable backtracking once the GPS destination is mapped.
        // This remains a soft cost: collision-free detours that briefly move
        // away from the goal remain available when the observed map requires it.
        private const double AwayFromGoalCostPerMeter = 1.0;
        // Preserve a forward terminal approach far enough out to allow the
        // planner to choose a non-reversing route before the braking envelope.
        private const double TerminalForwardApproachMeters = 30.0;
        private readonly double directGoalHeuristicWeight;
        private readonly double frontierGoalWeight;
        private readonly double awayFromGoalCostPerMeter;
        private readonly double reverseMotionCostMultiplier;
        private readonly double steeringCostPerEdge;


        public LandKinematicPlanner()
            : this(DirectGoalHeuristicWeight)
        {
        }

        // Test-only comparator for the retired greedy priority. Runtime callers
        // use the default admissible known-goal heuristic.
        internal LandKinematicPlanner(double directGoalHeuristicWeight)
            : this(directGoalHeuristicWeight, FrontierGoalWeight, AwayFromGoalCostPerMeter)
        {
        }

        internal LandKinematicPlanner(double directGoalHeuristicWeight, double frontierGoalWeight)
            : this(directGoalHeuristicWeight, frontierGoalWeight, AwayFromGoalCostPerMeter)
        {
        }

        internal LandKinematicPlanner(double directGoalHeuristicWeight, double frontierGoalWeight,
            double awayFromGoalCostPerMeter)
            : this(directGoalHeuristicWeight, frontierGoalWeight, awayFromGoalCostPerMeter,
                ReverseMotionCostMultiplier)
        {
        }

        internal LandKinematicPlanner(double directGoalHeuristicWeight, double frontierGoalWeight,
            double awayFromGoalCostPerMeter, double reverseMotionCostMultiplier)
            : this(directGoalHeuristicWeight, frontierGoalWeight, awayFromGoalCostPerMeter,
                reverseMotionCostMultiplier, SteeringCostPerEdge)
        {
        }

        internal LandKinematicPlanner(double directGoalHeuristicWeight, double frontierGoalWeight,
            double awayFromGoalCostPerMeter, double reverseMotionCostMultiplier,
            double steeringCostPerEdge)
        {
            this.directGoalHeuristicWeight = Finite(directGoalHeuristicWeight) && directGoalHeuristicWeight > 0
                ? directGoalHeuristicWeight : DirectGoalHeuristicWeight;
            this.frontierGoalWeight = Finite(frontierGoalWeight) && frontierGoalWeight > 0
                ? frontierGoalWeight : FrontierGoalWeight;
            this.awayFromGoalCostPerMeter = Finite(awayFromGoalCostPerMeter) &&
                awayFromGoalCostPerMeter >= 0 ? awayFromGoalCostPerMeter : AwayFromGoalCostPerMeter;
            this.reverseMotionCostMultiplier = Finite(reverseMotionCostMultiplier) &&
                reverseMotionCostMultiplier >= 1.0
                ? reverseMotionCostMultiplier : ReverseMotionCostMultiplier;
            this.steeringCostPerEdge = Finite(steeringCostPerEdge) && steeringCostPerEdge >= 0
                ? steeringCostPerEdge : SteeringCostPerEdge;
        }

        public string LastFailureDiagnostics { get; private set; }
        public string LastStepHeightFailure { get; private set; }
        public GridPoint? LastSelectedFrontier { get; private set; }
        private readonly List<GridPoint> missingSurfaceHeightCells = new List<GridPoint>();
        public IList<GridPoint> MissingSurfaceHeightCells => missingSurfaceHeightCells.AsReadOnly();

        private sealed class Node
        {
            public int Id;
            public int X;
            public int Z;
            public int HeadingBin;
            public double Heading;
            public double WorldX;
            public double WorldZ;
            public double Cost;
            public double Priority;
            public Node Parent;
            public sbyte Direction;
            public sbyte Steering;
            public double TravelDistance;
            public long Order;
        }

        private sealed class MinHeap
        {
            private readonly List<Node> nodes = new List<Node>();
            public int Count { get { return nodes.Count; } }

            public void Push(Node node)
            {
                nodes.Add(node);
                var index = nodes.Count - 1;
                while (index > 0)
                {
                    var parent = (index - 1) / 2;
                    if (Compare(nodes[parent], node) <= 0) break;
                    nodes[index] = nodes[parent];
                    index = parent;
                }
                nodes[index] = node;
            }

            public Node Pop()
            {
                var result = nodes[0];
                var tail = nodes[nodes.Count - 1];
                nodes.RemoveAt(nodes.Count - 1);
                if (nodes.Count == 0) return result;
                var index = 0;
                while (true)
                {
                    var left = index * 2 + 1;
                    if (left >= nodes.Count) break;
                    var right = left + 1;
                    var child = right < nodes.Count && Compare(nodes[right], nodes[left]) < 0 ? right : left;
                    if (Compare(nodes[child], tail) >= 0) break;
                    nodes[index] = nodes[child];
                    index = child;
                }
                nodes[index] = tail;
                return result;
            }

            private static int Compare(Node left, Node right)
            {
                var priority = left.Priority.CompareTo(right.Priority);
                return priority != 0 ? priority : left.Order.CompareTo(right.Order);
            }
        }

        public bool TryPlan(ObservedLandMap map, GridPoint start, double headingRadians,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            LandRouteFollowLimits limits, int maximumExpandedNodes, out Route route,
            out IList<PlanarPoint> continuousPath, out bool exploration,
            ICollection<GridPoint> excludedFrontiers = null)
        {
            var startPoint = frame.IsValid() ? frame.CellToWorld(start.X, start.Z) : new PlanarPoint(0, 0);
            return TryPlanFromPose(map, start, startPoint.X, startPoint.Z, headingRadians,
                waypointWorldX, waypointWorldZ, frame, limits, maximumExpandedNodes,
                out route, out continuousPath, out exploration, excludedFrontiers);
        }

        public bool TryPlanFromPose(ObservedLandMap map, GridPoint start,
            double startWorldX, double startWorldZ, double headingRadians,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            LandRouteFollowLimits limits, int maximumExpandedNodes, out Route route,
            out IList<PlanarPoint> continuousPath, out bool exploration,
            ICollection<GridPoint> excludedFrontiers = null)
        {
            route = null;
            continuousPath = null;
            exploration = false;
            LastSelectedFrontier = null;
            LastFailureDiagnostics = string.Empty;
            LastStepHeightFailure = string.Empty;
            missingSurfaceHeightCells.Clear();
            if (map == null || !frame.IsValid() || limits == null || !limits.IsValid() ||
                !Finite(startWorldX) || !Finite(startWorldZ) ||
                !Finite(headingRadians) || !Finite(waypointWorldX) || !Finite(waypointWorldZ) ||
                maximumExpandedNodes < 1 ||
                (!map.CanOccupy(start) && !map.CanRecoverFromCurrentPose(start)))
            {
                LastFailureDiagnostics = "invalid-input-or-start";
                route = Invalid(RouteStatus.InvalidEndpoint, 0);
                return false;
            }

            int goalX;
            int goalZ;
            if (!frame.TryWorldToCell(waypointWorldX, waypointWorldZ, out goalX, out goalZ))
            {
                LastFailureDiagnostics = "goal-outside-map";
                route = Invalid(RouteStatus.InvalidEndpoint, 0);
                return false;
            }

            int goalHeight;
            var directGoalKnown = map.TryGetSurfaceHeight(goalX, goalZ, out goalHeight) &&
                map.CanOccupy(new GridPoint(goalX, goalHeight, goalZ));
            int startHeight;
            if (!map.TryGetSurfaceHeight(start.X, start.Z, out startHeight))
            {
                route = Invalid(RouteStatus.InvalidEndpoint, 0);
                LastFailureDiagnostics = "start-surface-height-unobserved";
                return false;
            }
            start = new GridPoint(start.X, startHeight, start.Z);
            var startPoint = new PlanarPoint(startWorldX, startWorldZ);
            var waypointDistance = Distance(startPoint.X, startPoint.Z, waypointWorldX, waypointWorldZ);
            var goalHeuristicWeight = directGoalKnown
                ? directGoalHeuristicWeight : frontierGoalWeight;
            // The current vehicle cell can itself touch the observed-space
            // boundary. Treating it as a frontier marks exploration complete
            // without gathering any new view, after which nearby frontier
            // exclusion leaves the planner with no route. Require a small but
            // real approach before accepting an information-gathering stop.
            var minimumFrontierTravelMeters = Math.Max(4.0,
                limits.ArrivalRadiusMeters + map.CellSizeMeters);
            var minimumClearance = Math.Max(1, (int)Math.Ceiling(6.0 / map.CellSizeMeters));
            var preferredMapEdgeClearance = Math.Max(4,
                (int)Math.Ceiling(Math.Min(30.0, limits.WheelbaseMeters * 2.0) /
                    map.CellSizeMeters));
            var startClearance = map.ObstacleClearanceCells(start);
            // A long first arc can be rejected even when a short escape from a
            // constrained parking cell is clear. Use tighter motion primitives
            // until the vehicle has room to maneuver, then restore the normal
            // wheelbase-scaled search stride.
            var stepLength = Math.Max(10.0, Math.Min(18.0, limits.WheelbaseMeters));
            var tightInitialStepLength = startClearance < minimumClearance + 3
                ? Math.Max(3.0, Math.Min(6.0, limits.WheelbaseMeters)) : stepLength;
            var maxCurvature = Math.Tan(limits.MaximumSteeringAngleRadians) / limits.WheelbaseMeters;
            var startBin = HeadingToBin(headingRadians);
            var startId = Encode(start.X, start.Z, startBin, 0, map.Width, map.Depth);
            var nodes = new Dictionary<int, Node>();
            var heap = new MinHeap();
            long order = 0;
            var startNode = new Node
            {
                Id = startId, X = start.X, Z = start.Z, HeadingBin = startBin,
                Heading = headingRadians, WorldX = startPoint.X, WorldZ = startPoint.Z,
                Cost = 0, Priority = goalHeuristicWeight * waypointDistance, TravelDistance = 0,
                Parent = null, Order = order++
            };
            nodes.Add(startId, startNode);
            heap.Push(startNode);
            Node bestFrontier = null;
            var bestFrontierScore = double.MaxValue;
            var expanded = 0;
            var examinedFrontiers = 0;
            var rejectedFrontierProgress = 0;
            var rejectedFrontierClearance = 0;
            var bestFrontierClearance = 0;
            var rejectedTerminalReverseEdges = 0;
            var rejectedEdges = new int[14];

            while (heap.Count > 0 && expanded < maximumExpandedNodes)
            {
                var current = heap.Pop();
                Node currentBest;
                if (!nodes.TryGetValue(current.Id, out currentBest) ||
                    current.Cost > currentBest.Cost + 0.000001) continue;
                current = currentBest;
                expanded++;

                var goalDistance = Distance(current.WorldX, current.WorldZ,
                    waypointWorldX, waypointWorldZ);
                // A GPS point can sit closer to a known wall than the vehicle
                // clearance policy allows. Accept a collision-free stop cell
                // inside the waypoint radius instead of requiring the exact
                // GPS cell to be occupiable.
                if (goalDistance <= limits.ArrivalRadiusMeters)
                {
                    route = BuildRoute(current, nodes, expanded, map, frame, stepLength, maxCurvature,
                        out continuousPath);
                    exploration = false;
                    return route.Status == RouteStatus.Found;
                }
                if (directGoalKnown && current.X == goalX && current.Z == goalZ)
                {
                    var goalCellCenter = frame.CellToWorld(goalX, goalZ);
                    if (Distance(goalCellCenter.X, goalCellCenter.Z,
                            waypointWorldX, waypointWorldZ) <= Math.Min(limits.ArrivalRadiusMeters,
                                map.CellSizeMeters * 0.25))
                    {
                        route = BuildRoute(current, nodes, expanded, map, frame, stepLength,
                            maxCurvature, out continuousPath);
                        exploration = false;
                        return route.Status == RouteStatus.Found;
                    }
                }
                // A GPS cell can be visible through a different ray/camera
                // corridor while the car still has no observed route to it.
                // Keep a reachable sensor frontier as a fallback even when the
                // goal itself is known, so a blocked local map advances rather
                // than terminating with NoPath/SearchBudgetExceeded.
                if (IsNearFrontier(map, current))
                {
                    examinedFrontiers++;
                    if (Distance(current.WorldX, current.WorldZ, startPoint.X, startPoint.Z) <
                        minimumFrontierTravelMeters)
                        rejectedFrontierProgress++;
                    else if (IsNearExcludedFrontier(current, excludedFrontiers))
                        rejectedFrontierProgress++;
                    else
                    {
                        int frontierHeight;
                        if (!map.TryGetSurfaceHeight(current.X, current.Z, out frontierHeight)) frontierHeight = 0;
                        var clearance = map.ObstacleClearanceCells(new GridPoint(current.X,
                            frontierHeight, current.Z));
                        bestFrontierClearance = Math.Max(bestFrontierClearance, clearance);
                        if (clearance < minimumClearance + 1) rejectedFrontierClearance++;
                        else
                        {
                            var score = current.Cost + frontierGoalWeight * goalDistance;
                            if (score < bestFrontierScore)
                            {
                                bestFrontier = current;
                                bestFrontierScore = score;
                            }
                        }
                    }
                }

                // The open queue may use the direct-goal heuristic while
                // fallback frontiers are ranked with a stronger exploration
                // bias. Those are different objective scales, so queue
                // priority is not a valid lower bound for the frontier score.
                // Only use the early exit when both objectives are identical.
                if (bestFrontier != null && !directGoalKnown &&
                    current.Priority >= bestFrontierScore) break;

                for (var direction = -1; direction <= 1; direction += 2)
                for (var steering = -1; steering <= 1; steering++)
                {
                    var motionStep = current.Parent == null ? tightInitialStepLength : stepLength;
                    double nextX;
                    double nextZ;
                    double nextHeading;
                    if (!Integrate(current.WorldX, current.WorldZ, current.Heading,
                        direction, steering, motionStep, maxCurvature,
                        out nextX, out nextZ, out nextHeading))
                    { rejectedEdges[0]++; continue; }
                    var nextGoalDistance = Distance(nextX, nextZ, waypointWorldX, waypointWorldZ);
                    if (direction < 0 &&
                        nextGoalDistance <= Math.Max(TerminalForwardApproachMeters,
                            limits.ArrivalRadiusMeters * 4.0))
                    {
                        rejectedTerminalReverseEdges++;
                        continue;
                    }
                    int edgeFailure;
                    double terrainTravelMeters;
                    if (!SegmentIsFree(map, frame, current.WorldX, current.WorldZ,
                        current.Heading, direction, steering, motionStep,
                        maxCurvature, minimumClearance, missingSurfaceHeightCells,
                        out edgeFailure, out terrainTravelMeters))
                    { rejectedEdges[edgeFailure]++; continue; }
                    int cellX;
                    int cellZ;
                    if (!frame.TryWorldToCell(nextX, nextZ, out cellX, out cellZ))
                    { rejectedEdges[6]++; continue; }
                    var headingBin = HeadingToBin(nextHeading);
                    // Gear is part of the search state: two paths can reach the
                    // same cell and heading in opposite gears, and only one may
                    // avoid an expensive cusp at the next edge. Collapsing them
                    // into one state discarded that distinction and produced
                    // avoidable forward/reverse oscillations.
                    var nextId = Encode(cellX, cellZ, headingBin, direction, map.Width, map.Depth);
                    // Score the sampled 3D ground path, not just its planar arc.
                    // This lets a longer but flatter observed route beat an
                    // unnecessary climb-and-descent while retaining all of the
                    // same per-sample slope, occupancy, and clearance checks.
                    var reversePenalty = direction < 0 ? reverseMotionCostMultiplier : 1.0;
                    var steeringPenalty = steering == 0 ? 0.0 : steeringCostPerEdge;
                    var clearanceAtNode = map.ObstacleClearanceCells(
                        new GridPoint(current.X, 0, current.Z));
                    var gearChangePenalty = current.Direction != 0 && current.Direction != direction
                        ? clearanceAtNode < minimumClearance + 5 ? 12.0 : 120.0 : 0.0;
                    var edgeClearance = Math.Min(Math.Min(cellX, cellZ),
                        Math.Min(map.Width - 1 - cellX, map.Depth - 1 - cellZ));
                    var edgeDeficit = directGoalKnown && cellX == goalX && cellZ == goalZ ? 0 :
                        Math.Max(0, preferredMapEdgeClearance - edgeClearance);
                    var edgePenalty = edgeDeficit * edgeDeficit * 2.0;
                    var awayFromGoalMeters = directGoalKnown
                        ? Math.Max(0.0, nextGoalDistance - goalDistance) : 0.0;
                    var awayFromGoalPenalty = awayFromGoalMeters * awayFromGoalCostPerMeter;
                    var nextCost = current.Cost + terrainTravelMeters * reversePenalty + steeringPenalty +
                        gearChangePenalty + edgePenalty + awayFromGoalPenalty;
                    var nextPriority = nextCost + goalHeuristicWeight * nextGoalDistance;
                    Node previous;
                    if (nodes.TryGetValue(nextId, out previous) && previous.Cost <= nextCost + 0.000001)
                        continue;
                    var next = new Node
                    {
                        Id = nextId, X = cellX, Z = cellZ, HeadingBin = headingBin,
                        Heading = nextHeading, WorldX = nextX, WorldZ = nextZ,
                        Cost = nextCost, Priority = nextPriority, Parent = current, Direction = (sbyte)direction,
                        Steering = (sbyte)steering, TravelDistance = motionStep, Order = order++
                    };
                    nodes[nextId] = next;
                    heap.Push(next);
                }
            }

            if (bestFrontier != null)
            {
                var selectedFrontier = bestFrontier;
                int frontierHeight;
                if (!map.TryGetSurfaceHeight(selectedFrontier.X, selectedFrontier.Z, out frontierHeight)) frontierHeight = 0;
                LastSelectedFrontier = new GridPoint(selectedFrontier.X, frontierHeight, selectedFrontier.Z);
                route = BuildRoute(selectedFrontier, nodes, expanded, map, frame, stepLength, maxCurvature,
                    out continuousPath);
                exploration = true;
                return route.Status == RouteStatus.Found;
            }
            route = Invalid(expanded >= maximumExpandedNodes
                ? RouteStatus.SearchBudgetExceeded : RouteStatus.NoPath, expanded);
            LastFailureDiagnostics = "startClearance=" + startClearance + ";minimumClearance=" + minimumClearance +
                ";goalKnown=" + directGoalKnown + ";open=" + heap.Count +
                ";frontierNodes=" + examinedFrontiers + ";frontierProgressRejected=" + rejectedFrontierProgress +
                ";frontierClearanceRejected=" + rejectedFrontierClearance +
                ";bestFrontierClearance=" + bestFrontierClearance +
                ";terminalReverseEdgesRejected=" + rejectedTerminalReverseEdges +
                ";edgeReject(integrate,startMargin,startUnknown,sampleMargin,sampleUnknown,clearance,endpoint,heightUnknown,footprintBlocked)=" +
                rejectedEdges[0] + "," + rejectedEdges[1] + "," + rejectedEdges[2] + "," +
                rejectedEdges[3] + "," + rejectedEdges[4] + "," + rejectedEdges[5] + "," + rejectedEdges[6] + "," +
                rejectedEdges[7] + "," + rejectedEdges[8] +
                ";footprintReject(outside,unobserved,obstacle,heightUnknown,stepHeight)=" +
                rejectedEdges[9] + "," + rejectedEdges[10] + "," + rejectedEdges[11] + "," +
                rejectedEdges[12] + "," + rejectedEdges[13] +
                (string.IsNullOrEmpty(LastStepHeightFailure) ? string.Empty :
                    ";stepHeightDetails=" + LastStepHeightFailure.Replace(' ', '_'));
            return false;
        }

        private bool SegmentIsFree(ObservedLandMap map, PlanarNavigationFrame frame,
            double x, double z, double heading, int direction, int steering,
            double distance, double maximumCurvature, int minimumClearance,
            ICollection<GridPoint> missingSurfaceHeightCells, out int failureReason,
            out double terrainTravelMeters)
        {
            failureReason = 0;
            terrainTravelMeters = 0;
            int startCellX;
            int startCellZ;
            if (!frame.TryWorldToCell(x, z, out startCellX, out startCellZ) ||
                startCellX < 4 || startCellZ < 4 || startCellX >= map.Width - 4 ||
                startCellZ >= map.Depth - 4) { failureReason = 1; return false; }
            int startHeight;
            if (!map.TryGetSurfaceHeight(startCellX, startCellZ, out startHeight)) { failureReason = 2; return false; }
            var startCell = new GridPoint(startCellX, startHeight, startCellZ);
            var startingClearance = map.ObstacleClearanceCells(startCell);
            var startIsRecovery = map.CanRecoverFromCurrentPose(startCell) &&
                (!map.CanOccupy(startCell) || startingClearance < minimumClearance);
            if (!map.CanOccupy(startCell) && !startIsRecovery) { failureReason = 2; return false; }
            var endpointClearance = startingClearance;
            var resolution = Math.Max(0.5, frame.CellSizeMeters * 0.5);
            var samples = Math.Max(1, (int)Math.Ceiling(distance / resolution));
            var sampleDistance = distance / samples;
            var previousHeightMeters = startHeight * map.HeightResolutionMeters;
            for (var index = 1; index <= samples; index++)
            {
                double sampleX;
                double sampleZ;
                double sampleHeading;
                if (!Integrate(x, z, heading, direction, steering,
                    distance * index / samples, maximumCurvature,
                    out sampleX, out sampleZ, out sampleHeading)) { failureReason = 0; return false; }
                int cellX;
                int cellZ;
                if (!frame.TryWorldToCell(sampleX, sampleZ, out cellX, out cellZ))
                { failureReason = 5; return false; }
                if (cellX < 4 || cellZ < 4 || cellX >= map.Width - 4 ||
                    cellZ >= map.Depth - 4)
                { failureReason = 3; return false; }
                int height;
                if (!map.TryGetSurfaceHeight(cellX, cellZ, out height))
                {
                    if (map.IsObserved(cellX, cellZ) && !map.IsObstacle(cellX, cellZ))
                    {
                        var unknownCell = new GridPoint(cellX, 0, cellZ);
                        if (!missingSurfaceHeightCells.Contains(unknownCell))
                            missingSurfaceHeightCells.Add(unknownCell);
                    }
                    failureReason = 7;
                    return false;
                }
                var heightMeters = height * map.HeightResolutionMeters;
                var verticalChange = heightMeters - previousHeightMeters;
                terrainTravelMeters += Math.Sqrt(sampleDistance * sampleDistance +
                    verticalChange * verticalChange);
                previousHeightMeters = heightMeters;
                var cell = new GridPoint(cellX, height, cellZ);
                var canOccupySample = map.CanOccupy(cell);
                var recoverySample = startIsRecovery && map.CanRecoverFromCurrentPose(cell);
                if (!canOccupySample && !recoverySample)
                {
                    var footprintFailure = map.FootprintFailureReason(cell);
                    if (footprintFailure == 4)
                        map.CollectMissingFootprintSurfaceHeights(cell, missingSurfaceHeightCells);
                    else if (footprintFailure == 5 && string.IsNullOrEmpty(LastStepHeightFailure))
                        LastStepHeightFailure = map.FootprintStepHeightSummary(cell);
                    failureReason = footprintFailure >= 1 && footprintFailure <= 5
                        ? 8 + footprintFailure : 8;
                    return false;
                }
                var clearance = map.ObstacleClearanceCells(cell);
                endpointClearance = clearance;
                var recoveryEndpoint = recoverySample && index == samples;
                if (recoveryEndpoint ? clearance < minimumClearance :
                    recoverySample ? clearance < startingClearance : clearance < minimumClearance)
                { failureReason = 5; return false; }
            }
            // A recovery plan must make net progress out of the constrained
            // starting area. Allowing equal-clearance arcs let fresh occupied
            // footprints repeatedly extend the exception along a wall.
            if (startIsRecovery && startingClearance < minimumClearance &&
                endpointClearance <= startingClearance)
            { failureReason = 5; return false; }
            return true;
        }

        private static bool IsNearFrontier(ObservedLandMap map, Node node)
        {
            // Arc endpoints are spaced several cells apart. Requiring an exact
            // frontier-cell endpoint can make the bounded search walk around
            // inside observed space without ever landing on the sensor edge.
            for (var x = Math.Max(0, node.X - 2); x <= Math.Min(map.Width - 1, node.X + 2); x++)
            for (var z = Math.Max(0, node.Z - 2); z <= Math.Min(map.Depth - 1, node.Z + 2); z++)
            {
                int height;
                if (map.TryGetSurfaceHeight(x, z, out height) && map.IsFrontier(new GridPoint(x, height, z)))
                    return true;
            }
            return false;
        }

        private static bool IsNearExcludedFrontier(Node node, ICollection<GridPoint> excluded)
        {
            if (excluded == null || excluded.Count == 0) return false;
            var point = new GridPoint(node.X, 0, node.Z);
            foreach (var previous in excluded)
            {
                var dx = (long)point.X - previous.X;
                var dz = (long)point.Z - previous.Z;
                // A reached frontier remains inside the sensor fan after the
                // vehicle stops. Suppress its nearby cells so replanning must
                // advance to a distinct sensing edge rather than cycle there.
                if (dx * dx + dz * dz <= 16) return true;
            }
            return false;
        }

        private static bool Integrate(double x, double z, double heading, int direction,
            int steering, double distance, double maximumCurvature,
            out double nextX, out double nextZ, out double nextHeading)
        {
            var curvature = steering * maximumCurvature;
            var signedDistance = direction * distance;
            nextHeading = heading + curvature * signedDistance;
            if (Math.Abs(curvature) < 0.0000001)
            {
                nextX = x + Math.Sin(heading) * signedDistance;
                nextZ = z + Math.Cos(heading) * signedDistance;
            }
            else
            {
                nextX = x + (Math.Cos(heading) - Math.Cos(nextHeading)) / curvature;
                nextZ = z + (Math.Sin(nextHeading) - Math.Sin(heading)) / curvature;
            }
            return Finite(nextX) && Finite(nextZ) && Finite(nextHeading);
        }

        private static Route BuildRoute(Node terminal, Dictionary<int, Node> nodes,
            int expanded, ObservedLandMap map, PlanarNavigationFrame frame, double stepLength,
            double maximumCurvature, out IList<PlanarPoint> path)
        {
            path = null;
            var chain = new List<Node>();
            var current = terminal;
            while (current != null)
            {
                chain.Add(current);
                current = current.Parent;
            }
            chain.Reverse();
            var points = new List<PlanarPoint>();
            var routePoints = new List<GridPoint>();
            for (var index = 0; index < chain.Count; index++)
            {
                var node = chain[index];
                int height;
                if (!map.TryGetSurfaceHeight(node.X, node.Z, out height)) height = 0;
                var cell = new GridPoint(node.X, height, node.Z);
                if (routePoints.Count == 0 || routePoints[routePoints.Count - 1] != cell)
                    routePoints.Add(cell);
                if (index == 0) AddDistinct(points, new PlanarPoint(node.WorldX, node.WorldZ));
                else
                {
                    var previous = node.Parent;
                    var direction = node.Direction;
                    var steering = node.Steering;
                    var count = Math.Max(1, (int)Math.Ceiling(node.TravelDistance / 2.0));
                    for (var sample = 1; sample <= count; sample++)
                    {
                        double sampleX; double sampleZ; double sampleHeading;
                        Integrate(previous.WorldX, previous.WorldZ, previous.Heading,
                            direction, steering, node.TravelDistance * sample / count, maximumCurvature,
                            out sampleX, out sampleZ, out sampleHeading);
                        AddDistinct(points, new PlanarPoint(sampleX, sampleZ, direction));
                    }
                }
            }
            path = points.AsReadOnly();
            return new Route(RouteStatus.Found, routePoints, terminal.Cost, expanded);
        }

        private static void AddDistinct(List<PlanarPoint> points, PlanarPoint point)
        {
            if (points.Count == 0 || DistanceSquared(points[points.Count - 1], point) > 0.01)
                points.Add(point);
        }

        private static double DistanceSquared(PlanarPoint left, PlanarPoint right)
        {
            var dx = left.X - right.X;
            var dz = left.Z - right.Z;
            return dx * dx + dz * dz;
        }

        private static int Encode(int x, int z, int headingBin, int direction, int width, int depth)
            => (((x * depth + z) * HeadingBins + headingBin) * 3) + direction + 1;

        private static int HeadingToBin(double heading)
        {
            var angle = heading % (2 * Math.PI);
            if (angle < 0) angle += 2 * Math.PI;
            return ((int)Math.Round(angle * HeadingBins / (2 * Math.PI))) % HeadingBins;
        }

        private static Route Invalid(RouteStatus status, int expanded)
            => new Route(status, new GridPoint[0], 0, expanded);

        private static double Distance(double x1, double z1, double x2, double z2)
        {
            var dx = x1 - x2;
            var dz = z1 - z2;
            return Math.Sqrt(dx * dx + dz * dz);
        }


        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
