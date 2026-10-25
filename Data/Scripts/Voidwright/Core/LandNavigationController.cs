using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum LandNavigationActuationStatus
    {
        Ready,
        GuidanceUnavailable,
        GuidanceStale,
        InvalidGuidance
    }

    public struct LandNavigationActuationIntent
    {
        public readonly LandNavigationActuationStatus Status;
        public readonly double Throttle;
        public readonly double Steering;
        public readonly double DesiredSpeedMetersPerSecond;
        public readonly bool Reverse;
        public readonly bool Brake;
        public readonly bool HoldPosition;

        internal LandNavigationActuationIntent(LandNavigationActuationStatus status,
            double throttle, double steering, double desiredSpeedMetersPerSecond,
            bool reverse, bool brake, bool holdPosition)
        {
            Status = status;
            Throttle = throttle;
            Steering = steering;
            DesiredSpeedMetersPerSecond = desiredSpeedMetersPerSecond;
            Reverse = reverse;
            Brake = brake;
            HoldPosition = holdPosition;
        }
    }

    public static class LandNavigationActuationPolicy
    {
        public static LandNavigationActuationIntent Resolve(LandRouteFollowCommand guidance,
            bool guidanceReady, int guidanceTick, int sensorTick, int currentTick,
            int maximumAgeTicks, bool explorationPlan)
        {
            if (!guidanceReady)
                return Stop(LandNavigationActuationStatus.GuidanceUnavailable);
            if (guidanceTick != sensorTick || currentTick < guidanceTick || maximumAgeTicks < 0 ||
                currentTick - guidanceTick > maximumAgeTicks)
                return Stop(LandNavigationActuationStatus.GuidanceStale);
            if (guidance.Status != LandRouteFollowStatus.Tracking &&
                guidance.Status != LandRouteFollowStatus.Arrived)
                return Stop(LandNavigationActuationStatus.InvalidGuidance);

            var hold = guidance.Status == LandRouteFollowStatus.Arrived && explorationPlan;
            return new LandNavigationActuationIntent(LandNavigationActuationStatus.Ready,
                hold ? 0 : guidance.Throttle,
                hold ? 0 : guidance.Steering,
                hold ? 0 : guidance.DesiredSpeedMetersPerSecond,
                guidance.Reverse, guidance.Brake || hold, hold);
        }

        private static LandNavigationActuationIntent Stop(LandNavigationActuationStatus status)
            => new LandNavigationActuationIntent(status, 0, 0, 0, false, true, false);
    }

    /// <summary>Maps chassis-relative navigation intent into a controller's input frame.</summary>
    public static class LandNavigationControlFramePolicy
    {
        public static bool TryResolveChassisToControllerPolarity(double forwardAlignment,
            out double polarity)
        {
            polarity = 0;
            if (double.IsNaN(forwardAlignment) || double.IsInfinity(forwardAlignment) ||
                Math.Abs(forwardAlignment) < 0.9 || Math.Abs(forwardAlignment) > 1.001)
                return false;
            polarity = forwardAlignment < 0 ? -1 : 1;
            return true;
        }
    }

    public struct PlanarNavigationFrame
    {
        public readonly double OriginX;
        public readonly double OriginZ;
        public readonly double AxisXX;
        public readonly double AxisXZ;
        public readonly double AxisZX;
        public readonly double AxisZZ;
        public readonly double CellSizeMeters;

        public PlanarNavigationFrame(double originX, double originZ,
            double axisXX, double axisXZ, double axisZX, double axisZZ, double cellSizeMeters)
        {
            OriginX = originX;
            OriginZ = originZ;
            AxisXX = axisXX;
            AxisXZ = axisXZ;
            AxisZX = axisZX;
            AxisZZ = axisZZ;
            CellSizeMeters = cellSizeMeters;
        }

        public bool IsValid()
        {
            var xLength = Math.Sqrt(AxisXX * AxisXX + AxisXZ * AxisXZ);
            var zLength = Math.Sqrt(AxisZX * AxisZX + AxisZZ * AxisZZ);
            var dot = AxisXX * AxisZX + AxisXZ * AxisZZ;
            return Finite(OriginX) && Finite(OriginZ) && Finite(CellSizeMeters) && CellSizeMeters > 0 &&
                   Finite(xLength) && Finite(zLength) && Finite(dot) &&
                   Math.Abs(xLength - 1) <= 0.001 && Math.Abs(zLength - 1) <= 0.001 && Math.Abs(dot) <= 0.001;
        }

        public bool TryWorldToCell(double worldX, double worldZ, out int x, out int z)
        {
            double cellX;
            double cellZ;
            if (!TryWorldToCellCoordinates(worldX, worldZ, out cellX, out cellZ) ||
                cellX > int.MaxValue || cellX < int.MinValue ||
                cellZ > int.MaxValue || cellZ < int.MinValue)
            { x = 0; z = 0; return false; }
            x = (int)Math.Round(cellX);
            z = (int)Math.Round(cellZ);
            return true;
        }

        public bool TryWorldToCellCoordinates(double worldX, double worldZ, out double x, out double z)
        {
            x = 0;
            z = 0;
            if (!IsValid() || !Finite(worldX) || !Finite(worldZ)) return false;
            var dx = worldX - OriginX;
            var dz = worldZ - OriginZ;
            x = (dx * AxisXX + dz * AxisXZ) / CellSizeMeters;
            z = (dx * AxisZX + dz * AxisZZ) / CellSizeMeters;
            return Finite(x) && Finite(z);
        }

        public PlanarPoint CellToWorld(int x, int z)
            => new PlanarPoint(OriginX + (AxisXX * x + AxisZX * z) * CellSizeMeters,
                OriginZ + (AxisXZ * x + AxisZZ * z) * CellSizeMeters);

        public PlanarPoint CellCoordinatesToWorld(double x, double z)
            => new PlanarPoint(OriginX + (AxisXX * x + AxisZX * z) * CellSizeMeters,
                OriginZ + (AxisXZ * x + AxisZZ * z) * CellSizeMeters);

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    /// <summary>
    /// Connects a vehicle-specific occupancy map and destination cell to the
    /// continuous land path follower. A new destination always discards the old
    /// plan before planning, so a failed replan cannot keep steering toward stale GPS.
    /// </summary>
    public sealed class LandNavigationController
    {
        private const double ExplorationGoalDistanceWeight = 16.0;
        public const int MaximumNavigationDurationTicks = 45000;
        public const int ObservedMapDimension = 80;
        public const double ObservedMapHalfExtentMeters = 80.0;
        public const double ObservedMapCellSizeMeters = 2.0;
        // Occupancy already expands obstacles by the truck's measured footprint.
        // Keep one further 2 m cell as clearance; larger margins made nearby
        // zone destinations unreachable in this low-speed disposable fixture.
        private const double MinimumObservedObstacleClearanceMeters = 6.0;
        private const double RouteValidationLookaheadMeters = 12.0;
        private readonly RoutePlanner planner = new RoutePlanner();
        private readonly LandKinematicPlanner kinematicPlanner = new LandKinematicPlanner();
        private readonly LandRouteFollower follower = new LandRouteFollower();
        private Route route;
        private IList<PlanarPoint> path;
        private int progressSegment;
        private bool explorationPlan;
        private bool exactWorldEndpoint;
        private double worldEndpointGapMeters;
        private bool kinematicRecoveryPlan;
        private double pathCellSizeMeters;
        private GridPoint? reachedExplorationFrontier;
        private GridPoint? selectedKinematicFrontier;
        private readonly HashSet<GridPoint> reachedFrontiers = new HashSet<GridPoint>();
        private readonly HashSet<GridPoint> rejectedFrontiers = new HashSet<GridPoint>();
        private GridPoint? explorationGoal;
        private string lastPlanningDiagnostics = "not-planned";
        public Route CurrentRoute => route;
        public int ProgressSegment => progressSegment;
        public bool IsExplorationPlan => explorationPlan;
        public string LastPlanningDiagnostics => lastPlanningDiagnostics;
        public string LastStepHeightFailure => kinematicPlanner.LastStepHeightFailure;
        public IList<GridPoint> MissingSurfaceHeightCells => kinematicPlanner.MissingSurfaceHeightCells;
        public string LastRouteValidationReason { get; private set; }

        /// <summary>Discard the current path after measured motion stalls so the caller can rescan and replan.</summary>
        public void InvalidateCurrentRouteForRetry()
        {
            ClearPlan();
            reachedExplorationFrontier = null;
            selectedKinematicFrontier = null;
            explorationGoal = null;
            lastPlanningDiagnostics = "route-invalidated-after-stall";
        }

        public bool TryGetCurrentExplorationTarget(out double worldX, out double worldZ)
        {
            if (!explorationPlan || path == null || path.Count == 0)
            {
                worldX = 0;
                worldZ = 0;
                return false;
            }
            var target = path[path.Count - 1];
            worldX = target.X;
            worldZ = target.Z;
            return true;
        }

        public bool HasValidCurrentRoute(ITraversalModel map)
        {
            if (map == null || route == null || route.Status != RouteStatus.Found ||
                route.Points == null || route.Points.Count == 0)
            { LastRouteValidationReason = "route-missing"; return false; }
            var observedMap = map as ObservedLandMap;
            for (var index = 0; index < route.Points.Count; index++)
            {
                var point = route.Points[index];
                if (!map.CanOccupy(point) ||
                    (observedMap != null && (!HasMapMargin(point, observedMap, 4) ||
                     (!kinematicRecoveryPlan && index > 0 &&
                      observedMap.ObstacleClearanceCells(point) <
                          MinimumObservedObstacleClearanceCellsFor(observedMap)))))
                { LastRouteValidationReason = "route-cell-invalid"; return false; }
            }
            LastRouteValidationReason = "valid";
            return true;
        }

        public bool HasValidCurrentRoute(ITraversalModel map, double worldX, double worldZ,
            double maximumCrossTrackMeters)
        {
            // Keep a route stable while the sensor map learns about distant
            // obstacles. Replanning against the full route on every scan can
            // make a far-away new return replace the path before it becomes
            // relevant, producing oscillating detours. Revalidate a short
            // forward horizon and replan as the vehicle approaches later path
            // sections.
            if (map == null || route == null || route.Status != RouteStatus.Found ||
                route.Points == null || route.Points.Count == 0 || !Finite(worldX) || !Finite(worldZ) ||
                !Finite(maximumCrossTrackMeters) || maximumCrossTrackMeters <= 0 || path == null)
            { LastRouteValidationReason = "input-invalid"; return false; }
            var observedMap = map as ObservedLandMap;
            var recovering = false;
            var currentClearance = int.MaxValue;
            if (observedMap != null)
            {
                var currentRecovery = kinematicRecoveryPlan &&
                    observedMap.CanRecoverFromCurrentPose(worldX, worldZ);
                if (!observedMap.TryGetWorldClearance(worldX, worldZ, out currentClearance,
                    currentRecovery))
                { LastRouteValidationReason = "current-clearance"; return false; }
                recovering = kinematicRecoveryPlan && currentClearance <
                    MinimumObservedObstacleClearanceCellsFor(observedMap);
                var routeClearance = MinimumRouteClearanceCells(observedMap,
                    worldX, worldZ, RouteValidationLookaheadMeters);
                maximumCrossTrackMeters = LandRouteTrackingPolicy.MaximumCrossTrackMeters(
                    maximumCrossTrackMeters, routeClearance,
                    MinimumObservedObstacleClearanceCellsFor(observedMap),
                    observedMap.CellSizeMeters);
            }
            var nearestSquared = double.MaxValue;
            var nearestSegment = -1;
            var nearestT = 0.0;
            for (var index = 0; index < path.Count - 1; index++)
            {
                var a = path[index];
                var b = path[index + 1];
                var dx = b.X - a.X;
                var dz = b.Z - a.Z;
                var lengthSquared = dx * dx + dz * dz;
                if (lengthSquared < 0.000001) continue;
                var t = Math.Max(0, Math.Min(1,
                    ((worldX - a.X) * dx + (worldZ - a.Z) * dz) / lengthSquared));
                var offsetX = worldX - (a.X + t * dx);
                var offsetZ = worldZ - (a.Z + t * dz);
                var distanceSquared = offsetX * offsetX + offsetZ * offsetZ;
                if (distanceSquared < nearestSquared)
                {
                    nearestSquared = distanceSquared;
                    nearestSegment = index;
                    nearestT = t;
                }
            }
            if (nearestSquared > maximumCrossTrackMeters * maximumCrossTrackMeters || nearestSegment < 0)
            { LastRouteValidationReason = "cross-track"; return false; }
            if (observedMap == null) { LastRouteValidationReason = "valid-non-observed"; return true; }

            var remainingValidationDistance = RouteValidationLookaheadMeters;
            var sampleSpacing = Math.Max(0.5, observedMap.CellSizeMeters * 0.5);
            for (var index = nearestSegment; index < path.Count - 1 && remainingValidationDistance > 0;
                index++)
            {
                var a = path[index];
                var b = path[index + 1];
                var dx = b.X - a.X;
                var dz = b.Z - a.Z;
                var segmentLength = Math.Sqrt(dx * dx + dz * dz);
                if (segmentLength < 0.000001) continue;
                var startT = index == nearestSegment ? nearestT : 0.0;
                var available = segmentLength * (1.0 - startT);
                var checkedDistance = Math.Min(available, remainingValidationDistance);
                var samples = Math.Max(1, (int)Math.Ceiling(checkedDistance / sampleSpacing));
                for (var sample = 0; sample <= samples; sample++)
                {
                    var distance = checkedDistance * sample / samples;
                    var t = startT + distance / segmentLength;
                    var sampleX = a.X + dx * t;
                    var sampleZ = a.Z + dz * t;
                    // The current pose was checked above, with the narrowly
                    // scoped recovery allowance when needed. Requiring that
                    // same initial point to pass ordinary footprint clearance
                    // can deadlock a valid escape route before its first step.
                    var isInitialRecoverySample = recovering && index == nearestSegment && sample == 0 &&
                        DistanceSquared(new PlanarPoint(sampleX, sampleZ),
                            new PlanarPoint(worldX, worldZ)) <= sampleSpacing * sampleSpacing;
                    if (isInitialRecoverySample) continue;
                    var pathRecovery = recovering && observedMap.CanRecoverFromCurrentPose(sampleX, sampleZ);
                    int pathClearance;
                    if (!observedMap.TryGetWorldClearance(sampleX, sampleZ, out pathClearance,
                            pathRecovery) ||
                        (recovering
                            ? pathRecovery
                                ? pathClearance < currentClearance
                                : pathClearance < MinimumObservedObstacleClearanceCellsFor(observedMap)
                            : pathClearance < MinimumObservedObstacleClearanceCellsFor(observedMap)))
                    {
                        LastRouteValidationReason = "path-clearance;sample=" + sampleX.ToString("0.0") + "," +
                            sampleZ.ToString("0.0") + ";cells=" + pathClearance + ";recovery=" +
                            pathRecovery + ";current=" + currentClearance;
                        return false;
                    }
                }
                remainingValidationDistance -= checkedDistance;
            }
            LastRouteValidationReason = "valid";
            return true;
        }

        public Route PlanDestination(ITraversalModel map, GridPoint start, GridPoint destination,
            double worldOriginX, double worldOriginZ, double cellSizeMeters, int maximumExpandedNodes)
            => PlanDestination(map, start, destination,
                new PlanarNavigationFrame(worldOriginX, worldOriginZ, 1, 0, 0, 1, cellSizeMeters),
                maximumExpandedNodes);

        public Route PlanGpsDestination(ITraversalModel map, GridPoint start, string gps,
            PlanarNavigationFrame frame, int maximumExpandedNodes)
        {
            NavigationGoalGps goal;
            if (!NavigationGoalGpsParser.TryParse(gps, out goal))
            {
                ClearPlan();
                route = InvalidRoute();
                return route;
            }
            return PlanWorldDestination(map, start, goal.X, goal.Z, frame, maximumExpandedNodes);
        }

        public Route PlanWorldDestination(ITraversalModel map, GridPoint start,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            int maximumExpandedNodes)
            => PlanWorldDestinationCore(map, start, waypointWorldX, waypointWorldZ,
                frame, maximumExpandedNodes, 0, null, null);

        public Route PlanWorldDestinationKinematic(ITraversalModel map, GridPoint start,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            int maximumExpandedNodes, double headingRadians, LandRouteFollowLimits limits)
            => PlanWorldDestinationCore(map, start, waypointWorldX, waypointWorldZ,
                frame, maximumExpandedNodes, headingRadians, limits, null);

        public Route PlanWorldDestinationKinematicFromPose(ITraversalModel map, GridPoint start,
            double startWorldX, double startWorldZ, double waypointWorldX, double waypointWorldZ,
            PlanarNavigationFrame frame, int maximumExpandedNodes, double headingRadians,
            LandRouteFollowLimits limits)
            => PlanWorldDestinationCore(map, start, waypointWorldX, waypointWorldZ,
                frame, maximumExpandedNodes, headingRadians, limits,
                new PlanarPoint(startWorldX, startWorldZ));

        private Route PlanWorldDestinationCore(ITraversalModel map, GridPoint start,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            int maximumExpandedNodes, double headingRadians, LandRouteFollowLimits kinematicLimits,
            PlanarPoint? startWorldPose)
        {
            ClearPlan();
            selectedKinematicFrontier = null;
            int x;
            int z;
            if (!frame.TryWorldToCell(waypointWorldX, waypointWorldZ, out x, out z))
            {
                route = InvalidRoute();
                return route;
            }
            var requestedGoal = new GridPoint(x, 0, z);
            if (!explorationGoal.HasValue || explorationGoal.Value.X != requestedGoal.X ||
                explorationGoal.Value.Z != requestedGoal.Z)
            {
                reachedFrontiers.Clear();
                rejectedFrontiers.Clear();
                reachedExplorationFrontier = null;
                explorationGoal = requestedGoal;
            }
            var height = 0;
            var heightField = map as IHeightFieldTraversalModel;
            if (heightField != null && !heightField.TryGetSurfaceHeight(x, z, out height))
            {
                height = 0;
            }
            var goal = new GridPoint(x, height, z);
            var startHeight = 0;
            if (heightField != null && !heightField.TryGetSurfaceHeight(start.X, start.Z, out startHeight))
            {
                route = InvalidRoute();
                lastPlanningDiagnostics = "start-surface-height-unobserved";
                return route;
            }
            start = new GridPoint(start.X, startHeight, start.Z);
            var direct = planner.FindRoute(map, start, goal, maximumExpandedNodes);
            var observedMap = map as ObservedLandMap;
            if (direct.Status == RouteStatus.Found &&
                (observedMap == null || HasObservedRouteClearance(direct, observedMap)) &&
                (kinematicLimits == null || CanFollowRouteCurvature(direct, frame,
                    observedMap, headingRadians, kinematicLimits)))
            {
                lastPlanningDiagnostics = "direct=found";
                reachedExplorationFrontier = null;
                return SetRoute(direct, frame, false, map,
                    new PlanarPoint(waypointWorldX, waypointWorldZ), kinematicLimits);
            }

            if (kinematicLimits != null && observedMap != null)
            {
                Route kinematicRoute;
                IList<PlanarPoint> continuousPath;
                bool exploration;
                var excludedKinematicFrontiers = new HashSet<GridPoint>(reachedFrontiers);
                excludedKinematicFrontiers.UnionWith(rejectedFrontiers);
                var startPose = startWorldPose ?? frame.CellToWorld(start.X, start.Z);
                if (kinematicPlanner.TryPlanFromPose(observedMap, start, startPose.X, startPose.Z, headingRadians,
                    waypointWorldX, waypointWorldZ, frame, kinematicLimits,
                    maximumExpandedNodes, out kinematicRoute, out continuousPath, out exploration,
                    excludedKinematicFrontiers))
                {
                    route = kinematicRoute;
                    path = continuousPath;
                    explorationPlan = exploration;
                    selectedKinematicFrontier = exploration
                        ? kinematicPlanner.LastSelectedFrontier : (GridPoint?)null;
                    exactWorldEndpoint = !exploration && continuousPath != null && continuousPath.Count > 0 &&
                        DistanceSquared(continuousPath[continuousPath.Count - 1],
                            new PlanarPoint(waypointWorldX, waypointWorldZ)) <= 0.0001;
                    worldEndpointGapMeters = !exploration && continuousPath != null && continuousPath.Count > 0
                        ? Math.Sqrt(DistanceSquared(continuousPath[continuousPath.Count - 1],
                            new PlanarPoint(waypointWorldX, waypointWorldZ))) : 0;
                    kinematicRecoveryPlan = observedMap.CanRecoverFromCurrentPose(start) &&
                        (!observedMap.CanOccupy(start) || observedMap.ObstacleClearanceCells(start) <
                            MinimumObservedObstacleClearanceCellsFor(observedMap));
                    pathCellSizeMeters = frame.CellSizeMeters;
                    progressSegment = 0;
                    reachedExplorationFrontier = null;
                    lastPlanningDiagnostics = "kinematic=found;expanded=" + route.ExpandedNodes +
                        ";exploration=" + exploration;
                    return route;
                }
                lastPlanningDiagnostics = "kinematic=" + kinematicRoute.Status.ToString().ToLowerInvariant() +
                    ";expanded=" + kinematicRoute.ExpandedNodes + ";" +
                    kinematicPlanner.LastFailureDiagnostics;
                route = kinematicRoute;
                return route;
            }

            if (observedMap == null || !frame.IsValid())
            {
                lastPlanningDiagnostics = "direct=" + direct.Status.ToString().ToLowerInvariant() + ";exploration=unavailable";
                route = direct;
                return route;
            }

            Route bestRoute = null;
            var bestGoalDistance = double.MaxValue;
            var bestScore = double.MaxValue;
            var frontiers = 0;
            var rejectedNear = 0;
            var rejectedClearance = 0;
            var rejectedMargin = 0;
            var rejectedRoute = 0;
            var rejectedUnfound = 0;
            var rejectedRouteClearance = 0;
            var rejectedKinematic = 0;
            var reachable = 0;
            foreach (var frontier in observedMap.GetFrontierCells())
            {
                frontiers++;
                if (reachedFrontiers.Contains(frontier) || rejectedFrontiers.Contains(frontier) ||
                    (reachedExplorationFrontier.HasValue && frontier == reachedExplorationFrontier.Value)) continue;
                // Avoid repeatedly selecting a frontier already under the vehicle.
                // Re-scan there and advance to the next reachable exploration edge.
                // Keep at least one full map cell of travel before a frontier;
                // closer targets can be reported Arrived without adding a new scan edge.
                if (CellDistanceSquared(frontier, start) <= 1) { rejectedNear++; continue; }
                // Leave room to turn before approaching a known obstacle. The
                // occupancy footprint protects the chassis; this extra buffer
                // protects the follower's finite-radius steering arc.
                if (observedMap.ObstacleClearanceCells(frontier) <
                    MinimumObservedObstacleClearanceCellsFor(observedMap)) { rejectedClearance++; continue; }
                if (!HasMapMargin(frontier, observedMap, 4)) { rejectedMargin++; continue; }
                var candidateRoute = planner.FindRoute(observedMap, start, frontier, maximumExpandedNodes);
                if (candidateRoute.Status != RouteStatus.Found) { rejectedRoute++; rejectedUnfound++; continue; }
                if (!HasObservedRouteClearance(candidateRoute, observedMap))
                { rejectedRoute++; rejectedRouteClearance++; continue; }
                if (kinematicLimits != null && !CanFollowRouteCurvature(candidateRoute,
                    frame, observedMap, headingRadians, kinematicLimits)) { rejectedKinematic++; continue; }
                reachable++;
                var goalDx = (double)frontier.X - goal.X;
                var goalDz = (double)frontier.Z - goal.Z;
                var goalDistance = Math.Sqrt(goalDx * goalDx + goalDz * goalDz);
                // Favor frontiers that move the exploration boundary toward the
                // requested GPS point. Equal route/goal weights let nearby but
                // goal-averse frontiers keep winning and can create long loops.
                var score = candidateRoute.Cost + ExplorationGoalDistanceWeight * goalDistance;
                if (score > bestScore + 0.000001 ||
                    (Math.Abs(score - bestScore) <= 0.000001 && goalDistance >= bestGoalDistance)) continue;
                bestRoute = candidateRoute;
                bestScore = score;
                bestGoalDistance = goalDistance;
            }
            lastPlanningDiagnostics = "direct=" + direct.Status.ToString().ToLowerInvariant() +
                ";frontiers=" + frontiers + ";near=" + rejectedNear + ";clearance=" + rejectedClearance +
                ";margin=" + rejectedMargin + ";route=" + rejectedRoute +
                "(unfound=" + rejectedUnfound + ",clearance=" + rejectedRouteClearance + ")" +
                ";kinematic=" + rejectedKinematic + ";reachable=" + reachable;
            if (bestRoute != null) return SetRoute(bestRoute, frame, true, map, null, kinematicLimits);
            route = direct;
            return route;
        }

        private static bool CanFollowRouteCurvature(Route candidate, PlanarNavigationFrame frame,
            ObservedLandMap map, double headingRadians, LandRouteFollowLimits limits)
        {
            if (candidate == null || candidate.Status != RouteStatus.Found ||
                candidate.Points == null || candidate.Points.Count < 2 || limits == null ||
                !limits.IsValid() || !Finite(headingRadians)) return false;

            var raw = BuildSafeReducedPath(candidate.Points, frame, map);
            List<PlanarPoint> points;
            if (!TrySmoothKinematicPath(raw, frame, map, limits, out points) || points.Count < 2)
                return false;
            var maximumCurvature = Math.Tan(limits.MaximumSteeringAngleRadians) /
                limits.WheelbaseMeters;
            if (!Finite(maximumCurvature) || maximumCurvature <= 0) return false;

            var totalLength = PathLength(points);
            if (!Finite(totalLength) || totalLength < 0.001) return false;

            // Check the pure-pursuit curvature along the whole candidate route,
            // not only at its first point. A route can begin straight and then
            // demand an impossible corner farther ahead.
            var sampleStep = Math.Max(2.0, frame.CellSizeMeters * 2.0);
            for (var distance = 0.0; distance <= totalLength; distance += sampleStep)
            {
                var position = PointAtDistance(points, distance);
                var target = PointAtDistance(points, distance + limits.MinimumLookaheadMeters);
                var travelHeading = headingRadians;
                if (distance <= sampleStep * 0.5)
                {
                    var initialDx = target.X - position.X;
                    var initialDz = target.Z - position.Z;
                    var initialForward = initialDx * Math.Sin(headingRadians) +
                        initialDz * Math.Cos(headingRadians);
                    if (initialForward < -0.25) travelHeading += Math.PI;
                }
                if (distance > sampleStep * 0.5)
                {
                    var before = PointAtDistance(points, Math.Max(0, distance - sampleStep));
                    var after = PointAtDistance(points, Math.Min(totalLength, distance + sampleStep));
                    var tangentX = after.X - before.X;
                    var tangentZ = after.Z - before.Z;
                    if (tangentX * tangentX + tangentZ * tangentZ < 0.000001) return false;
                    travelHeading = Math.Atan2(tangentX, tangentZ);
                }
                var deltaX = target.X - position.X;
                var deltaZ = target.Z - position.Z;
                var localRight = deltaX * Math.Cos(travelHeading) - deltaZ * Math.Sin(travelHeading);
                var localForward = deltaX * Math.Sin(travelHeading) + deltaZ * Math.Cos(travelHeading);
                var chordSquared = localRight * localRight + localForward * localForward;
                if (!Finite(chordSquared) || chordSquared < 0.000001) return false;
                var requiredCurvature = Math.Abs(2 * localRight / chordSquared);
                if (!Finite(requiredCurvature) || requiredCurvature > maximumCurvature * 1.05)
                    return false;
            }
            return true;
        }

        private static bool TrySmoothKinematicPath(IList<PlanarPoint> raw,
            PlanarNavigationFrame frame, ObservedLandMap map, LandRouteFollowLimits limits,
            out List<PlanarPoint> smooth)
        {
            smooth = new List<PlanarPoint>();
            if (raw == null || raw.Count < 2 || limits == null || !limits.IsValid()) return false;
            var radius = limits.WheelbaseMeters / Math.Tan(limits.MaximumSteeringAngleRadians);
            if (!Finite(radius) || radius <= 0) return false;
            smooth.Add(raw[0]);
            var priorTangent = 0.0;
            for (var index = 1; index < raw.Count - 1; index++)
            {
                var previous = raw[index - 1];
                var corner = raw[index];
                var next = raw[index + 1];
                var inX = corner.X - previous.X;
                var inZ = corner.Z - previous.Z;
                var outX = next.X - corner.X;
                var outZ = next.Z - corner.Z;
                var inLength = Math.Sqrt(inX * inX + inZ * inZ);
                var outLength = Math.Sqrt(outX * outX + outZ * outZ);
                if (inLength < 0.001 || outLength < 0.001) return false;
                inX /= inLength; inZ /= inLength;
                outX /= outLength; outZ /= outLength;
                var turn = Math.Acos(Math.Max(-1, Math.Min(1, inX * outX + inZ * outZ)));
                if (turn < 0.02) continue;
                if (turn > Math.PI - 0.05) return false;
                var tangent = radius * Math.Tan(turn * 0.5);
                if (tangent >= inLength - priorTangent || tangent >= outLength) return false;
                var entry = new PlanarPoint(corner.X - inX * tangent, corner.Z - inZ * tangent);
                var exit = new PlanarPoint(corner.X + outX * tangent, corner.Z + outZ * tangent);
                AddDistinctPathPoint(smooth, entry);
                var turnSign = (inX * outZ - inZ * outX) < 0 ? -1.0 : 1.0;
                var center = new PlanarPoint(entry.X - turnSign * inZ * radius,
                    entry.Z + turnSign * inX * radius);
                var startAngle = Math.Atan2(entry.Z - center.Z, entry.X - center.X);
                var endAngle = Math.Atan2(exit.Z - center.Z, exit.X - center.X);
                var sweep = endAngle - startAngle;
                if (turnSign > 0) while (sweep < 0) sweep += 2 * Math.PI;
                else while (sweep > 0) sweep -= 2 * Math.PI;
                var samples = Math.Max(2, (int)Math.Ceiling(Math.Abs(sweep) * radius /
                    Math.Max(0.5, frame.CellSizeMeters * 0.5)));
                for (var step = 1; step <= samples; step++)
                {
                    var angle = startAngle + sweep * step / samples;
                    AddDistinctPathPoint(smooth, new PlanarPoint(center.X + radius * Math.Cos(angle),
                        center.Z + radius * Math.Sin(angle)));
                }
                priorTangent = tangent;
            }
            AddDistinctPathPoint(smooth, raw[raw.Count - 1]);
            if (map == null) return true;
            for (var index = 0; index < smooth.Count; index++)
            {
                int x; int z;
                if (!frame.TryWorldToCell(smooth[index].X, smooth[index].Z, out x, out z)) return false;
                int height = 0;
                var heightField = map as IHeightFieldTraversalModel;
                if (heightField != null && !heightField.TryGetSurfaceHeight(x, z, out height)) return false;
                var cell = new GridPoint(x, height, z);
                if (!map.CanOccupy(cell) || (index > 0 &&
                    map.ObstacleClearanceCells(cell) < MinimumObservedObstacleClearanceCellsFor(map))) return false;
            }
            return true;
        }

        private static void AddDistinctPathPoint(List<PlanarPoint> path, PlanarPoint point)
        {
            if (path.Count == 0 || DistanceSquared(path[path.Count - 1], point) > 0.01)
                path.Add(point);
        }

        private static double DistanceSquared(PlanarPoint left, PlanarPoint right)
        {
            var dx = left.X - right.X;
            var dz = left.Z - right.Z;
            return dx * dx + dz * dz;
        }

        private static double PathLength(IList<PlanarPoint> points)
        {
            var total = 0.0;
            for (var index = 1; index < points.Count; index++)
            {
                var dx = points[index].X - points[index - 1].X;
                var dz = points[index].Z - points[index - 1].Z;
                total += Math.Sqrt(dx * dx + dz * dz);
            }
            return total;
        }

        private static PlanarPoint PointAtDistance(IList<PlanarPoint> points, double distance)
        {
            var remaining = distance;
            for (var index = 1; index < points.Count; index++)
            {
                var start = points[index - 1];
                var end = points[index];
                var dx = end.X - start.X;
                var dz = end.Z - start.Z;
                var length = Math.Sqrt(dx * dx + dz * dz);
                if (length <= 0.000001) continue;
                if (remaining <= length)
                    return new PlanarPoint(start.X + dx * remaining / length,
                        start.Z + dz * remaining / length);
                remaining -= length;
            }
            return points[points.Count - 1];
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

        private static int MinimumObservedObstacleClearanceCellsFor(ObservedLandMap map)
            => Math.Max(1, (int)Math.Ceiling(MinimumObservedObstacleClearanceMeters /
                map.CellSizeMeters));

        public Route PlanDestination(ITraversalModel map, GridPoint start, GridPoint destination,
            PlanarNavigationFrame frame, int maximumExpandedNodes)
        {
            reachedExplorationFrontier = null;
            reachedFrontiers.Clear();
            rejectedFrontiers.Clear();
            explorationGoal = null;
            ClearPlan();
            if (!frame.IsValid())
            {
                route = InvalidRoute();
                return route;
            }

            route = planner.FindRoute(map, start, destination, maximumExpandedNodes);
            if (route.Status != RouteStatus.Found) return route;
            return SetRoute(route, frame, false, map);
        }

        private Route SetRoute(Route newRoute, PlanarNavigationFrame frame, bool exploration,
            ITraversalModel map)
            => SetRoute(newRoute, frame, exploration, map, null, null);

        private Route SetRoute(Route newRoute, PlanarNavigationFrame frame, bool exploration,
            ITraversalModel map, PlanarPoint? exactWorldEndpoint,
            LandRouteFollowLimits kinematicLimits = null)
        {
            route = newRoute;
            explorationPlan = exploration;
            pathCellSizeMeters = frame.CellSizeMeters;
            var worldPath = BuildSafeReducedPath(route.Points, frame, map);
            if (kinematicLimits != null)
            {
                List<PlanarPoint> smooth;
                if (!TrySmoothKinematicPath(worldPath, frame, map as ObservedLandMap,
                    kinematicLimits, out smooth))
                {
                    ClearPlan();
                    route = InvalidRoute();
                    return route;
                }
                worldPath = smooth;
            }
            var applyExactEndpoint = exactWorldEndpoint.HasValue && worldPath.Count > 0;
            var observedMap = map as ObservedLandMap;
            if (applyExactEndpoint && observedMap != null && worldPath.Count > 0)
                applyExactEndpoint = HasObservedSegmentClearance(worldPath[worldPath.Count - 1],
                    exactWorldEndpoint.Value, observedMap);
            if (applyExactEndpoint)
                worldPath[worldPath.Count - 1] = exactWorldEndpoint.Value;
            this.exactWorldEndpoint = applyExactEndpoint;
            worldEndpointGapMeters = exactWorldEndpoint.HasValue && worldPath.Count > 0
                ? Math.Sqrt(DistanceSquared(worldPath[worldPath.Count - 1], exactWorldEndpoint.Value)) : 0;
            path = worldPath.AsReadOnly();
            return route;
        }

        private static bool HasObservedSegmentClearance(PlanarPoint start, PlanarPoint end,
            ObservedLandMap map)
        {
            var dx = end.X - start.X;
            var dz = end.Z - start.Z;
            var length = Math.Sqrt(dx * dx + dz * dz);
            var spacing = Math.Max(0.5, map.CellSizeMeters * 0.5);
            var samples = Math.Max(1, (int)Math.Ceiling(length / spacing));
            var minimumClearanceCells = Math.Max(1,
                (int)Math.Ceiling(MinimumObservedObstacleClearanceMeters / map.CellSizeMeters));
            for (var sample = 0; sample <= samples; sample++)
            {
                var fraction = (double)sample / samples;
                int clearance;
                if (!map.TryGetWorldClearance(start.X + dx * fraction,
                        start.Z + dz * fraction, out clearance) ||
                    clearance < minimumClearanceCells)
                    return false;
            }
            return true;
        }

        private static List<PlanarPoint> BuildSafeReducedPath(IReadOnlyList<GridPoint> points,
            PlanarNavigationFrame frame, ITraversalModel map)
        {
            var reduced = new List<PlanarPoint>();
            if (points == null || points.Count == 0) return reduced;
            var anchor = 0;
            reduced.Add(frame.CellToWorld(points[anchor].X, points[anchor].Z));
            while (anchor < points.Count - 1)
            {
                var next = anchor + 1;
                for (var candidate = points.Count - 1; candidate > anchor + 1; candidate--)
                {
                    if (!SegmentIsOccupable(points[anchor], points[candidate], map)) continue;
                    next = candidate;
                    break;
                }
                anchor = next;
                reduced.Add(frame.CellToWorld(points[anchor].X, points[anchor].Z));
            }
            return reduced;
        }

        private static bool SegmentIsOccupable(GridPoint start, GridPoint end, ITraversalModel map)
        {
            if (map == null) return false;
            var dx = end.X - start.X;
            var dz = end.Z - start.Z;
            var steps = Math.Max(1, (int)Math.Ceiling(Math.Sqrt(dx * dx + dz * dz) * 4));
            for (var step = 1; step < steps; step++)
            {
                var t = (double)step / steps;
                var x = (int)Math.Round(start.X + dx * t);
                var z = (int)Math.Round(start.Z + dz * t);
                var height = (int)Math.Round(start.Y + (end.Y - start.Y) * t);
                var point = new GridPoint(x, height, z);
                var observedMap = map as ObservedLandMap;
                if (!map.CanOccupy(point) ||
                    (observedMap != null && (!HasMapMargin(point, observedMap, 4) ||
                     observedMap.ObstacleClearanceCells(point) <
                         MinimumObservedObstacleClearanceCellsFor(observedMap)))) return false;
            }
            return true;
        }

        private static bool HasObservedRouteClearance(Route candidate, ObservedLandMap map)
        {
            if (candidate == null || candidate.Status != RouteStatus.Found ||
                candidate.Points == null || candidate.Points.Count == 0 || map == null) return false;
            // The first cell is the vehicle's measured current pose and may
            // already be close to an obstacle. Every cell entered after it
            // needs extra room for the route follower's finite-radius turn.
            for (var index = 1; index < candidate.Points.Count; index++)
            {
                var point = candidate.Points[index];
                if (!HasMapMargin(point, map, 4) ||
                    !map.CanOccupy(point) ||
                    map.ObstacleClearanceCells(point) < MinimumObservedObstacleClearanceCellsFor(map))
                    return false;
            }
            return true;
        }

        private static bool HasMapMargin(GridPoint point, ObservedLandMap map, int margin)
        {
            if (map == null || margin < 0) return false;
            // Keep the requested physical buffer on the runtime map, but allow
            // compact synthetic maps to retain a usable interior for tests and
            // bounded local maps. The 80x80 runtime map still uses four cells.
            var effectiveMargin = Math.Min(margin, Math.Max(1,
                Math.Min(map.Width, map.Depth) / 8));
            return point.X >= effectiveMargin && point.Z >= effectiveMargin &&
                   point.X < map.Width - effectiveMargin &&
                   point.Z < map.Depth - effectiveMargin;
        }

        private void ClearPlan()
        {
            route = null;
            path = null;
            progressSegment = 0;
            explorationPlan = false;
            exactWorldEndpoint = false;
            worldEndpointGapMeters = 0;
            kinematicRecoveryPlan = false;
            pathCellSizeMeters = 0;
        }

        private static Route InvalidRoute()
            => new Route(RouteStatus.InvalidEndpoint, new GridPoint[0], 0, 0);

        private static long CellDistanceSquared(GridPoint left, GridPoint right)
        {
            var dx = (long)left.X - right.X;
            var dz = (long)left.Z - right.Z;
            return dx * dx + dz * dz;
        }

        public LandRouteFollowCommand Update(double worldX, double worldZ, double headingRadians,
            double forwardSpeedMetersPerSecond, LandRouteFollowLimits limits, bool wasReversing = false,
            bool allowReverse = true, bool wasBraking = false,
            ObservedLandMap observedMap = null)
        {
            if (route == null || route.Status != RouteStatus.Found || path == null)
                return new LandRouteFollowCommand(LandRouteFollowStatus.InvalidRoute,
                    progressSegment, 0, 0, wasReversing, true, 0, 0, 0);

            // Frontier centers are sensing locations, not parking targets.
            // Use a shorter stop radius than final GPS arrival so near frontiers
            // still advance the observed map before the next scan.
            var explorationArrivalRadius = Math.Max(limits.ArrivalRadiusMeters,
                Math.Max(1.0, pathCellSizeMeters * 2.0));
            var directArrivalRadius = exactWorldEndpoint
                ? limits.ArrivalRadiusMeters
                : Math.Max(0.1, limits.ArrivalRadiusMeters - worldEndpointGapMeters);
            var effectiveLimits = limits.WithArrivalRadius(
                explorationPlan ? explorationArrivalRadius : directArrivalRadius);
            if (observedMap != null)
            {
                var minimumRouteClearance = MinimumRouteClearanceCells(observedMap,
                    worldX, worldZ, 18.0);
                var requiredClearance = Math.Max(1,
                    (int)Math.Ceiling(MinimumObservedObstacleClearanceMeters / observedMap.CellSizeMeters));
                effectiveLimits = LandRouteClearanceLookaheadPolicy.Apply(effectiveLimits,
                    minimumRouteClearance, requiredClearance);
            }
            var command = follower.Update(path, progressSegment, worldX, worldZ, headingRadians,
                forwardSpeedMetersPerSecond, effectiveLimits, wasReversing, allowReverse,
                wasBraking);
            progressSegment = command.SegmentIndex;
            if (explorationPlan && command.Status == LandRouteFollowStatus.Arrived &&
                route.Points.Count > 0)
            {
                reachedExplorationFrontier = route.Points[route.Points.Count - 1];
                reachedFrontiers.Add(selectedKinematicFrontier ?? reachedExplorationFrontier.Value);
            }
            return command;
        }

        private int MinimumRouteClearanceCells(ObservedLandMap map, double worldX,
            double worldZ, double distanceLimitMeters)
        {
            if (map == null || path == null || path.Count < 2 || !Finite(worldX) ||
                !Finite(worldZ) || !Finite(distanceLimitMeters) || distanceLimitMeters <= 0)
                return 0;

            var firstSegment = Math.Max(0, Math.Min(progressSegment, path.Count - 2));
            var nearestSegment = firstSegment;
            var nearestPoint = path[firstSegment];
            var nearestSquared = double.MaxValue;
            for (var index = firstSegment; index < path.Count - 1; index++)
            {
                var a = path[index];
                var b = path[index + 1];
                var dx = b.X - a.X;
                var dz = b.Z - a.Z;
                var lengthSquared = dx * dx + dz * dz;
                if (lengthSquared < 0.000001) continue;
                var fraction = Math.Max(0, Math.Min(1,
                    ((worldX - a.X) * dx + (worldZ - a.Z) * dz) / lengthSquared));
                var projectedX = a.X + fraction * dx;
                var projectedZ = a.Z + fraction * dz;
                var offsetX = worldX - projectedX;
                var offsetZ = worldZ - projectedZ;
                var distanceSquared = offsetX * offsetX + offsetZ * offsetZ;
                if (distanceSquared >= nearestSquared) continue;
                nearestSquared = distanceSquared;
                nearestSegment = index;
                nearestPoint = new PlanarPoint(projectedX, projectedZ);
            }
            var clearanceMinimum = int.MaxValue;
            var travelled = 0.0;
            var spacing = Math.Max(0.5, map.CellSizeMeters * 0.5);
            for (var index = nearestSegment; index < path.Count - 1 && travelled < distanceLimitMeters;
                index++)
            {
                var start = index == nearestSegment ? nearestPoint : path[index];
                var end = path[index + 1];
                var dx = end.X - start.X;
                var dz = end.Z - start.Z;
                var length = Math.Sqrt(dx * dx + dz * dz);
                if (length < 0.000001) continue;
                var checkedDistance = Math.Min(length, distanceLimitMeters - travelled);
                var samples = Math.Max(1, (int)Math.Ceiling(checkedDistance / spacing));
                for (var sample = 0; sample <= samples; sample++)
                {
                    var fraction = checkedDistance * sample / samples / length;
                    var sampleX = start.X + dx * fraction;
                    var sampleZ = start.Z + dz * fraction;
                    int clearance;
                    var allowRecovery = kinematicRecoveryPlan &&
                        map.CanRecoverFromCurrentPose(sampleX, sampleZ);
                    if (!map.TryGetWorldClearance(sampleX, sampleZ, out clearance, allowRecovery))
                        return 0;
                    clearanceMinimum = Math.Min(clearanceMinimum, clearance);
                }
                travelled += checkedDistance;
            }
            return clearanceMinimum == int.MaxValue ? 0 : clearanceMinimum;
        }

        public void Invalidate()
        {
            reachedExplorationFrontier = null;
            selectedKinematicFrontier = null;
            reachedFrontiers.Clear();
            rejectedFrontiers.Clear();
            explorationGoal = null;
            ClearPlan();
        }

        public bool RejectCurrentExplorationFrontier()
        {
            if (!explorationPlan || route == null || route.Status != RouteStatus.Found || route.Points.Count == 0)
                return false;
            rejectedFrontiers.Add(selectedKinematicFrontier ?? route.Points[route.Points.Count - 1]);
            reachedExplorationFrontier = null;
            selectedKinematicFrontier = null;
            ClearPlan();
            return true;
        }

        /// <summary>
        /// Re-evaluate an active exploration leg after fresh observations. Adopt
        /// only a fully planned direct route; if the destination is still
        /// unobserved or blocked, retain the existing safe frontier route.
        /// </summary>
        public bool TryReplaceExplorationRouteWithDirect(ITraversalModel map, GridPoint start,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            int maximumExpandedNodes, double headingRadians, LandRouteFollowLimits limits)
        {
            var startPoint = frame.IsValid() ? frame.CellToWorld(start.X, start.Z) : new PlanarPoint(0, 0);
            return TryReplaceExplorationRouteWithDirectFromPose(map, start, startPoint.X,
                startPoint.Z, waypointWorldX, waypointWorldZ, frame, maximumExpandedNodes,
                headingRadians, limits);
        }

        public bool TryReplaceExplorationRouteWithDirectFromPose(ITraversalModel map,
            GridPoint start, double startWorldX, double startWorldZ,
            double waypointWorldX, double waypointWorldZ, PlanarNavigationFrame frame,
            int maximumExpandedNodes, double headingRadians, LandRouteFollowLimits limits)
        {
            if (!explorationPlan || route == null || route.Status != RouteStatus.Found ||
                map == null || limits == null || !Finite(startWorldX) || !Finite(startWorldZ)) return false;

            // Plan transactionally so a failed direct-route probe cannot discard
            // the already validated frontier route or its progress state.
            var candidate = new LandNavigationController();
            var candidateRoute = candidate.PlanWorldDestinationKinematicFromPose(map, start,
                startWorldX, startWorldZ, waypointWorldX, waypointWorldZ, frame, maximumExpandedNodes,
                headingRadians, limits);
            if (candidateRoute == null || candidateRoute.Status != RouteStatus.Found ||
                candidate.explorationPlan || candidate.path == null || candidate.path.Count < 2)
            {
                lastPlanningDiagnostics += ";exploration-refresh=no-direct-route";
                return false;
            }

            route = candidate.route;
            path = candidate.path;
            progressSegment = 0;
            explorationPlan = false;
            exactWorldEndpoint = candidate.exactWorldEndpoint;
            worldEndpointGapMeters = candidate.worldEndpointGapMeters;
            kinematicRecoveryPlan = candidate.kinematicRecoveryPlan;
            pathCellSizeMeters = candidate.pathCellSizeMeters;
            reachedExplorationFrontier = null;
            selectedKinematicFrontier = null;
            explorationGoal = candidate.explorationGoal;
            lastPlanningDiagnostics = candidate.lastPlanningDiagnostics +
                ";exploration-refresh=direct-route-adopted";
            LastRouteValidationReason = null;
            return true;
        }

    }
}
