using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    // Attention regions are requests for evidence, never clearance certificates.
    public sealed class LandAwarenessRegion
    {
        public string Name;
        public double OriginX, OriginZ, DirectionX, DirectionZ, RangeMeters;
        public int Gear;
        public int RaisedObstacleCells;
        public int ObservedEntityBounds;
        public int ObservedDynamicGrids;
        public string EntityInventoryState = "unknown";
        public long EntityObservationTick = -1;
        public long ObservationTick = -1;
        public long ObservationAgeTicks = -1;
        public string ObservationSource = "none";
        public string CoordinateFrame = "support_grid_XZ";
        public string GeometryState = "unknown";
        public string ClearanceState = "unknown";
        public string SupportState = "unknown";
    }

    public static class LandDirectionalAwareness
    {
        private struct PlaneDirection
        {
            public double X, Z;
            public PlaneDirection(double x, double z) { X = x; Z = z; }
        }
        public const double ImmediateMeters = 10.0;
        public const double TravelMeters = 25.0;
        public const double StrategicMeters = 50.0;
        public const int MaximumConsideredPoses = 512;

        public static IList<LandAwarenessRegion> Plan(double x, double z,
            IList<LandRoutePose> route, int nearestIndex, double stoppingMeters)
        {
            if (!Finite(x) || !Finite(z) || !Finite(stoppingMeters) ||
                stoppingMeters < 0 || route == null || route.Count < 2 ||
                route.Count > MaximumConsideredPoses || nearestIndex < 0 ||
                nearestIndex >= route.Count - 1) return new LandAwarenessRegion[0];
            var next = route[nearestIndex + 1];
            var travel = Direction(route, nearestIndex, Math.Max(TravelMeters, stoppingMeters));
            var strategic = Direction(route, nearestIndex, Math.Max(StrategicMeters, stoppingMeters));
            if (!Finite(travel.X) || !Finite(strategic.X))
                return new LandAwarenessRegion[0];
            return new[] {
                new LandAwarenessRegion { Name = "immediate", OriginX = x, OriginZ = z,
                    RangeMeters = Math.Max(ImmediateMeters, stoppingMeters), Gear = 0 },
                new LandAwarenessRegion { Name = "travel", OriginX = x, OriginZ = z,
                    DirectionX = travel.X, DirectionZ = travel.Z,
                    RangeMeters = Math.Max(TravelMeters, stoppingMeters), Gear = next.Gear },
                new LandAwarenessRegion { Name = "strategic", OriginX = x, OriginZ = z,
                    DirectionX = strategic.X, DirectionZ = strategic.Z,
                    RangeMeters = Math.Max(StrategicMeters, stoppingMeters), Gear = next.Gear }
            };
        }

        // The planner's authoritative static-grid inventory supplies observed
        // raised obstacle cells. All other geometry remains unknown here.
        // Limit the inventory walk even if a caller violates its own cap.
        public static void AddStaticObstacleEvidence(IList<LandAwarenessRegion> regions,
            ISet<LandRouteCell> obstacles, double cellMeters, double halfWidthMeters)
        {
            if (regions == null || obstacles == null || obstacles.Count > 8192 ||
                !Finite(cellMeters) || cellMeters <= 0 || !Finite(halfWidthMeters) ||
                halfWidthMeters <= 0) return;
            foreach (var region in regions)
            {
                if (region == null) continue;
                foreach (var cell in obstacles)
                {
                    var dx = cell.X * cellMeters - region.OriginX;
                    var dz = cell.Z * cellMeters - region.OriginZ;
                    if (region.Name == "immediate")
                    {
                        if (dx * dx + dz * dz <= region.RangeMeters * region.RangeMeters)
                            region.RaisedObstacleCells++;
                    }
                    else
                    {
                        var along = dx * region.DirectionX + dz * region.DirectionZ;
                        var across = Math.Abs(dx * region.DirectionZ - dz * region.DirectionX);
                        if (along >= 0 && along <= region.RangeMeters &&
                            across <= halfWidthMeters + cellMeters)
                            region.RaisedObstacleCells++;
                    }
                }
                region.GeometryState = "partial_observed_static_raised_cells";
            }
        }

        private static PlaneDirection Direction(IList<LandRoutePose> route,
            int start, double limit)
        {
            var origin = route[start];
            var distance = 0.0;
            var previous = origin;
            var target = route[start + 1];
            var gear = target.Gear;
            for (var i = start + 1; i < route.Count; i++)
            {
                var pose = route[i];
                if (pose.Gear != gear) break;
                var segment = Math.Sqrt((pose.X - previous.X) * (pose.X - previous.X) +
                                        (pose.Z - previous.Z) * (pose.Z - previous.Z));
                if (!Finite(segment)) return new PlaneDirection(double.NaN, double.NaN);
                if (distance + segment > limit) break;
                distance += segment;
                target = pose;
                previous = pose;
            }
            var dx = target.X - origin.X;
            var dz = target.Z - origin.Z;
            var length = Math.Sqrt(dx * dx + dz * dz);
            if (length < 0.001) return new PlaneDirection(double.NaN, double.NaN);
            return new PlaneDirection(dx / length, dz / length);
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
