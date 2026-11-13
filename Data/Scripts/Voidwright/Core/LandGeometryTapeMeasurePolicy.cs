using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum LandGeometryMeasurementStatus
    {
        Measured,
        ProbeOverlapsAtOrigin,
        Unknown
    }

    public delegate bool LandGeometrySphereOverlapQuery(double centerDistanceMeters,
        double probeRadiusMeters, out bool overlaps, out string reason);

    public sealed class LandGeometryTapeMeasureResult
    {
        public LandGeometryMeasurementStatus Status = LandGeometryMeasurementStatus.Unknown;
        public double RaySurfaceDistanceMeters = double.NaN;
        public double ProbeBoundaryCenterLowerMeters = double.NaN;
        public double ProbeBoundaryCenterUpperMeters = double.NaN;
        public double ClearanceLowerBoundMeters = double.NaN;
        public double ClearanceUpperBoundMeters = double.NaN;
        public double ClearanceEstimateMeters = double.NaN;
        public double NumericalUncertaintyMeters = double.NaN;
        public int QueryCount;
        public string Reason = "unavailable";
    }

    /// <summary>
    /// Refines a point-ray collision distance using virtual sphere overlap queries.
    /// The sphere center approaches the target from the terrain side, so the
    /// measured surface gap is center distance plus probe radius.
    /// </summary>
    public static class LandGeometryTapeMeasurePolicy
    {
        public static LandGeometryTapeMeasureResult Measure(double raySurfaceDistanceMeters,
            double probeRadiusMeters, double toleranceMeters, int maximumIterations,
            LandGeometrySphereOverlapQuery query)
        {
            var result = new LandGeometryTapeMeasureResult
            {
                RaySurfaceDistanceMeters = raySurfaceDistanceMeters
            };
            if (!Finite(raySurfaceDistanceMeters) || raySurfaceDistanceMeters <= 0 ||
                !Finite(probeRadiusMeters) || probeRadiusMeters <= 0 ||
                !Finite(toleranceMeters) || toleranceMeters <= 0 ||
                maximumIterations < 1 || maximumIterations > 32 || query == null)
            {
                result.Reason = "invalid probe distance, radius, tolerance, iteration bound, or query";
                return result;
            }

            bool overlaps;
            string queryReason;
            result.QueryCount++;
            if (!query(0, probeRadiusMeters, out overlaps, out queryReason))
            {
                result.Reason = "origin overlap query failed: " + (queryReason ?? "unknown");
                return result;
            }
            if (overlaps)
            {
                result.Status = LandGeometryMeasurementStatus.ProbeOverlapsAtOrigin;
                result.ProbeBoundaryCenterLowerMeters = 0;
                result.ProbeBoundaryCenterUpperMeters = 0;
                result.ClearanceLowerBoundMeters = 0;
                result.ClearanceUpperBoundMeters = probeRadiusMeters;
                result.NumericalUncertaintyMeters = probeRadiusMeters;
                result.Reason = "target chassis collision geometry intersects the probe at the terrain origin";
                return result;
            }

            var lower = 0.0;
            var upper = raySurfaceDistanceMeters + probeRadiusMeters;
            result.QueryCount++;
            if (!query(upper, probeRadiusMeters, out overlaps, out queryReason))
            {
                result.Reason = "ray-hit bracket query failed: " + (queryReason ?? "unknown");
                return result;
            }
            if (!overlaps)
            {
                result.Reason = "sphere query did not overlap the exact body reported by the point ray";
                return result;
            }

            var iterations = 0;
            while (upper - lower > toleranceMeters && iterations < maximumIterations)
            {
                var middle = lower + (upper - lower) * 0.5;
                result.QueryCount++;
                if (!query(middle, probeRadiusMeters, out overlaps, out queryReason))
                {
                    result.Reason = "boundary refinement query failed: " + (queryReason ?? "unknown");
                    return result;
                }
                if (overlaps) upper = middle;
                else lower = middle;
                iterations++;
            }

            result.ProbeBoundaryCenterLowerMeters = lower;
            result.ProbeBoundaryCenterUpperMeters = upper;
            result.ClearanceLowerBoundMeters = lower + probeRadiusMeters;
            result.ClearanceUpperBoundMeters = upper + probeRadiusMeters;
            result.ClearanceEstimateMeters = (result.ClearanceLowerBoundMeters +
                result.ClearanceUpperBoundMeters) * 0.5;
            result.NumericalUncertaintyMeters = result.ClearanceUpperBoundMeters -
                result.ClearanceLowerBoundMeters;
            if (upper - lower > toleranceMeters)
            {
                result.Reason = "bounded refinement ended before the requested tolerance";
                return result;
            }

            var disagreement = Math.Abs(result.ClearanceEstimateMeters - raySurfaceDistanceMeters);
            if (disagreement > Math.Max(toleranceMeters * 2, 0.02))
            {
                result.Reason = "sphere boundary and point-ray surface distance disagree";
                return result;
            }

            result.Status = LandGeometryMeasurementStatus.Measured;
            result.Reason = "sphere-overlap boundary refined and radius-corrected against the point-ray hit";
            return result;
        }

        public static bool TryGetProbeCenterWorld(TripwireVector3 originWorld,
            TripwireVector3 directionWorld, double centerDistanceMeters,
            out TripwireVector3 centerWorld)
        {
            centerWorld = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            if (!originWorld.IsFinite || !directionWorld.IsFinite ||
                !Finite(centerDistanceMeters) || centerDistanceMeters < 0) return false;
            var lengthSquared = directionWorld.X * directionWorld.X +
                directionWorld.Y * directionWorld.Y + directionWorld.Z * directionWorld.Z;
            if (!Finite(lengthSquared) || lengthSquared < 1e-12) return false;
            var inverseLength = 1.0 / Math.Sqrt(lengthSquared);
            centerWorld = new TripwireVector3(
                originWorld.X + directionWorld.X * inverseLength * centerDistanceMeters,
                originWorld.Y + directionWorld.Y * inverseLength * centerDistanceMeters,
                originWorld.Z + directionWorld.Z * inverseLength * centerDistanceMeters);
            return centerWorld.IsFinite;
        }

        public static bool IsChassisCollisionEntity(long entityId,
            ISet<long> chassisGridIds, ISet<long> wheelGridIds)
        {
            return entityId > 0 && chassisGridIds != null && chassisGridIds.Contains(entityId) &&
                (wheelGridIds == null || !wheelGridIds.Contains(entityId));
        }

        public static double Median(IList<double> values)
        {
            if (values == null || values.Count == 0) return double.NaN;
            var sorted = new List<double>();
            foreach (var value in values)
                if (Finite(value)) sorted.Add(value);
            if (sorted.Count == 0) return double.NaN;
            sorted.Sort();
            var middle = sorted.Count / 2;
            return sorted.Count % 2 == 0
                ? (sorted[middle - 1] + sorted[middle]) * 0.5
                : sorted[middle];
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
