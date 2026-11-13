using System;

namespace Voidwright.Core
{
    /// <summary>Produces bounded transverse wheel-support lanes with an exact tread-center sample.</summary>
    public static class WheelSupportLaneSamplingPolicy
    {
        public static bool TryGetLaneCount(double halfWidthMeters, double maximumSpacingMeters,
            int maximumLanes, out int laneCount)
        {
            laneCount = 0;
            if (!Finite(halfWidthMeters) || halfWidthMeters <= 0 ||
                !Finite(maximumSpacingMeters) || maximumSpacingMeters <= 0 || maximumLanes < 3)
                return false;

            var halfIntervals = Math.Max(1, (int)Math.Ceiling(halfWidthMeters / maximumSpacingMeters));
            if (halfIntervals > (maximumLanes - 1) / 2) return false;
            laneCount = halfIntervals * 2 + 1;
            return laneCount <= maximumLanes;
        }

        public static bool TryGetOffset(double halfWidthMeters, int laneIndex, int laneCount,
            out double axleOffsetMeters)
        {
            axleOffsetMeters = double.NaN;
            if (!Finite(halfWidthMeters) || halfWidthMeters <= 0 || laneCount < 3 ||
                laneCount % 2 == 0 || laneIndex < 0 || laneIndex >= laneCount)
                return false;
            axleOffsetMeters = -halfWidthMeters + laneIndex * (2 * halfWidthMeters) / (laneCount - 1.0);
            return Finite(axleOffsetMeters);
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
