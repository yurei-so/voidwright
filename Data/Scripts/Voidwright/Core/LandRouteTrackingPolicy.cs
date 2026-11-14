using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Tightens the replan trigger when a route has little clearance margin.
    /// This keeps path tracking error from consuming the remaining obstacle
    /// margin while leaving the route's clearance floor unchanged.
    /// </summary>
    public static class LandRouteTrackingPolicy
    {
        public const double MinimumCrossTrackMeters = 2.0;
        public const double ClearanceMarginPerCell = 0.5;

        public static double MaximumCrossTrackMeters(double configuredMaximumMeters,
            int minimumRouteClearanceCells, int requiredClearanceCells,
            double mapCellSizeMeters)
        {
            if (!Finite(configuredMaximumMeters) || configuredMaximumMeters <= 0 ||
                !Finite(mapCellSizeMeters) || mapCellSizeMeters <= 0 ||
                minimumRouteClearanceCells < 0 || requiredClearanceCells < 0)
                return configuredMaximumMeters;

            var clearanceSurplus = Math.Max(0,
                minimumRouteClearanceCells - requiredClearanceCells);
            var clearanceAllowance = MinimumCrossTrackMeters +
                clearanceSurplus * mapCellSizeMeters * ClearanceMarginPerCell;
            return Math.Min(configuredMaximumMeters,
                Math.Max(MinimumCrossTrackMeters, clearanceAllowance));
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
