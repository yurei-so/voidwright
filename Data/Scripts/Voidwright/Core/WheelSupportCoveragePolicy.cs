using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Evaluates bounded transverse samples across one wheel's contact patch.
    /// An isolated miss at the tire's extreme edge is not evidence that the wheel
    /// has no support; the center and a conservative majority must still be proven.
    /// </summary>
    public static class WheelSupportCoveragePolicy
    {
        public const double MinimumConfirmedFraction = 0.75;
        public const double CenterSeamProbeOffsetMeters = 0.025;
        public const double CenterSeamHeightToleranceMeters = 0.03;

        /// <summary>
        /// A missed exact center ray may be resolved only by two closely spaced,
        /// independently verified samples bracketing that center on the same
        /// collision surface and support plane.
        /// </summary>
        public static bool IsCenterLaneSupported(bool exactCenterConfirmed,
            bool negativeOffsetConfirmed, bool positiveOffsetConfirmed,
            bool sameSurface, double supportHeightDifferenceMeters)
        {
            if (exactCenterConfirmed) return true;
            return negativeOffsetConfirmed && positiveOffsetConfirmed && sameSurface &&
                Finite(supportHeightDifferenceMeters) && supportHeightDifferenceMeters >= 0 &&
                supportHeightDifferenceMeters <= CenterSeamHeightToleranceMeters;
        }

        public static bool ShouldAttemptCenterSeamProbe(int lane, int laneCount,
            bool directHitWasUsable)
        {
            return !directHitWasUsable && laneCount >= 3 && laneCount % 2 == 1 &&
                lane == (laneCount - 1) / 2;
        }

        public static double AccumulateMinimumConfirmedFraction(double current, double observed)
        {
            if (!Finite(observed) || observed < 0 || observed > 1) return current;
            return Finite(current) && current >= 0 && current <= 1
                ? Math.Min(current, observed) : observed;
        }

        public static bool IsSupported(bool[] confirmedLanes, out int confirmedCount, out int requiredCount)
        {
            confirmedCount = 0;
            requiredCount = 0;
            if (confirmedLanes == null || confirmedLanes.Length < 2) return false;

            for (var i = 0; i < confirmedLanes.Length; i++)
                if (confirmedLanes[i]) confirmedCount++;

            requiredCount = Math.Max(2, (int)Math.Ceiling(confirmedLanes.Length * MinimumConfirmedFraction));
            var centerLeft = (confirmedLanes.Length - 1) / 2;
            var centerRight = confirmedLanes.Length / 2;
            var centerSupported = confirmedLanes[centerLeft] && confirmedLanes[centerRight];
            return centerSupported && confirmedCount >= requiredCount;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
