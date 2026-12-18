using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Uses a shorter pure-pursuit preview when the observed route runs close
    /// to its clearance floor. The wider preview remains in use in open space.
    /// </summary>
    public static class LandRouteClearanceLookaheadPolicy
    {
        public const double TightTurnRadiusFraction = 0.95;
        public const double TightLookaheadSeconds = 0.9;

        public static LandRouteFollowLimits Apply(LandRouteFollowLimits limits,
            int minimumRouteClearanceCells, int requiredClearanceCells)
        {
            if (limits == null || !limits.IsValid() || minimumRouteClearanceCells < 0 ||
                requiredClearanceCells < 0 || minimumRouteClearanceCells > requiredClearanceCells + 1)
                return limits;

            var turnRadius = limits.WheelbaseMeters /
                Math.Tan(limits.MaximumSteeringAngleRadians);
            if (!Finite(turnRadius) || turnRadius <= 0) return limits;
            var minimumLookahead = Math.Max(limits.WheelbaseMeters,
                turnRadius * TightTurnRadiusFraction);
            var maximumLookahead = Math.Max(minimumLookahead, limits.MaximumLookaheadMeters);
            var seconds = Math.Min(limits.LookaheadSeconds, TightLookaheadSeconds);
            var adjusted = limits.WithLookahead(minimumLookahead, maximumLookahead, seconds);
            return adjusted.IsValid() ? adjusted : limits;
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
