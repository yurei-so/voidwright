using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Derives pure-pursuit lookahead from the installed wheel geometry. The
    /// minimum lookahead grows with turning radius to reduce steering chatter;
    /// the map and three-radius cap still bound how far ahead the follower aims.
    /// </summary>
    public static class LandRouteFollowerTuningPolicy
    {
        public const double MinimumLookaheadTurnRadiusFraction = 1.15;
        public const double LookaheadSeconds = 1.8;

        public static LandRouteFollowLimits Create(double wheelbaseMeters,
            double maximumSteeringAngleRadians, double mapHalfExtentMeters,
            double maximumSpeedMetersPerSecond, double maximumAccelerationMetersPerSecondSquared,
            double maximumBrakingMetersPerSecondSquared,
            double maximumLateralAccelerationMetersPerSecondSquared,
            double arrivalRadiusMeters, double minimumTurnRadiusFraction,
            double lookaheadSeconds)
        {
            if (!PositiveFinite(wheelbaseMeters) || !PositiveFinite(maximumSteeringAngleRadians) ||
                maximumSteeringAngleRadians >= Math.PI / 2 || !PositiveFinite(mapHalfExtentMeters) ||
                !PositiveFinite(minimumTurnRadiusFraction) || !Finite(lookaheadSeconds) || lookaheadSeconds < 0)
                return null;

            var minimumTurnRadius = wheelbaseMeters / Math.Tan(maximumSteeringAngleRadians);
            if (!PositiveFinite(minimumTurnRadius)) return null;
            var minimumLookahead = Math.Max(wheelbaseMeters,
                Math.Min(15.0, minimumTurnRadius * minimumTurnRadiusFraction));
            var maximumLookahead = Math.Max(minimumLookahead,
                Math.Min(2.0 * mapHalfExtentMeters, 3.0 * minimumTurnRadius));
            var limits = new LandRouteFollowLimits(wheelbaseMeters,
                maximumSteeringAngleRadians, maximumSpeedMetersPerSecond,
                maximumAccelerationMetersPerSecondSquared, maximumBrakingMetersPerSecondSquared,
                maximumLateralAccelerationMetersPerSecondSquared, minimumLookahead,
                maximumLookahead, lookaheadSeconds, arrivalRadiusMeters);
            return limits.IsValid() ? limits : null;
        }

        private static bool PositiveFinite(double value) => value > 0 && Finite(value);
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
