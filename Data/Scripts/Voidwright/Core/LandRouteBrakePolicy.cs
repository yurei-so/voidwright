using System;

namespace Voidwright.Core
{
    /// <summary>Prevents rapid brake/throttle chatter around the route speed target.</summary>
    public static class LandRouteBrakePolicy
    {
        public const double BrakeEngageOverspeedMetersPerSecond = 0.12;
        public const double BrakeReleaseOverspeedMetersPerSecond = 0.03;

        public static bool ShouldBrake(double speedErrorMetersPerSecond, bool currentlyBraking)
        {
            if (double.IsNaN(speedErrorMetersPerSecond) || double.IsInfinity(speedErrorMetersPerSecond))
                return true;
            var threshold = currentlyBraking
                ? BrakeReleaseOverspeedMetersPerSecond
                : BrakeEngageOverspeedMetersPerSecond;
            return speedErrorMetersPerSecond < -threshold;
        }
    }
}
