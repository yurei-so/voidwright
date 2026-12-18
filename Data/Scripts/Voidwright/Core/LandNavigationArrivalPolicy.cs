using System;

namespace Voidwright.Core
{
    /// <summary>Accepts a low-speed stop already inside the configured GPS radius.</summary>
    public static class LandNavigationArrivalPolicy
    {
        public const double MaximumStoppedSpeedMetersPerSecond = 0.08;

        public static bool IsStoppedInsideRadius(double targetDistanceMeters,
            double speedMetersPerSecond, double arrivalRadiusMeters)
        {
            return Finite(targetDistanceMeters) && targetDistanceMeters >= 0 &&
                   Finite(speedMetersPerSecond) && speedMetersPerSecond >= 0 &&
                   Finite(arrivalRadiusMeters) && arrivalRadiusMeters > 0 &&
                   targetDistanceMeters <= arrivalRadiusMeters &&
                   speedMetersPerSecond <= MaximumStoppedSpeedMetersPerSecond;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
