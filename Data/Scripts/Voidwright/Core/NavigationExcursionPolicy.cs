using System;

namespace Voidwright.Core
{
    /// <summary>Bounds a complete zone-navigation operation against runaway travel.</summary>
    public static class NavigationExcursionPolicy
    {
        // The four pinned V4R1 zone markers span 127.52 m. Leave enough room
        // for route variation while still stopping an unproductive excursion.
        public const double MaximumDisplacementMeters = 140.0;
        public const double MaximumPathLengthMeters = 200.0;

        public static bool Exceeds(double displacementMeters, double pathLengthMeters)
        {
            return !Finite(displacementMeters) || !Finite(pathLengthMeters) ||
                   displacementMeters < 0 || pathLengthMeters < 0 ||
                   displacementMeters >= MaximumDisplacementMeters ||
                   pathLengthMeters >= MaximumPathLengthMeters;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
