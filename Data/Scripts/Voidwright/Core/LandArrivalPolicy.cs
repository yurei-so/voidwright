using System;

namespace Voidwright.Core
{
    /// <summary>Maps a world-space LAND arrival sphere to its reachable ground-plane radius.</summary>
    public static class LandArrivalPolicy
    {
        public const double ApproachSpeedTaperDistanceMeters = 0.4;
        public const double MinimumApproachSpeedFraction = 0.4;

        public static bool TryGetPlanarRadius(double worldRadiusMeters,
            double gravityRelativeVerticalErrorMeters, out double planarRadiusMeters)
        {
            planarRadiusMeters = 0;
            if (!Finite(worldRadiusMeters) || !Finite(gravityRelativeVerticalErrorMeters) ||
                worldRadiusMeters < 0) return false;
            var vertical = Math.Abs(gravityRelativeVerticalErrorMeters);
            if (vertical > worldRadiusMeters) return false;
            planarRadiusMeters = Math.Sqrt(Math.Max(0,
                (worldRadiusMeters - vertical) * (worldRadiusMeters + vertical)));
            return true;
        }

        /// <summary>
        /// The LAND follower measures its arrival plane in controller-local
        /// right/forward coordinates. Bound that plane by both gravity-relative
        /// reachability and the controller-frame sphere so tilt cannot create a
        /// false in-radius result.
        /// </summary>
        public static bool TryGetConservativePlanarRadius(double worldRadiusMeters,
            double gravityRelativeVerticalErrorMeters, double controllerUpOffsetMeters,
            out double planarRadiusMeters)
        {
            planarRadiusMeters = 0;
            double gravityPlaneRadius;
            double controllerPlaneRadius;
            if (!TryGetPlanarRadius(worldRadiusMeters, gravityRelativeVerticalErrorMeters,
                    out gravityPlaneRadius) ||
                !TryGetPlanarRadius(worldRadiusMeters, controllerUpOffsetMeters,
                    out controllerPlaneRadius))
                return false;
            planarRadiusMeters = Math.Min(gravityPlaneRadius, controllerPlaneRadius);
            return true;
        }

        /// <summary>
        /// Tapers the LAND speed target over the final meter while retaining a
        /// positive crawl target. Reverse-torque braking remains available in
        /// RouteFollower and is not scaled down by its acceleration taper.
        /// </summary>
        public static double ApproachSpeedTarget(double baseSpeedMetersPerSecond,
            double planarDistanceMeters, double planarArrivalRadiusMeters)
        {
            if (!Finite(baseSpeedMetersPerSecond) || !Finite(planarDistanceMeters) ||
                !Finite(planarArrivalRadiusMeters) || baseSpeedMetersPerSecond <= 0 ||
                planarDistanceMeters < 0 || planarArrivalRadiusMeters < 0)
                return 0;
            var remaining = Math.Max(0, planarDistanceMeters - planarArrivalRadiusMeters);
            var fraction = Math.Min(1, remaining / ApproachSpeedTaperDistanceMeters);
            var minimum = baseSpeedMetersPerSecond * MinimumApproachSpeedFraction;
            return minimum + ((baseSpeedMetersPerSecond - minimum) * fraction);
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
