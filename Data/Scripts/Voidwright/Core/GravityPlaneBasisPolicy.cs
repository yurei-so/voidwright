using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Builds an orthonormal horizontal frame from a possibly tilted vehicle
    /// frame and the live gravity direction. The vehicle can roll or pitch on
    /// terrain; collision footprints are still projected onto the gravity plane.
    /// </summary>
    public static class GravityPlaneBasisPolicy
    {
        public static bool TryCreate(TripwireVector3 vehicleRight,
            TripwireVector3 vehicleForward, TripwireVector3 gravityUp,
            out TripwireVector3 groundRight, out TripwireVector3 groundForward)
        {
            groundRight = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            groundForward = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            TripwireVector3 up;
            TripwireVector3 right;
            TripwireVector3 forward;
            if (!TryNormalize(vehicleRight, out right) ||
                !TryNormalize(vehicleForward, out forward) ||
                !TryNormalize(gravityUp, out up))
                return false;

            var projectedForward = forward - up * Dot(forward, up);
            if (!TryNormalize(projectedForward, out groundForward))
                return false;

            if (!TryNormalize(Cross(groundForward, up), out groundRight))
                return false;

            // Reject a reversed or nearly vertical vehicle frame instead of
            // silently changing its steering handedness during clearance checks.
            return Dot(groundRight, right) >= 0.25;
        }

        private static bool TryNormalize(TripwireVector3 value, out TripwireVector3 normalized)
        {
            normalized = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            if (!value.IsFinite) return false;
            var lengthSquared = Dot(value, value);
            if (!Finite(lengthSquared) || lengthSquared < 0.25) return false;
            var inverseLength = 1.0 / Math.Sqrt(lengthSquared);
            normalized = value * inverseLength;
            return normalized.IsFinite;
        }

        private static TripwireVector3 Cross(TripwireVector3 a, TripwireVector3 b)
            => new TripwireVector3(a.Y * b.Z - a.Z * b.Y,
                a.Z * b.X - a.X * b.Z,
                a.X * b.Y - a.Y * b.X);

        private static double Dot(TripwireVector3 a, TripwireVector3 b)
            => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
