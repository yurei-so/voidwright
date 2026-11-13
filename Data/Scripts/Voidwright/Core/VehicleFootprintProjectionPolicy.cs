using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>Planar bounds for exact body corners expressed against a candidate body frame.</summary>
    public sealed class VehicleFootprintProjectionBounds
    {
        public double MinimumRight;
        public double MaximumRight;
        public double MinimumForward;
        public double MaximumForward;

        public double RightExtent => (MaximumRight - MinimumRight) * 0.5;
        public double ForwardExtent => (MaximumForward - MinimumForward) * 0.5;
        public double RightCenter => (MaximumRight + MinimumRight) * 0.5;
        public double ForwardCenter => (MaximumForward + MinimumForward) * 0.5;

        public bool IsValid => Finite(MinimumRight) && Finite(MaximumRight) &&
            Finite(MinimumForward) && Finite(MaximumForward) &&
            MaximumRight > MinimumRight && MaximumForward > MinimumForward;

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    /// <summary>
    /// Projects exact collision-envelope corners into the candidate body's right/forward axes.
    /// This avoids projecting a world AABB back into a rotated vehicle frame, which can count
    /// the vehicle's yaw expansion twice.
    /// </summary>
    public static class VehicleFootprintProjectionPolicy
    {
        public static bool TryProject(IList<TripwireVector3> cornerOffsets,
            TripwireVector3 bodyRight, TripwireVector3 bodyForward,
            out VehicleFootprintProjectionBounds bounds)
        {
            bounds = null;
            if (cornerOffsets == null || cornerOffsets.Count < 8 ||
                !bodyRight.IsFinite || !bodyForward.IsFinite ||
                LengthSquared(bodyRight) < 0.99 || LengthSquared(bodyRight) > 1.01 ||
                LengthSquared(bodyForward) < 0.99 || LengthSquared(bodyForward) > 1.01 ||
                Math.Abs(Dot(bodyRight, bodyForward)) > 0.01)
                return false;

            var result = new VehicleFootprintProjectionBounds
            {
                MinimumRight = double.PositiveInfinity,
                MaximumRight = double.NegativeInfinity,
                MinimumForward = double.PositiveInfinity,
                MaximumForward = double.NegativeInfinity
            };
            foreach (var corner in cornerOffsets)
            {
                if (!corner.IsFinite) return false;
                var right = Dot(corner, bodyRight);
                var forward = Dot(corner, bodyForward);
                if (!Finite(right) || !Finite(forward)) return false;
                result.MinimumRight = Math.Min(result.MinimumRight, right);
                result.MaximumRight = Math.Max(result.MaximumRight, right);
                result.MinimumForward = Math.Min(result.MinimumForward, forward);
                result.MaximumForward = Math.Max(result.MaximumForward, forward);
            }
            if (!result.IsValid) return false;
            bounds = result;
            return true;
        }

        private static double Dot(TripwireVector3 left, TripwireVector3 right)
            => left.X * right.X + left.Y * right.Y + left.Z * right.Z;

        private static double LengthSquared(TripwireVector3 value) => Dot(value, value);
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
