using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>
    /// Rules out collision only when a complete body-and-wheel box remains
    /// separated from an exact static block throughout a bounded local arc.
    /// A failure to prove separation retains the original sphere Tripwire.
    /// </summary>
    public static class DetailedVehicleSweepPolicy
    {
        // Covers the measured W steering response variation and the maximum
        // 1.1 m local arc yaw. It only widens the proof box.
        private const double ExtraYawRadians = 0.25;

        public static bool CanRuleOutCollision(AgentWireframeModel model,
            TripwireTrajectory path, TripwireObstacle obstacle,
            TripwireVector3 origin, TripwireVector3 right,
            TripwireVector3 up, TripwireVector3 forward,
            double marginMeters, bool reversing)
        {
            if (model == null || path == null || obstacle == null ||
                !model.SourceSnapshotComplete || !model.AssemblyInventoryComplete ||
                model.UnclassifiedAssemblyBlocks.Count != 0 || model.Blocks.Count == 0 ||
                model.WheelFootprints.Count != 4 || path.ReferencePath.Count < 2 ||
                obstacle.Bounds == null || !obstacle.Bounds.IsValid ||
                obstacle.Bounds.UncertaintyMeters != 0 || obstacle.WorldCorners.Count != 8 ||
                !origin.IsFinite || !ValidBasis(right, up, forward) ||
                !Finite(marginMeters) || marginMeters < 0 ||
                !path.DeviationBoundKnown || !Finite(path.MaximumDeviationMeters) ||
                path.MaximumDeviationMeters < 0 ||
                path.ReferencePath[0].DistanceTo(origin) > 0.05) return false;

            var bodyMin = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity };
            var bodyMax = new[] { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
            foreach (var block in model.Blocks)
            {
                if (block == null || block.Corners.Count != 8) return false;
                foreach (var corner in block.Corners)
                    if (!AddBounds(bodyMin, bodyMax, corner.X, corner.Y, corner.Z)) return false;
            }
            foreach (var wheel in model.WheelFootprints)
            {
                if (wheel == null || !wheel.IsCollisionBounded ||
                    !Finite(wheel.ConservativeCollisionRadiusMeters)) return false;
                var center = wheel.CenterInReferenceFrame;
                var radius = wheel.ConservativeCollisionRadiusMeters;
                if (radius <= 0 || !center.IsFinite ||
                    !AddBounds(bodyMin, bodyMax, center.X - radius, center.Y - radius, center.Z - radius) ||
                    !AddBounds(bodyMin, bodyMax, center.X + radius, center.Y + radius, center.Z + radius))
                    return false;
            }

            var travelMin = new[] { 0.0, 0.0, 0.0 };
            var travelMax = new[] { 0.0, 0.0, 0.0 };
            var maximumYaw = 0.0;
            for (var index = 0; index < path.ReferencePath.Count; index++)
            {
                var point = path.ReferencePath[index];
                if (!point.IsFinite) return false;
                var local = Project(point - origin, right, up, forward);
                for (var axis = 0; axis < 3; axis++)
                {
                    travelMin[axis] = Math.Min(travelMin[axis], local[axis]);
                    travelMax[axis] = Math.Max(travelMax[axis], local[axis]);
                }
                if (index == 0) continue;
                var segment = point - path.ReferencePath[index - 1];
                var length = Math.Sqrt(Dot(segment, segment));
                if (!Finite(length) || length <= 0.001) return false;
                // A backing path travels opposite the body's forward axis.
                // Measure its steering deviation from that travel axis; using
                // the forward axis here makes straight reverse look like a
                // 180-degree turn and discards every detailed separation proof.
                var cosine = Dot(segment, forward) / length;
                if (reversing) cosine = -cosine;
                maximumYaw = Math.Max(maximumYaw,
                    Math.Acos(Math.Max(-1.0, Math.Min(1.0, cosine))));
            }
            if (maximumYaw + ExtraYawRadians >= Math.PI / 2) return false;
            var maximumRadius = 0.0;
            for (var x = 0; x < 2; x++)
            for (var y = 0; y < 2; y++)
            for (var z = 0; z < 2; z++)
            {
                var radius = Math.Sqrt(Square(x == 0 ? bodyMin[0] : bodyMax[0]) +
                    Square(y == 0 ? bodyMin[1] : bodyMax[1]) +
                    Square(z == 0 ? bodyMin[2] : bodyMax[2]));
                maximumRadius = Math.Max(maximumRadius, radius);
            }
            if (!Finite(maximumRadius) || maximumRadius <= 0) return false;
            // First bound the modelled yaw exactly for every body corner and
            // wheel center. Only the remaining unmodelled attitude allowance
            // needs an isotropic expansion; applying both as one sphere added
            // nearly two metres to the forward bumper on W.
            var yawMin = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity };
            var yawMax = new[] { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
            foreach (var block in model.Blocks)
                foreach (var corner in block.Corners)
                    if (!AddYawBounds(yawMin, yawMax, corner.X, corner.Y, corner.Z, maximumYaw)) return false;
            foreach (var wheel in model.WheelFootprints)
            {
                var center = wheel.CenterInReferenceFrame;
                var radius = wheel.ConservativeCollisionRadiusMeters;
                var wheelMin = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity };
                var wheelMax = new[] { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
                if (!AddYawBounds(wheelMin, wheelMax, center.X, center.Y, center.Z, maximumYaw)) return false;
                if (!AddBounds(yawMin, yawMax, wheelMin[0] - radius, wheelMin[1] - radius, wheelMin[2] - radius) ||
                    !AddBounds(yawMin, yawMax, wheelMax[0] + radius, wheelMax[1] + radius, wheelMax[2] + radius))
                    return false;
            }
            var inflation = 2 * maximumRadius * Math.Sin(ExtraYawRadians / 2) +
                path.MaximumDeviationMeters + marginMeters + 0.10;

            var obstacleMin = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity };
            var obstacleMax = new[] { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
            foreach (var corner in obstacle.WorldCorners)
            {
                if (!corner.IsFinite) return false;
                var local = Project(corner - origin, right, up, forward);
                if (!AddBounds(obstacleMin, obstacleMax, local[0], local[1], local[2])) return false;
            }
            for (var axis = 0; axis < 3; axis++)
                if (yawMax[axis] + travelMax[axis] + inflation < obstacleMin[axis] ||
                    yawMin[axis] + travelMin[axis] - inflation > obstacleMax[axis])
                    return true;
            return false;
        }

        private static bool AddYawBounds(double[] minimum, double[] maximum,
            double x, double y, double z, double angle)
        {
            if (!Finite(x) || !Finite(y) || !Finite(z) || !Finite(angle) || angle < 0 || angle >= Math.PI / 2)
                return false;
            if (!AddYawPoint(minimum, maximum, x, y, z, -angle) ||
                !AddYawPoint(minimum, maximum, x, y, z, 0) ||
                !AddYawPoint(minimum, maximum, x, y, z, angle)) return false;
            var phase = Math.Atan2(z, x);
            for (var turn = -2; turn <= 2; turn++)
            {
                var xCritical = phase + turn * Math.PI;
                var zCritical = phase - Math.PI / 2 + turn * Math.PI;
                if (xCritical >= -angle && xCritical <= angle &&
                    !AddYawPoint(minimum, maximum, x, y, z, xCritical)) return false;
                if (zCritical >= -angle && zCritical <= angle &&
                    !AddYawPoint(minimum, maximum, x, y, z, zCritical)) return false;
            }
            return true;
        }

        private static bool AddYawPoint(double[] minimum, double[] maximum,
            double x, double y, double z, double angle)
        {
            var sine = Math.Sin(angle);
            var cosine = Math.Cos(angle);
            return AddBounds(minimum, maximum, x * cosine + z * sine,
                y, z * cosine - x * sine);
        }

        private static bool AddBounds(double[] minimum, double[] maximum, double x, double y, double z)
        {
            if (!Finite(x) || !Finite(y) || !Finite(z)) return false;
            var values = new[] { x, y, z };
            for (var axis = 0; axis < 3; axis++)
            {
                minimum[axis] = Math.Min(minimum[axis], values[axis]);
                maximum[axis] = Math.Max(maximum[axis], values[axis]);
            }
            return true;
        }

        private static bool ValidBasis(TripwireVector3 right, TripwireVector3 up, TripwireVector3 forward)
            => right.IsFinite && up.IsFinite && forward.IsFinite &&
               Math.Abs(Dot(right, right) - 1) < 0.01 &&
               Math.Abs(Dot(up, up) - 1) < 0.01 &&
               Math.Abs(Dot(forward, forward) - 1) < 0.01 &&
               Math.Abs(Dot(right, up)) < 0.01 &&
               Math.Abs(Dot(right, forward)) < 0.01 &&
               Math.Abs(Dot(up, forward)) < 0.01;

        private static double[] Project(TripwireVector3 value, TripwireVector3 right,
            TripwireVector3 up, TripwireVector3 forward)
            => new[] { Dot(value, right), Dot(value, up), Dot(value, forward) };

        private static double Dot(TripwireVector3 a, TripwireVector3 b)
            => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        private static double Square(double value) => value * value;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
