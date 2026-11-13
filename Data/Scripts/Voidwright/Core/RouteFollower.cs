using System;

namespace Voidwright.Core
{
    public enum GuidanceStatus { Tracking, Arrived, Invalid }

    public struct GuidanceCommand
    {
        public readonly GuidanceStatus Status;
        public readonly double Forward;
        public readonly double Right;
        public readonly double Up;
        public readonly double Yaw;

        public GuidanceCommand(GuidanceStatus status, double forward, double right, double up, double yaw)
        {
            Status = status;
            Forward = Clamp(forward);
            Right = Clamp(right);
            Up = Clamp(up);
            Yaw = Clamp(yaw);
        }

        private static double Clamp(double value)
        {
            if (double.IsNaN(value) || double.IsInfinity(value)) return 0;
            if (value < -1) return -1;
            if (value > 1) return 1;
            return value;
        }
    }

    /// <summary>
    /// Converts a target expressed in vehicle-local coordinates into a bounded,
    /// actuator-neutral guidance command. Game-facing adapters remain responsible
    /// for applying this intent to wheels or thrusters.
    /// </summary>
    public sealed class RouteFollower
    {
        public GuidanceCommand FollowLocalTarget(
            MobilityClass mobility,
            double rightMeters,
            double upMeters,
            double forwardMeters,
            double forwardSpeed,
            double maximumSpeed,
            double arrivalRadius)
        {
            if (!Finite(rightMeters) || !Finite(upMeters) || !Finite(forwardMeters) ||
                !Finite(forwardSpeed) || !Finite(maximumSpeed) || !Finite(arrivalRadius) ||
                maximumSpeed <= 0 || arrivalRadius < 0)
                return new GuidanceCommand(GuidanceStatus.Invalid, 0, 0, 0, 0);

            // Ground vehicles can only close distance in the ground plane. GPS
            // markers and recorded points may sit above/below the wheel plane,
            // so vertical offset must not make a land arrival unreachable.
            var groundDistance = Math.Sqrt((rightMeters * rightMeters) +
                                           (forwardMeters * forwardMeters));
            var distance = mobility == MobilityClass.Air
                ? Math.Sqrt((groundDistance * groundDistance) + (upMeters * upMeters))
                : groundDistance;
            if (distance <= arrivalRadius)
                return new GuidanceCommand(GuidanceStatus.Arrived, 0, 0, 0, 0);

            if (mobility == MobilityClass.Air)
            {
                var speedScale = SpeedScale(forwardSpeed, maximumSpeed);
                return new GuidanceCommand(
                    GuidanceStatus.Tracking,
                    (forwardMeters / distance) * speedScale,
                    (rightMeters / distance) * speedScale,
                    (upMeters / distance) * speedScale,
                    Math.Atan2(rightMeters, forwardMeters) / Math.PI);
            }

            var heading = Math.Atan2(rightMeters, forwardMeters);
            var yaw = Clamp(heading / (Math.PI / 2));
            var alignment = Math.Max(0, 1 - Math.Abs(yaw));
            var approach = Math.Min(1, groundDistance / Math.Max(arrivalRadius * 4, 1));
            var landSpeedScale = SpeedScale(forwardSpeed, maximumSpeed);
            // Distance tapering is for acceleration. Multiplying a negative
            // speed correction by the same taper suppresses braking exactly
            // where the vehicle needs it most, causing it to enter the arrival
            // radius with excess momentum. Keep bounded reverse-torque braking
            // independent of target distance and heading alignment.
            var throttle = landSpeedScale < 0
                ? landSpeedScale
                : alignment * approach * landSpeedScale;
            return new GuidanceCommand(GuidanceStatus.Tracking, throttle, 0, 0, yaw);
        }

        private static double SpeedScale(double speed, double maximumSpeed)
        {
            if (speed <= 0) return 1;
            return Clamp((maximumSpeed - speed) / maximumSpeed);
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);

        private static double Clamp(double value)
        {
            if (value < -1) return -1;
            if (value > 1) return 1;
            return value;
        }
    }
}
