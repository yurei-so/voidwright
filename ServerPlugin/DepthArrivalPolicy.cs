using System;

namespace Voidwright.ServerPlugin
{
    /// <summary>
    /// Converts a world-space arrival radius into the ground-plane radius a
    /// wheeled controller can actually close, and verifies the full 3D radius.
    /// </summary>
    internal static class DepthArrivalPolicy
    {
        public const double StationarySpeedLimitMetersPerSecond = 0.02;
        // Dedicated-server physics velocity can briefly disagree with the
        // observed W grid transform. Accept that known readback jitter only
        // when a fresh, independent position-derived speed is within the
        // stationary limit; without it, retain the strict reported-speed gate.
        public const double MaximumReportedSpeedWithPositionSampleMetersPerSecond = 0.08;
        public const double StationaryPositionPathLimitMeters = 0.02;
        public const double StationaryRotationPathLimitRadians = 0.01;
        public const long MinimumStationaryWindowTicks = 30;
        public const int ArrivalVerificationGraceTicks = 900;

        public static bool HasArrivalVerificationTimedOut(long elapsedTicks)
            => elapsedTicks >= ArrivalVerificationGraceTicks;

        public static bool IsNewHostSample(long hostUpdateTick, long lastHostUpdateTick)
            => hostUpdateTick >= 0 && hostUpdateTick > lastHostUpdateTick;

        /// <summary>
        /// After the mod publishes an exact operation-bound terminal arrival,
        /// its per-tick sensor heartbeat stops. The host may then verify the
        /// physical stop from live controller telemetry while the liveness
        /// record remains fresh and bound to that same operation. An ordinary
        /// running heartbeat must never start host arrival braking.
        /// </summary>
        public static bool HasCurrentArrivalEvidence(bool freshBoundHeartbeat,
            bool exactOperationCompletion)
            => exactOperationCompletion;

        public static bool IsStableArrival(
            double distanceMeters,
            double speedMetersPerSecond,
            double arrivalRadiusMeters,
            double maximumSpeedMetersPerSecond,
            bool actuatorsNeutral,
            bool freshBoundHeartbeat)
        {
            if (!Finite(distanceMeters) || !Finite(speedMetersPerSecond) ||
                !Finite(arrivalRadiusMeters) || !Finite(maximumSpeedMetersPerSecond) ||
                distanceMeters < 0 || speedMetersPerSecond < 0 || arrivalRadiusMeters <= 0 ||
                maximumSpeedMetersPerSecond <= 0 || !actuatorsNeutral || !freshBoundHeartbeat)
                return false;

            var stableSpeedLimit = Math.Min(StationarySpeedLimitMetersPerSecond,
                maximumSpeedMetersPerSecond);
            return distanceMeters <= arrivalRadiusMeters && speedMetersPerSecond <= stableSpeedLimit;
        }

        public static bool IsStableArrival(
            double distanceMeters,
            double reportedSpeedMetersPerSecond,
            bool positionSpeedFresh,
            double positionSpeedMetersPerSecond,
            double arrivalRadiusMeters,
            double maximumSpeedMetersPerSecond,
            bool actuatorsNeutral,
            bool freshBoundHeartbeat)
        {
            if (!Finite(distanceMeters) || !Finite(reportedSpeedMetersPerSecond) ||
                !Finite(arrivalRadiusMeters) || !Finite(maximumSpeedMetersPerSecond) ||
                distanceMeters < 0 || reportedSpeedMetersPerSecond < 0 || arrivalRadiusMeters <= 0 ||
                maximumSpeedMetersPerSecond <= 0 || !actuatorsNeutral || !freshBoundHeartbeat)
                return false;

            var stableSpeedLimit = Math.Min(StationarySpeedLimitMetersPerSecond,
                maximumSpeedMetersPerSecond);
            if (distanceMeters > arrivalRadiusMeters) return false;
            if (!positionSpeedFresh) return reportedSpeedMetersPerSecond <= stableSpeedLimit;
            return Finite(positionSpeedMetersPerSecond) && positionSpeedMetersPerSecond >= 0 &&
                   positionSpeedMetersPerSecond <= stableSpeedLimit &&
                   reportedSpeedMetersPerSecond <= MaximumReportedSpeedWithPositionSampleMetersPerSecond;
        }

        public static bool ShouldContinueBrakingForArrival(
            bool depthMode,
            double planarSpeedMetersPerSecond,
            double reportedSpeedMetersPerSecond,
            bool positionSpeedFresh,
            double positionSpeedMetersPerSecond)
        {
            if (!Finite(planarSpeedMetersPerSecond) || planarSpeedMetersPerSecond < 0 ||
                !Finite(reportedSpeedMetersPerSecond) || reportedSpeedMetersPerSecond < 0)
                return true;
            if (!depthMode) return planarSpeedMetersPerSecond > 0.05;
            if (!positionSpeedFresh)
                return reportedSpeedMetersPerSecond > StationarySpeedLimitMetersPerSecond;
            return !Finite(positionSpeedMetersPerSecond) || positionSpeedMetersPerSecond < 0 ||
                   positionSpeedMetersPerSecond > StationarySpeedLimitMetersPerSecond ||
                   reportedSpeedMetersPerSecond > MaximumReportedSpeedWithPositionSampleMetersPerSecond;
        }

        public static bool HasStationaryPoseWindow(long elapsedTicks,
            double positionPathMeters, double rotationPathRadians)
        {
            return elapsedTicks >= MinimumStationaryWindowTicks &&
                IsStationaryPosePathWithinBounds(elapsedTicks, positionPathMeters, rotationPathRadians);
        }

        public static bool IsStationaryPosePathWithinBounds(long elapsedTicks,
            double positionPathMeters, double rotationPathRadians)
        {
            return elapsedTicks >= 0 &&
                Finite(positionPathMeters) && positionPathMeters >= 0 &&
                positionPathMeters <= Math.Min(StationaryPositionPathLimitMeters,
                    StationarySpeedLimitMetersPerSecond * elapsedTicks / 60.0) &&
                Finite(rotationPathRadians) && rotationPathRadians >= 0 &&
                rotationPathRadians <= StationaryRotationPathLimitRadians;
        }

        public static bool TryGetPlanarRadius(
            double worldRadiusMeters,
            double verticalErrorMeters,
            out double planarRadiusMeters)
        {
            planarRadiusMeters = 0;
            if (!Finite(worldRadiusMeters) || !Finite(verticalErrorMeters) || worldRadiusMeters < 0)
                return false;

            var vertical = Math.Abs(verticalErrorMeters);
            if (vertical > worldRadiusMeters) return false;

            var remainingSquared = (worldRadiusMeters - vertical) * (worldRadiusMeters + vertical);
            planarRadiusMeters = Math.Sqrt(Math.Max(0, remainingSquared));
            return true;
        }

        public static bool IsWithinWorldRadius(
            double planarDistanceMeters,
            double verticalErrorMeters,
            double worldRadiusMeters)
        {
            if (!Finite(planarDistanceMeters) || !Finite(verticalErrorMeters) ||
                !Finite(worldRadiusMeters) || planarDistanceMeters < 0 || worldRadiusMeters < 0)
                return false;

            var vertical = Math.Abs(verticalErrorMeters);
            return vertical <= worldRadiusMeters &&
                   planarDistanceMeters <= worldRadiusMeters &&
                   (planarDistanceMeters * planarDistanceMeters + vertical * vertical) <=
                   worldRadiusMeters * worldRadiusMeters;
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
