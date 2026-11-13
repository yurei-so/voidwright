using System;

namespace Voidwright.Core
{
    /// <summary>Bounded stationary evidence required before a LAND arrival completes.</summary>
    public static class LandArrivalSettlePolicy
    {
        public const int SampleIntervalTicks = 20;
        // Brake-only time after movement timeout; it grants no translation.
        public const int MaximumSettleWindowTicks = 240;
        public const int RequiredStableSamples = 4;
        public const long MinimumStationaryWindowTicks = 60;
        public const double MaximumPositionSpeedMetersPerSecond = 0.02;
        public const double MaximumReportedSpeedMetersPerSecond = 0.08;
        public const double MaximumPositionStepMeters = 0.02;
        public const double MaximumRotationStepRadians = 0.01;

        public static bool ShouldLatchParkingBrake(bool isDepthNavigation, bool completedArrival)
        {
            return isDepthNavigation && !completedArrival;
        }

        public static bool IsSampleDue(long tick, long lastSampleTick)
        {
            return tick >= 0 && (lastSampleTick < 0 ||
                tick - lastSampleTick >= SampleIntervalTicks);
        }

        public static bool IsStableSample(double distanceToTargetMeters,
            double arrivalRadiusMeters, double reportedSpeedMetersPerSecond,
            double positionSpeedMetersPerSecond, double positionStepMeters,
            double rotationStepRadians, bool wheelOverridesNeutral,
            bool handBrakeApplied)
        {
            return Finite(distanceToTargetMeters) && Finite(arrivalRadiusMeters) &&
                Finite(reportedSpeedMetersPerSecond) && Finite(positionSpeedMetersPerSecond) &&
                Finite(positionStepMeters) && Finite(rotationStepRadians) &&
                distanceToTargetMeters >= 0 && arrivalRadiusMeters > 0 &&
                reportedSpeedMetersPerSecond >= 0 && positionSpeedMetersPerSecond >= 0 &&
                positionStepMeters >= 0 && rotationStepRadians >= 0 &&
                distanceToTargetMeters <= arrivalRadiusMeters &&
                reportedSpeedMetersPerSecond <= MaximumReportedSpeedMetersPerSecond &&
                positionSpeedMetersPerSecond <= MaximumPositionSpeedMetersPerSecond &&
                positionStepMeters <= MaximumPositionStepMeters &&
                rotationStepRadians <= MaximumRotationStepRadians &&
                wheelOverridesNeutral && handBrakeApplied;
        }

        public static bool IsConfirmed(int stableSamples, long stationaryWindowTicks)
        {
            return stableSamples >= RequiredStableSamples &&
                stationaryWindowTicks >= MinimumStationaryWindowTicks;
        }

        public static bool HasTimedOut(long currentTick, long settleStartedTick)
        {
            return currentTick < 0 || settleStartedTick < 0 ||
                currentTick - settleStartedTick >= MaximumSettleWindowTicks;
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
