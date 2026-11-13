using System;

namespace Voidwright.Core
{
    public enum LandMissionProgressStatus
    {
        Observe,
        Productive,
        Stalled,
        NoGoalProgress,
        Invalid
    }

    /// <summary>
    /// Uses bounded windows sized from the existing host no-motion timeout
    /// (180 simulation ticks) and the prior live W turn response (~0.07 rad/m).
    /// Goal distance may rise during a turn; improving target bearing is also
    /// accepted as useful progress.
    /// </summary>
    public static class LandMissionProgressPolicy
    {
        public const int NoMotionWindowTicks = 180;
        public const int GoalProgressWindowTicks = 600;
        public const double NoMotionPathMeters = 0.05;
        public const double StationarySpeedMps = 0.02;
        public const double GoalProgressPathMeters = 0.25;
        public const double MinimumDistanceImprovementMeters = 0.05;
        public const double MinimumBearingImprovementRadians = 0.015;

        public static LandMissionProgressStatus Evaluate(long elapsedTicks, double pathDeltaMeters,
            double peakSpeedMetersPerSecond, double startGoalDistanceMeters,
            double currentGoalDistanceMeters, double startAbsoluteBearingRadians,
            double currentAbsoluteBearingRadians)
        {
            if (elapsedTicks < 0 || !Finite(pathDeltaMeters) || !Finite(peakSpeedMetersPerSecond) ||
                !Finite(startGoalDistanceMeters) || !Finite(currentGoalDistanceMeters) ||
                !Finite(startAbsoluteBearingRadians) || !Finite(currentAbsoluteBearingRadians) ||
                pathDeltaMeters < 0 || peakSpeedMetersPerSecond < 0 ||
                startGoalDistanceMeters < 0 || currentGoalDistanceMeters < 0)
                return LandMissionProgressStatus.Invalid;

            if (elapsedTicks >= NoMotionWindowTicks && pathDeltaMeters < NoMotionPathMeters &&
                peakSpeedMetersPerSecond < StationarySpeedMps)
                return LandMissionProgressStatus.Stalled;

            var distanceImprovement = startGoalDistanceMeters - currentGoalDistanceMeters;
            var bearingImprovement = Math.Abs(startAbsoluteBearingRadians) - Math.Abs(currentAbsoluteBearingRadians);
            if (distanceImprovement >= MinimumDistanceImprovementMeters ||
                bearingImprovement >= MinimumBearingImprovementRadians)
                return LandMissionProgressStatus.Productive;

            if (elapsedTicks >= GoalProgressWindowTicks && pathDeltaMeters >= GoalProgressPathMeters)
                return LandMissionProgressStatus.NoGoalProgress;
            return LandMissionProgressStatus.Observe;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
