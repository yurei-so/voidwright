using System;

namespace Voidwright.Core
{
    public enum NavigationStartupSettleDecision
    {
        Waiting,
        Settled,
        TimedOut
    }

    /// <summary>Bounded, actuator-free startup settling for ordinary LAND navigation.</summary>
    public static class NavigationStartupSettlePolicy
    {
        public const int StableSamplesRequired = 12;
        public const int SampleIntervalTicks = 10;
        // A 300-tick navigation command previously received only a 100-tick
        // startup window, which cannot collect 12 distinct samples at this
        // cadence. Keep a bounded recovery margin without changing any motion
        // predicate or allowing actuators during startup settling.
        public const int MinimumWaitTicks = StableSamplesRequired * SampleIntervalTicks + 60;
        // Keep startup actuator-free while the vehicle's velocity readings
        // settle. Live W showed occasional reported-speed spikes above the
        // existing 0.08 m/s bound while fresh pose-derived speed stayed below
        // 0.01 m/s; the old two-second deadline expired before twelve later
        // bounded samples could accumulate. The speed predicates are unchanged.
        public const int MaximumWaitTicks = 300;
        public const double MaximumReportedSpeedWithFreshPositionSample = 0.08;
        public const double MaximumStableSpeed = 0.05;

        public static int WaitLimitTicks(int commandTimeoutTicks)
        {
            if (commandTimeoutTicks <= 0) return 0;
            return Math.Min(MaximumWaitTicks,
                Math.Max(MinimumWaitTicks, commandTimeoutTicks / 3));
        }

        public static bool IsStable(double reportedSpeed, bool positionVelocityFresh,
            double positionDerivedSpeed)
        {
            if (!Finite(reportedSpeed) || reportedSpeed < 0) return false;
            if (!positionVelocityFresh) return reportedSpeed <= MaximumStableSpeed;
            return Finite(positionDerivedSpeed) && positionDerivedSpeed >= 0 &&
                   positionDerivedSpeed <= MaximumStableSpeed &&
                   reportedSpeed <= MaximumReportedSpeedWithFreshPositionSample;
        }

        public static bool HasTimedOut(long currentTick, long startTick, int timeoutTicks)
        {
            return startTick >= 0 && currentTick >= startTick && timeoutTicks > 0 &&
                   currentTick - startTick >= timeoutTicks;
        }

        private static bool Finite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }

    /// <summary>Counts distinct simulation samples and resets on renewed motion.</summary>
    public sealed class NavigationStartupSettleGate
    {
        private long startTick = -1;
        private long lastSampleTick = -1;
        private int stableSamples;

        public int StableSamples { get { return stableSamples; } }

        public NavigationStartupSettleDecision Observe(long simulationTick, double reportedSpeed,
            int timeoutTicks)
            => Observe(simulationTick, reportedSpeed, false, double.NaN, timeoutTicks);

        public NavigationStartupSettleDecision Observe(long simulationTick, double reportedSpeed,
            bool positionVelocityFresh, double positionDerivedSpeed, int timeoutTicks)
        {
            if (simulationTick < 0 || timeoutTicks <= 0)
                return NavigationStartupSettleDecision.TimedOut;
            if (startTick < 0) startTick = simulationTick;
            if (simulationTick > lastSampleTick)
            {
                stableSamples = NavigationStartupSettlePolicy.IsStable(
                    reportedSpeed, positionVelocityFresh, positionDerivedSpeed) ? stableSamples + 1 : 0;
                lastSampleTick = simulationTick;
            }
            if (stableSamples >= NavigationStartupSettlePolicy.StableSamplesRequired)
                return NavigationStartupSettleDecision.Settled;
            return NavigationStartupSettlePolicy.HasTimedOut(simulationTick, startTick, timeoutTicks)
                ? NavigationStartupSettleDecision.TimedOut
                : NavigationStartupSettleDecision.Waiting;
        }
    }
}
