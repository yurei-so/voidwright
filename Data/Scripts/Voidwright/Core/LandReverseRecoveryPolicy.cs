using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Exact-W permission and bounded decision for an autonomous backing arc.
    /// The caller must independently validate the complete rear swept path on
    /// every dispatch tick and use the ordinary run path and stop budget.
    /// </summary>
    public static class LandReverseRecoveryPolicy
    {
        public const double MaximumReversePathMeters = 2.0;
        public const double MaximumRunPathAtEntryMeters = 0.25;
        // The neutral handbrake hold can accrue suspension path jitter after
        // entry was accepted. The live rear sweep and stop gates still apply.
        public const double MaximumRunPathAfterHoldMeters = 0.5;
        // The commanded travel target remains 0.1 m/s. W's suspension adds
        // vertical velocity to the reported 3D speed during a slow backing arc.
        public const double MaximumReportedSpeedMetersPerSecond = 0.15;
        public const int MaximumStationaryHoldTicks = 600;
        public const int StationarySampleIntervalTicks = 30;
        public const int RequiredStationarySamples = 3;
        public const double MaximumHoldSpeedMetersPerSecond = 0.05;
        public const double MaximumHoldPoseDeltaMeters = 0.02;

        public static double[] CandidateHeadingsRadians(double routeHeadingRadians)
        {
            if (double.IsNaN(routeHeadingRadians) || double.IsInfinity(routeHeadingRadians))
                return new double[0];
            if (Math.Abs(routeHeadingRadians) < 0.03)
                return new[] { 0.0, -Math.PI / 6.0, Math.PI / 6.0,
                    -Math.PI / 4.0, Math.PI / 4.0 };
            var side = Math.Sign(routeHeadingRadians);
            return new[] { side * Math.PI / 4.0, side * Math.PI / 6.0,
                0.0, -side * Math.PI / 6.0, -side * Math.PI / 4.0 };
        }

        // W's current Yellow approach is trapped against the lower obstacle row.
        // Its previously selected right-hand backing arc returned to the same
        // pose. A left-hand, full-steering arc backs toward Green and changes
        // the pose from which the forward route is evaluated. Each candidate
        // still needs a complete live rear sweep and wheel-support proof.
        public static double[] GreenSideEscapeHeadingsRadians()
            => new[] { Math.PI / 4.0, Math.PI / 24.0, 0.0,
                -Math.PI / 24.0, -Math.PI / 4.0 };

        public static bool IsStationaryHoldSample(double speed, double poseDelta)
            => Finite(speed) && speed >= 0 && speed <= MaximumHoldSpeedMetersPerSecond &&
               Finite(poseDelta) && poseDelta >= 0 && poseDelta <= MaximumHoldPoseDeltaMeters;

        public static bool IsAuthorized(string fixtureId, double x, double y, double z,
            double maximumSpeed, double arrivalRadius, int timeoutTicks)
        {
            if (fixtureId != "12cc7136a467f8291fa9b515cb57254d" ||
                maximumSpeed != 0.1 || arrivalRadius != 3.1 ||
                timeoutTicks < 60 || timeoutTicks > 3600) return false;
            return (x == 7575.6 && y == 8731.18 && z == -16204.47) ||
                   (x == 7635.9 && y == 8793.25 && z == -16179.98) ||
                   (x == 7693.85 && y == 8728.5 && z == -16156.82) ||
                   (x == 7633.4 && y == 8665.83 && z == -16181.37);
        }

        public static bool CanEnter(bool granted, VehicleClearanceResult forward,
            VehicleClearanceResult rear, double runPathMeters, double reportedSpeed,
            int priorAttempts, bool afterStationaryHold = false)
            => granted && priorAttempts == 0 && Finite(runPathMeters) &&
               runPathMeters >= 0 && runPathMeters <= (afterStationaryHold
                   ? MaximumRunPathAfterHoldMeters : MaximumRunPathAtEntryMeters) &&
               SafeSpeed(reportedSpeed) &&
               (forward != null &&
                forward.Status == VehicleClearanceStatus.Blocked &&
                (forward.ReasonCode == "swept_envelope_intersects_obstacle" ||
                 forward.ReasonCode == "previously_attempted_forward_route")) &&
               VehicleAwareClearancePolicy.IsMotionPermitted(rear);

        public static bool CanContinue(bool granted, VehicleClearanceResult rear,
            double reversePathMeters, double runPathMeters, double reportedSpeed)
            => granted && VehicleAwareClearancePolicy.IsMotionPermitted(rear) &&
               Finite(reversePathMeters) && reversePathMeters >= 0 &&
               reversePathMeters < MaximumReversePathMeters &&
               Finite(runPathMeters) && runPathMeters >= 0 && runPathMeters < 2.5 &&
               SafeSpeed(reportedSpeed);

        private static bool SafeSpeed(double speed)
            => Finite(speed) && speed <= MaximumReportedSpeedMetersPerSecond && speed >= 0;

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
