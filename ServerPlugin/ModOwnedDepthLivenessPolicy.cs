using Voidwright.Core;

namespace Voidwright.ServerPlugin
{
    /// <summary>Maps an exact-operation mod liveness result to a terminal host receipt.</summary>
    public static class ModOwnedDepthLivenessPolicy
    {
        public static bool IsExactOperationTerrainVerificationHold(VoidwrightSessionLiveness liveness,
            bool fresh, string expectedSessionId, string expectedRunId, string expectedOperationId,
            long latestBoundHeartbeatTick)
        {
            // The mod publishes liveness after its controller update, while the
            // host may read the next heartbeat first. Permit one publication
            // interval of skew only for a physically verified neutral hold.
            var minimumHoldTick = latestBoundHeartbeatTick >= 10
                ? latestBoundHeartbeatTick - 10 : 0;
            if (!fresh || liveness == null || liveness.PreflightState != "running" ||
                latestBoundHeartbeatTick < 0 || !liveness.IsBoundToOperation(expectedSessionId,
                    expectedRunId, expectedOperationId, minimumHoldTick))
                return false;

            var reason = liveness.TerminalReason ?? string.Empty;
            return reason.StartsWith("terrain observation UNKNOWN; wheels neutralized and exact-controller handbrake latched;",
                       System.StringComparison.Ordinal) ||
                   reason.StartsWith("terrain verification SAFE_HOLD stationary samples=",
                       System.StringComparison.Ordinal) ||
                   reason.StartsWith("terrain verification SAFE_HOLD is waiting for finite fresh pose and speed",
                       System.StringComparison.Ordinal) ||
                   reason.StartsWith("terrain SAFE_HOLD verified stationary; acquiring new pose, sensing, and complete swept-path evidence",
                       System.StringComparison.Ordinal) ||
                   reason.StartsWith("confirmed forward obstacle; neutral brake hold before fresh rear swept-path revalidation",
                       System.StringComparison.Ordinal) ||
                   reason.StartsWith("bounded reverse recovery waiting for stationary brake samples=",
                       System.StringComparison.Ordinal) ||
                   reason.StartsWith("stationary reverse hold verified; acquiring fresh pose and complete rear path evidence",
                       System.StringComparison.Ordinal);
        }

        public static bool CanUseTerrainVerificationHostHandoff(VoidwrightSessionLiveness liveness,
            bool fresh, string expectedSessionId, string expectedRunId, string expectedOperationId,
            long latestBoundHeartbeatTick, MovementPreflight hostPreflight,
            bool exactPhysicalSafeHoldVerified)
        {
            return exactPhysicalSafeHoldVerified && hostPreflight != null &&
                hostPreflight.HasOnlyFailedChecks("controller_readiness") &&
                IsExactOperationTerrainVerificationHold(liveness, fresh, expectedSessionId,
                    expectedRunId, expectedOperationId, latestBoundHeartbeatTick);
        }

        public static bool IsSafeWNavigationTerrainHoldPhysicalState(bool exactWBinding,
            bool controllerReady, bool exactFourWheelMap, bool gridHandbrakeActive,
            bool allWheelHandbrakesActive, bool wheelOverridesNeutral, bool operatorFree,
            bool autopilotDisabled, double reportedSpeedMps, double physicsSpeedMps,
            double maximumSpeedMps, bool boundedReverseBrakeTransition = false)
        {
            if (!exactWBinding || !controllerReady || !exactFourWheelMap ||
                !gridHandbrakeActive || !allWheelHandbrakesActive || !wheelOverridesNeutral ||
                !operatorFree || !autopilotDisabled || !Finite(reportedSpeedMps) ||
                !Finite(physicsSpeedMps) || !Finite(maximumSpeedMps) ||
                maximumSpeedMps < 0.1 || maximumSpeedMps > 0.8)
                return false;
            var holdSpeedCeiling = boundedReverseBrakeTransition
                ? System.Math.Min(0.2, maximumSpeedMps + 0.1)
                : maximumSpeedMps + 0.02;
            return reportedSpeedMps >= 0 && physicsSpeedMps >= 0 &&
                   reportedSpeedMps <= holdSpeedCeiling &&
                   physicsSpeedMps <= holdSpeedCeiling;
        }

        private static bool Finite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }

        public static bool TryGetTerminalFailure(VoidwrightSessionLiveness liveness,
            bool fresh, string expectedSessionId, string expectedRunId, string expectedOperationId,
            long latestBoundHeartbeatTick, out string status)
        {
            status = string.Empty;
            if (!fresh || liveness == null || latestBoundHeartbeatTick < 0 ||
                !liveness.IsBoundToOperation(expectedSessionId, expectedRunId,
                    expectedOperationId, latestBoundHeartbeatTick))
                return false;

            switch (liveness.PreflightState)
            {
                case "running":
                case "complete":
                    return false;
                case "timeout":
                case "depth-path-budget":
                case "preflight-blocked":
                case "error":
                    status = liveness.PreflightState;
                    return true;
                case "inactive":
                    status = "preflight-blocked";
                    return true;
                default:
                    status = "error";
                    return true;
            }
        }

        public static bool IsExactOperationCompletion(VoidwrightSessionLiveness liveness,
            bool fresh, string expectedSessionId, string expectedRunId, string expectedOperationId,
            long latestBoundHeartbeatTick)
        {
            return fresh && liveness != null && liveness.PreflightState == "complete" &&
                latestBoundHeartbeatTick >= 0 && liveness.IsBoundToOperation(expectedSessionId,
                    expectedRunId, expectedOperationId, latestBoundHeartbeatTick);
        }

        public static bool IsExactOperationArrivalSettling(VoidwrightSessionLiveness liveness,
            bool fresh, string expectedSessionId, string expectedRunId, string expectedOperationId,
            long latestBoundHeartbeatTick)
        {
            // The mod publishes the running state before it publishes its richer
            // settle reason. The caller must independently verify the exact
            // stationary, handbraked physical state before accepting this handoff.
            var reason = liveness == null ? string.Empty : liveness.TerminalReason ?? string.Empty;
            return fresh && liveness != null && liveness.PreflightState == "running" &&
                (reason.Length == 0 || reason.StartsWith("arrival settling;", System.StringComparison.Ordinal) ||
                 reason.StartsWith("path budget settling;", System.StringComparison.Ordinal)) &&
                latestBoundHeartbeatTick >= 0 && liveness.IsBoundToOperation(expectedSessionId,
                    expectedRunId, expectedOperationId, latestBoundHeartbeatTick);
        }

        public static bool ShouldReapplyNavigationBrakesForArrivalSettle(
            VoidwrightSessionLiveness liveness, bool fresh, string expectedSessionId,
            string expectedRunId, string expectedOperationId, long latestBoundHeartbeatTick,
            bool navigationBrakesReleased)
        {
            var reason = liveness == null ? string.Empty : liveness.TerminalReason ?? string.Empty;
            return navigationBrakesReleased && fresh && liveness != null &&
                liveness.PreflightState == "running" &&
                (reason.StartsWith("arrival settling;", System.StringComparison.Ordinal) ||
                 reason.StartsWith("path budget settling;", System.StringComparison.Ordinal)) &&
                latestBoundHeartbeatTick >= 0 && liveness.IsBoundToOperation(expectedSessionId,
                    expectedRunId, expectedOperationId, latestBoundHeartbeatTick);
        }
    }
}
