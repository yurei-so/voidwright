namespace Voidwright.Core
{
    /// <summary>Classifies an absent approval artifact while a valid mod heartbeat awaits host review.</summary>
    public static class HostApprovalWaitPolicy
    {
        public const int DefaultHostApprovalWaitTicks = 120;
        // The W brake-preparation lane needs twelve consecutive fresh transform
        // samples on each of four independent suspension grids. A live W run
        // exhausted 3600 preflight ticks with the best complete-assembly
        // stationary streak at only 7 of the required 12 samples. Allow a longer bounded
        // brake-settle window while keeping every stability and brake predicate
        // unchanged; the movement command retains its separate timeout.
        public const int NavigationHostApprovalWaitTicks = 6000;

        public static int MaximumWaitTicks(string action)
        {
            return string.Equals(action, "drive-to-coordinate-depth", System.StringComparison.Ordinal)
                ? NavigationHostApprovalWaitTicks : DefaultHostApprovalWaitTicks;
        }

        /// <summary>
        /// Gives navigation's actuator-free host/brake readiness handshake its
        /// own bounded window. The command timeout still bounds the movement
        /// phase after authorization succeeds.
        /// </summary>
        public static int MaximumPreflightTicks(string action, int commandTimeoutTicks)
        {
            if (commandTimeoutTicks <= 0) return commandTimeoutTicks;
            return string.Equals(action, "drive-to-coordinate-depth", System.StringComparison.Ordinal)
                ? NavigationHostApprovalWaitTicks : commandTimeoutTicks;
        }

        /// <summary>Applies the preflight ceiling before approval, then the original command budget after it.</summary>
        public static bool HasOperationTimedOut(string action, long currentTick, long operationStartTick,
            long movementStartTick, int commandTimeoutTicks)
        {
            var started = movementStartTick >= 0 ? movementStartTick : operationStartTick;
            var limit = movementStartTick >= 0 ? commandTimeoutTicks :
                MaximumPreflightTicks(action, commandTimeoutTicks);
            return MovementPreflight.HasOperationTimedOut(currentTick, started, limit);
        }

        public static bool HasExceededWait(string action, long elapsedTicks)
        {
            return elapsedTicks > MaximumWaitTicks(action);
        }

        public static bool IsTransientAbsence(bool heartbeatValid, string exceptionType)
        {
            return IsPending(heartbeatValid, exceptionType, null);
        }

        /// <summary>
        /// A missing approval or an observed zero-byte revocation is pending only
        /// while the exact current mod heartbeat is valid. Non-empty malformed
        /// approvals and unrelated I/O failures remain hard rejections.
        /// </summary>
        public static bool IsPending(bool heartbeatValid, string exceptionType, int? artifactLength)
        {
            if (!heartbeatValid) return false;
            if (exceptionType == "FileNotFoundException") return true;
            return string.IsNullOrEmpty(exceptionType) && artifactLength.HasValue && artifactLength.Value == 0;
        }
    }
}
