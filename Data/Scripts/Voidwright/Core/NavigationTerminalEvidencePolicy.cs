namespace Voidwright.Core
{
    /// <summary>Bounds read-only heartbeat refresh after a navigation adapter reports arrival.</summary>
    public static class NavigationTerminalEvidencePolicy
    {
        // Keep exact-bound read-only evidence alive long enough for the host
        // to observe braking and its independent stationary arrival window.
        // The controller is terminal during this interval and cannot actuate.
        public const int MaximumRefreshTicks = 300;

        public static bool ShouldRefresh(bool isNavigation, bool isComplete, long arrivalTick, long currentTick)
        {
            if (!isNavigation || !isComplete || arrivalTick < 0 || currentTick < arrivalTick)
                return false;
            return currentTick - arrivalTick <= MaximumRefreshTicks;
        }

    }
}
