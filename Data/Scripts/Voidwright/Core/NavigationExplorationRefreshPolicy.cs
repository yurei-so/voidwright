namespace Voidwright.Core
{
    /// <summary>Bounds route-refresh work while an exploration frontier is active.</summary>
    public static class NavigationExplorationRefreshPolicy
    {
        public const int MinimumNewObservedCells = 256;
        public const int MinimumTicksBetweenAttempts = 120;

        public static bool ShouldAttempt(bool explorationPlan, int observedCells,
            int observedCellsAtLastAttempt, long ticksSinceLastAttempt)
        {
            return explorationPlan && observedCells >= 0 && observedCellsAtLastAttempt >= 0 &&
                   observedCells - observedCellsAtLastAttempt >= MinimumNewObservedCells &&
                   ticksSinceLastAttempt >= MinimumTicksBetweenAttempts;
        }
    }
}
