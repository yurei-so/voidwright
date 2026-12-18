namespace Voidwright.Core
{
    /// <summary>Controls whether route acquisition remains in the bounded hold phase.</summary>
    public static class NavigationRouteWaitPolicy
    {
        public static bool ShouldHoldForMap(bool currentRouteValid, bool withinWarmup)
            => !currentRouteValid && withinWarmup;
    }
}
