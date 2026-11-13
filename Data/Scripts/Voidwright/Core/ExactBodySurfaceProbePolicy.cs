namespace Voidwright.Core
{
    /// <summary>
    /// Bounds exact body-surface diagnostics to a small batch per observation.
    /// </summary>
    public static class ExactBodySurfaceProbePolicy
    {
        public const int MaximumQueriesPerObservation = 16;

        public static bool ShouldAttempt(int attemptedThisObservation, bool rootGridAvailable)
        {
            return rootGridAvailable && attemptedThisObservation >= 0 &&
                   attemptedThisObservation < MaximumQueriesPerObservation;
        }
    }
}
