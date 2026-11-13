namespace Voidwright.Core
{
    /// <summary>
    /// Keeps bounded LAND navigation inside a cumulative path-length budget.
    /// The stop threshold reserves distance for braking and passive coast.
    /// </summary>
    public static class NavigationPathBudgetPolicy
    {
        // The current W Yellow recovery ledger has less than 3 m of reverse
        // allowance remaining. Keep host and mod on the same smaller run cap.
        public const double MaximumPathMeters = 2.3;
        public const double StoppingReserveMeters = 0.5;

        public static bool ShouldBeginStopping(double cumulativePathMeters,
            double maximumPathMeters, double stoppingReserveMeters)
        {
            if (!Finite(cumulativePathMeters) || !Finite(maximumPathMeters) ||
                !Finite(stoppingReserveMeters) || cumulativePathMeters < 0 ||
                maximumPathMeters <= 0 || stoppingReserveMeters < 0 ||
                stoppingReserveMeters >= maximumPathMeters)
                return true;

            return cumulativePathMeters >= maximumPathMeters - stoppingReserveMeters;
        }

        private static bool Finite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }
}
