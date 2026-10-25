namespace Voidwright.Core
{
    /// <summary>
    /// Adds a narrow hysteresis band around the navigation speed cap. Keeping
    /// the release point near the cap avoids holding the parking brake until
    /// the vehicle nearly stops after a brief overspeed sample.
    /// </summary>
    public static class NavigationSpeedBrakePolicy
    {
        public static bool ShouldApply(double speedMetersPerSecond,
            double maximumSpeedMetersPerSecond, bool currentlyBraking)
        {
            if (!Finite(speedMetersPerSecond) || !Finite(maximumSpeedMetersPerSecond) ||
                speedMetersPerSecond < 0 || maximumSpeedMetersPerSecond <= 0)
                return true;

            var engageMargin = MathMin(0.25, maximumSpeedMetersPerSecond * 0.10);
            var releaseMargin = MathMin(0.50, maximumSpeedMetersPerSecond * 0.20);
            var engageAt = MathMax(0.05, maximumSpeedMetersPerSecond - engageMargin);
            var releaseAt = MathMax(0.05, maximumSpeedMetersPerSecond - releaseMargin);
            return speedMetersPerSecond >= engageAt ||
                (currentlyBraking && speedMetersPerSecond > releaseAt);
        }

        private static double MathMin(double left, double right) => left < right ? left : right;
        private static double MathMax(double left, double right) => left > right ? left : right;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
