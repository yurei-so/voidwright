using System;

namespace Voidwright.Core
{
    /// <summary>Detects commanded navigation that makes no measured planar progress.</summary>
    public sealed class NavigationStallDetector
    {
        private readonly int minimumStallTicks;
        private readonly double minimumProgressMeters;
        private readonly double minimumCommand;
        private bool tracking;
        private long startTick;
        private double startX;
        private double startZ;

        public NavigationStallDetector(int minimumStallTicks, double minimumProgressMeters, double minimumCommand)
        {
            if (minimumStallTicks < 1 || !Positive(minimumProgressMeters) || !Positive(minimumCommand))
                throw new ArgumentException("Invalid navigation stall limits.");
            this.minimumStallTicks = minimumStallTicks;
            this.minimumProgressMeters = minimumProgressMeters;
            this.minimumCommand = minimumCommand;
        }

        public bool Update(long simulationTick, double worldX, double worldZ, double driveCommand)
        {
            if (simulationTick < 0 || !Finite(worldX) || !Finite(worldZ) || !Finite(driveCommand))
            {
                Reset();
                return false;
            }

            // Keep measuring across brief zero-command intervals, but only start
            // once navigation actually requests motion. Measuring planar motion
            // avoids false stalls when a valid detour temporarily increases the
            // full 3D GPS distance.
            if (!tracking && Math.Abs(driveCommand) < minimumCommand) return false;

            if (!tracking || simulationTick < startTick ||
                Distance(startX, startZ, worldX, worldZ) >= minimumProgressMeters)
            {
                tracking = true;
                startTick = simulationTick;
                startX = worldX;
                startZ = worldZ;
                return false;
            }

            if (simulationTick - startTick < minimumStallTicks) return false;
            Reset();
            return true;
        }

        public void Reset()
        {
            tracking = false;
            startTick = 0;
            startX = 0;
            startZ = 0;
        }

        private static double Distance(double x1, double z1, double x2, double z2)
        {
            var dx = x2 - x1;
            var dz = z2 - z1;
            return Math.Sqrt(dx * dx + dz * dz);
        }
        private static bool Positive(double value) => Finite(value) && value > 0;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
