using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>Chooses the nearest physics-ray hit outside the exact vehicle assembly.</summary>
    public static class WheelSupportRaySelectionPolicy
    {
        public const int MaximumAttemptsPerSupportRay = 2;

        /// <summary>
        /// Permit one fresh query of the identical ray after a missing external
        /// hit. A retry never fabricates support evidence; every accepted lane
        /// still needs a direct valid physics hit.
        /// </summary>
        public static bool ShouldRetryMissingExternalHit(int completedAttempts, bool externalHitFound)
        {
            return !externalHitFound && completedAttempts > 0 &&
                   completedAttempts < MaximumAttemptsPerSupportRay;
        }

        public static int SelectNearestExternalHitIndex(IList<long> entityIds,
            IList<double> rayFractions, ISet<long> assemblyEntityIds)
        {
            if (entityIds == null || rayFractions == null || assemblyEntityIds == null ||
                entityIds.Count == 0 || entityIds.Count != rayFractions.Count)
                return -1;

            var selected = -1;
            var nearest = double.PositiveInfinity;
            for (var index = 0; index < entityIds.Count; index++)
            {
                var entityId = entityIds[index];
                var fraction = rayFractions[index];
                if (entityId <= 0 || assemblyEntityIds.Contains(entityId) ||
                    !Finite(fraction) || fraction < 0 || fraction > 1)
                    continue;
                if (fraction >= nearest) continue;
                nearest = fraction;
                selected = index;
            }
            return selected;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
