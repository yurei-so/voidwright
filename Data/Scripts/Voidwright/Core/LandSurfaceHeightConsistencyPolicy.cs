using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>
    /// Rejects isolated static-grid height returns that disagree with nearby
    /// directly observed ground. Rejected cells remain unknown and blocked.
    /// </summary>
    public static class LandSurfaceHeightConsistencyPolicy
    {
        public static bool IsConsistent(int candidateHeightCells, IList<int> neighborHeightCells,
            int maximumDeviationCells, int minimumNeighborCount)
        {
            if (neighborHeightCells == null || maximumDeviationCells < 0 || minimumNeighborCount < 1)
                return false;
            var samples = new List<int>(neighborHeightCells.Count);
            for (var i = 0; i < neighborHeightCells.Count; i++)
                samples.Add(neighborHeightCells[i]);
            if (samples.Count < minimumNeighborCount) return false;
            samples.Sort();
            var middle = samples.Count / 2;
            var median = samples.Count % 2 == 0
                ? (samples[middle - 1] + samples[middle]) / 2.0
                : samples[middle];
            return Math.Abs(candidateHeightCells - median) <= maximumDeviationCells;
        }

        /// <summary>
        /// Allows a static deck patch to establish its first height samples when
        /// there is no voxel-ground reference yet. Static-grid support values
        /// must come from adjacent, top-facing hits on the same grid. Existing
        /// measured ground remains authoritative whenever it conflicts.
        /// </summary>
        public static bool IsConsistentWithStaticGridBootstrap(int candidateHeightCells,
            IList<int> measuredNeighborHeightCells, IList<int> sameGridNeighborHeightCells,
            int maximumDeviationCells, int minimumNeighborCount)
        {
            if (measuredNeighborHeightCells == null || sameGridNeighborHeightCells == null ||
                maximumDeviationCells < 0 || minimumNeighborCount < 1)
                return false;

            if (measuredNeighborHeightCells.Count >= minimumNeighborCount)
                return IsConsistent(candidateHeightCells, measuredNeighborHeightCells,
                    maximumDeviationCells, minimumNeighborCount);

            if (measuredNeighborHeightCells.Count > 0 &&
                !IsConsistent(candidateHeightCells, measuredNeighborHeightCells,
                    maximumDeviationCells, measuredNeighborHeightCells.Count))
                return false;

            var supportingHeights = new List<int>(measuredNeighborHeightCells.Count +
                sameGridNeighborHeightCells.Count);
            for (var index = 0; index < measuredNeighborHeightCells.Count; index++)
                supportingHeights.Add(measuredNeighborHeightCells[index]);
            for (var index = 0; index < sameGridNeighborHeightCells.Count; index++)
                supportingHeights.Add(sameGridNeighborHeightCells[index]);

            if (!IsConsistent(candidateHeightCells, supportingHeights,
                    maximumDeviationCells, minimumNeighborCount))
                return false;
            for (var index = 0; index < sameGridNeighborHeightCells.Count; index++)
                if (Math.Abs(candidateHeightCells - sameGridNeighborHeightCells[index]) >
                    maximumDeviationCells)
                    return false;
            return true;
        }
    }
}
