using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>
    /// Identifies ray hits on grids mechanically connected to the controlled vehicle.
    /// The caller must supply the current Mechanical grid group for the exact bound root.
    /// </summary>
    public static class VehicleAssemblyIdentityPolicy
    {
        public static bool IsVehicleAssemblyGrid(long hitGridEntityId,
            ICollection<long> mechanicalAssemblyGridEntityIds)
        {
            if (hitGridEntityId <= 0 || mechanicalAssemblyGridEntityIds == null) return false;
            foreach (var gridEntityId in mechanicalAssemblyGridEntityIds)
                if (gridEntityId == hitGridEntityId) return true;
            return false;
        }
    }
}
