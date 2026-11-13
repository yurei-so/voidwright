namespace Voidwright.Core
{
    /// <summary>
    /// Keeps stationary wheel-support observation independent from chassis
    /// clearance classification while preserving the combined fail-closed gate.
    /// </summary>
    public static class LandClearanceDiagnosticPolicy
    {
        public static bool ShouldCollectWheelSupport(VehicleClearanceStatus chassisStatus,
            int usedQueries, int maximumQueries)
        {
            return usedQueries >= 0 && maximumQueries > 0 && usedQueries < maximumQueries;
        }

        public static VehicleClearanceStatus MergeEvidenceStatus(
            VehicleClearanceStatus current, VehicleClearanceStatus observed)
        {
            if (current == VehicleClearanceStatus.Blocked ||
                observed == VehicleClearanceStatus.Blocked)
                return VehicleClearanceStatus.Blocked;
            if (current == VehicleClearanceStatus.Unknown ||
                observed == VehicleClearanceStatus.Unknown)
                return VehicleClearanceStatus.Unknown;
            return VehicleClearanceStatus.Traversable;
        }
    }
}
