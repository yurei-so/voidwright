namespace Voidwright.Core
{
    /// <summary>Routes non-dispatching preflight by action while retaining the explicit owner gate for movement.</summary>
    public static class ModOwnedCommandRoutingPolicy
    {
        public static string StageTwoMotionOwner(string action)
        {
            if (action == "direct-maneuver") return "voidwright-plugin";
            if (action == "drive-to-coordinate-depth" || action == "preflight-only" ||
                action == "suspension-calibration") return "voidwright-mod";
            return null;
        }

        public static bool ShouldHostReview(string commandKind, string motionOwner)
        {
            if (commandKind == "preflight-only") return true;
            return (commandKind == "drive-to-coordinate-depth" || commandKind == "direct-maneuver" ||
                commandKind == "suspension-calibration") &&
                motionOwner == "voidwright-mod";
        }
    }
}
