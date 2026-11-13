namespace Voidwright.Core
{
    /// <summary>Admission for run-bound brake-only stabilization before the stationary baseline.</summary>
    public static class LocalVehicleTestBrakePreparationPolicy
    {
        public static bool RequiresBrakeReapplication(bool brakeOnlyMode, bool brakesFullyApplied,
            double linearSpeed, double angularSpeed)
        {
            return brakeOnlyMode && (!brakesFullyApplied ||
                !Finite(linearSpeed) || !Finite(angularSpeed) ||
                linearSpeed > 0.02 || angularSpeed > 0.02);
        }

        public static bool CanApply(bool brakeOnlyMode, bool exactRunIdentity, bool exactAssembly,
            bool inventoryComplete, bool actuatorChannelsNeutral, bool writerAuditPassed,
            bool groundSupportVerified, bool gravityVerified, bool brakePathAvailable)
        {
            return brakeOnlyMode && exactRunIdentity && exactAssembly && inventoryComplete &&
                actuatorChannelsNeutral && writerAuditPassed && groundSupportVerified && gravityVerified &&
                brakePathAvailable;
        }

        private static bool Finite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }
}
