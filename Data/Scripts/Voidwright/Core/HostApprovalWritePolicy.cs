using System;

namespace Voidwright.Core
{
    /// <summary>Bounds writes without making a fresh heartbeat outrun its host approval.</summary>
    public static class HostApprovalWritePolicy
    {
        // A live W heartbeat needed a matching approval only 98 ms after the
        // prior write, so even a 100 ms floor could revoke the current heartbeat.
        // Keep a small I/O bound without outrunning observed updates.
        public const int MinimumWriteIntervalMilliseconds = 20;

        public static bool IsRateLimited(DateTime nowUtc, DateTime lastAttemptUtc)
        {
            return lastAttemptUtc != DateTime.MinValue && nowUtc >= lastAttemptUtc &&
                nowUtc - lastAttemptUtc < TimeSpan.FromMilliseconds(MinimumWriteIntervalMilliseconds);
        }
    }
}
