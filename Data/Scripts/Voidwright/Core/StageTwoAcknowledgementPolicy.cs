namespace Voidwright.Core
{
    /// <summary>Requires the mod-side same-session stage-two ack before terminal success.</summary>
    public static class StageTwoAcknowledgementPolicy
    {
        public const int MaximumRejectionSnapshotBytes = 262144;

        public static bool IsRequired(bool bootstrappedSession, bool acknowledged)
        {
            return bootstrappedSession && !acknowledged;
        }

        public static bool MayCompletePreflight(bool bootstrappedSession, bool acknowledged)
        {
            return !bootstrappedSession || acknowledged;
        }

        public static bool MayPersistRejectionSnapshot(int byteCount)
        {
            return byteCount > 0 && byteCount <= MaximumRejectionSnapshotBytes;
        }
    }
}
