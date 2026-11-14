namespace Voidwright.Core
{
    /// <summary>Decides whether the lifecycle gate should reject one incoming join.</summary>
    public static class PlayerSessionJoinAdmissionPolicy
    {
        /// <summary>
        /// Only rejects a request that the server has not already rejected.
        /// Existing server or plugin decisions must never be changed to allow.
        /// </summary>
        public static bool ShouldReject(bool acceptingNewPlayers, bool currentResultIsAccept)
            => currentResultIsAccept && !acceptingNewPlayers;
    }
}
