using System;
using System.Linq;
using System.Threading;
using Sandbox.Game;
using VRage.Network;
using Voidwright.Core;

namespace Voidwright.PlayerSessionPlugin
{
    /// <summary>
    /// Server-side admission hook for the independently authorized PlayerSession lifecycle.
    /// It does not disconnect players already admitted and therefore implements only
    /// the explicit leave-connected policy on close.
    /// </summary>
    internal static class PlayerSessionAdmissionGate
    {
        private static int acceptingNewPlayers;
        private static bool initialized;

        public static bool InitializeClosed()
        {
            Volatile.Write(ref acceptingNewPlayers, 0);
            initialized = true;
            return EnsureInstalledAsLastSubscriber();
        }

        public static bool SetAcceptingNewPlayers(bool accepting)
        {
            if (!initialized || !EnsureInstalledAsLastSubscriber())
                return false;

            Volatile.Write(ref acceptingNewPlayers, accepting ? 1 : 0);
            // Recheck after the state transition so callers cannot receipt a state
            // when another subscriber moved behind the gate during the write.
            if (EnsureInstalledAsLastSubscriber())
                return true;
            Volatile.Write(ref acceptingNewPlayers, 0);
            EnsureInstalledAsLastSubscriber();
            return false;
        }

        public static bool IsInstalledAsLastSubscriber()
        {
            var callback = MyVisualScriptLogicProvider.PlayerConnectRequest;
            var invocations = callback?.GetInvocationList();
            return invocations != null && invocations.Length > 0 &&
                   Equals(invocations[invocations.Length - 1], (SingleKeyPlayerConnectRequestEvent)OnPlayerConnectRequest);
        }

        public static bool IsAcceptingNewPlayers()
            => Volatile.Read(ref acceptingNewPlayers) != 0;

        /// <summary>
        /// Preserve all existing callbacks and their order, then place the VRageCage
        /// decision last so a later callback cannot turn a rejected request back into OK.
        /// </summary>
        public static bool EnsureInstalledAsLastSubscriber()
        {
            var current = MyVisualScriptLogicProvider.PlayerConnectRequest;
            var gate = (SingleKeyPlayerConnectRequestEvent)OnPlayerConnectRequest;
            if (current == null)
            {
                MyVisualScriptLogicProvider.PlayerConnectRequest = gate;
                return IsInstalledAsLastSubscriber();
            }

            var invocations = current.GetInvocationList();
            if (invocations.Length > 0 && Equals(invocations[invocations.Length - 1], gate))
                return true;

            if (invocations.Any(item => Equals(item, gate)))
                current -= gate;
            current += gate;
            MyVisualScriptLogicProvider.PlayerConnectRequest = current;
            return IsInstalledAsLastSubscriber();
        }

        private static void OnPlayerConnectRequest(ulong steamId, ref JoinResult result)
        {
            var accepting = Volatile.Read(ref acceptingNewPlayers) != 0;
            if (PlayerSessionJoinAdmissionPolicy.ShouldReject(accepting, result == JoinResult.OK))
                result = JoinResult.ServerFull;
        }
    }
}
