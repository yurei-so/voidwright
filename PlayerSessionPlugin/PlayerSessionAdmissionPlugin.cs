using System;
using System.Collections.Generic;
using System.IO;
using Sandbox.Game.World;
using Sandbox.ModAPI;
using VRage.Game.Components;
using VRage.Plugins;

namespace Voidwright.PlayerSessionPlugin
{
    /// <summary>
    /// Read-only-to-world PlayerSession adapter. Worker lifecycle commands may change
    /// join admission only; this plugin never kicks or identifies connected players.
    /// </summary>
    public sealed class PlayerSessionAdmissionPlugin : IPlugin
    {
        private const int MaximumTrackedSessions = 100;
        private const int MaximumProcessedCommands = 1024;
        private const int PollIntervalTicks = 30;

        private readonly Dictionary<string, string> activeSessions = new Dictionary<string, string>(StringComparer.Ordinal);
        private readonly HashSet<string> processedCommandIds = new HashSet<string>(StringComparer.Ordinal);
        private string instance;
        private string serverNonce;
        private string lastCommandId;
        private string lastCommandPayload;
        private string lastReceipt;
        private int updateTicks;
        private bool enabled;
        private bool challengePublished;

        public void Init(object gameInstance)
        {
            instance = Environment.GetEnvironmentVariable("VRAGECAGE_PLAYER_SESSION_INSTANCE") ?? String.Empty;
            serverNonce = Guid.NewGuid().ToString("N").ToLowerInvariant();
            enabled = PlayerSessionAdmissionWire.IsInstance(instance);
            if (!PlayerSessionAdmissionGate.InitializeClosed())
                enabled = false;
            if (!enabled)
                throw new InvalidOperationException("PlayerSession admission adapter could not establish a closed gate.");
        }

        public void Update()
        {
            updateTicks++;
            if (!PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber())
            {
                PlayerSessionAdmissionGate.SetAcceptingNewPlayers(false);
                challengePublished = false;
                return;
            }

            if (!enabled || MyAPIGateway.Utilities == null)
                return;

            if (!PlayerSessionAdmissionGate.SetAcceptingNewPlayers(activeSessions.Count > 0))
                return;

            if (!challengePublished || updateTicks % PollIntervalTicks == 0)
                challengePublished = Write(PlayerSessionAdmissionWire.ChallengeFile,
                    PlayerSessionAdmissionWire.FormatChallenge(instance, serverNonce,
                        activeSessions.Count > 0, PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber()));

            if (updateTicks % PollIntervalTicks != 0)
                return;

            var payload = Read(PlayerSessionAdmissionWire.CommandFile);
            PlayerSessionAdmissionWire.Command command;
            if (!PlayerSessionAdmissionWire.TryParseCommand(payload, out command) ||
                command.Instance != instance || command.ServerNonce != serverNonce)
                return;

            var receipt = Apply(command, payload);
            if (receipt != null && Write(PlayerSessionAdmissionWire.ReceiptFile, receipt))
                lastReceipt = receipt;

            challengePublished = Write(PlayerSessionAdmissionWire.ChallengeFile,
                PlayerSessionAdmissionWire.FormatChallenge(instance, serverNonce,
                    activeSessions.Count > 0, PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber()));
        }

        public void Dispose()
        {
            activeSessions.Clear();
            PlayerSessionAdmissionGate.SetAcceptingNewPlayers(false);
            challengePublished = false;
            enabled = false;
        }

        private string Apply(PlayerSessionAdmissionWire.Command command, string payload)
        {
            if (processedCommandIds.Contains(command.CommandId))
            {
                if (command.CommandId == lastCommandId && payload == lastCommandPayload && lastReceipt != null)
                    return lastReceipt;
                return PlayerSessionAdmissionWire.FormatReceipt(command, false,
                    PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());
            }
            if (command.Accepting && processedCommandIds.Count >= MaximumProcessedCommands)
            {
                return PlayerSessionAdmissionWire.FormatReceipt(command, false,
                    PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());
            }

            var policy = command.AdmissionPolicy + "|" + command.ExistingPlayerPolicy + "|" + command.InteractionMode;
            var added = false;
            var removedPolicy = (string)null;
            if (command.Accepting)
            {
                string existingPolicy;
                if (activeSessions.TryGetValue(command.SessionId, out existingPolicy))
                {
                    if (!String.Equals(existingPolicy, policy, StringComparison.Ordinal))
                        return PlayerSessionAdmissionWire.FormatReceipt(command, false,
                            PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());
                }
                else
                {
                    if (activeSessions.Count >= MaximumTrackedSessions)
                        return PlayerSessionAdmissionWire.FormatReceipt(command, false,
                            PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());
                    activeSessions.Add(command.SessionId, policy);
                    added = true;
                }
            }
            else
            {
                // The game API has no verified disconnect operation. Refuse a close
                // policy that would claim already-connected players were removed.
                if (command.ExistingPlayerPolicy == "disconnect-on-close")
                    return PlayerSessionAdmissionWire.FormatReceipt(command, false,
                        PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());

                string existingPolicy;
                if (activeSessions.TryGetValue(command.SessionId, out existingPolicy))
                {
                    if (!String.Equals(existingPolicy, policy, StringComparison.Ordinal))
                        return PlayerSessionAdmissionWire.FormatReceipt(command, false,
                            PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());
                    activeSessions.Remove(command.SessionId);
                    removedPolicy = existingPolicy;
                }
            }

            if (!PlayerSessionAdmissionGate.SetAcceptingNewPlayers(activeSessions.Count > 0))
            {
                if (added)
                    activeSessions.Remove(command.SessionId);
                if (removedPolicy != null)
                    activeSessions[command.SessionId] = removedPolicy;
                PlayerSessionAdmissionGate.SetAcceptingNewPlayers(activeSessions.Count > 0);
                return PlayerSessionAdmissionWire.FormatReceipt(command, false, false);
            }

            if (command.Accepting)
                processedCommandIds.Add(command.CommandId);
            lastCommandId = command.CommandId;
            lastCommandPayload = payload;
            lastReceipt = PlayerSessionAdmissionWire.FormatReceipt(command, true,
                PlayerSessionAdmissionGate.IsInstalledAsLastSubscriber());
            return lastReceipt;
        }

        private static string Read(string file)
        {
            try
            {
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(file, typeof(MySessionComponentBase)))
                {
                    var buffer = new char[PlayerSessionAdmissionWire.MaximumBytes + 1];
                    var count = reader.Read(buffer, 0, buffer.Length);
                    if (count <= 0 || count > PlayerSessionAdmissionWire.MaximumBytes)
                        return String.Empty;
                    return new String(buffer).Substring(0, count);
                }
            }
            catch
            {
                return String.Empty;
            }
        }

        private static bool Write(string file, string payload)
        {
            try
            {
                if (payload == null || payload.Length > PlayerSessionAdmissionWire.MaximumBytes)
                    return false;
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(file, typeof(MySessionComponentBase)))
                    writer.Write(payload);
                return String.Equals(Read(file), payload, StringComparison.Ordinal);
            }
            catch
            {
                return false;
            }
        }
    }
}
