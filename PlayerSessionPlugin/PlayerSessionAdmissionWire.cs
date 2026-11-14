using System;
using System.Text.RegularExpressions;

namespace Voidwright.PlayerSessionPlugin
{
    /// <summary>Strict bounded file protocol shared with the VRageCage worker adapter.</summary>
    internal static class PlayerSessionAdmissionWire
    {
        internal const string CommandFile = "vragecage-player-session-command-v1.txt";
        internal const string ReceiptFile = "vragecage-player-session-receipt-v1.txt";
        internal const string ChallengeFile = "vragecage-player-session-challenge-v1.txt";
        internal const int MaximumBytes = 2048;

        internal sealed class Command
        {
            public string CommandId;
            public string Instance;
            public string SessionId;
            public string ServerNonce;
            public bool Accepting;
            public string AdmissionPolicy;
            public string ExistingPlayerPolicy;
            public string InteractionMode;
        }

        internal static bool TryParseCommand(string text, out Command command)
        {
            command = null;
            if (String.IsNullOrEmpty(text) || text.Length > MaximumBytes)
                return false;
            var fields = text.TrimEnd('\r', '\n').Split('\t');
            if (fields.Length != 9 || fields[0] != "VWPS1" ||
                !IsHex32(fields[1]) || !IsInstance(fields[2]) || !IsHex32(fields[3]) ||
                !IsHex32(fields[4]) || (fields[5] != "open" && fields[5] != "close") ||
                fields[6] != "explicit-session-admission" ||
                (fields[7] != "leave-connected" && fields[7] != "disconnect-on-close") ||
                (fields[8] != "observe-only" && fields[8] != "interactive"))
                return false;

            command = new Command
            {
                CommandId = fields[1],
                Instance = fields[2],
                SessionId = fields[3],
                ServerNonce = fields[4],
                Accepting = fields[5] == "open",
                AdmissionPolicy = fields[6],
                ExistingPlayerPolicy = fields[7],
                InteractionMode = fields[8]
            };
            return true;
        }

        internal static string FormatChallenge(string instance, string nonce, bool accepting, bool gateInstalled)
            => "VWPH1\t" + instance + "\t" + nonce + "\t" + (accepting ? "open" : "closed") + "\t" +
               (gateInstalled ? "true" : "false") + "\n";

        internal static string FormatReceipt(Command command, bool applied, bool gateInstalled)
            => "VWPR1\t" + command.CommandId + "\t" + command.Instance + "\t" + command.SessionId + "\t" +
               command.ServerNonce + "\t" + (applied ? "applied" : "rejected") + "\t" +
               (applied && command.Accepting ? "true" : "false") + "\t" + command.AdmissionPolicy + "\t" +
               command.ExistingPlayerPolicy + "\t" + command.InteractionMode + "\t" +
               (gateInstalled ? "true" : "false") + "\n";

        private static bool IsHex32(string value) => Regex.IsMatch(value ?? "", "\\A[0-9a-f]{32}\\z");

        internal static bool IsInstance(string value)
            => !String.IsNullOrEmpty(value) && value.Length <= 64 &&
               Regex.IsMatch(value, "\\A[A-Za-z0-9][A-Za-z0-9._-]{0,63}\\z");
    }
}
