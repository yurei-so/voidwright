using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace Voidwright.Core
{
    // Saved with W's world. A matching pose and heading from an earlier run
    // must not be presented as a newly opened escape.
    public sealed class LandRecoveryAttemptHistory
    {
        public const string FileName = "voidwright-w-yellow-recovery-attempts-v1.txt";
        public const int MaximumEntries = 512;
        private const string Header = "VWRH1|12cc7136a467f8291fa9b515cb57254d|73396920176713659|109757373872418233|Yellow";
        private readonly List<Entry> entries = new List<Entry>();

        private sealed class Entry
        {
            public string Run;
            public string Operation;
            public string Gear;
            public double X, Y, Z, Heading;
        }

        public int Count { get { return entries.Count; } }

        public bool HasReverseAttemptInEarlierRun(string run)
        {
            if (!ValidId(run)) return false;
            foreach (var entry in entries)
                if (entry.Run != run && entry.Gear == "R") return true;
            return false;
        }

        public bool HasForwardRightRepositionInEarlierRun(string run)
        {
            if (!ValidId(run)) return true;
            foreach (var entry in entries)
                if (entry.Run != run && entry.Gear == "Q") return true;
            return false;
        }

        public bool HasForwardOpportunityInEarlierRun(string run,
            double x, double y, double z, double heading)
        {
            if (!ValidId(run) || !Finite(x) || !Finite(y) || !Finite(z) ||
                !Finite(heading)) return false;
            foreach (var entry in entries)
                if (entry.Run != run && entry.Gear == "O" &&
                    Distance(entry.X, entry.Y, entry.Z, x, y, z) <= 0.75 &&
                    Math.Abs(Normalize(entry.Heading - heading)) <= 0.1)
                {
                    // An old runtime could save an opening after suspension
                    // jitter or a few centimetres of backing. Require a real
                    // displacement from that run's recorded reverse entry.
                    foreach (var start in entries)
                        if (start.Run == entry.Run && start.Operation == entry.Operation &&
                            start.Gear == "R" && Distance(start.X, start.Y, start.Z,
                                entry.X, entry.Y, entry.Z) >= 1.25)
                            return true;
                }
            return false;
        }

        public bool TryGetForwardOpportunityAtPose(string run,
            double x, double y, double z, out double heading)
        {
            heading = 0;
            if (!ValidId(run) || !Finite(x) || !Finite(y) || !Finite(z)) return false;
            for (var i = entries.Count - 1; i >= 0; i--)
            {
                var entry = entries[i];
                if (entry.Run != run && entry.Gear == "O" &&
                    Distance(entry.X, entry.Y, entry.Z, x, y, z) <= 0.75 &&
                    HasForwardOpportunityInEarlierRun(run, x, y, z, entry.Heading))
                {
                    heading = entry.Heading;
                    return true;
                }
            }
            return false;
        }

        public bool WasTriedInEarlierRun(string run, string gear,
            double x, double y, double z, double heading)
        {
            if (!ValidId(run) || !ValidGear(gear) || !Finite(x) || !Finite(y) ||
                !Finite(z) || !Finite(heading)) return true;
            foreach (var entry in entries)
                if (entry.Run != run && entry.Gear == gear &&
                    Distance(entry.X, entry.Y, entry.Z, x, y, z) <= 0.75 &&
                    Math.Abs(Normalize(entry.Heading - heading)) <= 0.1)
                    return true;
            return false;
        }

        public bool WasReverseAttemptAtUnchangedPose(string run,
            double x, double y, double z, double heading)
        {
            if (!ValidId(run) || !Finite(x) || !Finite(y) || !Finite(z) ||
                !Finite(heading)) return true;
            foreach (var entry in entries)
                if (entry.Run != run && entry.Gear == "R" &&
                    Distance(entry.X, entry.Y, entry.Z, x, y, z) <= 0.1 &&
                    Math.Abs(Normalize(entry.Heading - heading)) <= 0.1)
                    return true;
            return false;
        }

        public bool WasCorridorDrivenInEarlierRun(string run,
            IList<TripwireVector3> candidate, double offsetX, double offsetY, double offsetZ)
        {
            if (!ValidId(run) || candidate == null || candidate.Count < 2 ||
                !Finite(offsetX) || !Finite(offsetY) || !Finite(offsetZ)) return true;
            var fromStart = 0.0;
            var overlap = 0.0;
            for (var i = 1; i < candidate.Count; i++)
            {
                if (!candidate[i].IsFinite || !candidate[i - 1].IsFinite) return true;
                var step = candidate[i].DistanceTo(candidate[i - 1]);
                fromStart += step;
                if (fromStart < 0.75) continue;
                var point = candidate[i];
                var matched = false;
                foreach (var entry in entries)
                    if (entry.Gear == "P" && entry.Run != run &&
                        Distance(entry.X, entry.Y, entry.Z,
                            point.X + offsetX, point.Y + offsetY, point.Z + offsetZ) <= 0.75)
                    { matched = true; break; }
                overlap = matched ? overlap + step : 0;
                if (overlap >= 1.0) return true;
            }
            return false;
        }

        public bool TryAdd(string run, string operation, string gear,
            double x, double y, double z, double heading)
        {
            if (entries.Count >= MaximumEntries || !ValidId(run) || !ValidId(operation) ||
                !ValidGear(gear) || !Finite(x) || !Finite(y) || !Finite(z) ||
                !Finite(heading) || Math.Abs(heading) > Math.PI) return false;
            entries.Add(new Entry { Run = run, Operation = operation, Gear = gear,
                X = x, Y = y, Z = z, Heading = heading });
            return true;
        }

        public string Serialize()
        {
            var body = new StringBuilder(Header).Append('\n');
            foreach (var e in entries)
                body.Append(e.Run).Append('|').Append(e.Operation).Append('|')
                    .Append(e.Gear).Append('|')
                    .Append(e.X.ToString("R", CultureInfo.InvariantCulture)).Append('|')
                    .Append(e.Y.ToString("R", CultureInfo.InvariantCulture)).Append('|')
                    .Append(e.Z.ToString("R", CultureInfo.InvariantCulture)).Append('|')
                    .Append(e.Heading.ToString("R", CultureInfo.InvariantCulture)).Append('\n');
            var signed = body.ToString();
            return signed + Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(signed)) + "\n";
        }

        public static bool TryParse(string text, out LandRecoveryAttemptHistory history)
        {
            history = null;
            if (string.IsNullOrEmpty(text) || text.Length > 100000 || !text.EndsWith("\n", StringComparison.Ordinal))
                return false;
            var last = text.LastIndexOf('\n', text.Length - 2);
            if (last < 0) return false;
            var signed = text.Substring(0, last + 1);
            var digest = text.Substring(last + 1, text.Length - last - 2);
            if (digest.Length != 64 || !string.Equals(digest,
                    Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(signed)), StringComparison.Ordinal))
                return false;
            var lines = signed.Split('\n');
            if (lines.Length < 2 || lines[0] != Header || lines.Length - 2 > MaximumEntries)
                return false;
            var parsed = new LandRecoveryAttemptHistory();
            for (var i = 1; i < lines.Length - 1; i++)
            {
                var fields = lines[i].Split('|');
                double x, y, z, heading;
                if (fields.Length != 7 ||
                    !double.TryParse(fields[3], NumberStyles.Float, CultureInfo.InvariantCulture, out x) ||
                    !double.TryParse(fields[4], NumberStyles.Float, CultureInfo.InvariantCulture, out y) ||
                    !double.TryParse(fields[5], NumberStyles.Float, CultureInfo.InvariantCulture, out z) ||
                    !double.TryParse(fields[6], NumberStyles.Float, CultureInfo.InvariantCulture, out heading) ||
                    !parsed.TryAdd(fields[0], fields[1], fields[2], x, y, z, heading))
                    return false;
            }
            history = parsed;
            return true;
        }

        private static bool ValidGear(string value) => value == "F" || value == "R" ||
            value == "P" || value == "O" || value == "Q";
        private static bool ValidId(string value)
        {
            if (value == null || value.Length != 32) return false;
            foreach (var c in value)
                if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
            return true;
        }
        private static double Distance(double ax, double ay, double az,
            double bx, double by, double bz)
        { var dx = ax - bx; var dy = ay - by; var dz = az - bz;
          return Math.Sqrt(dx * dx + dy * dy + dz * dz); }
        private static double Normalize(double angle)
        { while (angle > Math.PI) angle -= 2 * Math.PI;
          while (angle < -Math.PI) angle += 2 * Math.PI;
          return angle; }
        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
