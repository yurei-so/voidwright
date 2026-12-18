using System;
using System.Globalization;

namespace Voidwright.Core
{
    /// <summary>Validated world-space destination parsed from a Space Engineers GPS string.</summary>
    public sealed class NavigationGoalGps
    {
        public readonly string Name;
        public readonly double X;
        public readonly double Y;
        public readonly double Z;

        public NavigationGoalGps(string name, double x, double y, double z)
        {
            Name = name;
            X = x;
            Y = y;
            Z = z;
        }
    }

    public static class NavigationGoalGpsParser
    {
        public static bool TryParse(string value, out NavigationGoalGps goal)
        {
            goal = null;
            if (string.IsNullOrWhiteSpace(value) || value.Length > 512 ||
                value.IndexOf('\r') >= 0 || value.IndexOf('\n') >= 0) return false;

            var fields = value.Trim().Split(':');
            if (fields.Length < 5 || fields.Length > 7 ||
                !string.Equals(fields[0], "GPS", StringComparison.OrdinalIgnoreCase)) return false;
            var name = fields[1].Trim();
            if (name.Length == 0 || name.Length > 128) return false;

            double x;
            double y;
            double z;
            if (!TryCoordinate(fields[2], out x) || !TryCoordinate(fields[3], out y) ||
                !TryCoordinate(fields[4], out z)) return false;

            goal = new NavigationGoalGps(name, x, y, z);
            return true;
        }

        private static bool TryCoordinate(string value, out double coordinate)
        {
            return double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out coordinate) &&
                   !double.IsNaN(coordinate) && !double.IsInfinity(coordinate) &&
                   Math.Abs(coordinate) <= 1000000000;
        }
    }
}
