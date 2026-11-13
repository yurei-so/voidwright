using System;
using System.Globalization;

namespace Voidwright.Core
{
    /// <summary>Matches exact property values in the deterministic discovery JSON wire format.</summary>
    public static class DiscoveryJsonBindingPolicy
    {
        public static bool HasStringValue(string json, string property, string expected)
        {
            if (string.IsNullOrEmpty(json) || string.IsNullOrEmpty(property) || expected == null) return false;
            return json.IndexOf("\"" + property + "\":\"" + expected + "\"", StringComparison.Ordinal) >= 0;
        }

        public static bool HasInt64Value(string json, string property, long expected)
        {
            if (string.IsNullOrEmpty(json) || string.IsNullOrEmpty(property)) return false;
            var prefix = "\"" + property + "\":" + expected.ToString(CultureInfo.InvariantCulture);
            var index = json.IndexOf(prefix, StringComparison.Ordinal);
            if (index < 0) return false;
            var end = index + prefix.Length;
            return end < json.Length && (json[end] == ',' || json[end] == '}');
        }
    }
}
