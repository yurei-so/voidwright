using System;

namespace Voidwright.Core
{
    /// <summary>Builds the horizontal sensor fan used by land navigation.</summary>
    public static class LandNavigationScanPolicy
    {
        public static bool ShouldUseFullCircle(bool routeUnavailable, double goalBearingRadians)
        {
            if (routeUnavailable) return true;
            if (double.IsNaN(goalBearingRadians) || double.IsInfinity(goalBearingRadians)) return false;
            return false;
        }

        public static double[] CreateCenteredHalfCircleAngles(int count, double centerRadians)
        {
            if (count < 3 || double.IsNaN(centerRadians) || double.IsInfinity(centerRadians))
                return new double[0];
            var result = new double[count];
            for (var index = 0; index < result.Length; index++)
                result[index] = centerRadians + (-90.0 + index * (180.0 / (result.Length - 1))) * Math.PI / 180.0;
            return result;
        }

        public static double[] CreateCenteredFullCircleAngles(int count, double centerRadians)
        {
            if (count < 3 || double.IsNaN(centerRadians) || double.IsInfinity(centerRadians))
                return new double[0];
            var result = new double[count];
            for (var index = 0; index < result.Length; index++)
                result[index] = centerRadians + (-180.0 + index * (360.0 / (result.Length - 1))) * Math.PI / 180.0;
            return result;
        }
    }
}
