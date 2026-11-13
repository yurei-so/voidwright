using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>
    /// Samples a small set of forward steering arcs before committing to a
    /// short actuator step. A preview is advisory: the ordinary complete
    /// swept-path check must still pass on every movement tick.
    /// </summary>
    public static class LandDetourPreviewPolicy
    {
        public const double PreviewPathMeters = 4.0;
        public const int RefreshTicks = 30;
        public static readonly double MaximumHeadingRadians = Math.PI * 4.0 / 9.0;

        public static double[] CandidateHeadings(double preferredHeadingRadians)
        {
            if (!Finite(preferredHeadingRadians) ||
                Math.Abs(preferredHeadingRadians) > MaximumHeadingRadians)
                return new double[0];
            var candidates = new List<double> { preferredHeadingRadians };
            var alternates = new[] { Math.PI / 6.0, -Math.PI / 6.0,
                Math.PI / 4.0, -Math.PI / 4.0 };
            Array.Sort(alternates, (left, right) =>
                Math.Abs(left - preferredHeadingRadians).CompareTo(
                    Math.Abs(right - preferredHeadingRadians)));
            foreach (var angle in alternates)
                if (Math.Abs(angle - preferredHeadingRadians) > 0.03)
                    candidates.Add(angle);
            return candidates.ToArray();
        }

        public static double[] RouteFirstHeadings(double routeHeadingRadians,
            double sensorHeadingRadians)
        {
            var headings = new List<double>();
            foreach (var heading in CandidateHeadings(routeHeadingRadians))
                headings.Add(heading);
            foreach (var heading in CandidateHeadings(sensorHeadingRadians))
                if (!headings.Exists(value => Math.Abs(value - heading) <= 0.03))
                    headings.Add(heading);
            return headings.ToArray();
        }

        public static bool IsWithinObservedFan(double headingRadians,
            double[] beamAnglesRadians)
        {
            return Finite(headingRadians) && beamAnglesRadians != null &&
                beamAnglesRadians.Length >= 3 &&
                Finite(beamAnglesRadians[0]) &&
                Finite(beamAnglesRadians[beamAnglesRadians.Length - 1]) &&
                headingRadians >= beamAnglesRadians[0] &&
                headingRadians <= beamAnglesRadians[beamAnglesRadians.Length - 1];
        }

        public static bool IsRayCorridorObserved(double headingRadians,
            double[] beamAnglesRadians, double[] beamClearancesMeters,
            double requiredClearanceMeters)
        {
            if (!Finite(headingRadians) || !Finite(requiredClearanceMeters) ||
                requiredClearanceMeters <= 0 || beamAnglesRadians == null ||
                beamClearancesMeters == null ||
                beamAnglesRadians.Length != beamClearancesMeters.Length ||
                beamAnglesRadians.Length < 3) return false;
            var nearest = -1;
            var error = double.PositiveInfinity;
            for (var index = 1; index < beamAnglesRadians.Length - 1; index++)
            {
                if (!Finite(beamAnglesRadians[index]) ||
                    !Finite(beamClearancesMeters[index])) return false;
                var candidateError = Math.Abs(beamAnglesRadians[index] - headingRadians);
                if (candidateError < error)
                { nearest = index; error = candidateError; }
            }
            return nearest > 0 && nearest < beamAnglesRadians.Length - 1 &&
                error <= Math.PI / 12.0 &&
                Finite(beamClearancesMeters[nearest - 1]) &&
                Finite(beamClearancesMeters[nearest + 1]) &&
                Math.Min(beamClearancesMeters[nearest - 1],
                    Math.Min(beamClearancesMeters[nearest],
                        beamClearancesMeters[nearest + 1])) >= requiredClearanceMeters;
        }

        public static bool ShouldRequestBoundedBacking(bool reversing,
            bool selectedDetour, long currentTick, long previewTick,
            VehicleClearanceResult longPreview, VehicleClearanceResult shortSweep)
        {
            return !reversing && !selectedDetour && currentTick >= 0 &&
                previewTick == currentTick && longPreview != null &&
                longPreview.Status == VehicleClearanceStatus.Blocked &&
                longPreview.ReasonCode == "swept_envelope_intersects_obstacle" &&
                shortSweep != null &&
                shortSweep.Status == VehicleClearanceStatus.Traversable;
        }

        public static bool ShouldPreferBackingToOppositeDetour(double routeHeadingRadians,
            double selectedHeadingRadians, long currentTick, long previewTick,
            VehicleClearanceResult routePreview, VehicleClearanceResult shortSweep)
        {
            return Finite(routeHeadingRadians) && Finite(selectedHeadingRadians) &&
                Math.Abs(routeHeadingRadians) >= 0.15 &&
                routeHeadingRadians * selectedHeadingRadians < 0 &&
                ShouldRequestBoundedBacking(false, false, currentTick, previewTick,
                    routePreview, shortSweep);
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
