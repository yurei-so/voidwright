using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>Pure bounds and identity checks for the W-only suspension calibration.</summary>
    public static class SuspensionCalibrationPolicy
    {
        public const int RequiredSuspensionCount = 4;
        public const int MaximumSteps = 5;
        public const double MaximumStrength = 100.0;
        public const double MaximumStepDelta = 25.0;
        public const double StationarySpeedMps = 0.03;
        public const double MaximumSettlingDriftMeters = 0.015;
        public const double MaximumPoseDisplacementMeters = 0.25;
        public const double MaximumTiltChangeRadians = 0.12;
        public const double MinimumHostStationarySampleSeconds = 0.5;
        public const double MaximumHostStationarySampleSeconds = 1.5;
        public const int RequiredStationaryStartSamples = 3;
        public const int MaximumStartupSettleTicks = 600;

        public sealed class SuspensionSetting
        {
            public readonly long EntityId;
            public readonly double Strength, Height;
            public readonly bool Brake;
            public SuspensionSetting(long entityId, double strength, double height, bool brake)
            { EntityId = entityId; Strength = strength; Height = height; Brake = brake; }
        }

        public static bool HasExactBindings(long expectedGridId, long actualGridId,
            long expectedControllerId, long actualControllerId,
            IList<long> expectedSuspensionIds, IList<long> actualSuspensionIds)
        {
            if (expectedGridId <= 0 || actualGridId != expectedGridId ||
                expectedControllerId <= 0 || actualControllerId != expectedControllerId ||
                expectedSuspensionIds == null || actualSuspensionIds == null ||
                expectedSuspensionIds.Count != RequiredSuspensionCount ||
                actualSuspensionIds.Count != RequiredSuspensionCount) return false;
            var expected = new HashSet<long>();
            var actual = new HashSet<long>();
            for (var i = 0; i < RequiredSuspensionCount; i++)
                if (expectedSuspensionIds[i] <= 0 || actualSuspensionIds[i] <= 0 ||
                    !expected.Add(expectedSuspensionIds[i]) || !actual.Add(actualSuspensionIds[i])) return false;
            return expected.SetEquals(actual);
        }

        public static bool CanBegin(bool exactBinding, bool stationary, bool brakesActive,
            IList<SuspensionSetting> settings)
        {
            if (!exactBinding || !stationary || !brakesActive || settings == null ||
                settings.Count != RequiredSuspensionCount) return false;
            var ids = new HashSet<long>();
            foreach (var setting in settings)
                if (setting == null || setting.EntityId <= 0 || !ids.Add(setting.EntityId) ||
                    !Finite(setting.Strength) || setting.Strength < 0 || setting.Strength > MaximumStrength ||
                    !Finite(setting.Height)) return false;
            return true;
        }

        public static bool RequiresReversiblePrecondition(IList<SuspensionSetting> settings)
        {
            if (settings == null || settings.Count != RequiredSuspensionCount) return false;
            foreach (var setting in settings)
                if (setting == null || !Finite(setting.Strength) || setting.Strength != MaximumStrength)
                    return false;
            return true;
        }

        /// <summary>
        /// Host admission for the non-translating calibration action. This deliberately
        /// does not require movement preflight or Tripwire clearance; the mod still
        /// requires three fresh stationary samples before writing suspension settings.
        /// </summary>
        public static bool CanHostApprove(bool exactRunAndVehicle, bool exactSuspensionsAndWheelGrids,
            bool cameraOnVehicleGrid, bool physicsReady, bool operatorFree, bool autopilotInactive,
            bool allSuspensionBrakesActive, bool allWheelOverridesNeutral,
            double linearSpeedMps, double angularSpeedRadPerSecond)
        {
            return exactRunAndVehicle && exactSuspensionsAndWheelGrids && cameraOnVehicleGrid &&
                physicsReady && operatorFree && autopilotInactive && allSuspensionBrakesActive &&
                allWheelOverridesNeutral && Finite(linearSpeedMps) && linearSpeedMps >= 0 &&
                linearSpeedMps <= StationarySpeedMps && Finite(angularSpeedRadPerSecond) &&
                angularSpeedRadPerSecond >= 0 && angularSpeedRadPerSecond <= 0.02;
        }

        public static bool IsStableSample(double speedMps, double displacementMeters,
            double tiltChangeRadians)
        {
            return Finite(speedMps) && Math.Abs(speedMps) <= StationarySpeedMps &&
                Finite(displacementMeters) && Math.Abs(displacementMeters) <= MaximumSettlingDriftMeters &&
                Finite(tiltChangeRadians) && Math.Abs(tiltChangeRadians) <= MaximumTiltChangeRadians;
        }

        public static bool IsHostStationaryPoseSample(double displacementMeters,
            double orientationChangeRadians, double elapsedSeconds)
        {
            if (!Finite(displacementMeters) || displacementMeters < 0 ||
                !Finite(orientationChangeRadians) || orientationChangeRadians < 0 ||
                !Finite(elapsedSeconds) || elapsedSeconds < MinimumHostStationarySampleSeconds ||
                elapsedSeconds > MaximumHostStationarySampleSeconds ||
                displacementMeters > MaximumSettlingDriftMeters ||
                orientationChangeRadians > MaximumTiltChangeRadians) return false;
            return displacementMeters / elapsedSeconds <= StationarySpeedMps;
        }

        public static bool IsStablePoseSample(double displacementMeters,
            double tiltChangeRadians, double elapsedSeconds)
        {
            return Finite(displacementMeters) && displacementMeters >= 0 &&
                displacementMeters <= MaximumSettlingDriftMeters &&
                Finite(tiltChangeRadians) && Math.Abs(tiltChangeRadians) <= MaximumTiltChangeRadians &&
                Finite(elapsedSeconds) && elapsedSeconds > 0 &&
                elapsedSeconds <= MaximumHostStationarySampleSeconds &&
                displacementMeters / elapsedSeconds <= StationarySpeedMps;
        }

        public static bool HasStationaryStart(int stableSamples)
        { return stableSamples >= RequiredStationaryStartSamples; }

        public static bool IsSafeStep(double baselineDisplacementMeters, double currentDisplacementMeters,
            double tiltChangeRadians, int stepIndex)
        {
            return stepIndex >= 0 && stepIndex < MaximumSteps &&
                Finite(baselineDisplacementMeters) && Finite(currentDisplacementMeters) &&
                Math.Abs(currentDisplacementMeters - baselineDisplacementMeters) <= MaximumPoseDisplacementMeters &&
                Finite(tiltChangeRadians) && Math.Abs(tiltChangeRadians) <= MaximumTiltChangeRadians;
        }

        public static bool TryNextStrength(double currentStrength, int stepIndex, out double nextStrength)
        {
            nextStrength = currentStrength;
            if (!Finite(currentStrength) || currentStrength < 0 || currentStrength > MaximumStrength ||
                stepIndex < 0 || stepIndex >= MaximumSteps) return false;
            nextStrength = Math.Min(MaximumStrength, currentStrength + MaximumStepDelta);
            return nextStrength > currentStrength;
        }

        public static bool SettingsMatch(IList<SuspensionSetting> expected,
            IList<SuspensionSetting> actual, double tolerance)
        {
            if (expected == null || actual == null || expected.Count != RequiredSuspensionCount ||
                actual.Count != RequiredSuspensionCount || !Finite(tolerance) || tolerance < 0) return false;
            var byId = new Dictionary<long, SuspensionSetting>();
            foreach (var value in actual)
                if (value == null || value.EntityId <= 0 || byId.ContainsKey(value.EntityId)) return false;
                else byId.Add(value.EntityId, value);
            foreach (var value in expected)
            {
                SuspensionSetting observed;
                if (value == null || !byId.TryGetValue(value.EntityId, out observed) ||
                    !Finite(observed.Strength) || !Finite(observed.Height) ||
                    Math.Abs(value.Strength - observed.Strength) > tolerance ||
                    Math.Abs(value.Height - observed.Height) > tolerance || value.Brake != observed.Brake)
                    return false;
            }
            return byId.Count == RequiredSuspensionCount;
        }

        private static bool Finite(double value)
        { return !double.IsNaN(value) && !double.IsInfinity(value); }
    }
}
