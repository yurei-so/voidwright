using System;
using System.Collections.Generic;
using System.Text;

namespace Voidwright.Core
{
    public enum LandTerrainEvidenceStatus
    {
        Supported,
        Unsupported,
        Unknown
    }

    /// <summary>
    /// Classifies only the current exact-bound observation. Prior support never
    /// overrides a current hazard, stale sample, or incomplete swept path.
    /// </summary>
    public static class LandTerrainVerificationPolicy
    {
        public const int MaximumRescanAttempts = 3;
        public const int MaximumHoldTicks = 120;
        public const int StationarySampleIntervalTicks = 10;
        public const int RequiredStationarySamples = 3;
        public const double MaximumHoldSpeedMetersPerSecond = 0.01;
        public const double MaximumStationaryPositionDeltaMeters = 0.02;
        public const int MaximumDiagnosticSummaryCharacters = 8192;

        public static bool IsOwnedHoldProgress(bool exactNavigationAction, bool handBrakeOwned,
            bool recoveringOrRescanning, bool terminal, string reason)
        {
            if (!exactNavigationAction || !handBrakeOwned || !recoveringOrRescanning || terminal ||
                string.IsNullOrEmpty(reason)) return false;
            return reason.StartsWith("terrain observation UNKNOWN; wheels neutralized and exact-controller handbrake latched;", StringComparison.Ordinal) ||
                   reason.StartsWith("terrain verification SAFE_HOLD stationary samples=", StringComparison.Ordinal) ||
                   reason.StartsWith("terrain verification SAFE_HOLD is waiting for finite fresh pose and speed", StringComparison.Ordinal) ||
                   reason.StartsWith("terrain SAFE_HOLD verified stationary; acquiring new pose, sensing, and complete swept-path evidence", StringComparison.Ordinal);
        }

        /// <summary>
        /// Keeps failed terrain evidence useful in bounded receipts without allowing
        /// entity metadata or malformed text to add lines or unbounded payloads.
        /// </summary>
        public static string BoundDiagnosticSummary(string summary, int maximumCharacters)
        {
            if (maximumCharacters <= 0) return string.Empty;
            maximumCharacters = Math.Min(maximumCharacters, MaximumDiagnosticSummaryCharacters);
            summary = string.IsNullOrWhiteSpace(summary) ? "unavailable" : summary;
            var builder = new StringBuilder(Math.Min(summary.Length, maximumCharacters));
            var truncated = false;
            for (var i = 0; i < summary.Length; i++)
            {
                var character = summary[i];
                if (char.IsControl(character)) character = ' ';
                if (builder.Length >= maximumCharacters)
                {
                    truncated = true;
                    break;
                }
                builder.Append(character);
            }
            if (truncated && maximumCharacters >= 3)
            {
                builder.Length = maximumCharacters - 3;
                builder.Append("...");
            }
            return builder.ToString().Trim();
        }

        public static LandTerrainEvidenceStatus ClassifyCurrentObservation(
            bool confirmedHazard, bool exactBinding, bool freshPose, bool freshObservation,
            bool completeSweptPath, bool supportVerified, bool contradictory)
        {
            if (confirmedHazard) return LandTerrainEvidenceStatus.Unsupported;
            if (!exactBinding || !freshPose || !freshObservation || !completeSweptPath ||
                !supportVerified || contradictory)
                return LandTerrainEvidenceStatus.Unknown;
            return LandTerrainEvidenceStatus.Supported;
        }

        public static bool IsRecoverableClearanceUncertainty(VehicleClearanceStatus clearance,
            string reasonCode, VehicleClearanceStatus chassisStatus,
            VehicleClearanceStatus supportStatus)
        {
            if (clearance != VehicleClearanceStatus.Unknown ||
                chassisStatus != VehicleClearanceStatus.Traversable ||
                supportStatus != VehicleClearanceStatus.Unknown)
                return false;
            return string.Equals(reasonCode, "wheel_support_unverified", StringComparison.Ordinal) ||
                   string.Equals(reasonCode, "swept_volume_not_fully_observed", StringComparison.Ordinal);
        }

        public static bool ShouldRescan(LandTerrainEvidenceStatus current,
            int completedAttempts, long elapsedTicks, bool exactPoseFresh,
            bool authorizationFresh, bool safeHoldAvailable, bool emergencyStop)
        {
            return current == LandTerrainEvidenceStatus.Unknown &&
                   completedAttempts >= 0 && completedAttempts < MaximumRescanAttempts &&
                   elapsedTicks >= 0 && elapsedTicks <= MaximumHoldTicks &&
                   exactPoseFresh && authorizationFresh && safeHoldAvailable && !emergencyStop;
        }

        public static bool CanResume(LandTerrainEvidenceStatus current, long previousTick,
            long currentTick, bool exactPoseFresh, bool authorizationFresh,
            bool sweptPathValidated)
        {
            return current == LandTerrainEvidenceStatus.Supported &&
                   previousTick >= 0 && currentTick > previousTick && exactPoseFresh &&
                   authorizationFresh && sweptPathValidated;
        }

        public static bool IsStationarySample(double speedMetersPerSecond,
            double positionDeltaMeters)
        {
            return Finite(speedMetersPerSecond) && speedMetersPerSecond >= 0 &&
                   speedMetersPerSecond <= MaximumHoldSpeedMetersPerSecond &&
                   Finite(positionDeltaMeters) && positionDeltaMeters >= 0 &&
                   positionDeltaMeters <= MaximumStationaryPositionDeltaMeters;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public sealed class LandTerrainObservationHistory
    {
        public const int Capacity = 8;
        private readonly List<LandTerrainObservationRecord> records =
            new List<LandTerrainObservationRecord>(Capacity);

        public int Count { get { return records.Count; } }
        public LandTerrainObservationRecord Latest
        { get { return records.Count == 0 ? null : records[records.Count - 1]; } }

        public bool Add(long tick, LandTerrainEvidenceStatus status, string reasonCode)
        {
            if (tick < 0 || !Enum.IsDefined(typeof(LandTerrainEvidenceStatus), status)) return false;
            reasonCode = reasonCode ?? string.Empty;
            if (reasonCode.Length > 128 || reasonCode.IndexOf('\n') >= 0 || reasonCode.IndexOf('\r') >= 0)
                return false;
            if (records.Count > 0 && tick < records[records.Count - 1].Tick) return false;
            records.Add(new LandTerrainObservationRecord(tick, status, reasonCode));
            if (records.Count > Capacity) records.RemoveAt(0);
            return true;
        }
    }

    public sealed class LandTerrainObservationRecord
    {
        public readonly long Tick;
        public readonly LandTerrainEvidenceStatus Status;
        public readonly string ReasonCode;

        public LandTerrainObservationRecord(long tick, LandTerrainEvidenceStatus status,
            string reasonCode)
        {
            Tick = tick;
            Status = status;
            ReasonCode = reasonCode ?? string.Empty;
        }
    }
}
