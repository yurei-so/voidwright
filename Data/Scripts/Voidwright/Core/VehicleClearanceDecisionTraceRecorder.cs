using System;
using System.Text;

namespace Voidwright.Core
{
    /// <summary>
    /// Bounded telemetry sampler for evaluator-owned decision traces. It does not
    /// alter evaluation or motion permission; skipped/oversized traces stay explicit.
    /// </summary>
    public sealed class VehicleClearanceDecisionTraceRecorder
    {
        public const int DefaultMaximumPayloadBytes = 65536;
        public const int DefaultMaximumRecordsPerRun = 192;
        public const long DefaultRefreshIntervalTicks = 60;
        public const double DefaultMinimumPoseShiftMeters = 1.0;

        private readonly int maximumPayloadBytes;
        private readonly int maximumRecordsPerRun;
        private readonly long refreshIntervalTicks;
        private readonly double minimumPoseShiftMeters;
        private string runId;
        private string lastSignature;
        private TripwireVector3 lastPosition;
        private long lastTick;
        private bool hasLastPosition;
        private int emittedRecords;
        private bool budgetOmissionReported;

        public VehicleClearanceDecisionTraceRecorder(
            int maximumPayloadBytes = DefaultMaximumPayloadBytes,
            int maximumRecordsPerRun = DefaultMaximumRecordsPerRun,
            long refreshIntervalTicks = DefaultRefreshIntervalTicks,
            double minimumPoseShiftMeters = DefaultMinimumPoseShiftMeters)
        {
            if (maximumPayloadBytes < 1) throw new ArgumentException("Payload byte limit must be positive.", "maximumPayloadBytes");
            if (maximumRecordsPerRun < 1) throw new ArgumentException("Record limit must be positive.", "maximumRecordsPerRun");
            if (refreshIntervalTicks < 1) throw new ArgumentException("Refresh interval must be positive.", "refreshIntervalTicks");
            if (!Finite(minimumPoseShiftMeters) || minimumPoseShiftMeters <= 0)
                throw new ArgumentException("Minimum pose shift must be finite and positive.", "minimumPoseShiftMeters");
            this.maximumPayloadBytes = maximumPayloadBytes;
            this.maximumRecordsPerRun = maximumRecordsPerRun;
            this.refreshIntervalTicks = refreshIntervalTicks;
            this.minimumPoseShiftMeters = minimumPoseShiftMeters;
        }

        public VehicleClearanceTraceRecord TryRecord(string currentRunId,
            VehicleClearanceDecisionTrace trace)
        {
            if (trace == null) return null;
            currentRunId = string.IsNullOrWhiteSpace(currentRunId) ? "UNKNOWN" : currentRunId;
            if (!string.Equals(runId, currentRunId, StringComparison.Ordinal)) Reset(currentRunId);

            var positionKnown = trace.CandidatePath.Count > 0 && trace.CandidatePath[0].IsFinite;
            var position = positionKnown ? trace.CandidatePath[0] : new TripwireVector3(0, 0, 0);
            var signature = Signature(trace);
            var moved = positionKnown && hasLastPosition &&
                Distance(position, lastPosition) >= minimumPoseShiftMeters;
            var refreshed = trace.DecisionTick >= lastTick &&
                trace.DecisionTick - lastTick >= refreshIntervalTicks;
            var changed = !string.Equals(signature, lastSignature, StringComparison.Ordinal);
            var first = emittedRecords == 0;
            if (!first && !changed && !moved && !refreshed) return null;

            lastSignature = signature;
            lastTick = trace.DecisionTick;
            lastPosition = position;
            hasLastPosition = positionKnown;

            if (emittedRecords >= maximumRecordsPerRun)
            {
                if (budgetOmissionReported) return null;
                budgetOmissionReported = true;
                return new VehicleClearanceTraceRecord
                {
                    Sequence = emittedRecords,
                    OmissionReason = "run_record_budget_exhausted",
                    PayloadBytes = 0,
                    DecisionId = trace.DecisionId,
                    RouteId = trace.RouteId
                };
            }

            var json = trace.ToJson();
            var payloadBytes = Encoding.UTF8.GetByteCount(json);
            emittedRecords++;
            if (payloadBytes > maximumPayloadBytes)
                return new VehicleClearanceTraceRecord
                {
                    Sequence = emittedRecords,
                    OmissionReason = "payload_size_limit",
                    PayloadBytes = payloadBytes,
                    DecisionId = trace.DecisionId,
                    RouteId = trace.RouteId
                };
            return new VehicleClearanceTraceRecord
            {
                Sequence = emittedRecords,
                Json = json,
                PayloadBytes = payloadBytes,
                DecisionId = trace.DecisionId,
                RouteId = trace.RouteId
            };
        }

        private void Reset(string newRunId)
        {
            runId = newRunId;
            lastSignature = null;
            lastPosition = new TripwireVector3(0, 0, 0);
            lastTick = 0;
            hasLastPosition = false;
            emittedRecords = 0;
            budgetOmissionReported = false;
        }

        private static string Signature(VehicleClearanceDecisionTrace trace)
        {
            var signature = new StringBuilder();
            signature.Append(trace.RouteId).Append('|').Append(trace.Status).Append('|')
                .Append(trace.ReasonCode).Append('|').Append(trace.ObstacleIdentity).Append('|')
                .Append(trace.LateralWidthProfileStatus).Append('|').Append(trace.SupportVerified);
            foreach (var segment in trace.Segments)
                signature.Append('|').Append(segment.Status).Append(':').Append(segment.ProfileClass)
                    .Append(':').Append(segment.ObstacleIdentity);
            return signature.ToString();
        }

        private static double Distance(TripwireVector3 left, TripwireVector3 right)
        {
            var x = left.X - right.X; var y = left.Y - right.Y; var z = left.Z - right.Z;
            return Math.Sqrt(x * x + y * y + z * z);
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public sealed class VehicleClearanceTraceRecord
    {
        public int Sequence;
        public string Json;
        public string OmissionReason;
        public int PayloadBytes;
        public string DecisionId;
        public string RouteId;
        public bool Included => Json != null;
    }
}
