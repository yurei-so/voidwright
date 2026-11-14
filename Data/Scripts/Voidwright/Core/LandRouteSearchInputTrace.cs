using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace Voidwright.Core
{
    /// <summary>
    /// Bounded snapshot of the exact planar inputs passed to LandHybridRoutePlanner.
    /// Unoccupied cells describe planner belief only; they are not 3D clearance
    /// or wheel-support evidence.
    /// </summary>
    public sealed class LandRouteSearchInputTrace
    {
        public const string Schema = "voidwright.land-route-search-input.v1";
        public string InputId, MapSnapshotId, RunId, Purpose, CoordinateFrame, ObstacleSemantics;
        public string CellSha256;
        public const string RouteTerrainEvidenceStatus = "UNKNOWN";
        public const string RouteTerrainEvidenceReason =
            "planner input contains 2D obstacle cells only; route-bound terrain height and wheel-support samples are absent";
        public long GridId, CapturedTick;
        public TripwireVector3 MapOrigin, MapAxisX, MapAxisZ;
        public TripwireVector3 SupportPlaneOrigin, SupportPlaneNormal;
        public double CellSizeMeters, MinimumX, MaximumX, MinimumZ, MaximumZ;
        public double HalfWidthMeters, HalfLengthMeters, TurningRadiusMeters;
        public double SupportPlaneResidualMeters;
        public double StartX, StartZ, StartHeadingRadians, GoalX, GoalZ;
        public double ArrivalRadiusMeters, PrimitiveLengthMeters;
        public int MaximumExpandedStates, SourceBlockCount, AbovePlaneBlockCount;
        public int AtOrBelowPlaneBlockCount, ObstacleCellCount, CapturedObstacleCellCount;
        public bool MotionContractProvided, ForwardSupported, OrdinaryReverseSupported;
        public bool BoundedRecoverySupported, RecoveryAtStartOnly;
        public double MaximumRecoveryMeters, MaximumRouteMeters, ReverseStepPenaltyFactor;
        public double ClearanceMarginMeters;
        public bool CellSnapshotComplete, ObstacleCellsIncluded;
        public readonly List<LandRouteCell> ObstacleCells = new List<LandRouteCell>();

        public const int MaximumCapturedObstacleCells = 4096;
        public const int DefaultCellsPerRecord = 64;

        public static LandRouteSearchInputTrace Capture(string inputId, string runId,
            string purpose, long gridId, long capturedTick, TripwireVector3 mapOrigin,
            TripwireVector3 mapAxisX, TripwireVector3 mapAxisZ,
            TripwireVector3 supportPlaneOrigin, TripwireVector3 supportPlaneNormal,
            double supportPlaneResidualMeters, double cellSizeMeters,
            double minimumX, double maximumX, double minimumZ, double maximumZ,
            double halfWidthMeters, double halfLengthMeters, double turningRadiusMeters,
            double startX, double startZ, double startHeadingRadians,
            double goalX, double goalZ, double arrivalRadiusMeters,
            int maximumExpandedStates, double primitiveLengthMeters,
            LandRouteMotionContract motion, ISet<LandRouteCell> obstacles,
            int sourceBlockCount, int abovePlaneBlockCount, int atOrBelowPlaneBlockCount,
            string mapSnapshotId = null, bool includeObstacleCells = true)
        {
            if (obstacles == null) throw new ArgumentNullException("obstacles");
            var trace = new LandRouteSearchInputTrace
            {
                InputId = inputId ?? "UNKNOWN",
                MapSnapshotId = mapSnapshotId ?? inputId ?? "UNKNOWN",
                RunId = runId ?? "UNKNOWN",
                Purpose = purpose ?? "UNKNOWN",
                CoordinateFrame = "planner-local ground plane in meters; obstacle cell indices use CellSizeMeters",
                ObstacleSemantics = "static support-grid blocks classified above the measured support plane; unoccupied cells are planner belief only",
                GridId = gridId,
                CapturedTick = capturedTick,
                MapOrigin = mapOrigin,
                MapAxisX = mapAxisX,
                MapAxisZ = mapAxisZ,
                SupportPlaneOrigin = supportPlaneOrigin,
                SupportPlaneNormal = supportPlaneNormal,
                SupportPlaneResidualMeters = supportPlaneResidualMeters,
                CellSizeMeters = cellSizeMeters,
                MinimumX = minimumX,
                MaximumX = maximumX,
                MinimumZ = minimumZ,
                MaximumZ = maximumZ,
                HalfWidthMeters = halfWidthMeters,
                HalfLengthMeters = halfLengthMeters,
                TurningRadiusMeters = turningRadiusMeters,
                StartX = startX,
                StartZ = startZ,
                StartHeadingRadians = startHeadingRadians,
                GoalX = goalX,
                GoalZ = goalZ,
                ArrivalRadiusMeters = arrivalRadiusMeters,
                MaximumExpandedStates = maximumExpandedStates,
                PrimitiveLengthMeters = primitiveLengthMeters,
                SourceBlockCount = sourceBlockCount,
                AbovePlaneBlockCount = abovePlaneBlockCount,
                AtOrBelowPlaneBlockCount = atOrBelowPlaneBlockCount,
                ObstacleCellCount = obstacles.Count,
                MotionContractProvided = motion != null,
                ForwardSupported = motion == null || motion.ForwardSupported,
                OrdinaryReverseSupported = motion != null && motion.OrdinaryReverseSupported,
                BoundedRecoverySupported = motion != null && motion.BoundedRecoverySupported,
                RecoveryAtStartOnly = motion != null && motion.RecoveryAtStartOnly,
                MaximumRecoveryMeters = motion == null ? double.NaN : motion.MaximumRecoveryMeters,
                MaximumRouteMeters = motion == null ? double.NaN : motion.MaximumRouteMeters,
                ReverseStepPenaltyFactor = motion == null ? double.NaN : motion.ReverseStepPenaltyFactor,
                ClearanceMarginMeters = motion == null ? 0 : motion.ClearanceMarginMeters,
                ObstacleCellsIncluded = includeObstacleCells,
                CellSnapshotComplete = includeObstacleCells && obstacles.Count <= MaximumCapturedObstacleCells
            };
            var sorted = new List<LandRouteCell>(obstacles);
            sorted.Sort((left, right) => left.X != right.X ? left.X.CompareTo(right.X) : left.Z.CompareTo(right.Z));
            trace.CellSha256 = HashCells(sorted);
            var take = includeObstacleCells ? Math.Min(sorted.Count, MaximumCapturedObstacleCells) : 0;
            for (var index = 0; index < take; index++) trace.ObstacleCells.Add(sorted[index]);
            trace.CapturedObstacleCellCount = take;
            return trace;
        }

        /// <summary>Returns one header and bounded obstacle-cell chunks as JSON records.</summary>
        public IList<string> ToJsonRecords(int cellsPerRecord = DefaultCellsPerRecord)
        {
            if (cellsPerRecord < 1 || cellsPerRecord > 256)
                throw new ArgumentException("Cells per record must be between 1 and 256.", "cellsPerRecord");
            var records = new List<string>();
            var chunkCount = ObstacleCells.Count == 0 ? 0 :
                (ObstacleCells.Count + cellsPerRecord - 1) / cellsPerRecord;
            var header = new StringBuilder();
            header.Append("{\"schema\":").Append(Q(Schema));
            Add(header, "recordType", "header"); Add(header, "inputId", InputId);
            Add(header, "mapSnapshotId", MapSnapshotId);
            Add(header, "runId", RunId); Add(header, "purpose", Purpose);
            Add(header, "coordinateFrame", CoordinateFrame); Add(header, "obstacleSemantics", ObstacleSemantics);
            Add(header, "routeTerrainEvidenceStatus", RouteTerrainEvidenceStatus);
            Add(header, "routeTerrainEvidenceReason", RouteTerrainEvidenceReason);
            Add(header, "gridId", GridId.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"capturedTick\":").Append(CapturedTick.ToString(CultureInfo.InvariantCulture));
            Add(header, "mapOrigin", VectorJson(MapOrigin)); Add(header, "mapAxisX", VectorJson(MapAxisX));
            Add(header, "mapAxisZ", VectorJson(MapAxisZ)); Add(header, "supportPlaneOrigin", VectorJson(SupportPlaneOrigin));
            Add(header, "supportPlaneNormal", VectorJson(SupportPlaneNormal));
            Number(header, "supportPlaneResidualMeters", SupportPlaneResidualMeters);
            Number(header, "cellSizeMeters", CellSizeMeters); Number(header, "minimumX", MinimumX);
            Number(header, "maximumX", MaximumX); Number(header, "minimumZ", MinimumZ); Number(header, "maximumZ", MaximumZ);
            Number(header, "vehicleHalfWidthMeters", HalfWidthMeters); Number(header, "vehicleHalfLengthMeters", HalfLengthMeters);
            Number(header, "minimumTurningRadiusMeters", TurningRadiusMeters);
            Number(header, "startX", StartX); Number(header, "startZ", StartZ); Number(header, "startHeadingRadians", StartHeadingRadians);
            Number(header, "goalX", GoalX); Number(header, "goalZ", GoalZ);
            Number(header, "arrivalRadiusMeters", ArrivalRadiusMeters); Number(header, "primitiveLengthMeters", PrimitiveLengthMeters);
            header.Append(",\"maximumExpandedStates\":").Append(MaximumExpandedStates.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"sourceBlockCount\":").Append(SourceBlockCount.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"abovePlaneBlockCount\":").Append(AbovePlaneBlockCount.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"atOrBelowPlaneBlockCount\":").Append(AtOrBelowPlaneBlockCount.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"obstacleCellCount\":").Append(ObstacleCellCount.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"motionContractProvided\":").Append(MotionContractProvided ? "true" : "false");
            header.Append(",\"forwardSupported\":").Append(ForwardSupported ? "true" : "false");
            header.Append(",\"ordinaryReverseSupported\":").Append(OrdinaryReverseSupported ? "true" : "false");
            header.Append(",\"boundedRecoverySupported\":").Append(BoundedRecoverySupported ? "true" : "false");
            header.Append(",\"recoveryAtStartOnly\":").Append(RecoveryAtStartOnly ? "true" : "false");
            Number(header, "maximumRecoveryMeters", MaximumRecoveryMeters); Number(header, "maximumRouteMeters", MaximumRouteMeters);
            Number(header, "reverseStepPenaltyFactor", ReverseStepPenaltyFactor);
            Number(header, "clearanceMarginMeters", ClearanceMarginMeters);
            Add(header, "obstacleCellsSha256", CellSha256);
            header.Append(",\"capturedObstacleCellCount\":").Append(ObstacleCells.Count.ToString(CultureInfo.InvariantCulture));
            header.Append(",\"obstacleCellsIncluded\":").Append(ObstacleCellsIncluded ? "true" : "false");
            header.Append(",\"cellSnapshotComplete\":").Append(CellSnapshotComplete ? "true" : "false");
            header.Append(",\"chunkCount\":").Append(chunkCount.ToString(CultureInfo.InvariantCulture)).Append('}');
            records.Add(header.ToString());

            for (var chunk = 0; chunk < chunkCount; chunk++)
            {
                var start = chunk * cellsPerRecord;
                var end = Math.Min(ObstacleCells.Count, start + cellsPerRecord);
                var record = new StringBuilder();
                record.Append("{\"schema\":").Append(Q(Schema));
                Add(record, "recordType", "obstacleCells"); Add(record, "inputId", InputId);
                record.Append(",\"chunkIndex\":").Append(chunk.ToString(CultureInfo.InvariantCulture));
                record.Append(",\"chunkCount\":").Append(chunkCount.ToString(CultureInfo.InvariantCulture));
                record.Append(",\"cells\":[");
                for (var index = start; index < end; index++)
                {
                    if (index > start) record.Append(',');
                    var cell = ObstacleCells[index];
                    record.Append('[').Append(cell.X.ToString(CultureInfo.InvariantCulture)).Append(',')
                        .Append(cell.Z.ToString(CultureInfo.InvariantCulture)).Append(']');
                }
                record.Append("]}"); records.Add(record.ToString());
            }
            return records;
        }

        private static string HashCells(IList<LandRouteCell> cells)
        {
            var text = new StringBuilder();
            foreach (var cell in cells)
                text.Append(cell.X.ToString(CultureInfo.InvariantCulture)).Append(',')
                    .Append(cell.Z.ToString(CultureInfo.InvariantCulture)).Append('\n');
            return Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(text.ToString()));
        }

        private static string VectorJson(TripwireVector3 v)
            => "{\"x\":" + F(v.X) + ",\"y\":" + F(v.Y) + ",\"z\":" + F(v.Z) + "}";
        private static string F(double v) => !Finite(v) ? "null" : v.ToString("R", CultureInfo.InvariantCulture);
        private static bool Finite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);
        private static void Number(StringBuilder b, string key, double value)
            => b.Append(',').Append(Q(key)).Append(':').Append(F(value));
        private static void Add(StringBuilder b, string key, string value) => b.Append(',').Append(Q(key)).Append(':').Append(value != null && value.StartsWith("{", StringComparison.Ordinal) ? value : Q(value));
        private static string Q(string value)
        {
            if (value == null) return "null";
            var b = new StringBuilder("\"");
            foreach (var c in value)
            {
                if (c == '"' || c == '\\') b.Append('\\').Append(c);
                else if (c == '\n') b.Append("\\n");
                else if (c == '\r') b.Append("\\r");
                else if (c == '\t') b.Append("\\t");
                else if (c < 32) b.Append("\\u").Append(((int)c).ToString("x4", CultureInfo.InvariantCulture));
                else b.Append(c);
            }
            return b.Append('"').ToString();
        }
    }
}
