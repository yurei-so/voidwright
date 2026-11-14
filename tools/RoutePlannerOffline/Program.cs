using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using Voidwright.Core;

static class Program
{
    static double Number(JsonElement root, string name) => root.GetProperty(name).GetDouble();
    static double OptionalNumber(JsonElement root, string name, double fallback)
        => !root.TryGetProperty(name, out var value) || value.ValueKind == JsonValueKind.Null
            ? fallback : value.GetDouble();
    static double[] Numbers(JsonElement root, string name) => root.GetProperty(name)
        .EnumerateArray().Select(x => x.GetDouble()).ToArray();

    static object Run(JsonElement fixture, HashSet<LandRouteCell> obstacles,
        string name, LandRouteMotionContract contract)
    {
        var start = Numbers(fixture, "start");
        var goal = Numbers(fixture, "goal");
        var bounds = Numbers(fixture, "bounds");
        var watch = Stopwatch.StartNew();
        var result = LandHybridRoutePlanner.Plan(obstacles,
            start[0], start[1], Number(fixture, "headingRadians"), goal[0], goal[1],
            bounds[0], bounds[1], bounds[2], bounds[3], Number(fixture, "cellMeters"),
            Number(fixture, "halfWidthMeters"), Number(fixture, "halfLengthMeters"),
            Number(fixture, "turningRadiusMeters"), Number(fixture, "arrivalRadiusMeters"),
            fixture.GetProperty("maximumExpandedStates").GetInt32(),
            Number(fixture, "primitiveLengthMeters"), contract);
        watch.Stop();
        var limit = Number(fixture, "legRemainingMeters");
        return new {
            variant = name, found = result.Found, reason = result.Reason,
            pathMeters = result.PathMeters, forwardMeters = result.ForwardMeters,
            reverseMeters = result.ReverseMeters, directionChanges = result.DirectionChanges,
            poses = result.Poses.Count, expansions = result.ExpandedStates,
            route = (name == "aggregate_recovery_anywhere_hypothesis" ||
                     name == "aggregate_recovery_and_leg_budget_hypothesis" ||
                     name == "margin_aware_route_hypothesis") && result.Found
                ? result.Poses.Select(p => new { x = p.X, z = p.Z,
                    headingRadians = p.HeadingRadians, gear = p.Gear }).ToArray()
                : null,
            firstCollision = result.FirstCollisionRecorded ? new {
                kind = result.FirstCollisionWasOccupiedCell ? "planner_occupied_cell" : "planner_map_bounds",
                cell = result.FirstCollisionWasOccupiedCell
                    ? new[] { result.FirstCollisionCellX, result.FirstCollisionCellZ } : null,
                sampledPose = new[] { result.FirstCollisionX, result.FirstCollisionZ,
                    result.FirstCollisionHeadingRadians },
                fromPose = new[] { result.FirstCollisionFromX, result.FirstCollisionFromZ },
                gear = result.FirstCollisionGear, turn = result.FirstCollisionTurn
            } : null,
            maximumDepth = result.MaximumDepth, planningMilliseconds = watch.Elapsed.TotalMilliseconds,
            prunedUnsupportedReverse = result.PrunedUnsupportedReverse,
            prunedRecoveryLimit = result.PrunedRecoveryLimit,
            prunedRouteBudget = result.PrunedRouteBudget,
            rejectedCollisionPrimitives = result.RejectedCollisionPrimitives,
            rejectedOccupiedCellPrimitives = result.RejectedOccupiedCellPrimitives,
            rejectedMapBoundaryPrimitives = result.RejectedMapBoundaryPrimitives,
            minimumTurningRadiusMeters = Number(fixture, "turningRadiusMeters"),
            motionFeasibility = !result.Found ? "NO_ROUTE" : contract == null
                ? "HYPOTHETICAL_UNCONSTRAINED" : "PRIMITIVES_WITHIN_PLANNER_CONSTRAINTS",
            budgetFeasibility = !result.Found ? "NO_ROUTE" : result.PathMeters > limit
                ? "LEG_BUDGET_EXCEEDED" : "WITHIN_REMAINING_LEG_BUDGET",
            clearance = "UNKNOWN", groundSupport = "UNKNOWN",
            executionStatus = "AUTHORIZATION_AND_3D_VALIDATION_REQUIRED"
        };
    }

    static int ReplaySearchInput(string logPath, string inputId, string outputPath)
    {
        var headers = new Dictionary<string, JsonElement>();
        var chunks = new Dictionary<string, SortedDictionary<int, JsonElement>>();
        var recorded = new Dictionary<string, Dictionary<string, string>>();
        const string marker = "type=land-route-search-input data=";
        foreach (var line in File.ReadLines(logPath))
        {
            var markerIndex = line.IndexOf(marker, StringComparison.Ordinal);
            if (markerIndex >= 0)
            {
                using var record = JsonDocument.Parse(line.Substring(markerIndex + marker.Length));
                var value = record.RootElement.Clone();
                if (value.GetProperty("schema").GetString() != "voidwright.land-route-search-input.v1")
                    throw new InvalidDataException("unsupported LAND search-input schema");
                var id = value.GetProperty("inputId").GetString();
                if (value.GetProperty("recordType").GetString() == "header") headers[id] = value;
                else
                {
                    if (!chunks.TryGetValue(id, out var parts)) chunks[id] = parts = new SortedDictionary<int, JsonElement>();
                    parts[value.GetProperty("chunkIndex").GetInt32()] = value;
                }
                continue;
            }
            foreach (var type in new[] { "land-global-route", "land-forward-opportunity-result" })
            {
                var eventMarker = "type=" + type + " ";
                var eventIndex = line.IndexOf(eventMarker, StringComparison.Ordinal);
                if (eventIndex < 0) continue;
                var fields = line.Substring(eventIndex + eventMarker.Length).Split(' ')
                    .Select(token => token.Split(new[] { '=' }, 2))
                    .Where(pair => pair.Length == 2).ToDictionary(pair => pair[0], pair => pair[1]);
                if (fields.TryGetValue("inputId", out var linkedId)) recorded[linkedId] = fields;
            }
        }
        if (!headers.TryGetValue(inputId, out var header)) throw new InvalidDataException("planner input id not found");
        var mapId = header.GetProperty("mapSnapshotId").GetString();
        var snapshot = headers.Values.FirstOrDefault(item =>
            item.GetProperty("mapSnapshotId").GetString() == mapId &&
            item.GetProperty("obstacleCellsIncluded").GetBoolean());
        if (snapshot.ValueKind != JsonValueKind.Object || !snapshot.GetProperty("cellSnapshotComplete").GetBoolean())
            throw new InvalidDataException("complete obstacle-cell snapshot is unavailable; exact replay is unsafe");
        var snapshotId = snapshot.GetProperty("inputId").GetString();
        var expectedChunks = snapshot.GetProperty("chunkCount").GetInt32();
        if (expectedChunks < 0 || expectedChunks > 64 ||
            snapshot.GetProperty("obstacleCellCount").GetInt32() > 4096)
            throw new InvalidDataException("planner obstacle snapshot exceeds the bounded trace format");
        if (!chunks.TryGetValue(snapshotId, out var cellChunks) || cellChunks.Count != expectedChunks ||
            Enumerable.Range(0, expectedChunks).Any(index => !cellChunks.ContainsKey(index)))
            throw new InvalidDataException("obstacle-cell chunks are incomplete");

        var obstacles = new HashSet<LandRouteCell>();
        foreach (var chunk in cellChunks.Values)
        foreach (var cell in chunk.GetProperty("cells").EnumerateArray())
        {
            var values = cell.EnumerateArray().Select(value => value.GetInt32()).ToArray();
            if (values.Length != 2) throw new InvalidDataException("invalid obstacle-cell coordinate");
            obstacles.Add(new LandRouteCell(values[0], values[1]));
        }
        var expectedCount = snapshot.GetProperty("obstacleCellCount").GetInt32();
        var canonical = string.Concat(obstacles.OrderBy(cell => cell.X).ThenBy(cell => cell.Z)
            .Select(cell => cell.X.ToString(CultureInfo.InvariantCulture) + "," +
                cell.Z.ToString(CultureInfo.InvariantCulture) + "\n"));
        using (var sha = SHA256.Create())
        {
            var actualHash = string.Concat(sha.ComputeHash(Encoding.UTF8.GetBytes(canonical))
                .Select(value => value.ToString("x2", CultureInfo.InvariantCulture)));
            if (obstacles.Count != expectedCount || actualHash != snapshot.GetProperty("obstacleCellsSha256").GetString())
                throw new InvalidDataException("obstacle-cell count or hash mismatch");
        }

        LandRouteMotionContract motion = null;
        if (header.GetProperty("motionContractProvided").GetBoolean())
        {
            motion = new LandRouteMotionContract
            {
                ForwardSupported = header.GetProperty("forwardSupported").GetBoolean(),
                OrdinaryReverseSupported = header.GetProperty("ordinaryReverseSupported").GetBoolean(),
                BoundedRecoverySupported = header.GetProperty("boundedRecoverySupported").GetBoolean(),
                RecoveryAtStartOnly = header.GetProperty("recoveryAtStartOnly").GetBoolean(),
                MaximumRecoveryMeters = OptionalNumber(header, "maximumRecoveryMeters", 0),
                MaximumRouteMeters = OptionalNumber(header, "maximumRouteMeters", double.PositiveInfinity),
                ReverseStepPenaltyFactor = OptionalNumber(header, "reverseStepPenaltyFactor", 0),
                ClearanceMarginMeters = OptionalNumber(header, "clearanceMarginMeters", 0)
            };
        }
        var result = LandHybridRoutePlanner.Plan(obstacles,
            Number(header, "startX"), Number(header, "startZ"), Number(header, "startHeadingRadians"),
            Number(header, "goalX"), Number(header, "goalZ"),
            Number(header, "minimumX"), Number(header, "maximumX"),
            Number(header, "minimumZ"), Number(header, "maximumZ"), Number(header, "cellSizeMeters"),
            Number(header, "vehicleHalfWidthMeters"), Number(header, "vehicleHalfLengthMeters"),
            Number(header, "minimumTurningRadiusMeters"), Number(header, "arrivalRadiusMeters"),
            header.GetProperty("maximumExpandedStates").GetInt32(),
            Number(header, "primitiveLengthMeters"), motion);
        var status = result.Found ? "found" : "unavailable";
        var hasRecordedOutcome = recorded.TryGetValue(inputId, out var outcome);
        var recordedOutcome = hasRecordedOutcome
            ? outcome.GetValueOrDefault("status", "UNKNOWN") + ":" + outcome.GetValueOrDefault("reason", "UNKNOWN") : null;
        var outcomeMatches = hasRecordedOutcome && recordedOutcome == status + ":" + result.Reason;
        double recordedPathMeters;
        var pathMetersMatches = hasRecordedOutcome && outcome.TryGetValue("pathMeters", out var recordedPathText) &&
            double.TryParse(recordedPathText, NumberStyles.Float, CultureInfo.InvariantCulture, out recordedPathMeters) &&
            Math.Abs(recordedPathMeters - result.PathMeters) <= 0.00001;
        var expandedMatches = hasRecordedOutcome && outcome.TryGetValue("expanded", out var recordedExpanded) &&
            int.TryParse(recordedExpanded, NumberStyles.Integer, CultureInfo.InvariantCulture, out var expanded) &&
            expanded == result.ExpandedStates;
        var replayMatches = hasRecordedOutcome && outcomeMatches && pathMetersMatches && expandedMatches;
        var output = new {
            schema = "voidwright.route-search-replay.v1", inputId, mapSnapshotId = mapId,
            purpose = header.GetProperty("purpose").GetString(),
            replayBasis = "current checkout planner source; compare outcomeMatches for version drift",
            gridId = header.GetProperty("gridId").GetString(), obstacleCells = obstacles.Count,
            recordedOutcome, replayOutcome = status + ":" + result.Reason,
            outcomeMatches = hasRecordedOutcome ? (bool?)outcomeMatches : null,
            pathMetersMatches = hasRecordedOutcome ? (bool?)pathMetersMatches : null,
            expandedMatches = hasRecordedOutcome ? (bool?)expandedMatches : null,
            replayMatches = hasRecordedOutcome ? (bool?)replayMatches : null,
            found = result.Found, reason = result.Reason, expanded = result.ExpandedStates,
            pathMeters = result.PathMeters, forwardMeters = result.ForwardMeters,
            reverseMeters = result.ReverseMeters, rejectedCollisionPrimitives = result.RejectedCollisionPrimitives,
            rejectedOccupiedCellPrimitives = result.RejectedOccupiedCellPrimitives,
            rejectedMapBoundaryPrimitives = result.RejectedMapBoundaryPrimitives,
            firstCollision = result.FirstCollisionRecorded ? new {
                kind = result.FirstCollisionWasOccupiedCell ? "planner_occupied_cell" : "planner_map_bounds",
                cell = result.FirstCollisionWasOccupiedCell ? new[] { result.FirstCollisionCellX, result.FirstCollisionCellZ } : null,
                sampledPose = new[] { result.FirstCollisionX, result.FirstCollisionZ, result.FirstCollisionHeadingRadians }
            } : null,
            poses = result.Poses.Select((pose, index) => new { index, x = pose.X, z = pose.Z,
                headingRadians = pose.HeadingRadians, gear = pose.Gear }).ToArray(),
            clearance = "UNKNOWN", groundSupport = "UNKNOWN"
        };
        File.WriteAllText(outputPath, JsonSerializer.Serialize(output, new JsonSerializerOptions { WriteIndented = true }) + "\n");
        Console.WriteLine(outputPath);
        return 0;
    }

    static int Main(string[] args)
    {
        if (args.Length == 4 && args[0] == "--search-input")
            return ReplaySearchInput(args[1], args[2], args[3]);
        if (args.Length != 2) { Console.Error.WriteLine("usage: RoutePlannerOffline fixture.json result.json | --search-input game.log inputId result.json"); return 2; }
        using var document = JsonDocument.Parse(File.ReadAllText(args[0]));
        var fixture = document.RootElement;
        if (fixture.GetProperty("schema").GetString() != "voidwright.offline-route-fixture.v1")
            throw new InvalidDataException("unsupported fixture schema");
        var obstacles = new HashSet<LandRouteCell>();
        foreach (var row in fixture.GetProperty("obstacleCells").EnumerateArray())
        {
            var values = row.EnumerateArray().Select(x => x.GetInt32()).ToArray();
            if (values.Length != 2 || obstacles.Count > 8192) throw new InvalidDataException("invalid obstacle inventory");
            obstacles.Add(new LandRouteCell(values[0], values[1]));
        }
        var recovery = Number(fixture, "recoveryLimitMeters");
        var leg = Number(fixture, "legRemainingMeters");
        var variants = new object[] {
            Run(fixture, obstacles, "recorded_planner_policy", null),
            Run(fixture, obstacles, "forward_only_hypothesis", new LandRouteMotionContract()),
            Run(fixture, obstacles, "ordinary_reverse_supported_hypothesis", new LandRouteMotionContract { OrdinaryReverseSupported = true }),
            Run(fixture, obstacles, "forward_preferred_hypothesis", new LandRouteMotionContract { OrdinaryReverseSupported = true, ReverseStepPenaltyFactor = 3.0 }),
            Run(fixture, obstacles, "strong_forward_preference_hypothesis", new LandRouteMotionContract { OrdinaryReverseSupported = true, ReverseStepPenaltyFactor = 6.0 }),
            Run(fixture, obstacles, "extreme_forward_preference_hypothesis", new LandRouteMotionContract { OrdinaryReverseSupported = true, ReverseStepPenaltyFactor = 10.0 }),
            Run(fixture, obstacles, "bounded_recovery", new LandRouteMotionContract { BoundedRecoverySupported = true, RecoveryAtStartOnly = true, MaximumRecoveryMeters = recovery }),
            Run(fixture, obstacles, "margin_aware_route_hypothesis", new LandRouteMotionContract {
                ClearanceMarginMeters = OptionalNumber(fixture, "navigationClearanceMarginMeters", 0) }),
            Run(fixture, obstacles, "aggregate_recovery_anywhere_hypothesis", new LandRouteMotionContract { BoundedRecoverySupported = true, RecoveryAtStartOnly = false, MaximumRecoveryMeters = recovery }),
            Run(fixture, obstacles, "aggregate_recovery_and_leg_budget_hypothesis", new LandRouteMotionContract { BoundedRecoverySupported = true, RecoveryAtStartOnly = false, MaximumRecoveryMeters = recovery, MaximumRouteMeters = leg }),
            Run(fixture, obstacles, "forward_only", new LandRouteMotionContract()),
            Run(fixture, obstacles, "bounded_recovery_and_leg_budget", new LandRouteMotionContract { BoundedRecoverySupported = true, RecoveryAtStartOnly = true, MaximumRecoveryMeters = recovery, MaximumRouteMeters = leg })
        };
        var output = new { schema = "voidwright.offline-route-comparison.v1",
            fixturePath = Path.GetFullPath(args[0]),
            fixtureSnapshotId = fixture.GetProperty("snapshotId").GetString(),
            fixturePlanId = fixture.GetProperty("planId").GetString(),
            obstacleCells = obstacles.Count, variants };
        File.WriteAllText(args[1], JsonSerializer.Serialize(output, new JsonSerializerOptions { WriteIndented = true }) + "\n");
        Console.WriteLine(args[1]);
        return 0;
    }
}
