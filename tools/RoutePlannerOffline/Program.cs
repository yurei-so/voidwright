using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using Voidwright.Core;

static class Program
{
    static double Number(JsonElement root, string name) => root.GetProperty(name).GetDouble();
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
                     name == "aggregate_recovery_and_leg_budget_hypothesis") && result.Found
                ? result.Poses.Select(p => new { x = p.X, z = p.Z,
                    headingRadians = p.HeadingRadians, gear = p.Gear }).ToArray()
                : null,
            maximumDepth = result.MaximumDepth, planningMilliseconds = watch.Elapsed.TotalMilliseconds,
            prunedUnsupportedReverse = result.PrunedUnsupportedReverse,
            prunedRecoveryLimit = result.PrunedRecoveryLimit,
            prunedRouteBudget = result.PrunedRouteBudget,
            rejectedCollisionPrimitives = result.RejectedCollisionPrimitives,
            minimumTurningRadiusMeters = Number(fixture, "turningRadiusMeters"),
            motionFeasibility = !result.Found ? "NO_ROUTE" : contract == null
                ? "HYPOTHETICAL_UNCONSTRAINED" : "PRIMITIVES_WITHIN_PLANNER_CONSTRAINTS",
            budgetFeasibility = !result.Found ? "NO_ROUTE" : result.PathMeters > limit
                ? "LEG_BUDGET_EXCEEDED" : "WITHIN_REMAINING_LEG_BUDGET",
            clearance = "UNKNOWN", groundSupport = "UNKNOWN",
            executionStatus = "AUTHORIZATION_AND_3D_VALIDATION_REQUIRED"
        };
    }

    static int Main(string[] args)
    {
        if (args.Length != 2) { Console.Error.WriteLine("usage: RoutePlannerOffline fixture.json result.json"); return 2; }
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
