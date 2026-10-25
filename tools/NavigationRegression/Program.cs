using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using Voidwright.Core;

#nullable enable

internal static class Program
{
    private static int Main(string[] args)
    {
        try
        {
            var manifestPath = Path.GetFullPath(args.Length > 0 ? args[0] : "scenarios/navigation-regression/v1/blue-height-sensitivity.json");
            var outputDirectory = Path.GetFullPath(args.Length > 1 ? args[1] : "artifacts/navigation-regression/latest");
            var root = Directory.GetCurrentDirectory();
            var manifest = JsonDocument.Parse(File.ReadAllText(manifestPath));
            var doc = manifest.RootElement;
            Require(doc.GetProperty("schema").GetString() == "voidwright.navigation-regression.v1", "unsupported scenario schema");
            var map = doc.GetProperty("map");
            var manifestDirectory = Path.GetDirectoryName(manifestPath)!;
            var assetBase = map.TryGetProperty("assetBase", out var assetBaseElement)
                ? assetBaseElement.GetString() : "repository";
            Require(assetBase is "repository" or "manifest", "unsupported map.assetBase");
            var assetRoot = assetBase == "manifest" ? manifestDirectory : root;
            var geometryPaths = new Dictionary<string, string>
            {
                ["sourceEvidence"] = Path.GetFullPath(Path.Combine(assetRoot, map.GetProperty("sourceEvidence").GetString()!)),
                ["counterfactualEvidence"] = Path.GetFullPath(Path.Combine(assetRoot, map.GetProperty("counterfactualEvidence").GetString()!))
            };
            var vehicle = doc.GetProperty("vehicle");
            var plannerConfig = doc.GetProperty("planner");
            var controller = doc.GetProperty("controller");
            var results = new List<ScenarioResult>();
            foreach (var scenario in doc.GetProperty("scenarios").EnumerateArray())
            {
                var geometryKey = scenario.GetProperty("geometry").GetString()!;
                if (!geometryPaths.TryGetValue(geometryKey, out var geometryPath))
                    throw new InvalidDataException("unknown geometry binding: " + geometryKey);
                results.Add(RunScenario(scenario, geometryPath, assetRoot, vehicle, plannerConfig, controller, map));
            }
            Directory.CreateDirectory(outputDirectory);
            foreach (var result in results)
            {
                if (result.Telemetry is null) continue;
                Require(System.Text.RegularExpressions.Regex.IsMatch(result.Id, "^[a-z0-9][a-z0-9-]{0,95}$"),
                    "scenario id is not a safe telemetry filename");
                var fileName = "telemetry-" + result.Id + ".csv";
                File.WriteAllText(Path.Combine(outputDirectory, fileName), RenderTelemetry(result.Telemetry));
                result.TelemetryFile = fileName;
                result.TelemetrySampleCount = result.Telemetry.Count;
                result.Telemetry = null;
            }
            var sourceHash = CoreTreeHash(Path.Combine(root, "Data", "Scripts", "Voidwright", "Core"));
            var report = new RegressionReport
            {
                Schema = "voidwright.navigation-regression-report.v1",
                ScenarioManifest = Path.GetRelativePath(root, manifestPath),
                ScenarioManifestSha256 = Sha256(File.ReadAllBytes(manifestPath)),
                PlannerControllerCoreSha256 = sourceHash,
                Results = results.ToArray()
            };
            var jsonPath = Path.Combine(outputDirectory, "report.json");
            var markdownPath = Path.Combine(outputDirectory, "summary.md");
            File.WriteAllText(jsonPath, JsonSerializer.Serialize(report, new JsonSerializerOptions { WriteIndented = true }) + "\n");
            File.WriteAllText(markdownPath, RenderSummary(report));
            Console.WriteLine($"Navigation regression: {results.Count(r => r.RegressionPassed)}/{results.Count} scenarios matched expectations");
            Console.WriteLine(Path.GetRelativePath(root, jsonPath));
            Console.WriteLine(Path.GetRelativePath(root, markdownPath));
            return results.All(r => r.RegressionPassed) ? 0 : 1;
        }
        catch (Exception ex)
        {
            Console.Error.WriteLine("navigation-regression: " + ex.Message);
            return 2;
        }
    }

    private static ScenarioResult RunScenario(JsonElement scenario, string geometryPath, string assetRoot,
        JsonElement vehicle, JsonElement plannerConfig, JsonElement controller, JsonElement mapConfig)
    {
        using var geometryDoc = JsonDocument.Parse(File.ReadAllText(geometryPath));
        var geometry = geometryDoc.RootElement;
        Require(geometry.GetProperty("schema").GetString() == mapConfig.GetProperty("schema").GetString(), "geometry schema mismatch: " + geometryPath);
        var start = ReadPair(geometry.GetProperty("start"));
        var goal = ReadPair(geometry.GetProperty("goal"));
        Require(PairEquals(start, ReadPair(scenario.GetProperty("start"))), "scenario start does not match bound archived geometry");
        Require(PairEquals(goal, ReadPair(scenario.GetProperty("destination"))), "scenario destination does not match bound archived geometry");
        var walls = ReadPoints(geometry.GetProperty("walls"));
        var deck = ReadPoints(geometry.GetProperty("deck"));
        var size = Int(plannerConfig, "frameWidthCells");
        var cellSize = Number(plannerConfig, "cellSizeMeters");
        Require(Math.Ceiling(Number(plannerConfig, "plannerMinimumClearanceMeters") / cellSize) ==
                Number(plannerConfig, "minimumObstacleClearanceCells"), "clearance settings disagree");
        var frameMinimum = Number(plannerConfig, "frameMinimumMeters");
        var frame = new PlanarNavigationFrame(frameMinimum, frameMinimum, 1, 0, 0, 1, cellSize);
        var profile = new VehicleProfile(MobilityClass.Land,
            (int)Math.Ceiling(Number(vehicle, "halfWidthMeters") / cellSize),
            (int)Math.Ceiling(Number(vehicle, "halfHeightMeters") / cellSize),
            (int)Math.Ceiling(Number(vehicle, "halfLengthMeters") / cellSize),
            Number(vehicle, "maximumSlope"), Int(vehicle, "maximumStepCells"), Number(vehicle, "turnPenalty"),
            requiresObservedHeights: vehicle.GetProperty("requiresObservedHeights").GetBoolean(),
            heightResolutionMeters: Number(vehicle, "heightResolutionMeters"));
        var observed = new ObservedLandMap(size, size, frame, profile);
        for (var x = 0; x < size; x++)
        for (var z = 0; z < size; z++)
        {
            var point = frame.CellToWorld(x, z);
            if (deck.Any(block => Math.Abs(block.X - point.X) <= cellSize * 0.875 && Math.Abs(block.Z - point.Z) <= cellSize * 0.875))
            {
                observed.ObserveRay(point.X, point.Z, point.X, point.Z, false);
                observed.SetObservedSurfaceHeightMeters(point.X, point.Z, 0);
            }
            if (walls.Any(block => Math.Abs(block.X - point.X) < cellSize * 0.5 && Math.Abs(block.Z - point.Z) < cellSize * 0.5))
                observed.ObserveRay(point.X, point.Z, point.X, point.Z, true);
        }
        Require(frame.TryWorldToCell(start[0], start[1], out var startX, out var startZ), "start outside configured map frame");
        var startCell = new GridPoint(startX, 0, startZ);
        observed.ObserveOccupiedFootprint(start[0], start[1]);
        var limits = LandRouteFollowerTuningPolicy.Create(
            Number(vehicle, "wheelbaseMeters"), Number(vehicle, "maximumSteeringAngleRadians"),
            size * cellSize / 2.0, Number(vehicle, "maximumSpeedMetersPerSecond"),
            Number(controller, "maximumAccelerationMetersPerSecondSquared"),
            Number(controller, "maximumBrakingMetersPerSecondSquared"),
            Number(controller, "lateralAccelerationMetersPerSecondSquared"),
            Number(controller, "arrivalRadiusMeters"),
            Number(controller, "lookaheadTurningRadiusFraction"),
            Number(controller, "lookaheadSeconds"));
        if (limits == null || !limits.IsValid())
            throw new InvalidDataException("controller tuning produced invalid follower limits");
        var planner = new LandKinematicPlanner();
        var found = planner.TryPlanFromPose(observed, startCell, start[0], start[1], 0,
            goal[0], goal[1], frame, limits, Int(plannerConfig, "maximumExpandedNodes"),
            out var route, out var path, out var exploration);
        var status = route == null ? "Unknown" : route.Status.ToString();
        var expectedStatus = scenario.GetProperty("expectedPlannerStatus").GetString()!;
        var result = new ScenarioResult
        {
            Id = scenario.GetProperty("id").GetString()!,
            Label = scenario.GetProperty("label").GetString()!,
            Evidence = scenario.GetProperty("evidence").GetString()!,
            GeometryFile = Path.GetRelativePath(assetRoot, geometryPath),
            GeometrySha256 = Sha256(File.ReadAllBytes(geometryPath)),
            GeometryStart = start,
            Destination = goal,
            ObstacleCount = walls.Length,
            ExpectedPlannerStatus = expectedStatus,
            PlannerStatus = status,
            PlannerExpandedNodes = route?.ExpandedNodes ?? 0,
            Exploration = exploration,
            ArrivalSuccess = false,
            PathLengthMeters = null,
            MinimumClearanceMeters = null,
            ReverseDistanceMeters = null,
            ReverseSamples = null,
            SteeringSaturationSamples = null,
            SteeringSamples = null,
            SimulatedSeconds = null,
            ArrivalErrorMeters = null,
            ArrivalRadiusMeters = Number(controller, "arrivalRadiusMeters"),
            RegressionPassed = false,
            Limitations = new List<string>
            {
                "Offline rasterized archived map and deterministic kinematic follower only; not game physics or live vehicle validation."
            }
        };
        if (found && path != null && path.Count > 1)
        {
            var routePathLength = 0.0;
            var reverseDistance = 0.0;
            var minimumCells = int.MaxValue;
            for (var i = 1; i < path.Count; i++)
            {
                var segment = Distance(path[i - 1].X, path[i - 1].Z, path[i].X, path[i].Z);
                routePathLength += segment;
                if (path[i].Direction < 0) reverseDistance += segment;
                if (frame.TryWorldToCell(path[i].X, path[i].Z, out var x, out var z))
                    minimumCells = Math.Min(minimumCells, observed.ObstacleClearanceCells(new GridPoint(x, 0, z)));
            }
            var follower = Simulate(path, goal[0], goal[1], limits, vehicle, controller, observed, frame);
            result.PathLengthMeters = follower.PathLength;
            result.PlannerPathLengthMeters = routePathLength;
            result.MinimumClearanceMeters = minimumCells == int.MaxValue ? null : minimumCells * cellSize;
            if (follower.MinimumClearanceCells.HasValue)
            {
                var followerClearance = follower.MinimumClearanceCells.Value * Number(plannerConfig, "cellSizeMeters");
                result.MinimumClearanceMeters = result.MinimumClearanceMeters.HasValue
                    ? Math.Min(result.MinimumClearanceMeters.Value, followerClearance) : followerClearance;
            }
            result.ReverseDistanceMeters = reverseDistance;
            result.ReverseSamples = follower.ReverseSamples;
            result.SteeringSaturationSamples = follower.SaturatedSamples;
            result.SteeringSamples = follower.SteeringSamples;
            result.SimulatedSeconds = follower.Seconds;
            result.ArrivalErrorMeters = follower.ArrivalError;
            result.ArrivalSuccess = follower.Arrived;
            result.ControllerStop = follower.StopReason;
            result.ArrivalSuccess = result.ArrivalErrorMeters <= result.ArrivalRadiusMeters && follower.Arrived;
            result.Telemetry = follower.Frames;
        }
        else
        {
            result.ControllerStop = "not-run-no-planner-route";
            result.Limitations.Add("Controller metrics are unavailable because the planner returned no route; values are null, not inferred.");
        }
        var expectedArrivalElement = scenario.GetProperty("expectedFollowerArrival");
        var arrivalMatches = expectedArrivalElement.ValueKind == JsonValueKind.Null ||
                             expectedArrivalElement.GetBoolean() == result.ArrivalSuccess;
        result.RegressionPassed = expectedStatus == status && arrivalMatches;
        return result;
    }

    private static FollowerResult Simulate(IList<PlanarPoint> route, double goalX, double goalZ,
        LandRouteFollowLimits limits, JsonElement vehicle, JsonElement controller, ObservedLandMap map, PlanarNavigationFrame frame)
    {
        var follower = new LandRouteFollower();
        var x = route[0].X; var z = route[0].Z; var heading = 0.0; var speed = 0.0;
        var pathLength = 0.0; var seconds = 0.0; var reverseSamples = 0; var saturated = 0; var samples = 0;
        var minimumClearanceCells = int.MaxValue; var braking = false;
        var frames = new List<ControllerSample>();
        var dt = Number(controller, "timeStepSeconds");
        var maxSeconds = Number(controller, "maximumSimulationSeconds");
        var saturationThreshold = Number(controller, "steeringSaturationThreshold");
        var stopReason = "timeout";
        while (seconds < maxSeconds)
        {
            var command = follower.Update(route, 0, x, z, heading, speed, limits, speed < 0, true, braking);
            if (command.Status == LandRouteFollowStatus.InvalidRoute || command.Status == LandRouteFollowStatus.InvalidState)
            { stopReason = "invalid-controller-state:" + command.Status; break; }
            samples++;
            if (Math.Abs(command.Steering) >= saturationThreshold) saturated++;
            if (command.Reverse) reverseSamples++;
            var currentSpeed = Math.Abs(speed);
            var nextSpeed = command.Brake ? Math.Max(0, currentSpeed - Number(controller, "maximumBrakingMetersPerSecondSquared") * dt) : command.Throttle > 0
                ? Math.Min(command.DesiredSpeedMetersPerSecond, currentSpeed + Math.Min(Number(controller, "maximumAccelerationMetersPerSecondSquared"), command.Throttle * Number(controller, "maximumAccelerationMetersPerSecondSquared")) * dt)
                : Math.Max(0, currentSpeed - 0.05 * dt);
            speed = command.Reverse ? -nextSpeed : nextSpeed;
            braking = command.Brake;
            var curvature = Math.Tan(command.Steering * Number(vehicle, "maximumSteeringAngleRadians")) /
                            Number(vehicle, "wheelbaseMeters");
            heading += speed * curvature * dt;
            var nextX = x + speed * Math.Sin(heading) * dt;
            var nextZ = z + speed * Math.Cos(heading) * dt;
            pathLength += Distance(x, z, nextX, nextZ); x = nextX; z = nextZ; seconds += dt;
            if (frame.TryWorldToCell(x, z, out var cellX, out var cellZ))
                minimumClearanceCells = Math.Min(minimumClearanceCells,
                    map.ObstacleClearanceCells(new GridPoint(cellX, 0, cellZ)));
            frames.Add(new ControllerSample
            {
                Tick = samples,
                TimeSeconds = seconds,
                X = x,
                Z = z,
                HeadingRadians = heading,
                SpeedMetersPerSecond = speed,
                Steering = command.Steering,
                Reverse = command.Reverse,
                Brake = command.Brake,
                DistanceToTargetMeters = Distance(x, z, goalX, goalZ),
                ClearanceCells = frame.TryWorldToCell(x, z, out cellX, out cellZ)
                    ? map.ObstacleClearanceCells(new GridPoint(cellX, 0, cellZ)) : null
            });
            if (command.Status == LandRouteFollowStatus.Arrived)
            { stopReason = "arrived"; break; }
        }
        return new FollowerResult
        {
            PathLength = pathLength,
            Seconds = seconds,
            ArrivalError = Distance(x, z, goalX, goalZ),
            Arrived = stopReason == "arrived",
            ReverseSamples = reverseSamples,
            SaturatedSamples = saturated,
            SteeringSamples = samples,
            MinimumClearanceCells = minimumClearanceCells == int.MaxValue ? null : minimumClearanceCells,
            Frames = frames,
            StopReason = stopReason
        };
    }

    private static string RenderTelemetry(IReadOnlyList<ControllerSample> samples)
    {
        var output = new StringBuilder("tick,time_s,x_m,z_m,heading_rad,speed_mps,steering,reverse,brake,distance_to_target_m,raster_clearance_cells\n");
        foreach (var sample in samples)
        {
            string N(double value) => value.ToString("R", CultureInfo.InvariantCulture);
            output.Append(sample.Tick).Append(',').Append(N(sample.TimeSeconds)).Append(',')
                .Append(N(sample.X)).Append(',').Append(N(sample.Z)).Append(',')
                .Append(N(sample.HeadingRadians)).Append(',').Append(N(sample.SpeedMetersPerSecond)).Append(',')
                .Append(N(sample.Steering)).Append(',').Append(sample.Reverse ? "1" : "0").Append(',')
                .Append(sample.Brake ? "1" : "0").Append(',').Append(N(sample.DistanceToTargetMeters)).Append(',')
                .Append(sample.ClearanceCells?.ToString(CultureInfo.InvariantCulture) ?? "").Append('\n');
        }
        return output.ToString();
    }

    private static double[] ReadPair(JsonElement element)
    {
        Require(element.ValueKind == JsonValueKind.Array && element.GetArrayLength() == 2, "expected 2D point pair");
        return element.EnumerateArray().Select(v => v.GetDouble()).ToArray();
    }

    private static bool PairEquals(double[] left, double[] right)
        => left.Length == right.Length && Math.Abs(left[0] - right[0]) <= 1e-9 && Math.Abs(left[1] - right[1]) <= 1e-9;

    private static PlanarPoint[] ReadPoints(JsonElement element)
        => element.EnumerateArray().Select(p => { var pair = ReadPair(p); return new PlanarPoint(pair[0], pair[1]); }).ToArray();

    private static double Number(JsonElement objectElement, string name) => objectElement.GetProperty(name).GetDouble();
    private static int Int(JsonElement objectElement, string name) => objectElement.GetProperty(name).GetInt32();
    private static void Require(bool condition, string message) { if (!condition) throw new InvalidDataException(message); }
    private static double Distance(double x1, double z1, double x2, double z2)
    { var dx = x1 - x2; var dz = z1 - z2; return Math.Sqrt(dx * dx + dz * dz); }
    private static string Sha256(byte[] bytes) => Convert.ToHexString(SHA256.HashData(bytes)).ToLowerInvariant();
    private static string CoreTreeHash(string directory)
    {
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        foreach (var file in Directory.GetFiles(directory, "*.cs", SearchOption.AllDirectories).OrderBy(p => p, StringComparer.Ordinal))
        {
            var relative = Path.GetRelativePath(directory, file).Replace('\\', '/');
            hash.AppendData(Encoding.UTF8.GetBytes(relative + "\0"));
            hash.AppendData(File.ReadAllBytes(file));
        }
        return Convert.ToHexString(hash.GetHashAndReset()).ToLowerInvariant();
    }

    private static string RenderSummary(RegressionReport report)
    {
        var text = new StringBuilder();
        text.AppendLine("# Offline navigation regression").AppendLine();
        text.AppendLine($"Manifest: `{report.ScenarioManifest}`  ");
        text.AppendLine($"Manifest SHA-256: `{report.ScenarioManifestSha256}`  ");
        text.AppendLine($"Planner/controller Core SHA-256: `{report.PlannerControllerCoreSha256}`").AppendLine();
        text.AppendLine("| Scenario | Expected planner | Result | Arrival | Time (s) | Error (m) | Path (m) | Min clearance (m) | Reverse | Steering saturation |");
        text.AppendLine("|---|---|---|---:|---:|---:|---:|---:|---:|---:|");
        foreach (var r in report.Results)
            text.AppendLine($"| {r.Label} | {r.ExpectedPlannerStatus} | {r.PlannerStatus} ({(r.RegressionPassed ? "PASS" : "FAIL")}) | {Fmt(r.ArrivalSuccess)} | {Fmt(r.SimulatedSeconds)} | {Fmt(r.ArrivalErrorMeters)} | {Fmt(r.PathLengthMeters)} | {Fmt(r.MinimumClearanceMeters)} | {Fmt(r.ReverseSamples)} samples / {Fmt(r.ReverseDistanceMeters)} m | {Fmt(r.SteeringSaturationSamples)}/{Fmt(r.SteeringSamples)} |");
        text.AppendLine().AppendLine("`n/a` means the metric was not produced by that scenario. This is an offline raster and kinematic replay; it is not Space Engineers physics or live vehicle evidence.");
        return text.ToString();
    }

    private static string Fmt(object? value) => value switch
    {
        null => "n/a",
        bool b => b ? "yes" : "no",
        double d => d.ToString("0.00", CultureInfo.InvariantCulture),
        int i => i.ToString(CultureInfo.InvariantCulture),
        _ => Convert.ToString(value, CultureInfo.InvariantCulture) ?? "n/a"
    };

    private sealed class FollowerResult
    {
        public double PathLength { get; set; }
        public double Seconds { get; set; }
        public double ArrivalError { get; set; }
        public bool Arrived { get; set; }
        public int ReverseSamples { get; set; }
        public int SaturatedSamples { get; set; }
        public int SteeringSamples { get; set; }
        public int? MinimumClearanceCells { get; set; }
        public List<ControllerSample> Frames { get; set; } = new();
        public string StopReason { get; set; } = "";
    }

    private sealed class ControllerSample
    {
        public int Tick { get; set; }
        public double TimeSeconds { get; set; }
        public double X { get; set; }
        public double Z { get; set; }
        public double HeadingRadians { get; set; }
        public double SpeedMetersPerSecond { get; set; }
        public double Steering { get; set; }
        public bool Reverse { get; set; }
        public bool Brake { get; set; }
        public double DistanceToTargetMeters { get; set; }
        public int? ClearanceCells { get; set; }
    }

    private sealed class ScenarioResult
    {
        public string Id { get; set; } = "";
        public string Label { get; set; } = "";
        public string Evidence { get; set; } = "";
        public string GeometryFile { get; set; } = "";
        public string GeometrySha256 { get; set; } = "";
        public double[] GeometryStart { get; set; } = Array.Empty<double>();
        public double[] Destination { get; set; } = Array.Empty<double>();
        public int ObstacleCount { get; set; }
        public string ExpectedPlannerStatus { get; set; } = "";
        public string PlannerStatus { get; set; } = "";
        public int PlannerExpandedNodes { get; set; }
        public bool Exploration { get; set; }
        public bool ArrivalSuccess { get; set; }
        public double? PlannerPathLengthMeters { get; set; }
        public double? PathLengthMeters { get; set; }
        public double? MinimumClearanceMeters { get; set; }
        public double? ReverseDistanceMeters { get; set; }
        public int? ReverseSamples { get; set; }
        public int? SteeringSaturationSamples { get; set; }
        public int? SteeringSamples { get; set; }
        public double? SimulatedSeconds { get; set; }
        public double? ArrivalErrorMeters { get; set; }
        public double ArrivalRadiusMeters { get; set; }
        public string ControllerStop { get; set; } = "";
        public string? TelemetryFile { get; set; }
        public int? TelemetrySampleCount { get; set; }
        [System.Text.Json.Serialization.JsonIgnore]
        public List<ControllerSample>? Telemetry { get; set; }
        public bool RegressionPassed { get; set; }
        public List<string> Limitations { get; set; } = new();
    }

    private sealed class RegressionReport
    {
        public string Schema { get; set; } = "";
        public string ScenarioManifest { get; set; } = "";
        public string ScenarioManifestSha256 { get; set; } = "";
        public string PlannerControllerCoreSha256 { get; set; } = "";
        public ScenarioResult[] Results { get; set; } = Array.Empty<ScenarioResult>();
    }
}
