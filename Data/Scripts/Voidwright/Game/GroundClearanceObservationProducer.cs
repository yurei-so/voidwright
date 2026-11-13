using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Sandbox.ModAPI;
using VRage.Game.ModAPI;
using VRage.ModAPI;
using VRage.Utils;
using VRageMath;
using Voidwright.Core;

namespace Voidwright.Game
{
    /// <summary>
    /// Produces bounded, read-only downward physics samples under an Agent Core's
    /// physical grid group. Samples are diagnostic only: block-cell corners do not
    /// establish tire collision bounds or continuous terrain clearance.
    /// </summary>
    public sealed class GroundClearanceObservationProducer
    {
        public sealed class ExactBodySurfaceProbeResult
        {
            public IHitInfo SurfaceHit;
            public Vector3D RayStart;
            public Vector3D RayEnd;
            public double RayDistanceMeters = double.NaN;
            public double GroundGapMeters = double.NaN;
            public int QueryCount;
            public int HitCount;
            public int GroundHitCount;
            public long FirstHitEntityId;
            public string Reason = "unavailable";
        }

        public const string FileName = "ground-clearance-observation-v2.json";
        public const string TapeMeasureFileName = "land-geometry-tape-measure-v2.json";
        private const int MaximumSamples = 128;
        private const int MaximumTapeMeasureSamples = 8;
        private const int MaximumSelfHits = 8;
        private const double RayRangeMeters = 12.0;
        private const long PublishIntervalTicks = 300;
        private const long SupportedWGridId = 73396920176713659L;
        private readonly LandGeometryTapeMeasure tapeMeasure = new LandGeometryTapeMeasure();
        private long lastPublishedTick = long.MinValue;
        private string lastError;

        public void Update(AgentCoreSnapshot snapshot, long simulationTick)
        {
            if (snapshot == null || MyAPIGateway.Utilities == null ||
                (lastPublishedTick != long.MinValue && simulationTick - lastPublishedTick < PublishIntervalTicks))
                return;
            lastPublishedTick = simulationTick;

            try
            {
                var support = new Vector3D();
                foreach (var gridSnapshot in snapshot.PhysicalGrids)
                    if (gridSnapshot != null && gridSnapshot.EntityId == snapshot.RootGridEntityId)
                    {
                        support = new Vector3D(gridSnapshot.NaturalGravity);
                        break;
                    }
                if (!Finite(support) || support.LengthSquared() < 0.000001)
                {
                    PublishUnavailable(snapshot, simulationTick, "natural gravity is unavailable");
                    return;
                }
                support.Normalize();

                var assemblyGridIds = new HashSet<long>();
                var chassisGridIds = new HashSet<long>();
                var wheelGridIds = new HashSet<long>();
                var chassisMembershipComplete = snapshot.IsComplete && snapshot.AssemblyInventoryComplete;
                foreach (var member in snapshot.PhysicalGrids)
                {
                    if (member == null || member.EntityId <= 0)
                    { chassisMembershipComplete = false; continue; }
                    assemblyGridIds.Add(member.EntityId);
                    if (member.AssemblyRole == "wheel_assembly") wheelGridIds.Add(member.EntityId);
                    else if (member.EntityId == snapshot.RootGridEntityId ||
                        ((member.AssemblyRole == "main_body" || member.AssemblyRole == "mechanical_subgrid") &&
                         member.AssemblyRelationshipVerified && member.MotionParticipationVerified))
                        chassisGridIds.Add(member.EntityId);
                    else chassisMembershipComplete = false;
                }
                if (!chassisGridIds.Contains(snapshot.RootGridEntityId)) chassisMembershipComplete = false;

                bool latticeComplete;
                var samplePoints = BuildUndersideSamplePoints(snapshot, assemblyGridIds, wheelGridIds, out latticeComplete);
                latticeComplete &= chassisMembershipComplete;
                var samples = new List<Sample>(Math.Min(samplePoints.Count, MaximumSamples));
                var rootGrid = snapshot.RootGridEntityId == SupportedWGridId &&
                    snapshot.RootGridRuntimeReference != null &&
                    snapshot.RootGridRuntimeReference.EntityId == snapshot.RootGridEntityId
                    ? snapshot.RootGridRuntimeReference : null;
                var terrainHits = 0;
                var otherHits = 0;
                var misses = 0;
                var minimumSeparation = double.PositiveInfinity;
                for (var i = 0; i < samplePoints.Count && i < MaximumSamples; i++)
                {
                    var point = samplePoints[i];
                    var sample = CastDown(point.WorldPosition, support, assemblyGridIds,
                        "underside-" + i.ToString(CultureInfo.InvariantCulture));
                    sample.BodyGridEntityId = point.GridEntityId;
                    sample.BodyGridCell = point.GridCell;
                    samples.Add(sample);
                    if (!sample.Hit) { misses++; continue; }
                    if (sample.SurfaceKind == "voxel_terrain") terrainHits++;
                    else otherHits++;
                    var separation = Vector3D.Dot(sample.HitPoint - point.WorldPosition, support);
                    if (Finite(separation) && separation >= -0.02) minimumSeparation = Math.Min(minimumSeparation, separation);
                }

                var exactBodyQueries = 0;
                var exactBodyProbeOrder = new List<int>();
                for (var index = 0; index < samples.Count; index++)
                {
                    var sample = samples[index];
                    if (sample.Hit && Finite(sample.BodyPoint) && Finite(sample.HitPoint))
                        exactBodyProbeOrder.Add(index);
                }
                // Spend the bounded exact-body batch on the smallest observed
                // gaps first. Rotating by arbitrary sample order can leave the
                // actual limiting underbody column unqueried for several runs.
                exactBodyProbeOrder.Sort(delegate(int left, int right)
                {
                    var leftGap = Vector3D.Dot(samples[left].HitPoint - samples[left].BodyPoint, support);
                    var rightGap = Vector3D.Dot(samples[right].HitPoint - samples[right].BodyPoint, support);
                    var gapOrder = leftGap.CompareTo(rightGap);
                    return gapOrder != 0 ? gapOrder : left.CompareTo(right);
                });
                var tapeMeasureCount = 0;
                var tapeMeasurements = new List<Sample>();
                var componentRoles = BuildComponentRoles(snapshot);
                foreach (var index in exactBodyProbeOrder)
                {
                    if (!Voidwright.Core.ExactBodySurfaceProbePolicy.ShouldAttempt(exactBodyQueries, rootGrid != null))
                        break;
                    CaptureExactBodySurface(rootGrid, assemblyGridIds, samples[index], support);
                    if (exactBodyQueries % 2 == 0 && samples[index].Hit &&
                        tapeMeasureCount < MaximumTapeMeasureSamples)
                    {
                        CaptureTapeMeasure(samples[index], support, chassisGridIds, wheelGridIds,
                            chassisMembershipComplete, componentRoles);
                        tapeMeasurements.Add(samples[index]);
                        tapeMeasureCount++;
                    }
                    exactBodyQueries++;
                }

                var countComplete = latticeComplete && samplePoints.Count <= MaximumSamples && samples.Count == samplePoints.Count;
                var bodyEnvelopeVerified = false;
                var continuousBoundVerified = false;
                var payload = Serialize(snapshot, simulationTick, support, samples, countComplete,
                    terrainHits, otherHits, misses, minimumSeparation, bodyEnvelopeVerified, continuousBoundVerified);
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(FileName, typeof(VoidwrightSession)))
                    writer.Write(payload);
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(FileName, typeof(VoidwrightSession)))
                    if (!string.Equals(payload, reader.ReadToEnd(), StringComparison.Ordinal))
                        throw new InvalidOperationException("ground observation readback differs from the published sample");

                List<IMyMotorSuspension> suspensions;
                string suspensionResolution;
                var suspensionInventoryComplete = TryResolveExactSuspensions(snapshot,
                    out suspensions, out suspensionResolution);
                List<WheelFootprintEvidence> wheelFootprints = new List<WheelFootprintEvidence>();
                List<BoundingBoxD> wheelBounds = new List<BoundingBoxD>();
                HashSet<long> measuredWheelGridIds = new HashSet<long>();
                WorldDataTripwireProducer.GroundSupportSummary wheelGeometry =
                    new WorldDataTripwireProducer.GroundSupportSummary();
                var wheelGeometryComplete = suspensionInventoryComplete &&
                    WorldDataTripwireProducer.TryBuildWheelFootprints(snapshot, suspensions,
                        out wheelFootprints, out wheelBounds, out measuredWheelGridIds, out wheelGeometry);
                if (!wheelGeometryComplete)
                {
                    wheelFootprints = new List<WheelFootprintEvidence>();
                    wheelGeometry = new WorldDataTripwireProducer.GroundSupportSummary();
                }
                var wheelLayout = LandVehicleGeometryMeasurementPolicy.MeasureWheelLayout(
                    wheelFootprints, wheelGeometryComplete && snapshot.AssemblyInventoryComplete);
                var tapePayload = SerializeTapeMeasure(snapshot, simulationTick, support,
                    tapeMeasurements, chassisMembershipComplete, wheelGeometryComplete,
                    suspensionResolution, wheelFootprints, wheelLayout);
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(
                           TapeMeasureFileName, typeof(VoidwrightSession)))
                    writer.Write(tapePayload);
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           TapeMeasureFileName, typeof(VoidwrightSession)))
                    if (!string.Equals(tapePayload, reader.ReadToEnd(), StringComparison.Ordinal))
                        throw new InvalidOperationException("tape-measure readback differs from the published sample");

                var minimumText = Finite(minimumSeparation)
                    ? minimumSeparation.ToString("R", CultureInfo.InvariantCulture) : "unknown";
                MyLog.Default.WriteLineAndConsole("Voidwright ground observation: tick=" + simulationTick +
                    " core=" + snapshot.CoreEntityId + " grid=" + snapshot.RootGridEntityId +
                    " exactGridReferenceAvailable=" + (rootGrid != null) +
                    " exactBodyQueries=" + exactBodyQueries +
                    " samples=" + samples.Count + "/" + samplePoints.Count +
                    " terrainHits=" + terrainHits + " otherHits=" + otherHits + " misses=" + misses +
                    " minimumPointSeparationMeters=" + minimumText +
                    " sampleSetComplete=" + countComplete +
                    " collisionEnvelopeVerified=" + bodyEnvelopeVerified +
                    " continuousBoundVerified=" + continuousBoundVerified +
                    " motionEvidence=UNKNOWN artifact=" + FileName);
                if (lastError != null)
                    MyLog.Default.WriteLineAndConsole("Voidwright ground observation producer recovered.");
                lastError = null;
            }
            catch (Exception error)
            {
                var message = error.GetType().Name + ": " + error.Message;
                if (message == lastError) return;
                lastError = message;
                MyLog.Default.WriteLineAndConsole("Voidwright ground observation unavailable: " + message);
            }
        }

        private static List<UnderbodySamplePoint> BuildUndersideSamplePoints(
            AgentCoreSnapshot snapshot, HashSet<long> assemblyGridIds,
            HashSet<long> wheelGridIds, out bool complete)
        {
            var result = new List<UnderbodySamplePoint>();
            var unique = new HashSet<string>(StringComparer.Ordinal);
            complete = snapshot.IsComplete && snapshot.AssemblyInventoryComplete;
            foreach (var gridSnapshot in snapshot.PhysicalGrids)
            {
                if (gridSnapshot == null || !assemblyGridIds.Contains(gridSnapshot.EntityId))
                { complete = false; continue; }
                VRage.ModAPI.IMyEntity entity;
                if (MyAPIGateway.Entities == null || !MyAPIGateway.Entities.TryGetEntityById(gridSnapshot.EntityId, out entity))
                { complete = false; continue; }
                var grid = entity as IMyCubeGrid;
                if (grid == null || grid.MarkedForClose)
                { complete = false; continue; }
                if (wheelGridIds.Contains(grid.EntityId)) continue;

                var cellSize = (double)grid.GridSize;
                var right = Vector3D.Normalize(grid.WorldMatrix.Right);
                var up = Vector3D.Normalize(grid.WorldMatrix.Up);
                var backward = Vector3D.Normalize(grid.WorldMatrix.Backward);
                if (!Finite(cellSize) || cellSize <= 0 || !Finite(right) || !Finite(up) || !Finite(backward))
                { complete = false; continue; }

                foreach (var block in gridSnapshot.Blocks)
                {
                    if (block == null || block.EntityId <= 0)
                    { complete = false; continue; }
                    var bottomProjection = double.NegativeInfinity;
                    var bottomCorners = new List<Vector3D>(8);
                    for (var xIndex = 0; xIndex < 2; xIndex++)
                    for (var yIndex = 0; yIndex < 2; yIndex++)
                    for (var zIndex = 0; zIndex < 2; zIndex++)
                    {
                        var x = xIndex == 0 ? block.Min.X : block.Max.X;
                        var y = yIndex == 0 ? block.Min.Y : block.Max.Y;
                        var z = zIndex == 0 ? block.Min.Z : block.Max.Z;
                        var center = grid.GridIntegerToWorld(new Vector3I(x, y, z));
                        var corner = center + right * ((xIndex == 0 ? -0.5 : 0.5) * cellSize) +
                            up * ((yIndex == 0 ? -0.5 : 0.5) * cellSize) +
                            backward * ((zIndex == 0 ? -0.5 : 0.5) * cellSize);
                        if (!Finite(corner)) { complete = false; continue; }
                        var projection = Vector3D.Dot(corner, new Vector3D(gridSnapshot.NaturalGravity));
                        if (GroundClearanceEvidencePolicy.IsMoreDownwardProjection(
                                projection, bottomProjection))
                        {
                            bottomProjection = projection;
                            bottomCorners.Clear();
                            bottomCorners.Add(corner);
                        }
                        else if (Math.Abs(projection - bottomProjection) <= 0.02)
                        {
                            bottomCorners.Add(corner);
                        }
                    }
                    if (bottomCorners.Count == 0) { complete = false; continue; }
                    var centerPoint = Vector3D.Zero;
                    foreach (var corner in bottomCorners) centerPoint += corner;
                    centerPoint /= bottomCorners.Count;
                    AddSamplePoint(result, unique, centerPoint, grid);
                    if (bottomCorners.Count > 1)
                        foreach (var corner in bottomCorners) AddSamplePoint(result, unique, corner, grid);
                }
            }
            if (result.Count > MaximumSamples) complete = false;
            return result;
        }

        private static void AddSamplePoint(List<UnderbodySamplePoint> points, HashSet<string> unique,
            Vector3D point, IMyCubeGrid grid)
        {
            var key = grid.EntityId.ToString(CultureInfo.InvariantCulture) + ":" +
                      Math.Round(point.X * 20).ToString("0", CultureInfo.InvariantCulture) + ":" +
                      Math.Round(point.Y * 20).ToString("0", CultureInfo.InvariantCulture) + ":" +
                      Math.Round(point.Z * 20).ToString("0", CultureInfo.InvariantCulture);
            if (unique.Add(key)) points.Add(new UnderbodySamplePoint
            {
                WorldPosition = point,
                GridEntityId = grid.EntityId,
                GridCell = grid.WorldToGridInteger(point)
            });
        }

        private static Sample CastDown(
            Vector3D bodyPoint, Vector3D support, HashSet<long> assemblyGridIds, string sampleId)
        {
            var sample = new Sample { Id = sampleId, BodyPoint = bodyPoint, SurfaceKind = "unknown" };
            var start = bodyPoint - support * 0.08;
            sample.GroundRayStart = start;
            sample.GroundRayEnd = start + support * RayRangeMeters;
            var travelled = 0.0;
            for (var attempt = 0; attempt <= MaximumSelfHits; attempt++)
            {
                var remaining = RayRangeMeters - travelled;
                if (remaining <= 0.05) break;
                IHitInfo hit;
                if (!MyAPIGateway.Physics.CastRay(start, start + support * remaining, out hit) || hit == null)
                    break;
                var distance = Vector3D.Distance(start, hit.Position);
                if (!Finite(distance) || distance < 0 || distance > remaining + 0.1) break;
                var hitEntity = hit.HitEntity;
                // Physics rays commonly return the hit cube block, rather than its
                // owning grid. Resolve that ownership before deciding whether the
                // ray found terrain or another obstacle; otherwise every wheel/body
                // contact is misreported as an external hit.
                var hitGrid = hitEntity as IMyCubeGrid;
                var hitBlock = hitEntity as IMyCubeBlock;
                if (hitGrid == null && hitBlock != null) hitGrid = hitBlock.CubeGrid;
                var hitId = hitGrid != null ? hitGrid.EntityId : hitEntity == null ? 0 : hitEntity.EntityId;
                if (hitId > 0 && assemblyGridIds.Contains(hitId))
                {
                    travelled += distance + 0.05;
                    start = hit.Position + support * 0.05;
                    continue;
                }
                sample.Hit = true;
                sample.HitPoint = hit.Position;
                sample.SurfaceNormal = hit.Normal;
                sample.HitEntityId = hitId;
                if (hitEntity is IMyVoxelBase) sample.SurfaceKind = "voxel_terrain";
                else
                {
                    if (hitGrid != null) sample.SurfaceKind = hitGrid.IsStatic ? "static_grid" : "dynamic_grid";
                    else sample.SurfaceKind = "other";
                }
                return sample;
            }
            return sample;
        }

        private static void CaptureExactBodySurface(IMyCubeGrid rootGrid, HashSet<long> assemblyGridIds,
            Sample sample, Vector3D support)
        {
            sample.ExactBodyQueryAttempted = true;
            if (rootGrid == null || sample == null || !Finite(sample.BodyPoint) || !Finite(support)) return;
            if (!sample.Hit || !Finite(sample.HitPoint) || sample.HitEntityId <= 0)
            {
                sample.ExactBodyResult = "environment_hit_unavailable";
                return;
            }

            var result = ProbeExactBodySurface(rootGrid, assemblyGridIds, sample.HitPoint,
                sample.HitEntityId, support);
            sample.ExactBodyRayStart = result.RayStart;
            sample.ExactBodyRayEnd = result.RayEnd;
            sample.ExactBodyResult = result.Reason;
            var hit = result.SurfaceHit;
            if (hit == null) return;
            var hitGrid = hit.HitEntity as IMyCubeGrid;
            var hitBlock = hit.HitEntity as IMyCubeBlock;
            if (hitGrid == null && hitBlock != null) hitGrid = hitBlock.CubeGrid;
            sample.ExactBodyHit = true;
            sample.ExactBodyResult = "vehicle_physics_collision_surface";
            sample.ExactBodyHitEntityId = hit.HitEntity == null ? 0 : hit.HitEntity.EntityId;
            sample.ExactBodyHitGridId = hitGrid == null ? 0 : hitGrid.EntityId;
            sample.ExactBodySurface = hit.Position;
            sample.ExactBodySurfaceNormal = hit.Normal;
            sample.ExactBodyRayDistanceMeters = result.RayDistanceMeters;
            sample.ExactBodySurfaceOffsetAlongGroundMeters = Vector3D.Dot(
                hit.Position - sample.BodyPoint, support);
            var hitSlim = hitBlock == null ? null : hitBlock.SlimBlock;
            if (hitSlim == null && hitGrid != null)
            {
                sample.ExactBodyHitGridCell = hitGrid.WorldToGridInteger(hit.Position);
                hitSlim = hitGrid.GetCubeBlock(sample.ExactBodyHitGridCell);
            }
            if (hitSlim != null)
            {
                sample.ExactBodyBlockSubtype = hitSlim.BlockDefinition == null
                    ? "unknown" : hitSlim.BlockDefinition.Id.SubtypeName;
                sample.ExactBodyBlockPosition = hitSlim.Position;
                sample.ExactBodyHitGridCell = hitSlim.Position;
            }
            sample.EnvironmentGapFromExactBodySurfaceMeters = result.GroundGapMeters;
        }

        private void CaptureTapeMeasure(Sample sample, Vector3D support,
            HashSet<long> chassisGridIds, HashSet<long> wheelGridIds, bool chassisMembershipComplete,
            IDictionary<long, string> componentRoles)
        {
            if (sample == null || !sample.Hit || !Finite(sample.HitPoint) ||
                !Finite(sample.SurfaceNormal) || sample.HitEntityId <= 0)
                return;
            sample.TapeMeasure = tapeMeasure.Measure(sample.HitPoint, sample.SurfaceNormal,
                -support, sample.HitEntityId, chassisGridIds, wheelGridIds,
                chassisMembershipComplete, componentRoles);
        }

        private static IDictionary<long, string> BuildComponentRoles(AgentCoreSnapshot snapshot)
        {
            var result = new Dictionary<long, string>();
            if (snapshot == null || snapshot.PhysicalGrids == null) return result;
            foreach (var grid in snapshot.PhysicalGrids)
            {
                if (grid == null || grid.Blocks == null) continue;
                foreach (var block in grid.Blocks)
                {
                    if (block == null || block.EntityId <= 0) continue;
                    var subtype = string.IsNullOrEmpty(block.SubtypeId) ? "unknown" : block.SubtypeId;
                    result[block.EntityId] = "agent_block:" + subtype;
                    if (block.HasSuspensionState || block.IsMechanicalConnection)
                        result[block.EntityId] = "vehicle_component:" + subtype;
                }
            }
            return result;
        }

        public static ExactBodySurfaceProbeResult ProbeExactBodySurface(IMyCubeGrid rootGrid,
            HashSet<long> assemblyGridIds, Vector3D groundHitPoint, long groundEntityId,
            Vector3D support)
        {
            var result = new ExactBodySurfaceProbeResult();
            if (rootGrid == null || assemblyGridIds == null || groundEntityId <= 0 ||
                !Finite(groundHitPoint) || !Finite(support) ||
                Math.Abs(support.LengthSquared() - 1.0) > 0.02)
            { result.Reason = "invalid_exact_body_probe_binding_or_pose"; return result; }

            // Begin just above the observed ground surface and ray upward through
            // the physical gap. Skip only that exact ground entity if the start
            // epsilon overlaps its collider; any other intervening entity keeps
            // the body measurement unknown.
            var start = groundHitPoint - support * 0.05;
            var end = start - support * RayRangeMeters;
            result.RayStart = start;
            result.RayEnd = end;
            // A repeated single-hit cast can return the same broad ground collider
            // after each small epsilon and never expose the vehicle behind it.
            // Query the bounded segment once, then explicitly choose the nearest
            // exact assembly surface while retaining any intervening collision.
            var hits = new List<IHitInfo>();
            result.QueryCount++;
            if (MyAPIGateway.Physics == null)
            { result.Reason = "physics_unavailable"; return result; }
            MyAPIGateway.Physics.CastRay(start, end, hits, 0);
            if (hits == null || hits.Count == 0)
            { result.Reason = "no_body_collision_on_ground_to_body_ray"; return result; }
            if (hits.Count > 256)
            { result.Reason = "ground_to_body_ray_exceeded_bounded_hit_count"; return result; }
            result.HitCount = hits.Count;
            var nearestVehicleDistance = double.PositiveInfinity;
            var nearestInterveningDistance = double.PositiveInfinity;
            IHitInfo nearestVehicleHit = null;
            foreach (var hit in hits)
            {
                if (hit == null || hit.HitEntity == null || !Finite(hit.Position)) continue;
                var hitGrid = hit.HitEntity as IMyCubeGrid;
                var hitBlock = hit.HitEntity as IMyCubeBlock;
                if (hitGrid == null && hitBlock != null) hitGrid = hitBlock.CubeGrid;
                var hitId = hitGrid != null ? hitGrid.EntityId : hit.HitEntity.EntityId;
                if (result.FirstHitEntityId == 0) result.FirstHitEntityId = hitId;
                var distance = Vector3D.Distance(result.RayStart, hit.Position);
                if (!Finite(distance) || distance > RayRangeMeters + 0.1) continue;
                if (hitId == groundEntityId)
                {
                    result.GroundHitCount++;
                    continue;
                }
                if (hitId == rootGrid.EntityId || assemblyGridIds.Contains(hitId))
                {
                    if (distance < nearestVehicleDistance)
                    { nearestVehicleDistance = distance; nearestVehicleHit = hit; }
                    continue;
                }
                if (distance < nearestInterveningDistance) nearestInterveningDistance = distance;
            }
            if (nearestVehicleHit == null)
            {
                result.Reason = "no_exact_vehicle_surface_in_ground_to_body_ray:hitCount=" +
                    result.HitCount.ToString(CultureInfo.InvariantCulture) +
                    ":groundHitCount=" + result.GroundHitCount.ToString(CultureInfo.InvariantCulture) +
                    ":firstHitEntityId=" + result.FirstHitEntityId.ToString(CultureInfo.InvariantCulture);
                return result;
            }
            if (nearestInterveningDistance < nearestVehicleDistance - 0.01)
            { result.Reason = "intervening_non_ground_entity_before_vehicle_surface"; return result; }
            result.SurfaceHit = nearestVehicleHit;
            result.RayDistanceMeters = nearestVehicleDistance;
            result.GroundGapMeters = Vector3D.Dot(groundHitPoint - nearestVehicleHit.Position, support);
            result.Reason = "vehicle_physics_collision_surface";
            return result;
        }

        private static void PublishUnavailable(AgentCoreSnapshot snapshot, long tick, string reason)
        {
            var payload = "{\"schemaVersion\":1,\"source\":\"SpaceEngineers.Physics.CastRay\",\"capturedSimulationTick\":" +
                tick.ToString(CultureInfo.InvariantCulture) + ",\"coreEntityId\":" +
                snapshot.CoreEntityId.ToString(CultureInfo.InvariantCulture) + ",\"status\":\"unknown\",\"reason\":\"" +
                reason + "\",\"samples\":[]}";
            using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(FileName, typeof(VoidwrightSession)))
                writer.Write(payload);
            MyLog.Default.WriteLineAndConsole("Voidwright ground observation unavailable: " + reason + " tick=" + tick);
        }

        private static string Serialize(AgentCoreSnapshot snapshot, long tick, Vector3D support,
            List<Sample> samples, bool sampleSetComplete, int terrainHits, int otherHits, int misses,
            double minimumSeparation, bool bodyEnvelopeVerified, bool continuousBoundVerified)
        {
            var json = new StringBuilder(4096);
            json.Append("{\"schemaVersion\":2,\"source\":\"SpaceEngineers.Physics.CastRay\",\"capturedAtUtc\":\"")
                .Append(DateTime.UtcNow.ToString("o", CultureInfo.InvariantCulture))
                .Append("\",\"capturedSimulationTick\":").Append(tick.ToString(CultureInfo.InvariantCulture))
                .Append(",\"coreEntityId\":").Append(snapshot.CoreEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"rootGridEntityId\":").Append(snapshot.RootGridEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"exactBodyGridReferenceAvailable\":")
                .Append(snapshot.RootGridRuntimeReference != null &&
                        snapshot.RootGridRuntimeReference.EntityId == snapshot.RootGridEntityId ? "true" : "false")
                .Append(",\"geometryRevision\":\"").Append(snapshot.StructureFingerprint.ToString("X16", CultureInfo.InvariantCulture))
                .Append("\",\"referencePosition\":"); AppendVector(json, snapshot.CorePosition);
            json.Append(",\"referenceForward\":"); AppendVector(json, snapshot.CoreForward);
            json.Append(",\"referenceUp\":"); AppendVector(json, snapshot.CoreUp);
            json.Append(",\"supportDirectionTowardGround\":"); AppendVector(json, support);
            json.Append(",\"sampleCount\":").Append(samples.Count)
                .Append(",\"terrainHits\":").Append(terrainHits)
                .Append(",\"otherHits\":").Append(otherHits)
                .Append(",\"misses\":").Append(misses)
                .Append(",\"minimumPointSeparationMeters\":"); AppendNumber(json, minimumSeparation);
                json.Append(",\"exactBodyQueriesThisObservation\":")
                    .Append(samples.FindAll(sample => sample.ExactBodyQueryAttempted).Count)
                    .Append(",\"sampleSetComplete\":").Append(sampleSetComplete ? "true" : "false")
                .Append(",\"physicalCollisionEnvelopeVerified\":").Append(bodyEnvelopeVerified ? "true" : "false")
                .Append(",\"continuousBetweenSamplesBounded\":").Append(continuousBoundVerified ? "true" : "false")
                .Append(",\"motionEvidence\":\"unknown\",\"reason\":\"block-cell underside samples do not verify tire collision bounds or continuous terrain clearance\",\"samples\":[");
            for (var i = 0; i < samples.Count; i++)
            {
                if (i > 0) json.Append(',');
                var sample = samples[i];
                json.Append("{\"sampleId\":\"").Append(sample.Id)
                    .Append("\",\"bodyGridEntityId\":").Append(sample.BodyGridEntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"bodyGridCell\":"); AppendCell(json, sample.BodyGridCell);
                json.Append(",\"bodyPointWorld\":"); AppendVector(json, sample.BodyPoint);
                json.Append(",\"groundRayStartWorld\":"); AppendVector(json, sample.GroundRayStart);
                json.Append(",\"groundRayEndWorld\":"); AppendVector(json, sample.GroundRayEnd);
                json.Append(",\"hit\":").Append(sample.Hit ? "true" : "false")
                    .Append(",\"surfaceKind\":\"").Append(sample.SurfaceKind)
                    .Append("\",\"hitEntityId\":").Append(sample.HitEntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"hitPointWorld\":");
                if (sample.Hit) AppendVector(json, sample.HitPoint); else json.Append("null");
                json.Append(",\"surfaceNormal\":");
                if (sample.Hit) AppendVector(json, sample.SurfaceNormal); else json.Append("null");
                json.Append(",\"exactBodyQueryAttempted\":").Append(sample.ExactBodyQueryAttempted ? "true" : "false")
                    .Append(",\"exactBodyHit\":").Append(sample.ExactBodyHit ? "true" : "false")
                    .Append(",\"exactBodyResult\":\"").Append(sample.ExactBodyResult ?? string.Empty)
                    .Append("\",\"exactBodyHitEntityId\":").Append(sample.ExactBodyHitEntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"exactBodyHitGridId\":").Append(sample.ExactBodyHitGridId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"exactBodyHitGridCell\":"); AppendCell(json, sample.ExactBodyHitGridCell);
                json.Append(",\"exactBodyRayStartWorld\":"); AppendNullableVector(json, sample.ExactBodyRayStart, sample.ExactBodyQueryAttempted);
                json.Append(",\"exactBodyRayEndWorld\":"); AppendNullableVector(json, sample.ExactBodyRayEnd, sample.ExactBodyQueryAttempted);
                json.Append(",\"exactBodySurfaceNormal\":"); AppendNullableVector(json, sample.ExactBodySurfaceNormal, sample.ExactBodyHit);
                json.Append(",\"exactBodyRayDistanceMeters\":"); AppendNumber(json, sample.ExactBodyRayDistanceMeters);
                json.Append(",\"exactBodyGridId\":").Append(sample.ExactBodyHitGridId > 0
                        ? sample.ExactBodyHitGridId.ToString(CultureInfo.InvariantCulture) : "null")
                    .Append(",\"exactBodyBlockSubtype\":\"").Append(sample.ExactBodyBlockSubtype ?? string.Empty)
                    .Append("\",\"exactBodyBlockPosition\":");
                if (sample.ExactBodyHit)
                    json.Append('[').Append(sample.ExactBodyBlockPosition.X.ToString(CultureInfo.InvariantCulture))
                        .Append(',').Append(sample.ExactBodyBlockPosition.Y.ToString(CultureInfo.InvariantCulture))
                        .Append(',').Append(sample.ExactBodyBlockPosition.Z.ToString(CultureInfo.InvariantCulture)).Append(']');
                else json.Append("null");
                json.Append(",\"exactBodySurfaceWorld\":");
                if (sample.ExactBodyHit) AppendVector(json, sample.ExactBodySurface); else json.Append("null");
                json.Append(",\"exactBodySurfaceOffsetAlongGroundMeters\":");
                AppendNumber(json, sample.ExactBodySurfaceOffsetAlongGroundMeters);
                json.Append(",\"environmentGapFromExactBodySurfaceMeters\":");
                AppendNumber(json, sample.EnvironmentGapFromExactBodySurfaceMeters);
                json.Append('}');
            }
            json.Append("]}");
            return json.ToString();
        }

        private static bool TryResolveExactSuspensions(AgentCoreSnapshot snapshot,
            out List<IMyMotorSuspension> suspensions, out string reason)
        {
            suspensions = new List<IMyMotorSuspension>();
            reason = "exact_suspension_inventory_resolved";
            if (snapshot == null || !snapshot.IsComplete || !snapshot.AssemblyInventoryComplete ||
                snapshot.RootGridEntityId != SupportedWGridId)
            {
                reason = "exact_W_complete_snapshot_required";
                return false;
            }
            var expectedIds = new HashSet<long>();
            foreach (var grid in snapshot.PhysicalGrids)
            {
                if (grid == null) { reason = "grid_inventory_contains_null"; return false; }
                foreach (var block in grid.Blocks)
                {
                    if (block == null || block.TypedKind != "suspension") continue;
                    if (!block.MechanicalAttached || block.MechanicalPendingAttachment ||
                        block.MechanicalTopGridEntityId <= 0 || block.EntityId <= 0 ||
                        !expectedIds.Add(block.EntityId))
                    {
                        reason = "suspension_binding_incomplete_or_duplicated";
                        return false;
                    }
                    VRage.ModAPI.IMyEntity entity;
                    if (MyAPIGateway.Entities == null ||
                        !MyAPIGateway.Entities.TryGetEntityById(block.EntityId, out entity))
                    {
                        reason = "exact_suspension_entity_not_resolved";
                        return false;
                    }
                    var suspension = entity as IMyMotorSuspension;
                    if (suspension == null || suspension.CubeGrid == null ||
                        suspension.CubeGrid.EntityId != grid.EntityId || suspension.TopGrid == null ||
                        suspension.TopGrid.EntityId != block.MechanicalTopGridEntityId ||
                        !suspension.IsAttached || suspension.PendingAttachment)
                    {
                        reason = "resolved_suspension_owner_or_mechanical_subgrid_mismatch";
                        return false;
                    }
                    suspensions.Add(suspension);
                }
            }
            if (expectedIds.Count != 4 || suspensions.Count != 4)
            {
                reason = "expected_exactly_four_attached_W_suspensions";
                return false;
            }
            return true;
        }

        private static string SerializeTapeMeasure(AgentCoreSnapshot snapshot, long tick,
            Vector3D support, List<Sample> samples, bool chassisMembershipComplete,
            bool wheelGeometryComplete, string suspensionResolution,
            IList<WheelFootprintEvidence> wheels, LandVehicleGeometryMeasurements wheelLayout)
        {
            var measured = new List<double>();
            var min = double.PositiveInfinity;
            var max = double.NegativeInfinity;
            var minId = "unknown";
            foreach (var sample in samples)
            {
                if (sample == null || sample.TapeMeasure == null ||
                    sample.TapeMeasure.Status != LandGeometryMeasurementStatus.Measured ||
                    !Finite(sample.TapeMeasure.ClearanceEstimateMeters)) continue;
                var value = sample.TapeMeasure.ClearanceEstimateMeters;
                measured.Add(value);
                max = Math.Max(max, value);
                if (value < min) { min = value; minId = sample.Id; }
            }

            var json = new StringBuilder(8192);
            json.Append("{\"schemaVersion\":2,\"source\":\"LandGeometryTapeMeasure\",\"queryMethod\":\"")
                .Append("SpaceEngineers.Physics.CastRay+Entities.GetIntersectionWithSphere(volumetricTest=false)\"")
                .Append(",\"capturedAtUtc\":\"").Append(DateTime.UtcNow.ToString("o", CultureInfo.InvariantCulture))
                .Append("\",\"capturedSimulationTick\":").Append(tick.ToString(CultureInfo.InvariantCulture))
                .Append(",\"coreEntityId\":").Append(snapshot.CoreEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"rootGridEntityId\":").Append(snapshot.RootGridEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"geometryRevision\":\"").Append(snapshot.StructureFingerprint.ToString("X16", CultureInfo.InvariantCulture))
                .Append("\",\"referencePositionWorld\":"); AppendVector(json, snapshot.CorePosition);
            json.Append(",\"referenceUpWorld\":"); AppendVector(json, -support);
            json.Append(",\"probeShape\":\"sphere\",\"probeRadiusMeters\":")
                .Append(LandGeometryTapeMeasure.ProbeRadiusMeters.ToString("R", CultureInfo.InvariantCulture))
                .Append(",\"boundaryToleranceMeters\":")
                .Append(LandGeometryTapeMeasure.BoundaryToleranceMeters.ToString("R", CultureInfo.InvariantCulture))
                .Append(",\"maximumBoundaryIterations\":").Append(LandGeometryTapeMeasure.MaximumBoundaryIterations)
                .Append(",\"chassisMembershipComplete\":").Append(chassisMembershipComplete ? "true" : "false")
                .Append(",\"wheelGridCollisionExcluded\":true,\"attemptedSamples\":").Append(samples.Count)
                .Append(",\"measuredSamples\":").Append(measured.Count)
                .Append(",\"sampleCoverageComplete\":false,\"minimumObservedClearanceMeters\":");
            AppendNumber(json, min);
            json.Append(",\"minimumSampleId\":\"").Append(minId)
                .Append("\",\"medianObservedClearanceMeters\":");
            AppendNumber(json, LandGeometryTapeMeasurePolicy.Median(measured));
            json.Append(",\"maximumObservedClearanceMeters\":");
            AppendNumber(json, max);
            json.Append(",\"coordinateFrame\":{\"originWorld\":"); AppendVector(json, snapshot.CorePosition);
            json.Append(",\"axesWorldRightUpForward\":["); AppendVector(json, snapshot.CoreRight);
            json.Append(','); AppendVector(json, snapshot.CoreUp); json.Append(','); AppendVector(json, snapshot.CoreForward);
            json.Append("],\"localConvention\":\"x=right,y=up,z=forward; projections against measured core world axes\"}");
            json.Append(",\"suspensionInventory\":{\"complete\":")
                .Append(wheelGeometryComplete ? "true" : "false")
                .Append(",\"reason\":\"").Append((suspensionResolution ?? "unknown").Replace('"', '\''))
                .Append("\",\"wheelCount\":").Append(wheels == null ? 0 : wheels.Count).Append('}');
            json.Append(",\"wheelLayout\":{\"complete\":")
                .Append(wheelLayout != null && wheelLayout.WheelLayoutComplete ? "true" : "false")
                .Append(",\"reason\":\"").Append((wheelLayout == null ? "unknown" : wheelLayout.WheelLayoutReason).Replace('"', '\''))
                .Append("\",\"wheelbaseMeters\":"); AppendNumber(json, wheelLayout == null ? double.NaN : wheelLayout.WheelbaseMeters);
            json.Append(",\"frontTrackWidthMeters\":"); AppendNumber(json, wheelLayout == null ? double.NaN : wheelLayout.FrontTrackWidthMeters);
            json.Append(",\"rearTrackWidthMeters\":"); AppendNumber(json, wheelLayout == null ? double.NaN : wheelLayout.RearTrackWidthMeters);
            json.Append(",\"frontAxleCenterInCoreFrameMeters\":");
            if (wheelLayout != null && wheelLayout.WheelLayoutComplete)
                AppendVector(json, new Vector3D(wheelLayout.FrontAxleCenterInReferenceFrame.X,
                    wheelLayout.FrontAxleCenterInReferenceFrame.Y, wheelLayout.FrontAxleCenterInReferenceFrame.Z));
            else json.Append("null");
            json.Append(",\"rearAxleCenterInCoreFrameMeters\":");
            if (wheelLayout != null && wheelLayout.WheelLayoutComplete)
                AppendVector(json, new Vector3D(wheelLayout.RearAxleCenterInReferenceFrame.X,
                    wheelLayout.RearAxleCenterInReferenceFrame.Y, wheelLayout.RearAxleCenterInReferenceFrame.Z));
            else json.Append("null");
            json.Append(",\"frontAxleCenterWorld\":");
            if (wheelLayout != null && wheelLayout.WheelLayoutComplete)
                AppendVector(json, snapshot.CorePosition + snapshot.CoreRight * wheelLayout.FrontAxleCenterInReferenceFrame.X +
                    snapshot.CoreUp * wheelLayout.FrontAxleCenterInReferenceFrame.Y +
                    snapshot.CoreForward * wheelLayout.FrontAxleCenterInReferenceFrame.Z);
            else json.Append("null");
            json.Append(",\"rearAxleCenterWorld\":");
            if (wheelLayout != null && wheelLayout.WheelLayoutComplete)
                AppendVector(json, snapshot.CorePosition + snapshot.CoreRight * wheelLayout.RearAxleCenterInReferenceFrame.X +
                    snapshot.CoreUp * wheelLayout.RearAxleCenterInReferenceFrame.Y +
                    snapshot.CoreForward * wheelLayout.RearAxleCenterInReferenceFrame.Z);
            else json.Append("null");
            json.Append(",\"steeringWheelCount\":").Append(wheelLayout == null ? 0 : wheelLayout.SteeringWheelCount)
                .Append(",\"simplifiedBicycleTurningRadiusAtMaxSteerMeters\":");
            AppendNumber(json, wheelLayout == null ? double.NaN : wheelLayout.BicycleModelTurningRadiusAtMaxSteerMeters);
            json.Append(",\"turningGeometryReason\":\"")
                .Append((wheelLayout == null ? "unknown" : wheelLayout.TurningGeometryReason).Replace('"', '\''))
                .Append("\",\"turningRadiusIsSafetyBound\":false}");
            json.Append(",\"wheels\":[");
            for (var i = 0; wheels != null && i < wheels.Count; i++)
            {
                if (i > 0) json.Append(',');
                var wheel = wheels[i];
                json.Append("{\"suspensionEntityId\":").Append(wheel.SuspensionBlockId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"mechanicalWheelGridEntityId\":").Append(wheel.WheelGridId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"centerInCoreRightUpForwardMeters\":"); AppendVector(json, new Vector3D(
                        wheel.CenterInReferenceFrame.X, wheel.CenterInReferenceFrame.Y, wheel.CenterInReferenceFrame.Z));
                json.Append(",\"wheelAxisInCoreFrame\":"); AppendVector(json, new Vector3D(
                    wheel.WheelAxisInReferenceFrame.X, wheel.WheelAxisInReferenceFrame.Y, wheel.WheelAxisInReferenceFrame.Z));
                json.Append(",\"wheelCenterWorld\":"); AppendVector(json, snapshot.CorePosition +
                    snapshot.CoreRight * wheel.CenterInReferenceFrame.X + snapshot.CoreUp * wheel.CenterInReferenceFrame.Y +
                    snapshot.CoreForward * wheel.CenterInReferenceFrame.Z);
                json.Append(",\"tireCollisionWidthMeters\":"); AppendNumber(json, wheel.TireWidthMeters);
                json.Append(",\"tireCollisionRadiusMeters\":"); AppendNumber(json, wheel.TireRadiusMeters);
                json.Append(",\"steeringEnabled\":").Append(wheel.SteeringEnabled ? "true" : "false")
                    .Append(",\"maximumSteeringRadians\":"); AppendNumber(json, wheel.MaximumSteeringRadians);
                json.Append(",\"currentSteeringRadians\":"); AppendNumber(json, wheel.CurrentSteeringAngleRadians);
                json.Append(",\"suspensionTravelMeters\":"); AppendNumber(json, wheel.SuspensionTravelMeters);
                json.Append(",\"configuredRideHeightMeters\":"); AppendNumber(json, wheel.ConfiguredRideHeightMeters);
                json.Append(",\"geometrySource\":\"").Append((wheel.DimensionSource ?? "unknown").Replace('"', '\''))
                    .Append("\",\"contactPatchStatus\":\"unknown_collision_cylinder_does_not_establish_loaded_contact_patch\"}");
            }
            json.Append("],\"chassisEnvelope\":{\"status\":\"partial_sampled_collision_points_only\",\"fullDimensionsMeters\":null,\"method\":\"exact body collision points from bounded underside virtual-probe samples; not a complete hull\",\"sampledCollisionPointsWorld\":[");
            var firstCollisionPoint = true;
            var sampledMinimum = new Vector3D(double.PositiveInfinity);
            var sampledMaximum = new Vector3D(double.NegativeInfinity);
            var sampledPointCount = 0;
            foreach (var sample in samples)
                if (sample != null && sample.TapeMeasure != null && sample.TapeMeasure.ActualPhysicsGeometryTested &&
                    Finite(sample.TapeMeasure.ChassisCollisionPointWorld))
                {
                    if (!firstCollisionPoint) json.Append(',');
                    AppendVector(json, sample.TapeMeasure.ChassisCollisionPointWorld);
                    firstCollisionPoint = false;
                    var relative = sample.TapeMeasure.ChassisCollisionPointWorld - snapshot.CorePosition;
                    var local = new Vector3D(Vector3D.Dot(relative, snapshot.CoreRight),
                        Vector3D.Dot(relative, snapshot.CoreUp), Vector3D.Dot(relative, snapshot.CoreForward));
                    sampledMinimum = Vector3D.Min(sampledMinimum, local);
                    sampledMaximum = Vector3D.Max(sampledMaximum, local);
                    sampledPointCount++;
                }
            json.Append("],\"sampledPointCount\":").Append(sampledPointCount.ToString(CultureInfo.InvariantCulture))
                .Append(",\"sampledPointBoundsInCoreFrameMeters\":");
            if (sampledPointCount > 0) AppendVector(json, sampledMaximum - sampledMinimum);
            else json.Append("null");
            json.Append("},\"wheelSupportStatus\":\"not_collected_by_tape_measure; see separate preflight Tripwire evidence\",\"wheelContactPatchStatus\":\"unknown_not_measured\",\"forwardPathStatus\":\"not_collected_by_tape_measure; see separate preflight Tripwire evidence\",\"actuatorDispatch\":\"none\",\"samples\":[");
            for (var i = 0; i < samples.Count; i++)
            {
                if (i > 0) json.Append(',');
                AppendTapeSample(json, samples[i]);
            }
            json.Append("]}");
            return json.ToString();
        }

        private static void AppendTapeSample(StringBuilder json, Sample sample)
        {
            var measurement = sample.TapeMeasure;
            json.Append("{\"sampleId\":\"").Append(sample.Id)
                .Append("\",\"sourceGridId\":").Append(sample.BodyGridEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"sourceGridCell\":"); AppendCell(json, sample.BodyGridCell);
            json.Append(",\"status\":\"").Append(measurement == null ? "unknown" : measurement.Status.ToString())
                .Append("\",\"reason\":\"").Append(measurement == null ? "not_measured" :
                    measurement.Reason.Replace(' ', '_').Replace('"', '\''))
                .Append("\",\"probeOriginWorld\":"); AppendVector(json, sample.HitPoint);
            json.Append(",\"probeDirectionWorld\":");
            AppendNullableVector(json, measurement == null ? new Vector3D() : measurement.ProbeDirectionWorld,
                measurement != null && Finite(measurement.ProbeDirectionWorld));
            json.Append(",\"terrainSurfacePointWorld\":"); AppendVector(json, sample.HitPoint);
            json.Append(",\"terrainNormalWorld\":"); AppendVector(json, sample.SurfaceNormal);
            json.Append(",\"terrainEntityId\":").Append(sample.HitEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"chassisCollisionPointWorld\":");
            AppendNullableVector(json, measurement == null ? new Vector3D() : measurement.ChassisCollisionPointWorld,
                measurement != null && Finite(measurement.ChassisCollisionPointWorld));
            json.Append(",\"chassisCollisionNormalWorld\":");
            AppendNullableVector(json, measurement == null ? new Vector3D() : measurement.ChassisCollisionNormalWorld,
                measurement != null && Finite(measurement.ChassisCollisionNormalWorld));
            json.Append(",\"chassisEntityId\":").Append(measurement == null ? 0 : measurement.ChassisEntityId)
                .Append(",\"chassisGridId\":").Append(measurement == null ? 0 : measurement.ChassisGridId)
                .Append(",\"chassisBlockCell\":");
            if (measurement == null || measurement.ChassisGridId <= 0) json.Append("null");
            else AppendCell(json, measurement.ChassisBlockCell);
            json.Append(",\"chassisBlockSubtype\":\"").Append(measurement == null ? "unavailable" :
                (measurement.ChassisBlockSubtype ?? "unknown").Replace('"', '\''))
                .Append("\",\"pointRayClearanceMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.PointRayClearanceMeters);
            json.Append(",\"pointRayQuery\":{\"startWorld\":");
            AppendNullableVector(json, measurement == null ? new Vector3D() : measurement.PointRayStartWorld,
                measurement != null && Finite(measurement.PointRayStartWorld));
            json.Append(",\"endWorld\":");
            AppendNullableVector(json, measurement == null ? new Vector3D() : measurement.PointRayEndWorld,
                measurement != null && Finite(measurement.PointRayEndWorld));
            json.Append(",\"returnedHitCount\":").Append(measurement == null ? 0 : measurement.PointRayReturnedHitCount)
                .Append(",\"recordedHitCount\":").Append(measurement == null ? 0 : measurement.PointRayHits.Count)
                    .Append(",\"recordingComplete\":").Append(measurement != null && measurement.PointRayHitSetComplete ? "true" : "false")
                .Append(",\"collisionLayerMask\":0,\"physicalBodyIdAvailable\":false,\"hits\":[");
            if (measurement != null)
            for (var hitIndex = 0; hitIndex < measurement.PointRayHits.Count; hitIndex++)
            {
                if (hitIndex > 0) json.Append(',');
                var hit = measurement.PointRayHits[hitIndex];
                json.Append("{\"entityId\":").Append(hit.EntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"gridEntityId\":").Append(hit.GridEntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(",\"entityKind\":\"").Append(hit.EntityKind).Append("\",\"classification\":\"")
                    .Append(hit.Classification).Append("\",\"blockSubtype\":\"")
                    .Append((hit.BlockSubtype ?? string.Empty).Replace('"', '\''))
                    .Append("\",\"blockPosition\":");
                if (string.IsNullOrEmpty(hit.BlockSubtype)) json.Append("null"); else AppendCell(json, hit.BlockPosition);
                json.Append(",\"fraction\":"); AppendNumber(json, hit.Fraction);
                json.Append(",\"positionWorld\":"); AppendVector(json, hit.PositionWorld);
                json.Append(",\"normalWorld\":"); AppendVector(json, hit.NormalWorld);
                json.Append('}');
            }
            json.Append("]}")
                .Append(",\"probeBoundaryCenterLowerMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.ProbeBoundaryCenterLowerMeters);
            json.Append(",\"probeBoundaryCenterUpperMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.ProbeBoundaryCenterUpperMeters);
            json.Append(",\"clearanceLowerBoundMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.ClearanceLowerBoundMeters);
            json.Append(",\"clearanceUpperBoundMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.ClearanceUpperBoundMeters);
            json.Append(",\"clearanceEstimateMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.ClearanceEstimateMeters);
            json.Append(",\"numericalUncertaintyMeters\":");
            AppendNumber(json, measurement == null ? double.NaN : measurement.NumericalUncertaintyMeters);
            json.Append(",\"probeRadiusMeters\":").Append(LandGeometryTapeMeasure.ProbeRadiusMeters.ToString("R", CultureInfo.InvariantCulture))
                .Append(",\"sphereOverlapQueryCount\":").Append(measurement == null ? 0 : measurement.SphereOverlapQueryCount)
                .Append(",\"physicsRayQueries\":").Append(measurement == null ? 0 : measurement.PhysicsRayQueryCount)
                .Append(",\"overlapResultCount\":").Append(measurement == null ? 0 : measurement.OverlapResultCount)
                .Append(",\"sphereOverlapQueryTrace\":[");
            if (measurement != null)
            for (var queryIndex = 0; queryIndex < measurement.SphereOverlapQueries.Count; queryIndex++)
            {
                if (queryIndex > 0) json.Append(',');
                var query = measurement.SphereOverlapQueries[queryIndex];
                json.Append("{\"centerDistanceMeters\":"); AppendNumber(json, query.CenterDistanceMeters);
                json.Append(",\"centerWorld\":"); AppendVector(json, query.CenterWorld);
                json.Append(",\"radiusMeters\":"); AppendNumber(json, query.RadiusMeters);
                json.Append(",\"returnedEntityCount\":").Append(query.ReturnedEntityCount)
                    .Append(",\"recordedEntityCount\":").Append(query.Entities.Count)
                    .Append(",\"complete\":").Append(query.Complete ? "true" : "false")
                    .Append(",\"entities\":[");
                for (var entityIndex = 0; entityIndex < query.Entities.Count; entityIndex++)
                {
                    if (entityIndex > 0) json.Append(',');
                    AppendSphereCandidate(json, query.Entities[entityIndex]);
                }
                json.Append("]}");
            }
            json.Append("],\"sphereOverlapCandidates\":[");
            if (measurement != null)
            for (var candidateIndex = 0; candidateIndex < measurement.SphereOverlapCandidates.Count; candidateIndex++)
            {
                if (candidateIndex > 0) json.Append(',');
                AppendSphereCandidate(json, measurement.SphereOverlapCandidates[candidateIndex]);
            }
            json.Append(']')
                .Append(",\"actualPhysicsGeometryTested\":")
                .Append(measurement != null && measurement.ActualPhysicsGeometryTested ? "true" : "false")
                .Append(",\"chassisMembershipComplete\":")
                .Append(measurement != null && measurement.ChassisMembershipComplete ? "true" : "false")
                .Append(",\"queryMethod\":\"SpaceEngineers.Physics.CastRay+Entities.GetIntersectionWithSphere(volumetricTest=false)\"}");
        }

        private static void AppendSphereCandidate(StringBuilder json,
            LandGeometryTapeMeasure.SphereOverlapCandidate candidate)
        {
            if (candidate == null) { json.Append("null"); return; }
            json.Append("{\"sphereCenterDistanceMeters\":"); AppendNumber(json, candidate.SphereCenterDistanceMeters);
            json.Append(",\"sphereRadiusMeters\":"); AppendNumber(json, candidate.SphereRadiusMeters);
            json.Append(",\"entityId\":").Append(candidate.EntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"gridEntityId\":").Append(candidate.GridEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"topMostEntityId\":").Append(candidate.TopMostEntityId.ToString(CultureInfo.InvariantCulture))
                .Append(",\"entityKind\":\"").Append(candidate.EntityKind)
                .Append("\",\"classification\":\"").Append(candidate.Classification)
                .Append("\",\"componentRole\":\"").Append((candidate.ComponentRole ?? "unmapped").Replace('"', '\''))
                .Append("\",\"blockSubtype\":\"").Append((candidate.BlockSubtype ?? string.Empty).Replace('"', '\''))
                .Append("\",\"blockPosition\":");
            if (string.IsNullOrEmpty(candidate.BlockSubtype)) json.Append("null"); else AppendCell(json, candidate.BlockPosition);
            json.Append(",\"hasPhysics\":").Append(candidate.HasPhysics ? "true" : "false")
                .Append(",\"markedForClose\":").Append(candidate.MarkedForClose ? "true" : "false")
                .Append(",\"aabbMinWorld\":"); AppendVector(json, candidate.AabbMinWorld);
            json.Append(",\"aabbMaxWorld\":"); AppendVector(json, candidate.AabbMaxWorld);
            json.Append(",\"aabbSource\":\"CONSERVATIVE_ENTITY_WORLDAABB\"}");
        }

        private static void AppendVector(StringBuilder json, Vector3D value)
        {
            json.Append('['); AppendNumber(json, value.X); json.Append(','); AppendNumber(json, value.Y);
            json.Append(','); AppendNumber(json, value.Z); json.Append(']');
        }

        private static void AppendNullableVector(StringBuilder json, Vector3D value, bool available)
        {
            if (available && Finite(value)) AppendVector(json, value);
            else json.Append("null");
        }

        private static void AppendCell(StringBuilder json, Vector3I value)
        {
            json.Append('[').Append(value.X.ToString(CultureInfo.InvariantCulture)).Append(',')
                .Append(value.Y.ToString(CultureInfo.InvariantCulture)).Append(',')
                .Append(value.Z.ToString(CultureInfo.InvariantCulture)).Append(']');
        }

        private static void AppendNumber(StringBuilder json, double value)
        {
            if (!Finite(value)) json.Append("null");
            else json.Append(value.ToString("R", CultureInfo.InvariantCulture));
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static bool Finite(Vector3D value) => Finite(value.X) && Finite(value.Y) && Finite(value.Z);

        private sealed class Sample
        {
            public string Id;
            public long BodyGridEntityId;
            public Vector3I BodyGridCell;
            public Vector3D BodyPoint;
            public Vector3D GroundRayStart;
            public Vector3D GroundRayEnd;
            public Vector3D HitPoint;
            public Vector3D SurfaceNormal;
            public long HitEntityId;
            public string SurfaceKind;
            public bool Hit;
            public bool ExactBodyQueryAttempted;
            public bool ExactBodyHit;
            public string ExactBodyResult;
            public double ExactBodyRayDistanceMeters = double.NaN;
            public long ExactBodyHitEntityId;
            public long ExactBodyHitGridId;
            public Vector3I ExactBodyHitGridCell;
            public Vector3D ExactBodyRayStart;
            public Vector3D ExactBodyRayEnd;
            public Vector3D ExactBodySurfaceNormal;
            public string ExactBodyBlockSubtype;
            public Vector3I ExactBodyBlockPosition;
            public Vector3D ExactBodySurface;
            public double ExactBodySurfaceOffsetAlongGroundMeters = double.NaN;
            public double EnvironmentGapFromExactBodySurfaceMeters = double.NaN;
            public LandGeometryTapeMeasure.Measurement TapeMeasure;
        }

        private sealed class UnderbodySamplePoint
        {
            public Vector3D WorldPosition;
            public long GridEntityId;
            public Vector3I GridCell;
        }
    }
}
