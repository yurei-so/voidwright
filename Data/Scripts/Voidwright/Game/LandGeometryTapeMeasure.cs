using System;
using System.Collections.Generic;
using Sandbox.ModAPI;
using VRage.Game.ModAPI;
using VRage.ModAPI;
using VRageMath;
using Voidwright.Core;

namespace Voidwright.Game
{
    /// <summary>
    /// Read-only virtual sphere probe against an exact, enrolled chassis assembly.
    /// It creates no entities and applies no forces. Ray and sphere tests query the
    /// engine's current physics collision geometry; the result is still sparse.
    /// </summary>
    public sealed class LandGeometryTapeMeasure
    {
        public const double ProbeRadiusMeters = 0.025;
        public const double BoundaryToleranceMeters = 0.005;
        public const int MaximumBoundaryIterations = 16;
        public const int MaximumHitsPerQuery = 768;
        public const int MaximumRecordedSphereOverlapCandidates = 256;
        public const double MaximumProbeRangeMeters = 12.0;
        private const double SurfaceStartEpsilonMeters = 0.005;
        public const int MaximumRecordedRayHits = MaximumHitsPerQuery;
        public const int MaximumRecordedOverlapEntitiesPerQuery = 768;

        public sealed class Measurement
        {
            public LandGeometryMeasurementStatus Status = LandGeometryMeasurementStatus.Unknown;
            public string Reason = "unavailable";
            public Vector3D ProbeOriginWorld;
            public Vector3D ProbeDirectionWorld;
            public Vector3D PointRayStartWorld;
            public Vector3D PointRayEndWorld;
            public Vector3D TerrainPointWorld;
            public Vector3D TerrainNormalWorld;
            public Vector3D ChassisCollisionPointWorld;
            public Vector3D ChassisCollisionNormalWorld;
            public long TerrainEntityId;
            public long ChassisEntityId;
            public long ChassisGridId;
            public Vector3I ChassisBlockCell;
            public string ChassisBlockSubtype = "unavailable";
            public double PointRayClearanceMeters = double.NaN;
            public int PointRayReturnedHitCount;
            public double ProbeBoundaryCenterLowerMeters = double.NaN;
            public double ProbeBoundaryCenterUpperMeters = double.NaN;
            public double ClearanceLowerBoundMeters = double.NaN;
            public double ClearanceUpperBoundMeters = double.NaN;
            public double ClearanceEstimateMeters = double.NaN;
            public double NumericalUncertaintyMeters = double.NaN;
            public int PhysicsRayQueryCount;
            public int SphereOverlapQueryCount;
            public int OverlapResultCount;
            public readonly List<SphereOverlapCandidate> SphereOverlapCandidates = new List<SphereOverlapCandidate>();
            public readonly List<PointRayHit> PointRayHits = new List<PointRayHit>();
            public readonly List<SphereOverlapQuery> SphereOverlapQueries = new List<SphereOverlapQuery>();
            public bool PointRayHitSetComplete = true;
            public bool ActualPhysicsGeometryTested;
            public bool ChassisMembershipComplete;
            public string QueryMethod = "SpaceEngineers.Physics.CastRay+Entities.GetIntersectionWithSphere(volumetricTest=false)";
        }

        /// <summary>Entity returned by one physical sphere-overlap query; AABB is diagnostic proxy only.</summary>
        public sealed class SphereOverlapCandidate
        {
            public double SphereCenterDistanceMeters;
            public double SphereRadiusMeters;
            public long EntityId;
            public long GridEntityId;
            public long TopMostEntityId;
            public string EntityKind = "unknown";
            public string Classification = "unknown";
            public string BlockSubtype = "";
            public Vector3I BlockPosition;
            public bool HasPhysics;
            public bool MarkedForClose;
            public string ComponentRole = "unmapped";
            public Vector3D AabbMinWorld;
            public Vector3D AabbMaxWorld;
            public string AabbSource = "CONSERVATIVE_ENTITY_WORLDAABB";
        }

        public sealed class PointRayHit
        {
            public long EntityId;
            public long GridEntityId;
            public string EntityKind = "unknown";
            public string Classification = "unknown";
            public string BlockSubtype = "";
            public Vector3I BlockPosition;
            public Vector3D PositionWorld;
            public Vector3D NormalWorld;
            public double Fraction;
        }

        public sealed class SphereOverlapQuery
        {
            public double CenterDistanceMeters;
            public Vector3D CenterWorld;
            public double RadiusMeters;
            public int ReturnedEntityCount;
            public bool Complete;
            public readonly List<SphereOverlapCandidate> Entities = new List<SphereOverlapCandidate>();
        }

        public Measurement Measure(Vector3D terrainPointWorld, Vector3D terrainNormalWorld,
            Vector3D vehicleUpWorld, long terrainEntityId, ISet<long> chassisGridIds,
            ISet<long> wheelGridIds, bool chassisMembershipComplete,
            IDictionary<long, string> knownComponentRoles)
        {
            var result = new Measurement
            {
                ProbeOriginWorld = terrainPointWorld,
                TerrainPointWorld = terrainPointWorld,
                TerrainNormalWorld = terrainNormalWorld,
                TerrainEntityId = terrainEntityId,
                ChassisMembershipComplete = chassisMembershipComplete
            };
            if (MyAPIGateway.Physics == null || MyAPIGateway.Entities == null || terrainEntityId <= 0 ||
                chassisGridIds == null || chassisGridIds.Count == 0 || wheelGridIds == null ||
                !Finite(terrainPointWorld) || !Finite(terrainNormalWorld) || !Finite(vehicleUpWorld))
            {
                result.Reason = "physics query, exact target membership, terrain reference, or pose is unavailable";
                return result;
            }

            var direction = terrainNormalWorld;
            var normalLengthSquared = direction.LengthSquared();
            var upLengthSquared = vehicleUpWorld.LengthSquared();
            if (!Finite(normalLengthSquared) || normalLengthSquared < 1e-8 ||
                !Finite(upLengthSquared) || upLengthSquared < 1e-8)
            {
                result.Reason = "terrain normal or vehicle up axis is degenerate";
                return result;
            }
            direction.Normalize();
            var vehicleUp = Vector3D.Normalize(vehicleUpWorld);
            if (Vector3D.Dot(direction, vehicleUp) < 0) direction = -direction;
            if (Vector3D.Dot(direction, vehicleUp) < 0.25)
            {
                result.Reason = "terrain surface normal does not face toward the vehicle";
                return result;
            }
            result.ProbeDirectionWorld = direction;

            IHitInfo bodyHit;
            string rayReason;
            if (!TryFindChassisSurface(terrainPointWorld, direction, terrainEntityId,
                    chassisGridIds, wheelGridIds, knownComponentRoles, result, out bodyHit, out rayReason))
            {
                result.Reason = rayReason;
                return result;
            }
            result.PhysicsRayQueryCount = 1;
            result.ActualPhysicsGeometryTested = true;
            var grid = ResolveGrid(bodyHit.HitEntity);
            if (grid == null || !LandGeometryTapeMeasurePolicy.IsChassisCollisionEntity(
                    grid.EntityId, chassisGridIds, wheelGridIds))
            {
                result.Reason = "point ray did not resolve to an exact non-wheel chassis grid";
                return result;
            }
            result.ChassisEntityId = bodyHit.HitEntity.EntityId;
            result.ChassisGridId = grid.EntityId;
            result.ChassisCollisionPointWorld = bodyHit.Position;
            result.ChassisCollisionNormalWorld = bodyHit.Normal;
            result.PointRayClearanceMeters = Vector3D.Dot(bodyHit.Position - terrainPointWorld, direction);
            if (!Finite(result.PointRayClearanceMeters) || result.PointRayClearanceMeters <= 0 ||
                result.PointRayClearanceMeters > MaximumProbeRangeMeters)
            {
                result.Reason = "point-ray chassis surface is outside the bounded positive range";
                return result;
            }
            result.ChassisBlockCell = grid.WorldToGridInteger(bodyHit.Position);
            var slim = grid.GetCubeBlock(result.ChassisBlockCell);
            if (slim != null && slim.BlockDefinition != null)
                result.ChassisBlockSubtype = slim.BlockDefinition.Id.SubtypeName;

            var rayDistance = result.PointRayClearanceMeters;
            var refined = LandGeometryTapeMeasurePolicy.Measure(rayDistance, ProbeRadiusMeters,
                BoundaryToleranceMeters, MaximumBoundaryIterations,
                delegate(double centerDistance, double radius, out bool overlaps, out string reason)
                {
                    return QueryChassisOverlap(terrainPointWorld, direction, centerDistance,
                        radius, chassisGridIds, wheelGridIds, knownComponentRoles, result, out overlaps, out reason);
                });
            result.SphereOverlapQueryCount = refined.QueryCount;
            result.ProbeBoundaryCenterLowerMeters = refined.ProbeBoundaryCenterLowerMeters;
            result.ProbeBoundaryCenterUpperMeters = refined.ProbeBoundaryCenterUpperMeters;
            result.ClearanceLowerBoundMeters = refined.ClearanceLowerBoundMeters;
            result.ClearanceUpperBoundMeters = refined.ClearanceUpperBoundMeters;
            result.ClearanceEstimateMeters = refined.ClearanceEstimateMeters;
            result.NumericalUncertaintyMeters = refined.NumericalUncertaintyMeters;
            result.Status = refined.Status;
            result.Reason = refined.Reason;
            result.ActualPhysicsGeometryTested = true;
            if (!chassisMembershipComplete && result.Status == LandGeometryMeasurementStatus.Measured)
                result.Reason += "; exact chassis assembly coverage remains incomplete";
            return result;
        }

        private static bool TryFindChassisSurface(Vector3D terrainPoint, Vector3D direction,
            long terrainEntityId, ISet<long> chassisGridIds, ISet<long> wheelGridIds,
            IDictionary<long, string> knownComponentRoles, Measurement measurement,
            out IHitInfo selected, out string reason)
        {
            selected = null;
            reason = "unavailable";
            var start = terrainPoint + direction * SurfaceStartEpsilonMeters;
            var end = terrainPoint + direction * MaximumProbeRangeMeters;
            if (!Finite(start) || !Finite(end))
            { reason = "world-space point-ray endpoints are invalid"; return false; }

            var hits = new List<IHitInfo>();
            MyAPIGateway.Physics.CastRay(start, end, hits, 0);
            measurement.PointRayStartWorld = start;
            measurement.PointRayEndWorld = end;
            if (hits == null || hits.Count == 0)
            { reason = "no physics collision hit between terrain and chassis"; return false; }
            if (hits.Count > MaximumHitsPerQuery)
            { reason = "point-ray hit count exceeded the diagnostic bound"; return false; }
            measurement.PointRayReturnedHitCount = hits.Count;

            var ray = end - start;
            var lengthSquared = ray.LengthSquared();
            var nearestVehicle = double.PositiveInfinity;
            var nearestIntervening = double.PositiveInfinity;
            var nearestWheel = double.PositiveInfinity;
            foreach (var hit in hits)
            {
                if (hit == null || hit.HitEntity == null || !Finite(hit.Position))
                { measurement.PointRayHitSetComplete = false; continue; }
                var fraction = Vector3D.Dot(hit.Position - start, ray) / lengthSquared;
                if (!Finite(fraction) || fraction < -0.001 || fraction > 1.001) continue;
                var grid = ResolveGrid(hit.HitEntity);
                var id = grid == null ? hit.HitEntity.EntityId : grid.EntityId;
                if (measurement.PointRayHits.Count < MaximumRecordedRayHits)
                    measurement.PointRayHits.Add(CapturePointRayHit(hit, id, grid, chassisGridIds,
                        wheelGridIds, fraction));
                else measurement.PointRayHitSetComplete = false;
                if (id == terrainEntityId) continue;
                if (wheelGridIds.Contains(id))
                {
                    nearestWheel = Math.Min(nearestWheel, fraction);
                    continue;
                }
                if (chassisGridIds.Contains(id))
                {
                    if (fraction < nearestVehicle)
                    { nearestVehicle = fraction; selected = hit; }
                    continue;
                }
                nearestIntervening = Math.Min(nearestIntervening, fraction);
            }
            if (selected == null)
            { reason = "no exact non-wheel chassis collision body on terrain-normal ray"; return false; }
            if (nearestIntervening < nearestVehicle - 0.001 || nearestWheel < nearestVehicle - 0.001)
            { selected = null; reason = "an intervening obstacle or wheel body occludes the chassis measurement"; return false; }
            reason = "point ray hit an exact enrolled chassis collision body";
            return true;
        }

        private static bool QueryChassisOverlap(Vector3D origin, Vector3D direction,
            double centerDistance, double radius, ISet<long> chassisGridIds,
            ISet<long> wheelGridIds, IDictionary<long, string> knownComponentRoles,
            Measurement measurement, out bool overlaps, out string reason)
        {
            overlaps = false;
            reason = "unavailable";
            if (MyAPIGateway.Entities == null)
            { reason = "entity physics query is unavailable"; return false; }
            TripwireVector3 center;
            if (!LandGeometryTapeMeasurePolicy.TryGetProbeCenterWorld(
                    new TripwireVector3(origin.X, origin.Y, origin.Z),
                    new TripwireVector3(direction.X, direction.Y, direction.Z), centerDistance, out center))
            { reason = "world-space sphere center is invalid"; return false; }
            var sphere = new BoundingSphereD(new Vector3D(center.X, center.Y, center.Z), radius);
            var candidates = MyAPIGateway.Entities.GetIntersectionWithSphere(ref sphere,
                null, null, false, false);
            var trace = new SphereOverlapQuery
            {
                CenterDistanceMeters = centerDistance,
                CenterWorld = sphere.Center,
                RadiusMeters = radius,
                ReturnedEntityCount = candidates == null ? -1 : candidates.Count,
                Complete = candidates != null && candidates.Count <= MaximumRecordedOverlapEntitiesPerQuery
            };
            measurement.SphereOverlapQueries.Add(trace);
            if (candidates == null || candidates.Count > MaximumHitsPerQuery)
            { reason = "physical sphere-overlap query returned incomplete or excessive results"; return false; }
            measurement.OverlapResultCount = Math.Max(measurement.OverlapResultCount, candidates.Count);
            foreach (var candidate in candidates)
            {
                if (candidate == null) continue;
                var grid = ResolveGrid(candidate);
                var gridId = grid == null ? 0 : grid.EntityId;
                var record = CaptureOverlapCandidate(candidate, grid, gridId, centerDistance,
                    radius, chassisGridIds, wheelGridIds, knownComponentRoles);
                if (trace.Entities.Count < MaximumRecordedOverlapEntitiesPerQuery)
                    trace.Entities.Add(record);
                else trace.Complete = false;
                if (candidate.MarkedForClose) continue;
                if (grid == null) continue;
                if (wheelGridIds.Contains(gridId)) continue;
                if (chassisGridIds.Contains(gridId))
                {
                    overlaps = true;
                    if (measurement.SphereOverlapCandidates.Count < MaximumRecordedSphereOverlapCandidates)
                        measurement.SphereOverlapCandidates.Add(record);
                }
            }
            reason = "physical narrow-phase sphere overlap query completed";
            return true;
        }

        private static PointRayHit CapturePointRayHit(IHitInfo hit, long resolvedGridId,
            IMyCubeGrid grid, ISet<long> chassisGridIds, ISet<long> wheelGridIds, double fraction)
        {
            var block = hit.HitEntity as IMyCubeBlock;
            var id = hit.HitEntity == null ? 0 : hit.HitEntity.EntityId;
            var kind = EntityKind(hit.HitEntity);
            var classification = Classify(resolvedGridId, grid, chassisGridIds, wheelGridIds);
            return new PointRayHit
            {
                EntityId = id, GridEntityId = resolvedGridId, EntityKind = kind,
                Classification = classification,
                BlockSubtype = block == null || block.SlimBlock == null || block.SlimBlock.BlockDefinition == null
                    ? "" : block.SlimBlock.BlockDefinition.Id.SubtypeName,
                BlockPosition = block == null || block.SlimBlock == null ? Vector3I.Zero : block.SlimBlock.Position,
                PositionWorld = hit.Position, NormalWorld = hit.Normal, Fraction = fraction
            };
        }

        private static SphereOverlapCandidate CaptureOverlapCandidate(IMyEntity entity, IMyCubeGrid grid,
            long gridId, double centerDistance, double radius, ISet<long> chassisGridIds,
            ISet<long> wheelGridIds, IDictionary<long, string> knownComponentRoles)
        {
            var block = entity as IMyCubeBlock;
            var bounds = entity.WorldAABB;
            IMyEntity top = entity;
            try { top = entity.GetTopMostParent() ?? entity; } catch { }
            string role;
            var entityId = entity.EntityId;
            return new SphereOverlapCandidate
            {
                SphereCenterDistanceMeters = centerDistance, SphereRadiusMeters = radius,
                EntityId = entityId, GridEntityId = gridId,
                TopMostEntityId = top == null ? 0 : top.EntityId,
                EntityKind = EntityKind(entity),
                Classification = Classify(gridId, grid, chassisGridIds, wheelGridIds),
                BlockSubtype = block == null || block.SlimBlock == null || block.SlimBlock.BlockDefinition == null
                    ? "" : block.SlimBlock.BlockDefinition.Id.SubtypeName,
                BlockPosition = block == null || block.SlimBlock == null ? Vector3I.Zero : block.SlimBlock.Position,
                HasPhysics = entity.Physics != null,
                MarkedForClose = entity.MarkedForClose,
                ComponentRole = knownComponentRoles != null && knownComponentRoles.TryGetValue(entityId, out role)
                    ? role : "unmapped",
                AabbMinWorld = bounds.Min, AabbMaxWorld = bounds.Max
            };
        }

        private static string EntityKind(IMyEntity entity)
        {
            if (entity == null) return "unknown";
            if (entity is IMyVoxelBase) return "voxel";
            if (entity is IMyCubeGrid) return "grid";
            if (entity is IMyCubeBlock) return "cube_block";
            return "other_entity";
        }

        private static string Classify(long gridId, IMyCubeGrid grid,
            ISet<long> chassisGridIds, ISet<long> wheelGridIds)
        {
            if (gridId <= 0) return grid == null ? "non_grid" : "unknown_grid";
            if (wheelGridIds != null && wheelGridIds.Contains(gridId)) return "vehicle_wheel_subgrid";
            if (chassisGridIds != null && chassisGridIds.Contains(gridId)) return "vehicle_chassis";
            if (grid != null && grid.IsStatic) return "external_static_grid";
            return "external_dynamic_grid";
        }

        private static IMyCubeGrid ResolveGrid(IMyEntity entity)
        {
            var grid = entity as IMyCubeGrid;
            if (grid != null) return grid;
            var block = entity as IMyCubeBlock;
            if (block != null) return block.CubeGrid;
            return null;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static bool Finite(Vector3D value) => Finite(value.X) && Finite(value.Y) && Finite(value.Z);
    }
}
