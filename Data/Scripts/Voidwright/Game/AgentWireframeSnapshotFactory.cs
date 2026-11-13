using System;
using VRageMath;
using Voidwright.Core;

namespace Voidwright.Game
{
    /// <summary>Projects the latest game snapshot into the transport-neutral wireframe query model.</summary>
    public static class AgentWireframeSnapshotFactory
    {
        public static AgentWireframeModel Create(AgentCoreSnapshot snapshot)
        {
            if (snapshot == null) throw new ArgumentNullException("snapshot");
            var model = new AgentWireframeModel
            {
                AgentId = snapshot.AgentId,
                ReferenceEntityId = snapshot.CoreEntityId,
                CapturedSimulationTick = snapshot.CapturedSimulationTick,
                SourceSnapshotComplete = snapshot.IsComplete,
                AssemblyInventoryComplete = snapshot.AssemblyInventoryComplete
            };
            var wheelGridIds = new System.Collections.Generic.HashSet<long>();
            foreach (var grid in snapshot.PhysicalGrids)
            foreach (var block in grid.Blocks)
                if (block.TypedKind == "suspension")
                {
                    var attachedWheelKnown = block.MechanicalAttached && block.MechanicalTopGridEntityId > 0;
                    if (attachedWheelKnown) wheelGridIds.Add(block.MechanicalTopGridEntityId);
                    var wheelGrid = attachedWheelKnown ? snapshot.PhysicalGrids.Find(candidate =>
                        candidate.EntityId == block.MechanicalTopGridEntityId) : null;
                    if (!attachedWheelKnown || wheelGrid == null) model.AssemblyInventoryComplete = false;
                    if (wheelGrid != null)
                        model.WheelFootprints.Add(new WheelFootprintEvidence
                        {
                            SuspensionBlockId = block.EntityId,
                            WheelGridId = wheelGrid.EntityId,
                            CenterInReferenceFrame = ToTripwire(ToCore(wheelGrid.Position - snapshot.CorePosition,
                                snapshot.CoreRight, snapshot.CoreUp, snapshot.CoreForward)),
                            MaximumSteeringRadians = block.HasSuspensionDynamicState
                                ? block.SuspensionMaximumSteerAngleRadians : double.NaN,
                            CurrentSteeringAngleRadians = block.HasSuspensionDynamicState
                                ? block.SuspensionSteerAngleRadians : double.NaN,
                            ConfiguredRideHeightMeters = block.HasSuspensionDynamicState
                                ? block.SuspensionConfiguredHeightMeters : double.NaN,
                            DynamicStateCapturedTick = snapshot.CapturedSimulationTick,
                            DynamicSteeringObserved = block.HasSuspensionDynamicState,
                            ConfiguredRideHeightObserved = block.HasSuspensionDynamicState,
                            CenterVerified = false,
                            AxisVerified = false,
                            TireDimensionsVerified = false,
                            SteeringBoundsVerified = block.HasSuspensionDynamicState &&
                                Finite(block.SuspensionMaximumSteerAngleRadians) &&
                                Math.Abs(block.SuspensionMaximumSteerAngleRadians) <= Math.PI / 2,
                            SuspensionBoundsVerified = false,
                            DimensionSource = "unavailable: Agent Core snapshot has no tire collision dimensions or wheel-center API"
                        });
                    else
                        model.WheelFootprints.Add(new WheelFootprintEvidence
                        {
                            SuspensionBlockId = block.EntityId,
                            WheelGridId = block.MechanicalTopGridEntityId,
                            DimensionSource = "unknown: attached wheel grid is missing from the complete physical-grid inventory"
                        });
                }
            foreach (var grid in snapshot.PhysicalGrids)
            {
                VehicleAssemblyRole role;
                if (grid.AssemblyRole == "main_body") role = VehicleAssemblyRole.MainBody;
                else if (grid.AssemblyRole == "wheel_assembly") role = VehicleAssemblyRole.WheelAssembly;
                else if (grid.AssemblyRole == "mechanical_subgrid") role = VehicleAssemblyRole.MechanicalSubgrid;
                else role = VehicleAssemblyRole.Unknown;
                var known = grid.AssemblyRelationshipVerified && role != VehicleAssemblyRole.Unknown;
                model.AssemblyMembers.Add(new VehicleAssemblyMember
                {
                    GridEntityId = grid.EntityId,
                    Role = role,
                    RelationshipVerified = known,
                    MotionParticipationVerified = grid.MotionParticipationVerified,
                    GeometryComplete = snapshot.IsComplete
                });
                if (!known) model.AssemblyInventoryComplete = false;
            }
            foreach (var grid in snapshot.PhysicalGrids)
            foreach (var block in grid.Blocks)
            {
                var centerOffset = block.WorldCenter - snapshot.CorePosition;
                var center = ToCore(centerOffset, snapshot.CoreRight, snapshot.CoreUp, snapshot.CoreForward);
                var right = ToCore(grid.Right, snapshot.CoreRight, snapshot.CoreUp, snapshot.CoreForward);
                var up = ToCore(grid.Up, snapshot.CoreRight, snapshot.CoreUp, snapshot.CoreForward);
                // Grid local +Z is the grid's backward axis; the snapshot stores forward.
                var backward = ToCore(-grid.Forward, snapshot.CoreRight, snapshot.CoreUp, snapshot.CoreForward);
                var halfX = Math.Max(1, block.Max.X - block.Min.X + 1) * grid.GridSizeMeters * 0.5;
                var halfY = Math.Max(1, block.Max.Y - block.Min.Y + 1) * grid.GridSizeMeters * 0.5;
                var halfZ = Math.Max(1, block.Max.Z - block.Min.Z + 1) * grid.GridSizeMeters * 0.5;
                var geometry = new AgentWireframeBlock
                {
                    GridEntityId = grid.EntityId,
                    BlockEntityId = block.EntityId,
                    DefinitionType = block.DefinitionType,
                    SubtypeId = block.SubtypeId,
                    DamageRatio = block.DamageRatio,
                    IsFunctional = block.IsFunctional,
                    HasIntegrityData = true
                };
                for (var xSign = -1; xSign <= 1; xSign += 2)
                for (var ySign = -1; ySign <= 1; ySign += 2)
                for (var zSign = -1; zSign <= 1; zSign += 2)
                    geometry.Corners.Add(new AgentWireframePoint(
                        center.X + right.X * halfX * xSign + up.X * halfY * ySign + backward.X * halfZ * zSign,
                        center.Y + right.Y * halfX * xSign + up.Y * halfY * ySign + backward.Y * halfZ * zSign,
                        center.Z + right.Z * halfX * xSign + up.Z * halfY * ySign + backward.Z * halfZ * zSign));
                if (wheelGridIds.Contains(grid.EntityId))
                {
                    geometry.IsWheelVisualProxy = true;
                    model.WheelBlocks.Add(geometry);
                }
                else if (grid.AssemblyRole == "main_body" || grid.AssemblyRole == "mechanical_subgrid")
                    model.Blocks.Add(geometry);
                else
                {
                    geometry.IsUnclassifiedAssemblyProxy = true;
                    model.UnclassifiedAssemblyBlocks.Add(geometry);
                }
            }
            return model;
        }

        private static AgentWireframePoint ToCore(
            Vector3D vector,
            Vector3D coreRight,
            Vector3D coreUp,
            Vector3D coreForward)
            => new AgentWireframePoint(
                Vector3D.Dot(vector, coreRight),
                Vector3D.Dot(vector, coreUp),
                Vector3D.Dot(vector, coreForward));

        private static TripwireVector3 ToTripwire(AgentWireframePoint point)
            => new TripwireVector3(point.X, point.Y, point.Z);

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
