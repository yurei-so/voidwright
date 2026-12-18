using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    /// <summary>One planar range return in the navigation map's world frame.</summary>
    public struct LandRangeRayObservation
    {
        public readonly double StartWorldX;
        public readonly double StartWorldZ;
        public readonly double EndWorldX;
        public readonly double EndWorldZ;
        public readonly bool Hit;

        public LandRangeRayObservation(double startWorldX, double startWorldZ,
            double endWorldX, double endWorldZ, bool hit)
        {
            StartWorldX = startWorldX;
            StartWorldZ = startWorldZ;
            EndWorldX = endWorldX;
            EndWorldZ = endWorldZ;
            Hit = hit;
        }
    }

    /// <summary>Engine ray endpoints before projection onto a gravity-plane map.</summary>
    public struct LandRangeRay3DObservation
    {
        public readonly double StartX, StartY, StartZ;
        public readonly double EndX, EndY, EndZ;
        public readonly bool Hit;

        public LandRangeRay3DObservation(double startX, double startY, double startZ,
            double endX, double endY, double endZ, bool hit)
        {
            StartX = startX;
            StartY = startY;
            StartZ = startZ;
            EndX = endX;
            EndY = endY;
            EndZ = endZ;
            Hit = hit;
        }
    }

    public struct LandSurfaceHit3DObservation
    {
        public readonly double X, Y, Z;
        public readonly bool IsVoxelSurface;

        public LandSurfaceHit3DObservation(double x, double y, double z, bool isVoxelSurface)
        { X = x; Y = y; Z = z; IsVoxelSurface = isVoxelSurface; }
    }

    public struct LandSurfaceHeightObservation
    {
        public readonly double WorldX;
        public readonly double WorldZ;
        public readonly double HeightMeters;

        public LandSurfaceHeightObservation(double worldX, double worldZ, double heightMeters)
        { WorldX = worldX; WorldZ = worldZ; HeightMeters = heightMeters; }
    }

    public static class LandSurfaceHeightProjector
    {
        public static bool TryProject(IList<LandSurfaceHit3DObservation> hits,
            double originX, double originY, double originZ,
            double rightX, double rightY, double rightZ,
            double upX, double upY, double upZ,
            double forwardX, double forwardY, double forwardZ,
            out List<LandSurfaceHeightObservation> projected)
        {
            projected = null;
            if (hits == null || hits.Count == 0 || !Finite(originX) || !Finite(originY) || !Finite(originZ) ||
                !UnitAxis(rightX, rightY, rightZ) || !UnitAxis(upX, upY, upZ) ||
                !UnitAxis(forwardX, forwardY, forwardZ) || Math.Abs(Dot(rightX, rightY, rightZ, upX, upY, upZ)) > 0.001 ||
                Math.Abs(Dot(rightX, rightY, rightZ, forwardX, forwardY, forwardZ)) > 0.001 ||
                Math.Abs(Dot(upX, upY, upZ, forwardX, forwardY, forwardZ)) > 0.001)
                return false;

            var result = new List<LandSurfaceHeightObservation>(hits.Count);
            foreach (var hit in hits)
            {
                if (!Finite(hit.X) || !Finite(hit.Y) || !Finite(hit.Z)) return false;
                if (!hit.IsVoxelSurface) continue;
                var dx = hit.X - originX;
                var dy = hit.Y - originY;
                var dz = hit.Z - originZ;
                result.Add(new LandSurfaceHeightObservation(
                    Dot(dx, dy, dz, rightX, rightY, rightZ),
                    Dot(dx, dy, dz, forwardX, forwardY, forwardZ),
                    Dot(dx, dy, dz, upX, upY, upZ)));
            }
            if (result.Count == 0) return false;
            projected = result;
            return true;
        }

        private static double Dot(double ax, double ay, double az, double bx, double by, double bz)
            => ax * bx + ay * by + az * bz;
        private static bool UnitAxis(double x, double y, double z)
        {
            if (!Finite(x) || !Finite(y) || !Finite(z)) return false;
            var length = Math.Sqrt(x * x + y * y + z * z);
            return Finite(length) && Math.Abs(length - 1) <= 0.001;
        }
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    /// <summary>
    /// Projects engine ray endpoints into a local gravity-plane frame. The caller
    /// supplies unit right/forward axes derived from the vehicle's gravity frame.
    /// Height is intentionally discarded; this does not classify terrain.
    /// </summary>
    public static class LandRangeFanProjector
    {
        public static bool TryProject(IList<LandRangeRay3DObservation> rays,
            double originX, double originY, double originZ,
            double rightX, double rightY, double rightZ,
            double forwardX, double forwardY, double forwardZ,
            out List<LandRangeRayObservation> projected)
        {
            projected = null;
            if (rays == null || rays.Count == 0 || !Finite(originX) || !Finite(originY) || !Finite(originZ) ||
                !UnitAxis(rightX, rightY, rightZ) || !UnitAxis(forwardX, forwardY, forwardZ) ||
                Math.Abs(rightX * forwardX + rightY * forwardY + rightZ * forwardZ) > 0.001)
                return false;

            var result = new List<LandRangeRayObservation>(rays.Count);
            for (var i = 0; i < rays.Count; i++)
            {
                var ray = rays[i];
                if (!Finite(ray.StartX) || !Finite(ray.StartY) || !Finite(ray.StartZ) ||
                    !Finite(ray.EndX) || !Finite(ray.EndY) || !Finite(ray.EndZ)) return false;
                var startDx = ray.StartX - originX;
                var startDy = ray.StartY - originY;
                var startDz = ray.StartZ - originZ;
                var endDx = ray.EndX - originX;
                var endDy = ray.EndY - originY;
                var endDz = ray.EndZ - originZ;
                result.Add(new LandRangeRayObservation(
                    Dot(startDx, startDy, startDz, rightX, rightY, rightZ),
                    Dot(startDx, startDy, startDz, forwardX, forwardY, forwardZ),
                    Dot(endDx, endDy, endDz, rightX, rightY, rightZ),
                    Dot(endDx, endDy, endDz, forwardX, forwardY, forwardZ), ray.Hit));
            }
            projected = result;
            return true;
        }

        private static double Dot(double ax, double ay, double az, double bx, double by, double bz)
            => ax * bx + ay * by + az * bz;

        private static bool UnitAxis(double x, double y, double z)
        {
            if (!Finite(x) || !Finite(y) || !Finite(z)) return false;
            var length = Math.Sqrt(x * x + y * y + z * z);
            return Finite(length) && Math.Abs(length - 1) <= 0.001;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    /// <summary>
    /// Conservative local 2D occupancy map built from planar range observations.
    /// Unobserved cells remain blocked; a no-hit ray marks only its measured span free.
    /// A hit marks its endpoint blocked. This map does not infer terrain beyond the
    /// planar, zero-height evidence supplied by the caller.
    /// </summary>
    public sealed class ObservedLandMap : ITraversalModel, IHeightFieldTraversalModel
    {
        private readonly bool[,] observed;
        private readonly bool[,] obstacles;
        private readonly bool[,] surfaceHeightObserved;
        private readonly bool[,] surfaceHeightInferred;
        private readonly bool[,] currentPoseFootprint;
        private readonly List<GridPoint> currentPoseCells = new List<GridPoint>();
        private readonly byte[,] clearEvidenceFrames;
        private readonly long[,] lastClearEvidenceFrame;
        private readonly PlanarNavigationFrame frame;
        private readonly VehicleProfile vehicle;
        private long nextObservationFrame;
        private int[,] heights;
        private LandTraversalModel traversalModel;
        private int[,] obstacleClearance;
        private bool obstacleClearanceDirty = true;

        public int Width => observed.GetLength(0);
        public int Depth => observed.GetLength(1);
        public double CellSizeMeters => frame.CellSizeMeters;
        public double HeightResolutionMeters => vehicle.HeightResolutionMeters;
        public int MaximumStepCells => vehicle.MaximumStepCells;
        public int ObservedCellCount
        {
            get
            {
                var count = 0;
                for (var x = 0; x < Width; x++)
                for (var z = 0; z < Depth; z++)
                    if (observed[x, z]) count++;
                return count;
            }
        }

        public bool IsObserved(int x, int z) => Inside(x, z) && observed[x, z];
        public bool IsObstacle(int x, int z) => Inside(x, z) && obstacles[x, z];
        public bool HasObservedSurfaceHeight(int x, int z) => Inside(x, z) && surfaceHeightObserved[x, z];
        public bool HasKnownSurfaceHeight(int x, int z) => Inside(x, z) &&
            (surfaceHeightObserved[x, z] || surfaceHeightInferred[x, z]);
        public bool TryGetCellCenter(int x, int z, out double worldX, out double worldZ)
        {
            worldX = worldZ = 0;
            if (!Inside(x, z)) return false;
            var point = frame.CellToWorld(x, z);
            worldX = point.X;
            worldZ = point.Z;
            return true;
        }

        public void CollectObservedSurfaceHeightNeighbors(int centerX, int centerZ,
            int radiusCells, ICollection<int> destination)
        {
            if (destination == null || radiusCells < 1 || !Inside(centerX, centerZ)) return;
            for (var x = Math.Max(0, centerX - radiusCells);
                x <= Math.Min(Width - 1, centerX + radiusCells); x++)
            for (var z = Math.Max(0, centerZ - radiusCells);
                z <= Math.Min(Depth - 1, centerZ + radiusCells); z++)
            {
                if ((x == centerX && z == centerZ) || !observed[x, z] || obstacles[x, z] ||
                    !surfaceHeightObserved[x, z]) continue;
                destination.Add(heights[x, z]);
            }
        }

        public bool IsKnownSafeWorldPoint(double worldX, double worldZ, int minimumClearanceCells)
        {
            int x;
            int z;
            if (minimumClearanceCells < 0 || !frame.TryWorldToCell(worldX, worldZ, out x, out z))
                return false;
            int height;
            if (!TryGetSurfaceHeight(x, z, out height)) return false;
            var point = new GridPoint(x, height, z);
            return CanOccupy(point) && ObstacleClearanceCells(point) >= minimumClearanceCells;
        }

        public bool TryGetWorldClearance(double worldX, double worldZ, out int clearanceCells,
            bool allowCurrentPoseRecovery = false)
        {
            int x;
            int z;
            if (!frame.TryWorldToCell(worldX, worldZ, out x, out z) || !Inside(x, z))
            { clearanceCells = 0; return false; }
            int height;
            if (!TryGetSurfaceHeight(x, z, out height)) { clearanceCells = 0; return false; }
            var point = new GridPoint(x, height, z);
            if (!CanOccupy(point) &&
                !(allowCurrentPoseRecovery && CanRecoverFromCurrentPose(point)))
            { clearanceCells = 0; return false; }
            clearanceCells = ObstacleClearanceCells(point);
            return true;
        }

        public int ObstacleClearanceCells(GridPoint point)
        {
            if (!Inside(point.X, point.Z)) return int.MaxValue;
            EnsureObstacleClearance();
            return obstacleClearance[point.X, point.Z];
        }

        public IEnumerable<GridPoint> GetFrontierCells()
        {
            for (var x = 0; x < Width; x++)
            for (var z = 0; z < Depth; z++)
            {
                var point = new GridPoint(x, heights[x, z], z);
                if (IsFrontier(point)) yield return point;
            }
        }

        public bool IsFrontier(GridPoint point)
        {
            if (!CanOccupy(point)) return false;
            for (var footprintX = point.X - vehicle.HalfWidthCells;
                footprintX <= point.X + vehicle.HalfWidthCells; footprintX++)
            for (var footprintZ = point.Z - vehicle.HalfLengthCells;
                footprintZ <= point.Z + vehicle.HalfLengthCells; footprintZ++)
                if (!IsObserved(footprintX + 1, footprintZ) || !IsObserved(footprintX - 1, footprintZ) ||
                    !IsObserved(footprintX, footprintZ + 1) || !IsObserved(footprintX, footprintZ - 1))
                    return true;
            return false;
        }

        public ObservedLandMap(int width, int depth, PlanarNavigationFrame frame, VehicleProfile vehicle)
        {
            observed = new bool[Math.Max(0, width), Math.Max(0, depth)];
            obstacles = new bool[Math.Max(0, width), Math.Max(0, depth)];
            surfaceHeightObserved = new bool[Math.Max(0, width), Math.Max(0, depth)];
            surfaceHeightInferred = new bool[Math.Max(0, width), Math.Max(0, depth)];
            currentPoseFootprint = new bool[Math.Max(0, width), Math.Max(0, depth)];
            clearEvidenceFrames = new byte[Math.Max(0, width), Math.Max(0, depth)];
            lastClearEvidenceFrame = new long[Math.Max(0, width), Math.Max(0, depth)];
            heights = new int[Math.Max(0, width), Math.Max(0, depth)];
            this.frame = frame;
            this.vehicle = vehicle ?? new VehicleProfile(MobilityClass.Land, 0, 0, 0, 0, 0, 0);
        }

        public bool ObserveRay(double startWorldX, double startWorldZ,
            double endWorldX, double endWorldZ, bool hit)
            => ObserveRay(startWorldX, startWorldZ, endWorldX, endWorldZ, hit,
                NextObservationFrame());

        private bool ObserveRay(double startWorldX, double startWorldZ,
            double endWorldX, double endWorldZ, bool hit, long observationFrame)
        {
            int startX;
            int startZ;
            int endX;
            int endZ;
            double startCellX;
            double startCellZ;
            double endCellX;
            double endCellZ;
            if (!frame.TryWorldToCellCoordinates(startWorldX, startWorldZ, out startCellX, out startCellZ) ||
                !frame.TryWorldToCellCoordinates(endWorldX, endWorldZ, out endCellX, out endCellZ) ||
                !frame.TryWorldToCell(startWorldX, startWorldZ, out startX, out startZ) ||
                !frame.TryWorldToCell(endWorldX, endWorldZ, out endX, out endZ) ||
                !Inside(startX, startZ) || !Inside(endX, endZ)) return false;

            var x = startX;
            var z = startZ;
            var dx = Math.Abs(endX - startX);
            var sx = startX < endX ? 1 : -1;
            var dz = -Math.Abs(endZ - startZ);
            var sz = startZ < endZ ? 1 : -1;
            var error = dx + dz;
            while (true)
            {
                var distanceToRay = DistanceToSegment(x, z, startCellX, startCellZ, endCellX, endCellZ);
                if (x == endX && z == endZ)
                {
                    if (hit)
                    {
                        observed[x, z] = true;
                        clearEvidenceFrames[x, z] = 0;
                        lastClearEvidenceFrame[x, z] = observationFrame;
                        if (!obstacles[x, z])
                        {
                            obstacles[x, z] = true;
                            obstacleClearanceDirty = true;
                        }
                    }
                    else if (distanceToRay <= 0.5)
                    {
                        observed[x, z] = true;
                        RecordClearEvidence(x, z, observationFrame);
                    }
                    break;
                }
                if (distanceToRay <= 0.5)
                {
                    observed[x, z] = true;
                    if (distanceToRay <= 0.35)
                        RecordClearEvidence(x, z, observationFrame);
                }
                var twiceError = 2 * error;
                if (twiceError >= dz) { error += dz; x += sx; }
                if (twiceError <= dx) { error += dx; z += sz; }
                if (!Inside(x, z)) return false;
            }
            traversalModel = null;
            return true;
        }

        private void EnsureObstacleClearance()
        {
            if (!obstacleClearanceDirty && obstacleClearance != null) return;
            obstacleClearance = new int[Width, Depth];
            var frontier = new Queue<GridPoint>();
            for (var x = 0; x < Width; x++)
            for (var z = 0; z < Depth; z++)
            {
                obstacleClearance[x, z] = int.MaxValue;
                if (!obstacles[x, z]) continue;
                obstacleClearance[x, z] = 0;
                frontier.Enqueue(new GridPoint(x, 0, z));
            }

            while (frontier.Count > 0)
            {
                var point = frontier.Dequeue();
                var nextDistance = obstacleClearance[point.X, point.Z] + 1;
                for (var dx = -1; dx <= 1; dx++)
                for (var dz = -1; dz <= 1; dz++)
                {
                    if (dx == 0 && dz == 0) continue;
                    var x = point.X + dx;
                    var z = point.Z + dz;
                    if (Inside(x, z) && obstacleClearance[x, z] > nextDistance)
                    {
                        obstacleClearance[x, z] = nextDistance;
                        frontier.Enqueue(new GridPoint(x, 0, z));
                    }
                }
            }
            obstacleClearanceDirty = false;
        }

        /// <summary>
        /// Applies a complete sensor fan atomically after validating every ray endpoint.
        /// Invalid or out-of-map fans leave the prior map unchanged.
        /// </summary>
        public bool ObserveRayFan(IList<LandRangeRayObservation> rays)
        {
            if (rays == null || rays.Count == 0 || Width == 0 || Depth == 0 || !frame.IsValid()) return false;
            var clippedRays = new List<LandRangeRayObservation>(rays.Count);
            for (var i = 0; i < rays.Count; i++)
            {
                var ray = rays[i];
                double startX;
                double startZ;
                double endX;
                double endZ;
                if (!FiniteCoordinate(ray.StartWorldX) || !FiniteCoordinate(ray.StartWorldZ) ||
                    !FiniteCoordinate(ray.EndWorldX) || !FiniteCoordinate(ray.EndWorldZ) ||
                    !frame.TryWorldToCellCoordinates(ray.StartWorldX, ray.StartWorldZ, out startX, out startZ) ||
                    !frame.TryWorldToCellCoordinates(ray.EndWorldX, ray.EndWorldZ, out endX, out endZ)) return false;
                LandRangeRayObservation clipped;
                if (TryClipRay(ray, out clipped)) clippedRays.Add(clipped);
            }
            if (clippedRays.Count == 0) return false;
            var observationFrame = NextObservationFrame();
            for (var i = 0; i < clippedRays.Count; i++)
            {
                var ray = clippedRays[i];
                if (!ObserveRay(ray.StartWorldX, ray.StartWorldZ,
                    ray.EndWorldX, ray.EndWorldZ, ray.Hit, observationFrame)) return false;
            }
            return true;
        }

        private long NextObservationFrame()
        {
            if (nextObservationFrame == long.MaxValue)
            {
                Array.Clear(lastClearEvidenceFrame, 0, lastClearEvidenceFrame.Length);
                nextObservationFrame = 0;
            }
            return ++nextObservationFrame;
        }

        private void RecordClearEvidence(int x, int z, long observationFrame)
        {
            if (!obstacles[x, z] || lastClearEvidenceFrame[x, z] == observationFrame) return;
            lastClearEvidenceFrame[x, z] = observationFrame;
            if (clearEvidenceFrames[x, z] < 2) clearEvidenceFrames[x, z]++;
            if (clearEvidenceFrames[x, z] < 2) return;
            obstacles[x, z] = false;
            obstacleClearanceDirty = true;
        }

        private bool TryClipRay(LandRangeRayObservation ray, out LandRangeRayObservation clipped)
        {
            clipped = default(LandRangeRayObservation);
            double startX;
            double startZ;
            double endX;
            double endZ;
            if (!frame.TryWorldToCellCoordinates(ray.StartWorldX, ray.StartWorldZ, out startX, out startZ) ||
                !frame.TryWorldToCellCoordinates(ray.EndWorldX, ray.EndWorldZ, out endX, out endZ)) return false;

            var deltaX = endX - startX;
            var deltaZ = endZ - startZ;
            var first = 0.0;
            var last = 1.0;
            if (!Clip(-deltaX, startX, ref first, ref last) ||
                !Clip(deltaX, Width - 1 - startX, ref first, ref last) ||
                !Clip(-deltaZ, startZ, ref first, ref last) ||
                !Clip(deltaZ, Depth - 1 - startZ, ref first, ref last) || first > last)
                return false;

            var start = frame.CellCoordinatesToWorld(startX + first * deltaX, startZ + first * deltaZ);
            var end = frame.CellCoordinatesToWorld(startX + last * deltaX, startZ + last * deltaZ);
            var reachesOriginalEndpoint = last >= 1 - 0.000000001;
            clipped = new LandRangeRayObservation(start.X, start.Z, end.X, end.Z,
                ray.Hit && reachesOriginalEndpoint);
            return true;
        }

        private static bool Clip(double p, double q, ref double first, ref double last)
        {
            if (Math.Abs(p) <= 0.000000001) return q >= 0;
            var ratio = q / p;
            if (p < 0)
            {
                if (ratio > last) return false;
                if (ratio > first) first = ratio;
            }
            else
            {
                if (ratio < first) return false;
                if (ratio < last) last = ratio;
            }
            return true;
        }

        private static double DistanceToSegment(double x, double z,
            double startX, double startZ, double endX, double endZ)
        {
            var dx = endX - startX;
            var dz = endZ - startZ;
            var lengthSquared = dx * dx + dz * dz;
            var t = lengthSquared <= 0.000001 ? 0 :
                Math.Max(0, Math.Min(1, ((x - startX) * dx + (z - startZ) * dz) / lengthSquared));
            var offsetX = x - (startX + t * dx);
            var offsetZ = z - (startZ + t * dz);
            return Math.Sqrt(offsetX * offsetX + offsetZ * offsetZ);
        }

        /// <summary>
        /// Marks cells currently occupied by a grounded vehicle as observed clear.
        /// Call only from a fresh pose/contact sample; range rays cannot see below the chassis.
        /// </summary>
        public bool ObserveOccupiedFootprint(double worldX, double worldZ)
            => ObserveOccupiedFootprint(worldX, worldZ, vehicle.HalfWidthCells, vehicle.HalfLengthCells);

        public bool ObserveOccupiedFootprint(double worldX, double worldZ,
            int physicalHalfWidthCells, int physicalHalfLengthCells)
        {
            int centerX;
            int centerZ;
            foreach (var prior in currentPoseCells)
                if (Inside(prior.X, prior.Z)) currentPoseFootprint[prior.X, prior.Z] = false;
            currentPoseCells.Clear();
            if (physicalHalfWidthCells < 0 || physicalHalfLengthCells < 0 ||
                !frame.TryWorldToCell(worldX, worldZ, out centerX, out centerZ)) return false;
            for (var x = centerX - physicalHalfWidthCells; x <= centerX + physicalHalfWidthCells; x++)
            for (var z = centerZ - physicalHalfLengthCells; z <= centerZ + physicalHalfLengthCells; z++)
            {
                if (!Inside(x, z)) return false;
                observed[x, z] = true;
                currentPoseFootprint[x, z] = true;
                currentPoseCells.Add(new GridPoint(x, heights[x, z], z));
            }
            traversalModel = null;
            return true;
        }

        public bool SetObservedHeight(int x, int z, int heightCells)
        {
            if (!Inside(x, z) || !observed[x, z] || obstacles[x, z]) return false;
            heights[x, z] = heightCells;
            surfaceHeightObserved[x, z] = true;
            surfaceHeightInferred[x, z] = false;
            traversalModel = null;
            return true;
        }

        // Caller may fill a tiny occluded cell only when independent nearby
        // direct samples tightly agree. Preserve provenance so inferred height
        // never masquerades as a ray hit in diagnostics.
        public bool SetInferredSurfaceHeightMeters(int x, int z, double heightMeters)
        {
            if (!Inside(x, z) || !observed[x, z] || obstacles[x, z] ||
                !FiniteCoordinate(heightMeters) || !FiniteCoordinate(vehicle.HeightResolutionMeters)) return false;
            var quantized = Math.Round(heightMeters / vehicle.HeightResolutionMeters,
                MidpointRounding.AwayFromZero);
            if (quantized > int.MaxValue || quantized < int.MinValue) return false;
            heights[x, z] = (int)quantized;
            surfaceHeightInferred[x, z] = true;
            traversalModel = null;
            return true;
        }

        public bool SetObservedSurfaceHeightMeters(double worldX, double worldZ, double heightMeters)
        {
            int x;
            int z;
            if (!FiniteCoordinate(heightMeters) || !frame.TryWorldToCell(worldX, worldZ, out x, out z) ||
                !FiniteCoordinate(vehicle.HeightResolutionMeters)) return false;
            var quantized = Math.Round(heightMeters / vehicle.HeightResolutionMeters,
                MidpointRounding.AwayFromZero);
            if (quantized > int.MaxValue || quantized < int.MinValue) return false;
            return SetObservedHeight(x, z, (int)quantized);
        }

        public bool CanOccupy(GridPoint point)
        {
            if (!Inside(point.X, point.Z) || point.Y != heights[point.X, point.Z]) return false;
            for (var x = point.X - vehicle.HalfWidthCells; x <= point.X + vehicle.HalfWidthCells; x++)
            for (var z = point.Z - vehicle.HalfLengthCells; z <= point.Z + vehicle.HalfLengthCells; z++)
            {
                if (!Inside(x, z) || !observed[x, z] || obstacles[x, z] ||
                    (vehicle.RequiresObservedHeights && !HasKnownSurfaceHeight(x, z)) ||
                    Math.Abs(heights[x, z] - point.Y) > vehicle.MaximumStepCells) return false;
            }
            return true;
        }

        // Distinguish map-data gaps from observed hazards when a swept vehicle
        // footprint cannot be occupied. Navigation uses this only for bounded
        // planner diagnostics; it does not relax occupancy policy.
        public int FootprintFailureReason(GridPoint point)
        {
            if (!Inside(point.X, point.Z) || point.Y != heights[point.X, point.Z]) return 1;
            for (var x = point.X - vehicle.HalfWidthCells; x <= point.X + vehicle.HalfWidthCells; x++)
            for (var z = point.Z - vehicle.HalfLengthCells; z <= point.Z + vehicle.HalfLengthCells; z++)
            {
                if (!Inside(x, z)) return 1;
                if (!observed[x, z]) return 2;
                if (obstacles[x, z]) return 3;
                if (vehicle.RequiresObservedHeights && !HasKnownSurfaceHeight(x, z)) return 4;
                if (Math.Abs(heights[x, z] - point.Y) > vehicle.MaximumStepCells) return 5;
            }
            return 0;
        }

        public void CollectMissingFootprintSurfaceHeights(GridPoint point,
            ICollection<GridPoint> destination)
        {
            if (destination == null || !Inside(point.X, point.Z)) return;
            for (var x = point.X - vehicle.HalfWidthCells; x <= point.X + vehicle.HalfWidthCells; x++)
            for (var z = point.Z - vehicle.HalfLengthCells; z <= point.Z + vehicle.HalfLengthCells; z++)
                if (Inside(x, z) && observed[x, z] && !obstacles[x, z] && !HasKnownSurfaceHeight(x, z))
                {
                    var cell = new GridPoint(x, heights[x, z], z);
                    if (!destination.Contains(cell)) destination.Add(cell);
                }
        }

        public string FootprintStepHeightSummary(GridPoint point)
        {
            if (!Inside(point.X, point.Z)) return "sample=" + point.X + "," + point.Z + ";outside=true";
            var minimum = int.MaxValue;
            var maximum = int.MinValue;
            var minimumX = -1;
            var minimumZ = -1;
            var maximumX = -1;
            var maximumZ = -1;
            for (var x = point.X - vehicle.HalfWidthCells; x <= point.X + vehicle.HalfWidthCells; x++)
            for (var z = point.Z - vehicle.HalfLengthCells; z <= point.Z + vehicle.HalfLengthCells; z++)
            {
                if (!Inside(x, z) || !observed[x, z] || obstacles[x, z] ||
                    (vehicle.RequiresObservedHeights && !HasKnownSurfaceHeight(x, z))) continue;
                if (heights[x, z] < minimum) { minimum = heights[x, z]; minimumX = x; minimumZ = z; }
                if (heights[x, z] > maximum) { maximum = heights[x, z]; maximumX = x; maximumZ = z; }
            }
            if (minimum == int.MaxValue) return "sample=" + point.X + "," + point.Z + ";no-measured-footprint-heights=true";
            return "sample=" + point.X + "," + point.Z + ";centerHeight=" + point.Y +
                ";minHeight=" + minimum + "@" + minimumX + "," + minimumZ +
                ";maxHeight=" + maximum + "@" + maximumX + "," + maximumZ +
                ";maxStepCells=" + vehicle.MaximumStepCells;
        }

        public bool CanOccupyCenter(GridPoint point)
        {
            return Inside(point.X, point.Z) && observed[point.X, point.Z] && !obstacles[point.X, point.Z] &&
                point.Y == heights[point.X, point.Z] &&
                (!vehicle.RequiresObservedHeights || HasKnownSurfaceHeight(point.X, point.Z));
        }

        public bool CanRecoverFromCurrentPose(GridPoint point)
        {
            return CanOccupyCenter(point) && currentPoseFootprint[point.X, point.Z];
        }

        public bool CanRecoverFromCurrentPose(double worldX, double worldZ)
        {
            int x;
            int z;
            if (!frame.TryWorldToCell(worldX, worldZ, out x, out z) || !Inside(x, z)) return false;
            var point = new GridPoint(x, heights[x, z], z);
            return CanRecoverFromCurrentPose(point);
        }

        public System.Collections.Generic.IEnumerable<TraversalEdge> GetNeighbors(GridPoint point, GridPoint? previous)
            => AsTraversalModel().GetNeighbors(point, previous);

        public double EstimateRemainingCost(GridPoint point, GridPoint goal)
            => Math.Abs(point.X - goal.X) + Math.Abs(point.Z - goal.Z);

        public bool TryGetSurfaceHeight(int x, int z, out int heightCells)
        {
            heightCells = 0;
            if (!Inside(x, z) || !observed[x, z] || obstacles[x, z] ||
                (vehicle.RequiresObservedHeights && !HasKnownSurfaceHeight(x, z))) return false;
            heightCells = heights[x, z];
            return true;
        }

        private LandTraversalModel AsTraversalModel()
        {
            if (traversalModel != null) return traversalModel;
            var blocked = new bool[Width, Depth];
            for (var x = 0; x < Width; x++)
            for (var z = 0; z < Depth; z++)
                blocked[x, z] = !observed[x, z] || obstacles[x, z] ||
                    (vehicle.RequiresObservedHeights && !HasKnownSurfaceHeight(x, z));
            traversalModel = new LandTraversalModel(heights, blocked, vehicle, frame.CellSizeMeters);
            return traversalModel;
        }

        private bool Inside(int x, int z)
            => x >= 0 && z >= 0 && x < Width && z < Depth;

        private static bool FiniteCoordinate(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
