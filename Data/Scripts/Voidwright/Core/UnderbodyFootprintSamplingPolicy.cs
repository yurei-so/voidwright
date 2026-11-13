using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public sealed class UnderbodyFootprintSample
    {
        public double Right;
        public double Forward;
        public double Down;
    }

    /// <summary>
    /// Samples the union of individual body-block footprints. Keeping each block
    /// separate avoids inventing the empty corners created by combining a global
    /// lowest point with one rectangle spanning the whole vehicle.
    /// </summary>
    public static class UnderbodyFootprintSamplingPolicy
    {
        /// <summary>
        /// Resolves the gravity offset of a sampled underbody point from an exact
        /// game-grid line intersection. Grid-cell corners are only a broad-phase
        /// envelope and may lie outside a partial block's collision geometry.
        /// </summary>
        public static bool TryResolveExactSurfaceDownOffset(bool hitFound,
            TripwireVector3 queryColumn, TripwireVector3 exactSurface,
            TripwireVector3 down, double maximumRayDistanceMeters,
            out double downOffsetMeters)
        {
            downOffsetMeters = double.NaN;
            if (!hitFound || !queryColumn.IsFinite || !exactSurface.IsFinite ||
                !ValidAxis(down) || !Finite(maximumRayDistanceMeters) || maximumRayDistanceMeters <= 0)
                return false;
            var displacement = exactSurface - queryColumn;
            var offset = Dot(displacement, down);
            var lateral = displacement - down * offset;
            var lateralLengthSquared = Dot(lateral, lateral);
            if (!Finite(offset) || !lateral.IsFinite || !Finite(lateralLengthSquared) ||
                lateralLengthSquared > 0.0004 ||
                Math.Abs(offset) > maximumRayDistanceMeters)
                return false;
            downOffsetMeters = offset;
            return true;
        }

        private sealed class ProjectedBlock
        {
            public readonly List<Point2> Hull = new List<Point2>();
            public double LowestDown;
        }

        private struct Point2
        {
            public double X;
            public double Y;
            public Point2(double x, double y) { X = x; Y = y; }
        }

        public static bool TryMapSampleToWorld(UnderbodyFootprintSample sample,
            TripwireVector3 origin, TripwireVector3 bodyRight,
            TripwireVector3 bodyForward, TripwireVector3 down,
            out TripwireVector3 worldPoint)
        {
            worldPoint = new TripwireVector3(double.NaN, double.NaN, double.NaN);
            if (sample == null || !origin.IsFinite || !Finite(sample.Right) ||
                !Finite(sample.Forward) || !Finite(sample.Down) ||
                !ValidAxis(bodyRight) || !ValidAxis(bodyForward) || !ValidAxis(down) ||
                Math.Abs(Dot(bodyRight, bodyForward)) > 0.02 ||
                Math.Abs(Dot(bodyRight, down)) > 0.02 ||
                Math.Abs(Dot(bodyForward, down)) > 0.02)
                return false;
            worldPoint = origin + bodyRight * sample.Right +
                bodyForward * sample.Forward + down * sample.Down;
            return worldPoint.IsFinite;
        }

        public static bool TryBuildSamples(IList<IList<TripwireVector3>> blockCorners,
            TripwireVector3 bodyRight, TripwireVector3 bodyForward, TripwireVector3 down,
            double spacing, out List<UnderbodyFootprintSample> samples)
        {
            samples = new List<UnderbodyFootprintSample>();
            if (blockCorners == null || blockCorners.Count == 0 ||
                !ValidAxis(bodyRight) || !ValidAxis(bodyForward) || !ValidAxis(down) ||
                Math.Abs(Dot(bodyRight, bodyForward)) > 0.02 ||
                Math.Abs(Dot(bodyRight, down)) > 0.02 ||
                Math.Abs(Dot(bodyForward, down)) > 0.02 ||
                !Finite(spacing) || spacing <= 0 || spacing > 2.0)
                return false;

            var blocks = new List<ProjectedBlock>(blockCorners.Count);
            var minimumRight = double.PositiveInfinity;
            var maximumRight = double.NegativeInfinity;
            var minimumForward = double.PositiveInfinity;
            var maximumForward = double.NegativeInfinity;
            foreach (var corners in blockCorners)
            {
                if (corners == null || corners.Count < 8) return false;
                var projected = new List<Point2>(corners.Count);
                var lowestDown = double.NegativeInfinity;
                foreach (var corner in corners)
                {
                    if (!corner.IsFinite) return false;
                    var right = Dot(corner, bodyRight);
                    var forward = Dot(corner, bodyForward);
                    var downHeight = Dot(corner, down);
                    if (!Finite(right) || !Finite(forward) || !Finite(downHeight)) return false;
                    projected.Add(new Point2(right, forward));
                    lowestDown = Math.Max(lowestDown, downHeight);
                }

                var hull = ConvexHull(projected);
                if (hull.Count < 3) return false;
                var block = new ProjectedBlock { LowestDown = lowestDown };
                block.Hull.AddRange(hull);
                blocks.Add(block);
                foreach (var point in hull)
                {
                    minimumRight = Math.Min(minimumRight, point.X);
                    maximumRight = Math.Max(maximumRight, point.X);
                    minimumForward = Math.Min(minimumForward, point.Y);
                    maximumForward = Math.Max(maximumForward, point.Y);
                }
            }

            if (!Finite(minimumRight) || !Finite(maximumRight) ||
                !Finite(minimumForward) || !Finite(maximumForward) ||
                maximumRight <= minimumRight || maximumForward <= minimumForward)
                return false;

            var rightCount = (int)Math.Ceiling((maximumRight - minimumRight) / spacing) + 1;
            var forwardCount = (int)Math.Ceiling((maximumForward - minimumForward) / spacing) + 1;
            if (rightCount <= 0 || forwardCount <= 0 || rightCount > 512 || forwardCount > 512 ||
                (long)rightCount * forwardCount > 65536)
                return false;

            for (var r = 0; r < rightCount; r++)
            for (var f = 0; f < forwardCount; f++)
                AddIfCovered(samples, blocks, minimumRight + r * spacing,
                    minimumForward + f * spacing);

            // A narrow or rotated block can fall between lattice lines. Include
            // each projected block's centroid so every observed block contributes
            // at least one query center.
            foreach (var block in blocks)
            {
                var centerRight = 0.0;
                var centerForward = 0.0;
                foreach (var point in block.Hull)
                {
                    centerRight += point.X;
                    centerForward += point.Y;
                }
                AddIfCovered(samples, blocks, centerRight / block.Hull.Count,
                    centerForward / block.Hull.Count);
            }
            return samples.Count > 0;
        }

        private static void AddIfCovered(List<UnderbodyFootprintSample> samples,
            IList<ProjectedBlock> blocks, double right, double forward)
        {
            var lowestDown = double.NegativeInfinity;
            foreach (var block in blocks)
                if (Contains(block.Hull, right, forward))
                    lowestDown = Math.Max(lowestDown, block.LowestDown);
            if (!Finite(lowestDown)) return;
            foreach (var sample in samples)
                if (Math.Abs(sample.Right - right) < 0.000001 &&
                    Math.Abs(sample.Forward - forward) < 0.000001)
                {
                    sample.Down = Math.Max(sample.Down, lowestDown);
                    return;
                }
            samples.Add(new UnderbodyFootprintSample
            {
                Right = right,
                Forward = forward,
                Down = lowestDown
            });
        }

        private static bool Contains(IList<Point2> polygon, double x, double y)
        {
            var inside = false;
            for (int i = 0, j = polygon.Count - 1; i < polygon.Count; j = i++)
            {
                var a = polygon[i];
                var b = polygon[j];
                var cross = (x - a.X) * (b.Y - a.Y) - (y - a.Y) * (b.X - a.X);
                var dot = (x - a.X) * (x - b.X) + (y - a.Y) * (y - b.Y);
                if (Math.Abs(cross) <= 0.000001 && dot <= 0.000001) return true;
                if ((a.Y > y) != (b.Y > y) &&
                    x < (b.X - a.X) * (y - a.Y) / (b.Y - a.Y) + a.X)
                    inside = !inside;
            }
            return inside;
        }

        private static List<Point2> ConvexHull(List<Point2> points)
        {
            points.Sort((left, right) => left.X != right.X
                ? left.X.CompareTo(right.X) : left.Y.CompareTo(right.Y));
            var unique = new List<Point2>();
            foreach (var point in points)
                if (unique.Count == 0 || Math.Abs(unique[unique.Count - 1].X - point.X) > 0.000001 ||
                    Math.Abs(unique[unique.Count - 1].Y - point.Y) > 0.000001)
                    unique.Add(point);
            if (unique.Count < 3) return unique;
            var hull = new List<Point2>();
            foreach (var point in unique)
            {
                while (hull.Count >= 2 && Cross(hull[hull.Count - 2], hull[hull.Count - 1], point) <= 0)
                    hull.RemoveAt(hull.Count - 1);
                hull.Add(point);
            }
            var lowerCount = hull.Count;
            for (var i = unique.Count - 2; i >= 0; i--)
            {
                var point = unique[i];
                while (hull.Count > lowerCount && Cross(hull[hull.Count - 2], hull[hull.Count - 1], point) <= 0)
                    hull.RemoveAt(hull.Count - 1);
                hull.Add(point);
            }
            hull.RemoveAt(hull.Count - 1);
            return hull;
        }

        private static double Cross(Point2 origin, Point2 a, Point2 b)
            => (a.X - origin.X) * (b.Y - origin.Y) - (a.Y - origin.Y) * (b.X - origin.X);

        private static double Dot(TripwireVector3 left, TripwireVector3 right)
            => left.X * right.X + left.Y * right.Y + left.Z * right.Z;

        private static bool ValidAxis(TripwireVector3 axis)
            => axis.IsFinite && Math.Abs(Dot(axis, axis) - 1.0) <= 0.01;

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
