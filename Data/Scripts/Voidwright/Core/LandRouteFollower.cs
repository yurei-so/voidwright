using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum LandRouteFollowStatus { Tracking, Arrived, InvalidRoute, InvalidState }

    public struct PlanarPoint
    {
        public readonly double X;
        public readonly double Z;
        // Direction of travel from the preceding point: +1 forward, -1 reverse.
        // Zero keeps ordinary geometric routes on the follower's legacy mode.
        public readonly sbyte Direction;

        public PlanarPoint(double x, double z)
        {
            X = x;
            Z = z;
            Direction = 0;
        }

        public PlanarPoint(double x, double z, sbyte direction)
        {
            X = x;
            Z = z;
            Direction = direction;
        }
    }

    public sealed class LandRouteFollowLimits
    {
        public double WheelbaseMeters { get; private set; }
        public double MaximumSteeringAngleRadians { get; private set; }
        public double MaximumSpeedMetersPerSecond { get; private set; }
        public double MaximumAccelerationMetersPerSecondSquared { get; private set; }
        public double MaximumBrakingMetersPerSecondSquared { get; private set; }
        public double MaximumLateralAccelerationMetersPerSecondSquared { get; private set; }
        public double MinimumLookaheadMeters { get; private set; }
        public double MaximumLookaheadMeters { get; private set; }
        public double LookaheadSeconds { get; private set; }
        public double ArrivalRadiusMeters { get; private set; }

        public LandRouteFollowLimits(double wheelbaseMeters, double maximumSteeringAngleRadians,
            double maximumSpeedMetersPerSecond, double maximumAccelerationMetersPerSecondSquared,
            double maximumBrakingMetersPerSecondSquared, double maximumLateralAccelerationMetersPerSecondSquared,
            double minimumLookaheadMeters, double maximumLookaheadMeters, double lookaheadSeconds,
            double arrivalRadiusMeters)
        {
            WheelbaseMeters = wheelbaseMeters;
            MaximumSteeringAngleRadians = maximumSteeringAngleRadians;
            MaximumSpeedMetersPerSecond = maximumSpeedMetersPerSecond;
            MaximumAccelerationMetersPerSecondSquared = maximumAccelerationMetersPerSecondSquared;
            MaximumBrakingMetersPerSecondSquared = maximumBrakingMetersPerSecondSquared;
            MaximumLateralAccelerationMetersPerSecondSquared = maximumLateralAccelerationMetersPerSecondSquared;
            MinimumLookaheadMeters = minimumLookaheadMeters;
            MaximumLookaheadMeters = maximumLookaheadMeters;
            LookaheadSeconds = lookaheadSeconds;
            ArrivalRadiusMeters = arrivalRadiusMeters;
        }

        public bool IsValid()
        {
            return Positive(WheelbaseMeters) && Positive(MaximumSteeringAngleRadians) &&
                   MaximumSteeringAngleRadians < Math.PI / 2 && Positive(MaximumSpeedMetersPerSecond) &&
                   Positive(MaximumAccelerationMetersPerSecondSquared) &&
                   Positive(MaximumBrakingMetersPerSecondSquared) &&
                   Positive(MaximumLateralAccelerationMetersPerSecondSquared) &&
                   Positive(MinimumLookaheadMeters) && MaximumLookaheadMeters >= MinimumLookaheadMeters &&
                   Finite(MaximumLookaheadMeters) && LookaheadSeconds >= 0 && Finite(LookaheadSeconds) &&
                   ArrivalRadiusMeters > 0 && Finite(ArrivalRadiusMeters);
        }

        public LandRouteFollowLimits WithArrivalRadius(double arrivalRadiusMeters)
            => new LandRouteFollowLimits(WheelbaseMeters, MaximumSteeringAngleRadians,
                MaximumSpeedMetersPerSecond, MaximumAccelerationMetersPerSecondSquared,
                MaximumBrakingMetersPerSecondSquared, MaximumLateralAccelerationMetersPerSecondSquared,
                MinimumLookaheadMeters, MaximumLookaheadMeters, LookaheadSeconds, arrivalRadiusMeters);

        public LandRouteFollowLimits WithLookahead(double minimumLookaheadMeters,
            double maximumLookaheadMeters, double lookaheadSeconds)
            => new LandRouteFollowLimits(WheelbaseMeters, MaximumSteeringAngleRadians,
                MaximumSpeedMetersPerSecond, MaximumAccelerationMetersPerSecondSquared,
                MaximumBrakingMetersPerSecondSquared, MaximumLateralAccelerationMetersPerSecondSquared,
                minimumLookaheadMeters, maximumLookaheadMeters, lookaheadSeconds, ArrivalRadiusMeters);

        private static bool Positive(double value) => value > 0 && Finite(value);
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public struct LandRouteFollowCommand
    {
        public readonly LandRouteFollowStatus Status;
        public readonly int SegmentIndex;
        public readonly double Throttle;
        public readonly double Steering;
        public readonly bool Reverse;
        public readonly bool Brake;
        public readonly double DesiredSpeedMetersPerSecond;
        public readonly double LookaheadMeters;
        public readonly double CurvaturePerMeter;
        public readonly double PreviewCurvaturePerMeter;

        public LandRouteFollowCommand(LandRouteFollowStatus status, int segmentIndex,
            double throttle, double steering, bool reverse, bool brake, double desiredSpeedMetersPerSecond,
            double lookaheadMeters, double curvaturePerMeter, double previewCurvaturePerMeter = 0)
        {
            Status = status;
            SegmentIndex = segmentIndex;
            Throttle = Clamp01(throttle);
            Steering = ClampSigned(steering);
            Reverse = reverse;
            Brake = brake;
            DesiredSpeedMetersPerSecond = Finite(desiredSpeedMetersPerSecond)
                ? Math.Max(0, desiredSpeedMetersPerSecond) : 0;
            LookaheadMeters = Finite(lookaheadMeters) ? Math.Max(0, lookaheadMeters) : 0;
            CurvaturePerMeter = Finite(curvaturePerMeter) ? curvaturePerMeter : 0;
            PreviewCurvaturePerMeter = Finite(previewCurvaturePerMeter) ? previewCurvaturePerMeter : 0;
        }

        private static double Clamp01(double value)
        {
            if (!Finite(value) || value < 0) return 0;
            return value > 1 ? 1 : value;
        }

        private static double ClampSigned(double value)
        {
            if (!Finite(value)) return 0;
            return value < -1 ? -1 : value > 1 ? 1 : value;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    /// <summary>
    /// Pure-pursuit path tracking for a ground vehicle. It returns bounded forward or
    /// reverse intent; callers must independently enforce live sensing, authority, and stop gates.
    /// Heading zero points along +Z and positive steering turns toward +X.
    /// </summary>
    public sealed class LandRouteFollower
    {
        private const double SpeedResponseSeconds = 0.6;

        public LandRouteFollowCommand Update(IList<PlanarPoint> route, int progressSegment,
            double x, double z, double headingRadians, double forwardSpeedMetersPerSecond,
            LandRouteFollowLimits limits, bool wasReversing = false, bool allowReverse = true,
            bool wasBraking = false)
        {
            if (route == null || route.Count < 1 || limits == null || !limits.IsValid())
                return Invalid(LandRouteFollowStatus.InvalidRoute, progressSegment);
            if (!Finite(x) || !Finite(z) || !Finite(headingRadians) ||
                !Finite(forwardSpeedMetersPerSecond))
                return Invalid(LandRouteFollowStatus.InvalidState, progressSegment);
            foreach (var point in route)
                if (!Finite(point.X) || !Finite(point.Z))
                    return Invalid(LandRouteFollowStatus.InvalidRoute, progressSegment);

            var last = route.Count - 1;
            var plannedDirections = route.Count > 1 && route[1].Direction != 0;
            if (plannedDirections)
                for (var index = 1; index < route.Count; index++)
                    if (route[index].Direction != -1 && route[index].Direction != 1)
                        return Invalid(LandRouteFollowStatus.InvalidRoute, progressSegment);
            var endDistance = Distance(x, z, route[last].X, route[last].Z);
            if (route.Count == 1)
            {
                if (endDistance > limits.ArrivalRadiusMeters)
                    return Invalid(LandRouteFollowStatus.InvalidRoute, 0);
                var singlePointStopped = Math.Abs(forwardSpeedMetersPerSecond) <= 0.05;
                return new LandRouteFollowCommand(singlePointStopped ? LandRouteFollowStatus.Arrived :
                    LandRouteFollowStatus.Tracking, 0, 0, 0, wasReversing, !singlePointStopped, 0, 0, 0);
            }

            var hasSegment = false;
            for (var index = 0; index < route.Count - 1; index++)
                if (Distance(route[index].X, route[index].Z,
                    route[index + 1].X, route[index + 1].Z) > 0.000001)
                { hasSegment = true; break; }
            if (!hasSegment) return Invalid(LandRouteFollowStatus.InvalidRoute, progressSegment);

            if (endDistance <= limits.ArrivalRadiusMeters && !plannedDirections)
            {
                var stopped = Math.Abs(forwardSpeedMetersPerSecond) <= 0.05;
                return new LandRouteFollowCommand(stopped ? LandRouteFollowStatus.Arrived :
                    LandRouteFollowStatus.Tracking, last - 1, 0, 0, wasReversing, !stopped, 0, 0, 0);
            }

            var segment = Math.Max(0, Math.Min(progressSegment, last - 1));
            var direction = plannedDirections ? route[segment + 1].Direction : (sbyte)0;
            var cuspPoint = FindNextDirectionChange(route, segment, direction, plannedDirections);
            var nearestEnd = cuspPoint > 0 ? cuspPoint - 1 : last - 1;
            var nearest = FindNearestProjection(route, segment, nearestEnd, x, z);
            segment = nearest.Segment;
            if (plannedDirections)
            {
                direction = route[segment + 1].Direction;
                cuspPoint = FindNextDirectionChange(route, segment, direction, true);
            }
            var lookahead = Clamp(limits.MinimumLookaheadMeters +
                Math.Max(0, forwardSpeedMetersPerSecond) * limits.LookaheadSeconds,
                limits.MinimumLookaheadMeters, limits.MaximumLookaheadMeters);
            var distanceToCusp = double.MaxValue;
            var cuspDistance = double.MaxValue;
            var cuspStopRadius = Math.Max(0.5, Math.Min(1.5, limits.ArrivalRadiusMeters));
            if (cuspPoint > 0)
            {
                distanceToCusp = DistanceAlong(route, segment, nearest.Point, cuspPoint);
                lookahead = Math.Min(lookahead, distanceToCusp);
                cuspDistance = Distance(x, z, route[cuspPoint].X, route[cuspPoint].Z);
                if (cuspDistance <= cuspStopRadius)
                {
                    if (Math.Abs(forwardSpeedMetersPerSecond) > 0.05)
                        return new LandRouteFollowCommand(LandRouteFollowStatus.Tracking,
                            segment, 0, 0, wasReversing, true, 0, lookahead, 0);
                    segment = cuspPoint;
                    direction = route[segment + 1].Direction;
                    cuspPoint = FindNextDirectionChange(route, segment, direction, true);
                    var nextEnd = cuspPoint > 0 ? cuspPoint - 1 : last - 1;
                    nearest = FindNearestProjection(route, segment, nextEnd, x, z);
                    segment = nearest.Segment;
                    distanceToCusp = cuspPoint > 0
                        ? DistanceAlong(route, segment, nearest.Point, cuspPoint) : double.MaxValue;
                    cuspDistance = cuspPoint > 0
                        ? Distance(x, z, route[cuspPoint].X, route[cuspPoint].Z) : double.MaxValue;
                    lookahead = Math.Min(lookahead, distanceToCusp);
                }
            }
            var remainingPathToEnd = DistanceAlong(route, segment, nearest.Point, last);
            if (plannedDirections && cuspPoint <= 0 &&
                endDistance <= limits.ArrivalRadiusMeters &&
                remainingPathToEnd <= limits.ArrivalRadiusMeters * 2.0)
            {
                var stopped = Math.Abs(forwardSpeedMetersPerSecond) <= 0.05;
                return new LandRouteFollowCommand(stopped ? LandRouteFollowStatus.Arrived :
                    LandRouteFollowStatus.Tracking, segment, 0, 0, wasReversing, !stopped, 0, 0, 0);
            }
            var target = PointAtDistance(route, segment, nearest.Point, lookahead);
            var deltaX = target.X - x;
            var deltaZ = target.Z - z;
            var bodyForward = deltaX * Math.Sin(headingRadians) + deltaZ * Math.Cos(headingRadians);
            var reverse = plannedDirections ? direction < 0 : allowReverse &&
                (wasReversing ? bodyForward <= 0.25 : bodyForward < -0.25);
            if (reverse != wasReversing && Math.Abs(forwardSpeedMetersPerSecond) > 0.05)
                return new LandRouteFollowCommand(LandRouteFollowStatus.Tracking, segment,
                    0, 0, wasReversing, true, 0, lookahead, 0);
            var travelHeading = headingRadians + (reverse ? Math.PI : 0);
            var localRight = deltaX * Math.Cos(travelHeading) - deltaZ * Math.Sin(travelHeading);
            var localForward = deltaX * Math.Sin(travelHeading) + deltaZ * Math.Cos(travelHeading);
            var chordSquared = localRight * localRight + localForward * localForward;
            if (!Finite(chordSquared) || chordSquared < 0.000001)
                return Invalid(LandRouteFollowStatus.InvalidState, segment);

            var curvature = 2 * localRight / chordSquared;
            var steeringAngle = Math.Atan(limits.WheelbaseMeters * curvature);
            var steering = Clamp((reverse ? -steeringAngle : steeringAngle) /
                limits.MaximumSteeringAngleRadians, -1, 1);
            var distanceToStop = cuspPoint > 0
                ? Math.Max(distanceToCusp, cuspDistance) : endDistance;
            var stopRadius = cuspPoint > 0 ? cuspStopRadius : limits.ArrivalRadiusMeters;
            var remaining = Math.Max(0, distanceToStop - stopRadius);
            var stoppingSpeed = Math.Sqrt(2 * limits.MaximumBrakingMetersPerSecondSquared * remaining);
            var curveSpeed = Math.Abs(curvature) < 0.000001
                ? limits.MaximumSpeedMetersPerSecond
                : Math.Sqrt(limits.MaximumLateralAccelerationMetersPerSecondSquared / Math.Abs(curvature));
            var previewCurvature = 0.0;
            var previewSpeed = PreviewCurveSpeed(route, segment, nearest.Point, cuspPoint, direction,
                plannedDirections, lookahead, forwardSpeedMetersPerSecond, limits,
                out previewCurvature);
            var desiredSpeed = Math.Min(limits.MaximumSpeedMetersPerSecond,
                Math.Min(stoppingSpeed, Math.Min(curveSpeed, previewSpeed)));
            if (cuspPoint <= 0)
                desiredSpeed = Math.Min(desiredSpeed,
                    Math.Max(0.08, endDistance * 0.25));
            var travelSpeed = reverse ? Math.Max(0, -forwardSpeedMetersPerSecond) :
                Math.Max(0, forwardSpeedMetersPerSecond);
            var speedError = desiredSpeed - travelSpeed;
            var brake = LandRouteBrakePolicy.ShouldBrake(speedError, wasBraking);
            var throttle = brake ? 0 : Clamp(speedError /
                (limits.MaximumAccelerationMetersPerSecondSquared * SpeedResponseSeconds), 0, 1);
            return new LandRouteFollowCommand(LandRouteFollowStatus.Tracking, segment,
                throttle, steering, reverse, brake, desiredSpeed, lookahead, curvature,
                previewCurvature);
        }

        private static double PreviewCurveSpeed(IList<PlanarPoint> route, int segment,
            PlanarPoint projection, int cuspPoint, sbyte direction, bool plannedDirections,
            double lookahead, double speed, LandRouteFollowLimits limits,
            out double maximumCurvature)
        {
            maximumCurvature = 0;
            var horizon = lookahead + speed * speed /
                (2 * limits.MaximumBrakingMetersPerSecondSquared);
            var end = cuspPoint > 0 ? cuspPoint : route.Count - 1;
            var travelled = Distance(projection.X, projection.Z,
                route[segment + 1].X, route[segment + 1].Z);
            var best = limits.MaximumSpeedMetersPerSecond;
            for (var middle = Math.Max(1, segment + 1); middle < end; middle++)
            {
                var before = route[middle - 1];
                var corner = route[middle];
                var after = route[middle + 1];
                if (plannedDirections && (route[middle].Direction != direction ||
                    route[middle + 1].Direction != direction)) break;
                if (middle == segment + 1)
                    travelled = Distance(projection.X, projection.Z, corner.X, corner.Z);
                else
                    travelled += Distance(before.X, before.Z, corner.X, corner.Z);
                if (travelled > horizon) break;
                var ax = corner.X - before.X;
                var az = corner.Z - before.Z;
                var bx = after.X - corner.X;
                var bz = after.Z - corner.Z;
                var a = Math.Sqrt(ax * ax + az * az);
                var b = Math.Sqrt(bx * bx + bz * bz);
                var chord = Distance(before.X, before.Z, after.X, after.Z);
                if (a < 0.001 || b < 0.001 || chord < 0.001) continue;
                var curvature = 2 * (ax * bz - az * bx) / (a * b * chord);
                var magnitude = Math.Abs(curvature);
                if (magnitude < 0.000001) continue;
                maximumCurvature = Math.Max(maximumCurvature, magnitude);
                var cornerSpeed = Math.Min(limits.MaximumSpeedMetersPerSecond,
                    Math.Sqrt(limits.MaximumLateralAccelerationMetersPerSecondSquared / magnitude));
                var reachableSpeed = Math.Sqrt(cornerSpeed * cornerSpeed +
                    2 * limits.MaximumBrakingMetersPerSecondSquared * travelled);
                best = Math.Min(best, reachableSpeed);
            }
            return best;
        }

        private static int FindNextDirectionChange(IList<PlanarPoint> route, int segment,
            sbyte direction, bool plannedDirections)
        {
            if (!plannedDirections || direction == 0) return -1;
            for (var point = segment + 1; point < route.Count - 1; point++)
                if (route[point].Direction != route[point + 1].Direction) return point;
            return -1;
        }

        private static double DistanceAlong(IList<PlanarPoint> route, int segment,
            PlanarPoint start, int endPoint)
        {
            var distance = Distance(start.X, start.Z, route[segment + 1].X, route[segment + 1].Z);
            for (var point = segment + 1; point < endPoint; point++)
                distance += Distance(route[point].X, route[point].Z,
                    route[point + 1].X, route[point + 1].Z);
            return distance;
        }

        private static Projection FindNearestProjection(IList<PlanarPoint> route, int first,
            int maximumSegment, double x, double z)
        {
            var best = new Projection(first, route[first], double.MaxValue);
            var end = Math.Max(first, Math.Min(route.Count - 2, maximumSegment));
            for (var index = first; index <= end; index++)
            {
                var a = route[index];
                var b = route[index + 1];
                var dx = b.X - a.X;
                var dz = b.Z - a.Z;
                var lengthSquared = dx * dx + dz * dz;
                if (lengthSquared < 0.000001) continue;
                var t = Clamp(((x - a.X) * dx + (z - a.Z) * dz) / lengthSquared, 0, 1);
                var point = new PlanarPoint(a.X + t * dx, a.Z + t * dz);
                var distance = Distance(x, z, point.X, point.Z);
                if (distance < best.Distance)
                    best = new Projection(index, point, distance);
            }
            return best;
        }

        private static PlanarPoint PointAtDistance(IList<PlanarPoint> route, int segment,
            PlanarPoint start, double distance)
        {
            var current = start;
            for (var index = segment; index < route.Count - 1; index++)
            {
                var end = route[index + 1];
                var dx = end.X - current.X;
                var dz = end.Z - current.Z;
                var length = Math.Sqrt(dx * dx + dz * dz);
                if (length < 0.000001) { current = end; continue; }
                if (distance <= length)
                    return new PlanarPoint(current.X + dx * distance / length,
                        current.Z + dz * distance / length);
                distance -= length;
                current = end;
            }
            return route[route.Count - 1];
        }

        private struct Projection
        {
            public readonly int Segment;
            public readonly PlanarPoint Point;
            public readonly double Distance;
            public Projection(int segment, PlanarPoint point, double distance)
            { Segment = segment; Point = point; Distance = distance; }
        }

        private static LandRouteFollowCommand Invalid(LandRouteFollowStatus status, int segment)
            => new LandRouteFollowCommand(status, segment, 0, 0, false, true, 0, 0, 0);

        private static double Distance(double ax, double az, double bx, double bz)
        {
            var dx = ax - bx;
            var dz = az - bz;
            return Math.Sqrt(dx * dx + dz * dz);
        }

        private static double Clamp(double value, double minimum, double maximum)
            => Math.Max(minimum, Math.Min(maximum, value));

        private static double Clamp(double value, double maximumMagnitude)
            => Clamp(value, -maximumMagnitude, maximumMagnitude);

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
