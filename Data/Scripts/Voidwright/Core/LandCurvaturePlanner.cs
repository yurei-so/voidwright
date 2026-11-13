using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum LandCurvaturePlanStatus
    {
        Tracking,
        NeedsReposition,
        InvalidGeometry
    }

    public sealed class LandCurvaturePlan
    {
        public LandCurvaturePlanStatus Status;
        public string Reason;
        public double CurvaturePerMeter;
        public double TurningRadiusMeters;
        public double WheelbaseMeters;
        public double MaximumSteeringRadians;
        public double SteeringResponseScale;
        public double SteeringAngleRadians;
        public double NormalizedSteeringCommand;
        public readonly List<LandCurvaturePoint> Path = new List<LandCurvaturePoint>();
    }

    public struct LandCurvaturePoint
    {
        public readonly double RightMeters;
        public readonly double ForwardMeters;
        public readonly double HeadingRadians;

        public LandCurvaturePoint(double rightMeters, double forwardMeters, double headingRadians)
        {
            RightMeters = rightMeters;
            ForwardMeters = forwardMeters;
            HeadingRadians = headingRadians;
        }
    }

    /// <summary>
    /// Forward-only local pure-pursuit planner for conventional, front-steered
    /// LAND vehicles. Its output is one constant-curvature arc; collision and
    /// support evidence must still validate that exact arc before actuation.
    /// </summary>
    public static class LandCurvaturePlanner
    {
        public const double MinimumWheelbaseMeters = 0.25;
        public const double MaximumPathMeters = 10.0;

        public static LandCurvaturePlan PlanFromHeading(double targetHeadingRadians,
            double wheelbaseMeters, double maximumSteeringRadians,
            double steeringResponseScale, double lookaheadMeters, double pathLengthMeters)
        {
            if (!Finite(targetHeadingRadians) || !Finite(wheelbaseMeters) ||
                !Finite(maximumSteeringRadians) || !Finite(steeringResponseScale) || !Finite(lookaheadMeters) ||
                !Finite(pathLengthMeters) || wheelbaseMeters < MinimumWheelbaseMeters ||
                maximumSteeringRadians <= 0 || maximumSteeringRadians >= Math.PI / 2.0 ||
                steeringResponseScale <= 0 || steeringResponseScale > 1 ||
                lookaheadMeters <= 0 || pathLengthMeters <= 0 || pathLengthMeters > MaximumPathMeters)
                return Invalid("steering_geometry_or_horizon_is_invalid");

            var heading = Normalize(targetHeadingRadians);
            if (Math.Cos(heading) <= 0.000001)
                return new LandCurvaturePlan
                {
                    Status = LandCurvaturePlanStatus.NeedsReposition,
                    Reason = "target_is_not_in_the_forward_reachable_half_plane"
                };

            // Pure pursuit to a point on the selected local heading ray. The
            // point is reachable only through a finite-radius arc. Clamping is
            // by measured wheelbase and steering travel, never by a fake pivot.
            var targetRight = Math.Sin(heading) * lookaheadMeters;
            var targetForward = Math.Cos(heading) * lookaheadMeters;
            var targetDistanceSquared = targetRight * targetRight + targetForward * targetForward;
            if (!Finite(targetDistanceSquared) || targetDistanceSquared <= 1e-9)
                return Invalid("pure_pursuit_lookahead_is_degenerate");

            var idealMaximumCurvature = Math.Tan(maximumSteeringRadians) / wheelbaseMeters;
            var maximumCurvature = idealMaximumCurvature * steeringResponseScale;
            var curvature = 2.0 * targetRight / targetDistanceSquared;
            curvature = Math.Max(-maximumCurvature, Math.Min(maximumCurvature, curvature));
            var steeringAngle = Math.Atan(curvature * wheelbaseMeters / steeringResponseScale);
            // The W LAND adapter's established polarity maps negative command
            // to positive rightward chassis curvature.
            var normalizedCommand = -steeringAngle / maximumSteeringRadians;
            var result = new LandCurvaturePlan
            {
                Status = LandCurvaturePlanStatus.Tracking,
                Reason = "forward_pure_pursuit_arc_with_measured_curvature_limit",
                CurvaturePerMeter = curvature,
                TurningRadiusMeters = Math.Abs(curvature) < 1e-9
                    ? double.PositiveInfinity : 1.0 / Math.Abs(curvature),
                WheelbaseMeters = wheelbaseMeters,
                MaximumSteeringRadians = maximumSteeringRadians,
                SteeringResponseScale = steeringResponseScale,
                SteeringAngleRadians = steeringAngle,
                NormalizedSteeringCommand = Math.Max(-1.0, Math.Min(1.0, normalizedCommand))
            };
            BuildPath(result, pathLengthMeters);
            return result;
        }

        private static void BuildPath(LandCurvaturePlan plan, double length)
        {
            var segments = Math.Max(1, (int)Math.Ceiling(length / 0.1));
            var step = length / segments;
            plan.Path.Add(new LandCurvaturePoint(0, 0, 0));
            for (var index = 1; index <= segments; index++)
            {
                var distance = index * step;
                double right;
                double forward;
                if (Math.Abs(plan.CurvaturePerMeter) < 1e-9)
                {
                    right = 0;
                    forward = distance;
                }
                else
                {
                    var heading = plan.CurvaturePerMeter * distance;
                    right = (1.0 - Math.Cos(heading)) / plan.CurvaturePerMeter;
                    forward = Math.Sin(heading) / plan.CurvaturePerMeter;
                }
                plan.Path.Add(new LandCurvaturePoint(right, forward,
                    plan.CurvaturePerMeter * distance));
            }
        }

        private static LandCurvaturePlan Invalid(string reason)
            => new LandCurvaturePlan { Status = LandCurvaturePlanStatus.InvalidGeometry, Reason = reason };

        private static double Normalize(double angle)
        {
            while (angle > Math.PI) angle -= Math.PI * 2.0;
            while (angle < -Math.PI) angle += Math.PI * 2.0;
            return angle;
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
