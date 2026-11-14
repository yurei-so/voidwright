using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum LandObservationMotionStatus
    {
        Unknown,
        Drifting,
        StableAtSamples
    }

    public sealed class LandObservationGridSample
    {
        public long GridId;
        public double[] Position;
        public double[] Right;
        public double[] Up;
        public double[] Forward;
        public double[] LinearVelocity;
    }

    public sealed class LandObservationMotionSample
    {
        public string RunId;
        public long AgentCoreId;
        public long Tick;
        public bool GridCoverageComplete;
        public readonly List<LandObservationGridSample> Grids = new List<LandObservationGridSample>();
    }

    public sealed class LandObservationMotionResult
    {
        public LandObservationMotionStatus Status;
        public string Reason;
        public double MaximumReportedSpeedMetersPerSecond = double.NaN;
        public double MaximumPositionSpeedMetersPerSecond = double.NaN;
        public double MaximumOrientationSpeedRadiansPerSecond = double.NaN;
        public double MaximumPositionDeltaMeters = double.NaN;
    }

    /// <summary>
    /// Classifies two exact, read-only Agent Core observations. StableAtSamples
    /// describes only the captured instants; it is not a continuous stop proof
    /// and grants no movement authority.
    /// </summary>
    public static class LandObservationMotionPolicy
    {
        public const double StableSpeedMetersPerSecond = 0.01;
        public const double StableAngularSpeedRadiansPerSecond = 0.02;
        public const long MaximumSampleGapTicks = 120;

        public static LandObservationMotionResult Compare(
            LandObservationMotionSample previous, LandObservationMotionSample current)
        {
            var result = new LandObservationMotionResult
            {
                Status = LandObservationMotionStatus.Unknown,
                Reason = "sample_missing_or_identity_mismatch"
            };
            if (previous == null || current == null || previous.Grids == null || current.Grids == null ||
                string.IsNullOrEmpty(previous.RunId) || previous.RunId != current.RunId ||
                previous.AgentCoreId <= 0 || previous.AgentCoreId != current.AgentCoreId ||
                current.Tick <= previous.Tick ||
                !previous.GridCoverageComplete || !current.GridCoverageComplete ||
                previous.Grids.Count == 0 || previous.Grids.Count != current.Grids.Count)
            {
                result.Reason = "sample_missing_stale_identity_or_incomplete_grid_coverage";
                return result;
            }

            var dt = (current.Tick - previous.Tick) / 60.0;
            var maxReportedSpeed = 0.0;
            var maxPositionSpeed = 0.0;
            var maxOrientationSpeed = 0.0;
            var maxPositionDelta = 0.0;
            for (var index = 0; index < current.Grids.Count; index++)
            {
                var before = previous.Grids[index];
                var now = current.Grids[index];
                if (before == null || now == null || before.GridId <= 0 || before.GridId != now.GridId ||
                    !Vector(before.Position) || !Vector(now.Position) ||
                    !Vector(before.Right) || !Vector(before.Up) || !Vector(before.Forward) ||
                    !Vector(now.Right) || !Vector(now.Up) || !Vector(now.Forward) ||
                    !Vector(before.LinearVelocity) || !Vector(now.LinearVelocity))
                {
                    result.Reason = "grid_identity_or_transform_incomplete";
                    return result;
                }

                var reportedSpeed = Magnitude(now.LinearVelocity);
                var positionDelta = Distance(before.Position, now.Position);
                var positionSpeed = positionDelta / dt;
                var orientationDelta = Math.Max(Rotation(before.Right, now.Right),
                    Math.Max(Rotation(before.Up, now.Up), Rotation(before.Forward, now.Forward)));
                var orientationSpeed = orientationDelta / dt;
                if (!Finite(reportedSpeed) || !Finite(positionSpeed) || !Finite(orientationSpeed))
                {
                    result.Reason = "non_finite_motion_measurement";
                    return result;
                }
                maxReportedSpeed = Math.Max(maxReportedSpeed, reportedSpeed);
                maxPositionSpeed = Math.Max(maxPositionSpeed, positionSpeed);
                maxOrientationSpeed = Math.Max(maxOrientationSpeed, orientationSpeed);
                maxPositionDelta = Math.Max(maxPositionDelta, positionDelta);
            }

            result.MaximumReportedSpeedMetersPerSecond = maxReportedSpeed;
            result.MaximumPositionSpeedMetersPerSecond = maxPositionSpeed;
            result.MaximumOrientationSpeedRadiansPerSecond = maxOrientationSpeed;
            result.MaximumPositionDeltaMeters = maxPositionDelta;
            if (current.Tick - previous.Tick > MaximumSampleGapTicks &&
                maxReportedSpeed <= StableSpeedMetersPerSecond)
            {
                result.Reason = "sample_gap_too_large_for_pose_comparison";
                return result;
            }
            result.Status = maxReportedSpeed > StableSpeedMetersPerSecond ||
                maxPositionSpeed > StableSpeedMetersPerSecond ||
                maxOrientationSpeed > StableAngularSpeedRadiansPerSecond
                ? LandObservationMotionStatus.Drifting : LandObservationMotionStatus.StableAtSamples;
            result.Reason = result.Status == LandObservationMotionStatus.Drifting
                ? "motion_exceeds_read_only_sample_threshold"
                : "within_threshold_at_two_samples_only";
            return result;
        }

        private static bool Vector(double[] value)
            => value != null && value.Length == 3 && Finite(value[0]) && Finite(value[1]) && Finite(value[2]);

        private static double Magnitude(double[] value)
            => Math.Sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);

        private static double Distance(double[] left, double[] right)
        {
            var x = left[0] - right[0]; var y = left[1] - right[1]; var z = left[2] - right[2];
            return Math.Sqrt(x * x + y * y + z * z);
        }

        private static double Rotation(double[] left, double[] right)
        {
            var leftLength = Magnitude(left); var rightLength = Magnitude(right);
            if (leftLength <= 0 || rightLength <= 0) return double.NaN;
            var dot = (left[0] * right[0] + left[1] * right[1] + left[2] * right[2]) /
                (leftLength * rightLength);
            return Math.Acos(Math.Max(-1.0, Math.Min(1.0, dot)));
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
