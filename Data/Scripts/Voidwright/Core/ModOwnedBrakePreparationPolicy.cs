using System;

namespace Voidwright.Core
{
    /// <summary>Admission and abort rules for the exact W navigation brake-release handshake.</summary>
    public static class ModOwnedBrakePreparationPolicy
    {
        public const int RequiredStationarySamples = 12;
        // Each independent wheel grid has already supplied 12 stable transform
        // samples before the combined gate starts counting. Require six more
        // simultaneous fresh samples across the full exact assembly.
        public const int RequiredConcurrentStationarySamples = 6;
        public const double MaximumStationarySpeedMetersPerSecond = 0.01;
        public const double MaximumReportedSpeedWithPoseMetersPerSecond = 0.08;
        public const double MaximumWheelGridReportedSpeedWithPoseMetersPerSecond = 0.15;
        public const double MaximumReportedAngularSpeedWithPoseRadiansPerSecond = 0.08;
        public const double MaximumPositionDriftMeters = 0.02;
        public const double MaximumOrientationDriftRadians = 0.02;
        public const long MaximumPoseSampleGapTicks = 120;
        public const double MaximumStationaryAngularSpeedRadiansPerSecond = 0.02;

        public static bool IsStationaryPoseSample(
            double previousX, double previousY, double previousZ,
            double currentX, double currentY, double currentZ,
            double baselineX, double baselineY, double baselineZ,
            long previousTick, long currentTick,
            double reportedSpeed, double reportedAngularSpeed,
            out double positionSpeed, out double positionDrift)
        {
            positionSpeed = double.NaN;
            positionDrift = double.NaN;
            if (!Finite(previousX) || !Finite(previousY) || !Finite(previousZ) ||
                !Finite(currentX) || !Finite(currentY) || !Finite(currentZ) ||
                !Finite(baselineX) || !Finite(baselineY) || !Finite(baselineZ) ||
                currentTick <= previousTick || currentTick - previousTick > MaximumPoseSampleGapTicks ||
                !Finite(reportedSpeed) || reportedSpeed < 0 ||
                reportedSpeed > MaximumReportedSpeedWithPoseMetersPerSecond ||
                !Finite(reportedAngularSpeed) || reportedAngularSpeed < 0 ||
                reportedAngularSpeed > MaximumStationaryAngularSpeedRadiansPerSecond)
                return false;

            var dx = currentX - previousX;
            var dy = currentY - previousY;
            var dz = currentZ - previousZ;
            var dt = (currentTick - previousTick) / 60.0;
            positionSpeed = Math.Sqrt(dx * dx + dy * dy + dz * dz) / dt;
            dx = currentX - baselineX;
            dy = currentY - baselineY;
            dz = currentZ - baselineZ;
            positionDrift = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            return Finite(positionSpeed) && positionSpeed <= MaximumStationarySpeedMetersPerSecond &&
                Finite(positionDrift) && positionDrift <= MaximumPositionDriftMeters;
        }

        public static bool IsStationaryTransformSample(
            double[] previousPosition, double[] currentPosition, double[] baselinePosition,
            double[] previousRight, double[] previousUp, double[] previousForward,
            double[] currentRight, double[] currentUp, double[] currentForward,
            double[] baselineRight, double[] baselineUp, double[] baselineForward,
            long previousTick, long currentTick, double reportedSpeed, double maximumReportedSpeed,
            double reportedAngularSpeed,
            out double positionSpeed, out double positionDrift,
            out double angularSpeed, out double orientationDrift)
        {
            positionSpeed = positionDrift = angularSpeed = orientationDrift = double.NaN;
            if (!Vector3(previousPosition) || !Vector3(currentPosition) || !Vector3(baselinePosition) ||
                !Vector3(previousRight) || !Vector3(previousUp) || !Vector3(previousForward) ||
                !Vector3(currentRight) || !Vector3(currentUp) || !Vector3(currentForward) ||
                !Vector3(baselineRight) || !Vector3(baselineUp) || !Vector3(baselineForward) ||
                currentTick <= previousTick || currentTick - previousTick > MaximumPoseSampleGapTicks ||
                !Finite(reportedSpeed) || reportedSpeed < 0 ||
                !Finite(maximumReportedSpeed) || maximumReportedSpeed <= 0 ||
                reportedSpeed > maximumReportedSpeed ||
                !Finite(reportedAngularSpeed) || reportedAngularSpeed < 0 ||
                reportedAngularSpeed > MaximumReportedAngularSpeedWithPoseRadiansPerSecond)
                return false;

            var dt = (currentTick - previousTick) / 60.0;
            positionSpeed = Distance(previousPosition, currentPosition) / dt;
            positionDrift = Distance(baselinePosition, currentPosition);
            angularSpeed = RotationAngle(previousRight, previousUp, previousForward,
                currentRight, currentUp, currentForward) / dt;
            orientationDrift = RotationAngle(baselineRight, baselineUp, baselineForward,
                currentRight, currentUp, currentForward);
            return Finite(positionSpeed) && positionSpeed <= MaximumStationarySpeedMetersPerSecond &&
                Finite(positionDrift) && positionDrift <= MaximumPositionDriftMeters &&
                Finite(angularSpeed) && angularSpeed <= MaximumStationaryAngularSpeedRadiansPerSecond &&
                Finite(orientationDrift) && orientationDrift <= MaximumOrientationDriftRadians;
        }

        public static bool CanRelease(string instance, string expectedInstance, string action,
            bool exactRun, bool exactAssembly, bool freshHeartbeat, bool sensorClear,
            bool stationary, double linearSpeed, double angularSpeed, int stationarySamples,
            bool actuatorsNeutral, bool writerAuditPassed, bool groundSupportVerified,
            bool gravityVerified, bool brakeReadbackAvailable, bool boundedSpeed,
            bool propulsionOutputNeutral)
        {
            return string.Equals(instance, expectedInstance, StringComparison.Ordinal) &&
                string.Equals(action, "drive-to-coordinate-depth", StringComparison.Ordinal) &&
                exactRun && exactAssembly && freshHeartbeat && sensorClear && stationary &&
                Finite(linearSpeed) && linearSpeed >= 0 &&
                linearSpeed <= MaximumReportedSpeedWithPoseMetersPerSecond &&
                Finite(angularSpeed) && angularSpeed >= 0 &&
                angularSpeed <= MaximumReportedAngularSpeedWithPoseRadiansPerSecond &&
                stationarySamples >= RequiredConcurrentStationarySamples && actuatorsNeutral &&
                writerAuditPassed && groundSupportVerified && gravityVerified && brakeReadbackAvailable &&
                boundedSpeed && propulsionOutputNeutral;
        }

        public static bool MustReapply(bool releaseActive, bool exactRun, bool exactAssembly,
            bool freshHeartbeat, bool sensorClear, bool stationary, double linearSpeed,
            double angularSpeed, bool actuatorsNeutral, bool writerAuditPassed,
            bool groundSupportVerified, bool gravityVerified, bool brakesReadBackClear,
            bool hostApprovalLost)
        {
            if (!releaseActive) return false;
            if (!exactRun || !exactAssembly || !freshHeartbeat || !sensorClear || !stationary ||
                !Finite(linearSpeed) || linearSpeed < 0 ||
                linearSpeed > MaximumReportedSpeedWithPoseMetersPerSecond ||
                !Finite(angularSpeed) || angularSpeed < 0 ||
                angularSpeed > MaximumReportedAngularSpeedWithPoseRadiansPerSecond ||
                !actuatorsNeutral || !writerAuditPassed || !groundSupportVerified ||
                !gravityVerified || !brakesReadBackClear)
                return true;
            return hostApprovalLost;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

        private static bool Vector3(double[] value)
        {
            return value != null && value.Length == 3 && Finite(value[0]) && Finite(value[1]) && Finite(value[2]);
        }

        private static double Distance(double[] left, double[] right)
        {
            var x = left[0] - right[0];
            var y = left[1] - right[1];
            var z = left[2] - right[2];
            return Math.Sqrt(x * x + y * y + z * z);
        }

        private static double RotationAngle(double[] fromRight, double[] fromUp, double[] fromForward,
            double[] toRight, double[] toUp, double[] toForward)
        {
            var trace = Dot(fromRight, toRight) + Dot(fromUp, toUp) + Dot(fromForward, toForward);
            var cosine = (trace - 1.0) / 2.0;
            cosine = Math.Max(-1.0, Math.Min(1.0, cosine));
            return Math.Acos(cosine);
        }

        private static double Dot(double[] left, double[] right)
        {
            return left[0] * right[0] + left[1] * right[1] + left[2] * right[2];
        }
    }
}
