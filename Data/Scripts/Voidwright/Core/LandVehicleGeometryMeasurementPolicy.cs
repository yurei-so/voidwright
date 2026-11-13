using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public sealed class LandVehicleGeometryMeasurements
    {
        public bool WheelLayoutComplete;
        public string WheelLayoutReason = "wheel_layout_unavailable";
        public double WheelbaseMeters = double.NaN;
        public double FrontTrackWidthMeters = double.NaN;
        public double RearTrackWidthMeters = double.NaN;
        public double BicycleModelTurningRadiusAtMaxSteerMeters = double.NaN;
        public string TurningGeometryReason = "steering_configuration_unavailable";
        public TripwireVector3 FrontAxleCenterInReferenceFrame;
        public TripwireVector3 RearAxleCenterInReferenceFrame;
        public int WheelCount;
        public int SteeringWheelCount;
        public readonly List<long> FrontWheelSuspensionIds = new List<long>();
        public readonly List<long> RearWheelSuspensionIds = new List<long>();
        public readonly List<long> SteeringSuspensionIds = new List<long>();
    }

    /// <summary>Measures a simple two-axle wheel layout from verified live tire centers.</summary>
    public static class LandVehicleGeometryMeasurementPolicy
    {
        public const double MaximumAxleLongitudinalSpreadMeters = 0.45;
        public const double MinimumWheelbaseMeters = 0.25;
        public const double MinimumTrackWidthMeters = 0.25;

        public static LandVehicleGeometryMeasurements MeasureWheelLayout(
            IList<WheelFootprintEvidence> wheels, bool inventoryComplete)
        {
            var result = new LandVehicleGeometryMeasurements
            {
                WheelCount = wheels == null ? 0 : wheels.Count
            };
            if (wheels == null || wheels.Count != 4 || !inventoryComplete)
            {
                result.WheelLayoutReason = "requires_complete_exact_four-wheel_inventory";
                return result;
            }

            var front = new List<WheelFootprintEvidence>();
            var rear = new List<WheelFootprintEvidence>();
            var highestForward = double.NegativeInfinity;
            var lowestForward = double.PositiveInfinity;
            foreach (var wheel in wheels)
            {
                if (wheel == null || wheel.SuspensionBlockId <= 0 || wheel.WheelGridId <= 0 ||
                    !wheel.CenterVerified || !wheel.CenterInReferenceFrame.IsFinite ||
                    !wheel.AxisVerified || !wheel.WheelAxisInReferenceFrame.IsFinite)
                {
                    result.WheelLayoutReason = "wheel_center_or_mechanical_transform_unverified";
                    return result;
                }
                highestForward = Math.Max(highestForward, wheel.CenterInReferenceFrame.Z);
                lowestForward = Math.Min(lowestForward, wheel.CenterInReferenceFrame.Z);
                if (!wheel.SteeringEnabledObserved)
                {
                    result.WheelLayoutReason = "steering_configuration_unavailable";
                    return result;
                }
                if (wheel.SteeringEnabled)
                {
                    result.SteeringWheelCount++;
                    result.SteeringSuspensionIds.Add(wheel.SuspensionBlockId);
                }
            }

            if (!Finite(highestForward) || !Finite(lowestForward) ||
                highestForward - lowestForward < MinimumWheelbaseMeters)
            {
                result.WheelLayoutReason = "front_and_rear_axles_not_separated";
                return result;
            }
            var split = (highestForward + lowestForward) * 0.5;
            foreach (var wheel in wheels)
            {
                if (wheel.CenterInReferenceFrame.Z >= split) front.Add(wheel);
                else rear.Add(wheel);
            }
            if (front.Count != 2 || rear.Count != 2)
            {
                result.WheelLayoutReason = "wheel_centers_do_not_form_two_pairs";
                return result;
            }
            var frontTrack = TrackWidth(front);
            var rearTrack = TrackWidth(rear);
            var frontCenter = MeanForward(front);
            var rearCenter = MeanForward(rear);
            if (!Finite(frontTrack) || !Finite(rearTrack) ||
                frontTrack < MinimumTrackWidthMeters || rearTrack < MinimumTrackWidthMeters ||
                !Finite(frontCenter) || !Finite(rearCenter) || frontCenter - rearCenter < MinimumWheelbaseMeters)
            {
                result.WheelLayoutReason = "axle_spacing_or_track_width_invalid";
                return result;
            }

            result.FrontTrackWidthMeters = frontTrack;
            result.RearTrackWidthMeters = rearTrack;
            result.WheelbaseMeters = frontCenter - rearCenter;
            result.FrontAxleCenterInReferenceFrame = MeanPosition(front);
            result.RearAxleCenterInReferenceFrame = MeanPosition(rear);
            result.WheelLayoutComplete = true;
            result.WheelLayoutReason = "measured_from_verified_tire_collision_centers_in_vehicle_frame";
            foreach (var wheel in front) result.FrontWheelSuspensionIds.Add(wheel.SuspensionBlockId);
            foreach (var wheel in rear) result.RearWheelSuspensionIds.Add(wheel.SuspensionBlockId);
            var frontSteerCount = front.FindAll(wheel => wheel.SteeringEnabled).Count;
            var rearSteerCount = rear.FindAll(wheel => wheel.SteeringEnabled).Count;
            if (frontSteerCount == 2 && rearSteerCount == 0)
            {
                var steeringLimit = Math.Min(front[0].MaximumSteeringRadians, front[1].MaximumSteeringRadians);
                if (Finite(steeringLimit) && steeringLimit > 0 && steeringLimit < Math.PI / 2.0)
                {
                    result.BicycleModelTurningRadiusAtMaxSteerMeters =
                        result.WheelbaseMeters / Math.Tan(steeringLimit);
                    result.TurningGeometryReason = "two_front_wheels_steer_rear_pair_fixed; simplified_bicycle_estimate_not_Ackermann_or_collision_bound";
                }
                else result.TurningGeometryReason = "front_axle_steering_limit_is_zero_or_invalid";
            }
            else result.TurningGeometryReason = "steering_layout_is_not_two_front_wheels_and_fixed_rear_pair";
            return result;
        }

        private static double TrackWidth(IList<WheelFootprintEvidence> axle)
        {
            if (axle == null || axle.Count != 2) return double.NaN;
            var forwardSpread = Math.Abs(axle[0].CenterInReferenceFrame.Z - axle[1].CenterInReferenceFrame.Z);
            if (!Finite(forwardSpread) || forwardSpread > MaximumAxleLongitudinalSpreadMeters)
                return double.NaN;
            return Math.Abs(axle[0].CenterInReferenceFrame.X - axle[1].CenterInReferenceFrame.X);
        }

        private static double MeanForward(IList<WheelFootprintEvidence> axle)
            => axle == null || axle.Count != 2 ? double.NaN :
                (axle[0].CenterInReferenceFrame.Z + axle[1].CenterInReferenceFrame.Z) * 0.5;

        private static TripwireVector3 MeanPosition(IList<WheelFootprintEvidence> axle)
            => new TripwireVector3(
                (axle[0].CenterInReferenceFrame.X + axle[1].CenterInReferenceFrame.X) * 0.5,
                (axle[0].CenterInReferenceFrame.Y + axle[1].CenterInReferenceFrame.Y) * 0.5,
                (axle[0].CenterInReferenceFrame.Z + axle[1].CenterInReferenceFrame.Z) * 0.5);

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
