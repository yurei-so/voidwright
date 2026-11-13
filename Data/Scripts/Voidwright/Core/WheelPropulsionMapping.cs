using System;

namespace Voidwright.Core
{
    /// <summary>Resolves wheel propulsion sign from the controller/grid frame and wheel inversion.</summary>
    public static class WheelPropulsionMapping
    {
        private const double MaximumValidatedLandAdapterDuty = 0.02;
        private const double ForwardLandAdapterDutyFraction = 0.60;

        /// <summary>
        /// Scales normalized LAND controller demand into a proportional wheel
        /// override. Forward acceleration uses a conservative fraction of the
        /// validated cap; braking retains the full bounded reverse authority.
        /// </summary>
        public static double ScaleLandAdapterDemand(double controllerDemand, bool accelerating)
        {
            if (double.IsNaN(controllerDemand) || double.IsInfinity(controllerDemand)) return 0.0;
            var normalized = Math.Max(-1.0, Math.Min(1.0, controllerDemand));
            var fraction = accelerating ? ForwardLandAdapterDutyFraction : 1.0;
            return normalized * MaximumValidatedLandAdapterDuty * fraction;
        }

        /// <summary>
        /// Resolves the direct override sign that reproduces native wheel
        /// propulsion for a controller-frame input. Native input first applies
        /// InvertPropulsion, then RevolveInvert in MyMotorSuspension.Accelerate;
        /// a nonzero direct override bypasses RevolveInvert, so both operations
        /// must be folded into the per-wheel override sign here.
        /// </summary>
        public static double ResolveDirectOverride(double controllerInput,
            bool revolveInvert, bool invertPropulsion)
        {
            if (double.IsNaN(controllerInput) || double.IsInfinity(controllerInput)) return 0;
            if (Math.Abs(controllerInput) < 0.000001) return 0;

            var nativeInputForward = controllerInput > 0;
            var nativeAccelerateForward = nativeInputForward != invertPropulsion;
            var nativeWheelUp = revolveInvert == nativeAccelerateForward;
            var overrideAccelerateForward = nativeWheelUp;
            var overridePositive = overrideAccelerateForward != invertPropulsion;
            return Math.Abs(controllerInput) * (overridePositive ? 1.0 : -1.0);
        }

        public static double ResolveAdapterOverride(double controllerInput, bool propulsionEnabled,
            bool revolveInvert, bool invertPropulsion)
        {
            if (!propulsionEnabled || double.IsNaN(controllerInput) || double.IsInfinity(controllerInput))
                return 0.0;
            var magnitude = Math.Min(Math.Abs(controllerInput), MaximumValidatedLandAdapterDuty);
            var boundedInput = controllerInput < 0 ? -magnitude : magnitude;
            return ResolveDirectOverride(boundedInput, revolveInvert, invertPropulsion);
        }

        public static double ResolvePolarity(double controllerToGridForwardAlignment,
            bool invertPropulsion)
        {
            if (double.IsNaN(controllerToGridForwardAlignment) ||
                double.IsInfinity(controllerToGridForwardAlignment) ||
                Math.Abs(controllerToGridForwardAlignment) < 0.5)
                return 0;

            var frameSign = controllerToGridForwardAlignment < 0 ? -1.0 : 1.0;
            return invertPropulsion ? -frameSign : frameSign;
        }
    }

    /// <summary>Maps a requested visual steering direction through the game suspension's direct-override inversion.</summary>
    public static class WheelSteeringMapping
    {
        /// <summary>
        /// MyMotorSuspension.Steer flips nonzero SteeringOverride when InvertSteer is false.
        /// Fold that installed-engine behavior into the direct override so positive always
        /// means the requested positive wheel angle.
        /// </summary>
        public static double ResolveDirectOverride(double requestedSteering, bool invertSteer)
        {
            if (double.IsNaN(requestedSteering) || double.IsInfinity(requestedSteering)) return 0;
            return invertSteer ? requestedSteering : -requestedSteering;
        }
    }
}
