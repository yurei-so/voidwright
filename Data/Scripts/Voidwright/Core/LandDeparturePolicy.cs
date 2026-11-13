using System;

namespace Voidwright.Core
{
    public struct LandDepartureDecision
    {
        public bool Valid;
        public bool Turning;
        public int TurnSign;
        public double RequestedHeadingRadians;
    }

    /// <summary>
    /// Selects a forward, observable turning arc when a zone lies outside the
    /// camera fan. The live swept-path and terrain gates still decide whether
    /// the arc is drivable. A chosen turn side remains fixed across the rear
    /// bearing wrap until the destination enters the observable front fan.
    /// </summary>
    public static class LandDeparturePolicy
    {
        public static LandDepartureDecision Resolve(double targetBearingRadians,
            int committedTurnSign, double fanHalfAngleRadians)
        {
            if (!Finite(targetBearingRadians) || !Finite(fanHalfAngleRadians) ||
                Math.Abs(targetBearingRadians) > Math.PI + 1e-6 ||
                fanHalfAngleRadians < Math.PI / 4 || fanHalfAngleRadians > Math.PI / 2 ||
                (committedTurnSign != -1 && committedTurnSign != 0 && committedTurnSign != 1))
                return new LandDepartureDecision();

            var releaseAngle = fanHalfAngleRadians - Math.PI / 9.0;
            if (Math.Abs(targetBearingRadians) <= releaseAngle)
                return new LandDepartureDecision { Valid = true,
                    RequestedHeadingRadians = targetBearingRadians };

            var sign = committedTurnSign != 0 ? committedTurnSign :
                targetBearingRadians >= 0 ? 1 : -1;
            return new LandDepartureDecision
            {
                Valid = true,
                Turning = true,
                TurnSign = sign,
                RequestedHeadingRadians = sign * (fanHalfAngleRadians - Math.PI / 9.0)
            };
        }

        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
