using System;
using System.Collections.Generic;

namespace Voidwright.Core
{
    public enum VehicleAssemblyRole
    {
        MainBody,
        MechanicalSubgrid,
        WheelAssembly,
        ArticulatedAttachment,
        ConnectorDockedExternal,
        Trailer,
        Environment,
        Unknown
    }

    public enum VehicleMembershipStatus
    {
        Included,
        Excluded,
        Constrained,
        Unknown
    }

    public sealed class VehicleAssemblyMember
    {
        public long GridEntityId;
        public VehicleAssemblyRole Role;
        public bool RelationshipVerified;
        public bool MotionParticipationVerified;
        public bool GeometryComplete;
    }

    public sealed class WheelFootprintEvidence
    {
        public long SuspensionBlockId;
        public long WheelGridId;
        public TripwireVector3 CenterInReferenceFrame;
        public TripwireVector3 WheelAxisInReferenceFrame;
        public double TireWidthMeters = double.NaN;
        public double TireRadiusMeters = double.NaN;
        public double MaximumSteeringRadians = double.NaN;
        public double SuspensionTravelMeters = double.NaN;
        public double CurrentSteeringAngleRadians = double.NaN;
        public double ConfiguredRideHeightMeters = double.NaN;
        public long DynamicStateCapturedTick;
        public bool DynamicSteeringObserved;
        public bool SteeringEnabledObserved;
        public bool SteeringEnabled;
        public bool ConfiguredRideHeightObserved;
        public double WheelbaseMeters = double.NaN;
        public double TrackWidthMeters = double.NaN;
        public bool CenterVerified;
        public bool AxisVerified;
        public bool TireDimensionsVerified;
        public bool SteeringBoundsVerified;
        public bool SuspensionBoundsVerified;
        public string DimensionSource;

        public bool IsCollisionBounded
            => SuspensionBlockId > 0 && WheelGridId > 0 && CenterVerified && CenterInReferenceFrame.IsFinite &&
               AxisVerified && WheelAxisInReferenceFrame.IsFinite && TireDimensionsVerified &&
               Positive(TireWidthMeters) && Positive(TireRadiusMeters) && SteeringBoundsVerified &&
               NonNegative(MaximumSteeringRadians) && SuspensionBoundsVerified &&
               NonNegative(SuspensionTravelMeters) && !string.IsNullOrWhiteSpace(DimensionSource);

        // Conservative lateral half-span for any steering angle in [-max,+max].
        public double SteeringSweepLateralHalfSpanMeters
        {
            get
            {
                if (!IsCollisionBounded || MaximumSteeringRadians > Math.PI / 2.0) return double.NaN;
                return Math.Abs(Math.Cos(MaximumSteeringRadians)) * TireWidthMeters * 0.5 +
                       Math.Abs(Math.Sin(MaximumSteeringRadians)) * TireRadiusMeters;
            }
        }

        public double ConservativeCollisionRadiusMeters
        {
            get
            {
                if (!IsCollisionBounded) return double.NaN;
                return Math.Sqrt(TireWidthMeters * TireWidthMeters * 0.25 +
                                TireRadiusMeters * TireRadiusMeters) + SuspensionTravelMeters;
            }
        }

        private static bool Positive(double value) => Finite(value) && value > 0;
        private static bool NonNegative(double value) => Finite(value) && value >= 0;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    public sealed class ScanDownEvidence
    {
        public string Source;
        public TripwireBinding Binding;
        public long CapturedTick;
        public long ReferenceEntityId;
        public TripwireVector3 ReferencePosition;
        public int DownwardRayCount;
        public bool OriginsAndDirectionsVerified;
        public bool TerrainHitsClassified;
        public bool WheelPatchesCovered;
        public bool CandidatePathCovered;
        public bool SupportContinuous;
        public bool SlopeAndDropoffBounded;
    }

    public sealed class VehicleGeometryEvidence
    {
        public VehicleClearanceStatus BodyStatus;
        public VehicleClearanceStatus WheelStatus;
        public VehicleClearanceStatus GroundStatus;
        public double BodyMinimumClearanceMeters = double.NaN;
        public double WheelMinimumClearanceMeters = double.NaN;
        public double StoppingDistanceMeters = double.NaN;
    }

    /// <summary>Combines independent evidence channels; an incomplete channel cannot be hidden by another PASS.</summary>
    public static class VehicleGeometryEvidencePolicy
    {
        public static VehicleClearanceStatus Combine(VehicleGeometryEvidence evidence)
        {
            if (evidence == null) return VehicleClearanceStatus.Unknown;
            if (evidence.BodyStatus == VehicleClearanceStatus.Blocked ||
                evidence.WheelStatus == VehicleClearanceStatus.Blocked ||
                evidence.GroundStatus == VehicleClearanceStatus.Blocked)
                return VehicleClearanceStatus.Blocked;
            if (evidence.BodyStatus != VehicleClearanceStatus.Traversable ||
                evidence.WheelStatus != VehicleClearanceStatus.Traversable ||
                evidence.GroundStatus != VehicleClearanceStatus.Traversable ||
                !FiniteNonNegative(evidence.StoppingDistanceMeters))
                return VehicleClearanceStatus.Unknown;
            return VehicleClearanceStatus.Traversable;
        }

        public static VehicleClearanceStatus ValidateScanDown(
            ScanDownEvidence scan, TripwireBinding expectedBinding, long expectedReferenceEntityId,
            TripwireVector3 expectedStart, long currentTick, long maximumAgeTicks)
        {
            if (scan == null || string.IsNullOrWhiteSpace(scan.Source) ||
                expectedBinding == null || !expectedBinding.Matches(scan.Binding) ||
                scan.ReferenceEntityId <= 0 || scan.ReferenceEntityId != expectedReferenceEntityId ||
                !scan.ReferencePosition.IsFinite || !expectedStart.IsFinite ||
                scan.ReferencePosition.DistanceTo(expectedStart) > 0.05 ||
                scan.CapturedTick <= 0 || currentTick < scan.CapturedTick || maximumAgeTicks < 0 ||
                currentTick - scan.CapturedTick > maximumAgeTicks || scan.DownwardRayCount <= 0 ||
                !scan.OriginsAndDirectionsVerified || !scan.TerrainHitsClassified ||
                !scan.WheelPatchesCovered || !scan.CandidatePathCovered || !scan.SupportContinuous ||
                !scan.SlopeAndDropoffBounded)
                return VehicleClearanceStatus.Unknown;
            return VehicleClearanceStatus.Traversable;
        }

        public static VehicleMembershipStatus Classify(VehicleAssemblyMember member)
        {
            if (member == null || member.GridEntityId <= 0 || !member.RelationshipVerified ||
                member.Role == VehicleAssemblyRole.Unknown) return VehicleMembershipStatus.Unknown;
            if (member.Role == VehicleAssemblyRole.Environment) return VehicleMembershipStatus.Excluded;
            if (member.Role == VehicleAssemblyRole.ConnectorDockedExternal)
                return member.MotionParticipationVerified ? VehicleMembershipStatus.Constrained : VehicleMembershipStatus.Unknown;
            if (member.Role == VehicleAssemblyRole.Trailer || member.Role == VehicleAssemblyRole.ArticulatedAttachment)
                return member.MotionParticipationVerified && member.GeometryComplete
                    ? VehicleMembershipStatus.Included : VehicleMembershipStatus.Unknown;
            if (member.Role == VehicleAssemblyRole.MainBody || member.Role == VehicleAssemblyRole.MechanicalSubgrid ||
                member.Role == VehicleAssemblyRole.WheelAssembly)
                return member.GeometryComplete ? VehicleMembershipStatus.Included : VehicleMembershipStatus.Unknown;
            return VehicleMembershipStatus.Unknown;
        }

        private static bool FiniteNonNegative(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value) && value >= 0;
    }
}
