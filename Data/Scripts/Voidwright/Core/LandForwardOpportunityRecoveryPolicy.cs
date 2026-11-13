using System;

namespace Voidwright.Core
{
    public enum LandRecoveryState
    {
        NormalNavigation,
        ForwardBlocked,
        RecoveryEvaluation,
        Reversing,
        ForwardCandidateFound,
        RecoveryComplete,
        Blocked
    }

    public enum LandForwardBlockReason
    {
        None,
        PhysicalObstruction,
        TurningRoom,
        UnknownTerrain,
        StaleObservation,
        SearchExhausted,
        PlannerFailure,
        Budget,
        ControllerIncompatible,
        Unverified
    }

    public sealed class LandForwardOpportunityInput
    {
        public LandRecoveryState CurrentState;
        public LandForwardBlockReason ForwardBlockReason;
        public bool ForwardSweepTraversable;
        public bool ForwardSupportVerified;
        public bool ForwardControllerCompatible;
        public bool ForwardWithinBudget;
        public bool UsefulForwardManeuver;
        public bool ForwardObservationFresh;
        public bool SteeringFeasible;
        public bool TurningClearanceVerified;
        public int CandidateStableObservations;
        public bool ForwardRoute3DValidated;
        public bool RearSweepTraversable;
        public bool RearSupportVerified;
        public bool ReverseControllerCompatible;
        public bool RecoveryGranted;
        public double CumulativeRecoveryMeters;
        public double CandidateReverseMeters;
        public long SimulationTick;
        public long LastEvaluationTick;
        public bool NewObservation;
        public bool MeaningfulNewPose;
        public bool CheckpointReached;
        public bool CandidatePreviouslyRejected;
        public bool SafelyPaused;
    }

    public sealed class LandForwardOpportunityDecision
    {
        public LandRecoveryState State;
        public string Reason;
        public bool ShouldPauseReverse;
        public bool MayEvaluateReverse;
        public bool ForwardEscapeValidated;
        public double RemainingRecoveryMeters;
    }

    // Decision support only. This policy cannot grant an actuator command.
    public static class LandForwardOpportunityRecoveryPolicy
    {
        public const int EvaluationIntervalTicks = 30;
        public static LandForwardOpportunityDecision Evaluate(LandForwardOpportunityInput input)
        {
            var result = new LandForwardOpportunityDecision { State = LandRecoveryState.Blocked,
                Reason = "invalid_recovery_evidence", RemainingRecoveryMeters = 0 };
            if (input == null || input.SimulationTick < 0 ||
                !Finite(input.CumulativeRecoveryMeters) || input.CumulativeRecoveryMeters < 0 ||
                !Finite(input.CandidateReverseMeters) || input.CandidateReverseMeters < 0)
                return result;
            result.RemainingRecoveryMeters = Math.Max(0,
                LandReverseRecoveryPolicy.MaximumReversePathMeters - input.CumulativeRecoveryMeters);
            var forwardValidated = input.ForwardSweepTraversable &&
                input.ForwardSupportVerified && input.ForwardControllerCompatible &&
                input.ForwardWithinBudget && input.UsefulForwardManeuver &&
                input.ForwardObservationFresh && input.SteeringFeasible &&
                input.TurningClearanceVerified && input.CandidateStableObservations >= 2 &&
                (input.CurrentState != LandRecoveryState.Reversing || input.MeaningfulNewPose) &&
                !input.CandidatePreviouslyRejected;
            result.ForwardEscapeValidated = forwardValidated;
            if (input.CurrentState == LandRecoveryState.Reversing &&
                !ShouldEvaluate(input))
            {
                result.State = LandRecoveryState.Reversing;
                result.Reason = "awaiting_bounded_forward_reevaluation";
                return result;
            }
            if (forwardValidated)
            {
                result.State = input.CurrentState == LandRecoveryState.ForwardCandidateFound &&
                    input.SafelyPaused && input.ForwardRoute3DValidated
                    ? LandRecoveryState.RecoveryComplete :
                    LandRecoveryState.ForwardCandidateFound;
                result.ShouldPauseReverse = input.CurrentState == LandRecoveryState.Reversing;
                result.Reason = result.State == LandRecoveryState.RecoveryComplete
                    ? "validated_forward_escape_after_safe_pause" : "validated_forward_candidate_requires_safe_pause";
                return result;
            }
            if (input.ForwardBlockReason != LandForwardBlockReason.PhysicalObstruction &&
                input.ForwardBlockReason != LandForwardBlockReason.TurningRoom)
            {
                result.State = LandRecoveryState.Blocked;
                result.Reason = "forward_block_not_physically_established_" + input.ForwardBlockReason;
                return result;
            }
            result.State = LandRecoveryState.ForwardBlocked;
            if (!input.RecoveryGranted || !input.ReverseControllerCompatible ||
                !input.RearSweepTraversable || !input.RearSupportVerified)
            {
                result.Reason = "rear_recovery_authority_or_3d_evidence_missing";
                return result;
            }
            if (result.RemainingRecoveryMeters <= 0 ||
                input.CandidateReverseMeters > result.RemainingRecoveryMeters + 1e-9)
            {
                result.Reason = "aggregate_recovery_limit_reached";
                return result;
            }
            result.State = input.CurrentState == LandRecoveryState.Reversing
                ? LandRecoveryState.Reversing : LandRecoveryState.RecoveryEvaluation;
            result.MayEvaluateReverse = true;
            result.Reason = "bounded_reposition_candidate_only";
            return result;
        }

        private static bool ShouldEvaluate(LandForwardOpportunityInput input)
            => input.CheckpointReached || input.MeaningfulNewPose || input.NewObservation ||
                input.LastEvaluationTick < 0 ||
                input.SimulationTick - input.LastEvaluationTick >= EvaluationIntervalTicks;
        private static bool Finite(double value)
            => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
