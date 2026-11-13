using System;

namespace Voidwright.Core
{
    public enum LandMissionState
    {
        Idle,
        AcquirePose,
        Sense,
        Plan,
        Validate,
        Drive,
        Assess,
        Replan,
        Recover,
        ArrivalCandidate,
        Complete,
        Blocked,
        SafeStop
    }

    /// <summary>
    /// Run-scoped LAND mission lifecycle. It makes the live observe/plan/validate/
    /// drive/assess loop explicit without granting authority or changing safety gates.
    /// A new operation starts a new instance; experiment-wide path accounting is
    /// owned by the host ledger, never inferred from this run-local state.
    /// </summary>
    public sealed class LandMissionStateMachine
    {
        public LandMissionState State { get; private set; }
        public long LastTransitionTick { get; private set; }
        public int TransitionCount { get; private set; }
        public int ReplanCount { get; private set; }
        public int RecoveryAttempts { get; private set; }
        public string LastTransitionReason { get; private set; }
        public bool CanDispatchActuators { get { return State == LandMissionState.Drive; } }

        public LandMissionStateMachine()
        {
            State = LandMissionState.Idle;
            LastTransitionReason = "not_started";
            LastTransitionTick = -1;
        }

        public bool Start(long tick)
        {
            return Move(LandMissionState.AcquirePose, tick, "mission_operation_started");
        }

        public bool PoseAcquired(long tick, bool freshAndFinite)
        {
            return Move(freshAndFinite ? LandMissionState.Sense : LandMissionState.Blocked,
                tick, freshAndFinite ? "fresh_pose_acquired" : "pose_stale_or_invalid");
        }

        public bool SenseCompleted(long tick, bool freshEvidence)
        {
            return Move(freshEvidence ? LandMissionState.Plan : LandMissionState.Blocked,
                tick, freshEvidence ? "fresh_sensing_complete" : "sensing_missing_or_stale");
        }

        public bool PlanCompleted(long tick, bool validPlan)
        {
            return Move(validPlan ? LandMissionState.Validate : LandMissionState.Blocked,
                tick, validPlan ? "local_curvature_plan_available" : "local_plan_invalid");
        }

        public bool ValidationCompleted(long tick, bool clearancePermitsMotion)
        {
            return Move(clearancePermitsMotion ? LandMissionState.Drive : LandMissionState.Blocked,
                tick, clearancePermitsMotion ? "exact_swept_path_validated" : "swept_clearance_rejected");
        }

        public bool BeginAssessment(long tick)
        {
            return Move(LandMissionState.Assess, tick, "measuring_last_control_interval");
        }

        public bool RequestReplan(long tick, bool freshAssessment)
        {
            if (!freshAssessment)
                return Move(LandMissionState.Blocked, tick, "assessment_pose_missing_or_stale");
            var moved = Move(LandMissionState.Replan, tick, "fresh_progress_assessment_complete");
            if (moved) ReplanCount++;
            return moved;
        }

        public bool BeginNextCycle(long tick)
        {
            return Move(LandMissionState.Sense, tick, "reobserve_before_next_local_plan");
        }

        public bool BeginArrivalCandidate(long tick)
        {
            return Move(LandMissionState.ArrivalCandidate, tick, "local_arrival_radius_candidate");
        }

        public bool ConfirmArrival(long tick, bool stableHostEvidence)
        {
            return Move(stableHostEvidence ? LandMissionState.Complete : LandMissionState.Blocked,
                tick, stableHostEvidence ? "stable_host_arrival_confirmed" : "arrival_not_host_confirmed");
        }

        public bool BeginRecovery(long tick, int maximumAttempts, bool physicallyBounded)
        {
            if (maximumAttempts < 0 || maximumAttempts > LandTerrainVerificationPolicy.MaximumRescanAttempts ||
                RecoveryAttempts >= maximumAttempts || !physicallyBounded)
                return Move(LandMissionState.Blocked, tick, "recovery_unavailable_or_budget_exhausted");
            RecoveryAttempts++;
            return Move(LandMissionState.Recover, tick, "bounded_recovery_requested");
        }

        public bool ResumeAfterRecovery(long tick, bool freshExactPose)
        {
            return Move(freshExactPose ? LandMissionState.AcquirePose : LandMissionState.SafeStop,
                tick, freshExactPose ? "recovery_stopped_and_pose_reacquired" : "recovery_pose_unverified");
        }

        public bool Stop(long tick, bool safeStop, string reason)
        {
            if (string.IsNullOrWhiteSpace(reason)) reason = "terminal_condition";
            return Move(safeStop ? LandMissionState.SafeStop : LandMissionState.Blocked,
                tick, reason);
        }

        private bool Move(LandMissionState next, long tick, string reason)
        {
            if (tick < 0 || IsTerminal(State) || !Allowed(State, next)) return false;
            State = next;
            LastTransitionTick = tick;
            TransitionCount++;
            LastTransitionReason = reason ?? string.Empty;
            return true;
        }

        private static bool IsTerminal(LandMissionState state)
        {
            return state == LandMissionState.Complete || state == LandMissionState.Blocked ||
                state == LandMissionState.SafeStop;
        }

        private static bool Allowed(LandMissionState from, LandMissionState to)
        {
            switch (from)
            {
                case LandMissionState.Idle: return to == LandMissionState.AcquirePose;
                case LandMissionState.AcquirePose:
                    return to == LandMissionState.Sense || to == LandMissionState.Blocked ||
                        to == LandMissionState.SafeStop;
                case LandMissionState.Sense:
                    return to == LandMissionState.Plan || to == LandMissionState.Blocked ||
                        to == LandMissionState.SafeStop;
                case LandMissionState.Plan:
                    return to == LandMissionState.Validate || to == LandMissionState.ArrivalCandidate || to == LandMissionState.Blocked ||
                        to == LandMissionState.SafeStop;
                case LandMissionState.Validate:
                    return to == LandMissionState.Drive || to == LandMissionState.ArrivalCandidate ||
                        to == LandMissionState.Recover || to == LandMissionState.Blocked ||
                        to == LandMissionState.SafeStop;
                case LandMissionState.Drive:
                    return to == LandMissionState.Assess || to == LandMissionState.ArrivalCandidate ||
                        to == LandMissionState.Blocked || to == LandMissionState.SafeStop;
                case LandMissionState.Assess:
                    return to == LandMissionState.Replan || to == LandMissionState.ArrivalCandidate ||
                        to == LandMissionState.Recover || to == LandMissionState.Blocked || to == LandMissionState.SafeStop;
                case LandMissionState.Replan:
                    return to == LandMissionState.Sense || to == LandMissionState.Plan ||
                        to == LandMissionState.Blocked || to == LandMissionState.SafeStop;
                case LandMissionState.Recover:
                    return to == LandMissionState.AcquirePose || to == LandMissionState.SafeStop ||
                        to == LandMissionState.Blocked;
                case LandMissionState.ArrivalCandidate:
                    return to == LandMissionState.Complete || to == LandMissionState.Blocked ||
                        to == LandMissionState.SafeStop;
                default: return false;
            }
        }
    }
}
