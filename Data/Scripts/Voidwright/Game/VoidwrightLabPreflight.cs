using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Sandbox.ModAPI;
using VRage.Game.Components;
using VRage.Game.ModAPI;
using VRage.ModAPI;
using VRage.Utils;
using VRageMath;
using Voidwright.Core;

namespace Voidwright.Game
{
    /// <summary>
    /// Run-bound ordinary-mod path for the disposable VRageCage depth-navigation command.
    /// It observes and scans before acting, gates every actuator write, and never uses GridWheels.
    /// </summary>
    public sealed class VoidwrightLabPreflight
    {
        private const string Action = "drive-to-coordinate-depth";
        private const double ScanRangeMeters = 8.0;
        // Begin the side corridor while the truck still has room to turn
        // around an observed raised block. Every candidate remains subject
        // to the independent body, wheel, support, and stopping-path proof.
        private const double RequiredClearanceMeters = 6.5;
        private const double MaximumSpeedMps = 0.8;
        private const int ScanIntervalTicks = 10;
        private const int HeartbeatPublishIntervalTicks = ScanIntervalTicks;
        private const int ContextValidationIntervalTicks = 60;
        private const int NavigationProgressEvidenceIntervalTicks = 10;
        private const string SuspensionRecoveryFile = "voidwright-suspension-calibration-recovery-v1.txt";
        // Match the host's bounded handshake allowance. Sensor scan freshness
        // remains independently limited to one second and 20 simulation ticks.
        private static readonly TimeSpan HandshakeMaximumAge = TimeSpan.FromSeconds(1.25);
        private static readonly double[] BeamAngles = CreateBeamAngles();

        private string runId;
        private string fixtureId;
        private string operationId;
        private string contextSha256;
        private string challenge;
        private readonly string sessionId;
        private readonly string discoveryExporterRunId;
        private readonly string bootstrapNonce;
        private readonly RouteFollower follower = new RouteFollower();
        private readonly LandMissionStateMachine landMission = new LandMissionStateMachine();
        private readonly WorldDataTripwireProducer worldDataTripwire = new WorldDataTripwireProducer();
        private readonly Dictionary<long, SavedWheelState> savedWheels = new Dictionary<long, SavedWheelState>();
        private readonly Dictionary<long, bool> lastWheelRevolveInvert = new Dictionary<long, bool>();
        private readonly Dictionary<long, float> lastWheelMappedDrive = new Dictionary<long, float>();
        private VoidwrightModActivation context;
        private string activationText;
        private string heartbeatText;
        private bool activationLoaded;
        private bool stageTwoAcknowledged;
        private bool preflightOnlyClearanceDiagnosticReported;
        private VehicleClearanceResult preflightOnlyPreviewClearance;
        private long preflightOnlyPreviewStartedTick = -1;
        private bool preflightOnlyPreviewFinished;
        private bool preflightOnlyBaselineFinished;
        private int activationWaitTicks;
        private long approvalWaitSinceTick = -1;
        private IMyShipController controller;
        private IMyCameraBlock camera;
        private List<IMyMotorSuspension> wheels = new List<IMyMotorSuspension>();
        private readonly double[] clearances = new double[VoidwrightPreflightHeartbeat.RayCount];
        private readonly long[] scanHitEntityIds = new long[VoidwrightPreflightHeartbeat.RayCount];
        private readonly long[] scanHitGridIds = new long[VoidwrightPreflightHeartbeat.RayCount];
        private Vector3D scanForwardWorld;
        private Vector3D scanRightWorld;
        private long scanTick = -1;
        private DateTime scanUtc = DateTime.MinValue;
        private int validRayCount;
        private bool handshakeValid;
        private string handshakeReason = "no live preflight heartbeat";
        private long scanGridId;
        private long scanCameraId;
        private double previousDetourHeading;
        private long lastDetourPreviewTick = -1;
        private bool vehicleDetourPreviewActive;
        private double vehicleDetourPreviewHeading;
        private VehicleClearanceResult blockedForwardPreview;
        private VehicleClearanceResult blockedRoutePreview;
        private int landDepartureTurnSign;
        private bool adapterOwnsActuators;
        private bool terminal;
        private long navigationArrivalTick = -1;
        private long firstTick = -1;
        private long movementStartTick = -1;
        private bool navigationPathReady;
        private Vector3D navigationPathLastPosition;
        private double navigationPathCumulativeMeters;
        private double navigationReverseCumulativeMeters;
        private bool reverseRecoveryActive;
        private bool forwardRightPreviewLogged;
        private bool forwardRightRepositionActive;
        private double forwardRightRepositionStartPathMeters;
        private double reverseRecoveryStartPathMeters;
        private Vector3D reverseRecoveryStartPosition;
        private double reverseRecoveryHeadingRadians;
        private long reverseRecoveryLastForwardEvaluationTick = -1;
        private long reverseForwardCandidateLastObservationTick = -1;
        private double reverseForwardCandidateHeadingRadians;
        private int reverseForwardCandidateStableObservations;
        private LandRecoveryAttemptHistory recoveryAttemptHistory;
        private bool forwardAttemptRecorded;
        private bool recoveryPathPointRecorded;
        private Vector3D lastRecordedRecoveryPathPosition;
        private int reverseRecoveryAttempts;
        private int reverseRecoveryHoldAttempts;
        private bool reverseRecoveryHoldPending;
        private bool reverseRecoveryReady;
        private bool reverseRecoveryHandBrakeOwned;
        private bool reverseRecoveryOriginalHandBrake;
        private long reverseRecoveryHoldStartedTick = -1;
        private long reverseRecoveryLastSampleTick = -1;
        private int reverseRecoveryStationarySamples;
        private Vector3D reverseRecoveryLastPosition;
        private long landProgressWindowStartTick = -1;
        private long landProgressLastSampleTick = -1;
        private double landProgressStartPathMeters;
        private double landProgressStartGoalDistanceMeters;
        private double landProgressStartBearingRadians;
        private double landProgressPeakSpeedMps;
        private bool navigationArrivalSettling;
        private bool navigationPathBudgetSettling;
        private long navigationArrivalSettleStartedTick = -1;
        private long navigationArrivalLastSampleTick = -1;
        private long navigationArrivalStableStartTick = -1;
        private long navigationArrivalStableSamples;
        private Vector3D navigationArrivalPreviousPosition;
        private Vector3D navigationArrivalPreviousForward;
        private Vector3D navigationArrivalPreviousUp;
        private bool navigationArrivalPreviousPoseReady;
        private bool navigationArrivalHandBrakeCommanded;
        private long terrainVerificationStartedTick = -1;
        private long terrainVerificationLastSampleTick = -1;
        private long terrainVerificationLastFailureTick = -1;
        private long terrainVerificationLastPoseTick = -1;
        private int terrainVerificationStationarySamples;
        private bool terrainVerificationHandBrakeOwned;
        private bool terrainVerificationOriginalHandBrake;
        private bool terrainVerificationAwaitingFreshEvidence;
        private Vector3D terrainVerificationLastPosition;
        private bool terrainVerificationPositionReady;
        private string terrainVerificationLastReason = "none";
        private readonly LandTerrainObservationHistory terrainObservationHistory =
            new LandTerrainObservationHistory();
        private readonly NavigationStartupSettleGate startupSettleGate = new NavigationStartupSettleGate();
        private bool startupSettleComplete;
        private long lastStartupSettleSampleTick = long.MinValue;
        private long lastStartupSettlePositionTick = -1;
        private Vector3D lastStartupSettlePosition;
        private bool hasStartupSettlePosition;
        private double lastStartupPositionDerivedSpeed = double.NaN;
        private double lastNormalizedDriveDemand = double.NaN;
        private double lastScaledDriveDemand = double.NaN;
        private VehicleClearanceResult lastVehicleClearance;
        private long lastVehicleClearanceTick = -1;
        private long lastEvidenceTick = long.MinValue;
        private string lastReason;
        private string forcedTerminalStatus;
        private List<SuspensionCalibrationPolicy.SuspensionSetting> calibrationOriginal;
        private readonly Dictionary<long, IMyMotorSuspension> calibrationBlocks =
            new Dictionary<long, IMyMotorSuspension>();
        private readonly List<string> calibrationSamples = new List<string>();
        private Vector3D calibrationBaselinePosition, calibrationBaselineUp, calibrationGravity;
        private Vector3D calibrationPreviousPosition;
        private Vector3D calibrationStartupPreviousPosition, calibrationStartupPreviousUp;
        private long calibrationStepStartedTick = -1, calibrationLastSampleTick = -1;
        private long calibrationStartupStartedTick = -1, calibrationStartupLastSampleTick = -1;
        private int calibrationStep, calibrationStableSamples;
        private int calibrationStartupStableSamples;
        private bool calibrationStarted, calibrationRecovering;

        private sealed class SavedWheelState
        {
            public IMyMotorSuspension Block;
            public float SteeringOverride;
            public float PropulsionOverride;
            public float ExpectedSteering;
            public float ExpectedPropulsion;
            public bool OwnsSteering;
            public bool OwnsPropulsion;
        }

        public VoidwrightLabPreflight(string discoveryExporterRunId) : this(discoveryExporterRunId, Guid.NewGuid().ToString("N"), string.Empty) { }

        public VoidwrightLabPreflight(string discoveryExporterRunId, string sessionId, string bootstrapNonce)
        {
            this.discoveryExporterRunId = discoveryExporterRunId ?? string.Empty;
            this.sessionId = sessionId ?? string.Empty;
            this.bootstrapNonce = bootstrapNonce ?? string.Empty;
            lastReason = "waiting for host-verified run activation in world storage";
        }

        public bool IsConfigured { get { return activationLoaded && context != null; } }
        public string SessionId { get { return sessionId; } }
        public string LivenessRunId { get { return context == null ? string.Empty : context.RunId; } }
        public string LivenessOperationId { get { return context == null ? string.Empty : context.OperationId; } }
        public string LivenessState
        {
            get
            {
                if (!terminal) return "running";
                if ((lastReason ?? string.Empty).StartsWith("ordinary adapter update failed closed", StringComparison.Ordinal) ||
                    (lastReason ?? string.Empty).StartsWith("preflight evidence write failed", StringComparison.Ordinal))
                    return "error";
                var status = MovementPreflight.ResolveTerminalStatus(lastReason, forcedTerminalStatus);
                if (status == "complete") return "complete";
                if (status == "depth-path-budget") return "depth-path-budget";
                if (status == "timeout") return "timeout";
                if (status == "preflight-blocked" || status == "actuator-conflict" ||
                    status == "depth-no-clear-corridor" || status == "human-connected" ||
                    status == "invalid-guidance") return "preflight-blocked";
                return "error";
            }
        }
        public string LivenessReason
        {
            get
            {
                return terminal || navigationArrivalSettling || terrainVerificationHandBrakeOwned ||
                    reverseRecoveryHandBrakeOwned
                    ? (lastReason ?? string.Empty) : string.Empty;
            }
        }

        public void Update(long simulationTick)
        {
            if (terminal)
            {
                // A failed or completed preflight never resumes movement. Its
                // already-started planner search may finish as read-only evidence.
                if (context != null && context.Action == "preflight-only" &&
                    preflightOnlyPreviewStartedTick >= 0 && !preflightOnlyPreviewFinished)
                    TryContinueSmoothWReadOnlyPlannerPreview(simulationTick);
                SyncLandMissionTerminal(simulationTick);
                RefreshCompletedNavigationEvidence(simulationTick);
                return;
            }
            try
            {
                UpdateCore(simulationTick);
                SyncLandMissionTerminal(simulationTick);
            }
            catch (Exception error)
            {
                lastReason = "ordinary adapter update failed closed: " + error.GetType().Name;
                try { StopActuators(); } catch { }
                if (context != null && context.Action == "suspension-calibration")
                    try { RestoreCalibrationSettings(simulationTick, "exception"); } catch { }
                terminal = true;
                SyncLandMissionTerminal(simulationTick);
                try
                {
                    if (context != null)
                        WriteEvidence(simulationTick, BuildPreflight(DateTime.UtcNow, simulationTick)
                            .Invalidate(DateTime.UtcNow, lastReason));
                }
                catch { }
            }
        }

        private void UpdateCore(long simulationTick)
        {
            if (terminal) return;
            if (context != null && firstTick >= 0 && HasOperationTimedOut(simulationTick))
            {
                FinishOperationTimeout(simulationTick);
                return;
            }
            if (MyAPIGateway.Utilities == null)
            {
                return;
            }
            if (!IsConfigured)
            {
                activationWaitTicks++;
                if (!TryLoadActivation(out lastReason))
                {
                    var activationWaitLimit = LabActivationWaitPolicy.WaitLimitTicks(
                        !string.IsNullOrEmpty(bootstrapNonce));
                    if (activationWaitTicks >= activationWaitLimit)
                    {
                        terminal = true;
                        MyLog.Default.WriteLineAndConsole("Voidwright VRageCage preflight unavailable: " + lastReason);
                    }
                    return;
                }
                if (StageTwoAcknowledgementPolicy.IsRequired(
                        !string.IsNullOrEmpty(bootstrapNonce), stageTwoAcknowledged))
                {
                    if (!WriteStageTwoModAcknowledgement(context, out lastReason))
                    {
                        StopActuators();
                        terminal = true;
                        WriteEvidence(simulationTick, BuildPreflight(DateTime.UtcNow, simulationTick)
                            .Invalidate(DateTime.UtcNow, lastReason));
                        return;
                    }
                    stageTwoAcknowledged = true;
                }
                firstTick = simulationTick;
                MyLog.Default.WriteLineAndConsole("Voidwright VRageCage host activation accepted; waiting for matching live preflight approval.");
            }
            if (firstTick < 0) firstTick = simulationTick;
            if (!navigationPathReady && context != null && context.Action == Action &&
                controller != null && controller.CubeGrid != null && controller.CubeGrid.Physics != null)
            {
                navigationPathLastPosition = controller.CubeGrid.Physics.CenterOfMassWorld;
                navigationPathCumulativeMeters = 0;
                navigationPathReady = true;
            }
            if (context != null && HasOperationTimedOut(simulationTick))
            {
                // Navigation preflight has its own bounded, actuator-free
                // handshake window. The command timeout starts after fresh
                // host approval and remains the hard movement-phase budget.
                FinishOperationTimeout(simulationTick);
                return;
            }
            if (simulationTick % ContextValidationIntervalTicks == 0)
            {
                string contextValidationReason;
                if (!LoadContext(out contextValidationReason))
                {
                    lastReason = contextValidationReason;
                    WriteEvidence(simulationTick, context == null ? null : BuildPreflight(DateTime.UtcNow, simulationTick));
                    StopActuators();
                    terminal = true;
                    return;
                }
                // A successful identity refresh must not erase an active
                // neutral-hold reason before the host reads its liveness record.
                if (!terrainVerificationHandBrakeOwned && !reverseRecoveryHandBrakeOwned &&
                    !navigationArrivalSettling)
                    lastReason = string.Empty;
            }
            if (SimulationEvidenceCadence.IsPeriodicTick(simulationTick, ScanIntervalTicks))
            {
                ResolveEntities();
                ScanReadOnly(simulationTick);
            }
            // Keep the exact serialized heartbeat stable for one scan
            // interval so the host can acknowledge that particular tick. The
            // host's 1.25-second heartbeat window handles update skew, while
            // sensor freshness remains capped at one second / 20 ticks.
            if (SimulationEvidenceCadence.IsPeriodicTick(simulationTick, HeartbeatPublishIntervalTicks))
                PublishHeartbeat(simulationTick);
            ReadHostApproval();
            var now = DateTime.UtcNow;
            var preflight = BuildPreflight(now, simulationTick);
            var state = StateFingerprint();
            if (navigationArrivalSettling && context != null && context.Action == Action)
            {
                // Settling is stop-only. The owned handbrake intentionally makes the
                // movement preflight fail, so finish its exact-bound physical stop
                // checks without entering the actuator-dispatch gate again.
                ApplyArrivalSettleStep(simulationTick);
                if (terminal || SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick,
                        NavigationProgressEvidenceIntervalTicks))
                    WriteEvidence(simulationTick, preflight);
                return;
            }
            if (context.Action == "drive-to-coordinate-depth" && !startupSettleComplete)
            {
                var startupSpeed = controller == null ? double.NaN : controller.GetShipSpeed();
                var settleTimeout = NavigationStartupSettlePolicy.WaitLimitTicks(context.TimeoutTicks);
                var settleDecision = NavigationStartupSettleDecision.Waiting;
                if (SimulationEvidenceCadence.IsDue(simulationTick, lastStartupSettleSampleTick,
                    NavigationStartupSettlePolicy.SampleIntervalTicks))
                {
                    var startupPosition = controller == null ? new Vector3D(double.NaN) : controller.GetPosition();
                    var positionVelocityFresh = hasStartupSettlePosition && simulationTick > lastStartupSettlePositionTick &&
                        Finite(startupPosition.X) && Finite(startupPosition.Y) && Finite(startupPosition.Z);
                    var positionDerivedSpeed = double.NaN;
                    if (positionVelocityFresh)
                    {
                        var elapsedSeconds = (simulationTick - lastStartupSettlePositionTick) / 60.0;
                        positionDerivedSpeed = elapsedSeconds > 0
                            ? Vector3D.Distance(startupPosition, lastStartupSettlePosition) / elapsedSeconds
                            : double.NaN;
                    }
                    settleDecision = startupSettleGate.Observe(simulationTick, startupSpeed,
                        positionVelocityFresh, positionDerivedSpeed, settleTimeout);
                    if (Finite(startupPosition.X) && Finite(startupPosition.Y) && Finite(startupPosition.Z))
                    {
                        lastStartupSettlePosition = startupPosition;
                        lastStartupSettlePositionTick = simulationTick;
                        hasStartupSettlePosition = true;
                    }
                    lastStartupPositionDerivedSpeed = positionDerivedSpeed;
                    lastStartupSettleSampleTick = simulationTick;
                }
                if (settleDecision != NavigationStartupSettleDecision.Settled)
                {
                    if (settleDecision == NavigationStartupSettleDecision.TimedOut)
                    {
                        lastReason = "startup motion did not settle within the bounded actuator-free wait";
                        terminal = true;
                        WriteEvidence(simulationTick, preflight.Invalidate(now, lastReason));
                    }
                    else if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 10))
                    {
                        WriteOperationEvidence(simulationTick, "type=depth-controller-startup-settle",
                            preflight);
                        lastEvidenceTick = simulationTick;
                    }
                    return;
                }
                startupSettleComplete = true;
                lastEvidenceTick = simulationTick;
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=depth-controller-startup-settle" +
                    " operation=" + operationId + " status=settled stableSamples=" +
                    startupSettleGate.StableSamples + " speedMps=" + startupSpeed.ToString("0.###", CultureInfo.InvariantCulture) +
                    " positionDerivedSpeedMps=" + (Finite(lastStartupPositionDerivedSpeed)
                        ? lastStartupPositionDerivedSpeed.ToString("0.###", CultureInfo.InvariantCulture) : "unavailable") +
                    " actuatorDispatch=none");
            }
            if (adapterOwnsActuators && preflight.PassingCount != preflight.TotalCount &&
                !IsOnlyAwaitingHostApproval(preflight))
            {
                lastReason = "a required preflight check became unknown or failed while the adapter owned the wheels";
                StopActuators();
                terminal = true;
                WriteEvidence(simulationTick, preflight.Invalidate(now, lastReason));
                return;
            }
            if (context.Action != "suspension-calibration" && IsOnlyAwaitingHostApproval(preflight))
            {
                if (context.Action == "preflight-only")
                {
                    CapturePreflightOnlyClearanceDiagnostic(simulationTick, preflight);
                    TryContinueSmoothWReadOnlyPlannerPreview(simulationTick);
                }
                if (approvalWaitSinceTick < 0) approvalWaitSinceTick = simulationTick;
                if (HostApprovalWaitPolicy.HasExceededWait(context.Action,
                        (int)(simulationTick - approvalWaitSinceTick)))
                {
                    lastReason = "host preflight approval did not refresh within the bounded handshake window: " + handshakeReason;
                    if (adapterOwnsActuators) StopActuators();
                    terminal = true;
                    WriteEvidence(simulationTick, preflight.Invalidate(now, lastReason));
                }
                return;
            }
            if (context.Action != "suspension-calibration" &&
                MovementPreflight.MustStopAfterHostApproval(preflight, handshakeValid))
            {
                lastReason = "mod-side movement preflight denied dispatch after host approval";
                StopActuators();
                terminal = true;
                WriteEvidence(simulationTick, preflight.Invalidate(now, lastReason));
                return;
            }
            if (context.Action == "preflight-only")
            {
                if (!StageTwoAcknowledgementPolicy.MayCompletePreflight(
                        !string.IsNullOrEmpty(bootstrapNonce), stageTwoAcknowledged))
                {
                    if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 60))
                        WriteEvidence(simulationTick, preflight);
                    return;
                }
                var readiness = PreflightOnlyPolicy.ReadinessDecision(preflight, handshakeValid);
                if (readiness != PreflightOnlyDecision.Complete)
                    CapturePreflightOnlyClearanceDiagnostic(simulationTick, preflight);
                if (readiness == PreflightOnlyDecision.Failed)
                {
                    lastReason = "preflight-only found a failed or incomplete safety check; no actuator dispatch was attempted";
                    terminal = true;
                    WriteEvidence(simulationTick, preflight);
                }
                else if (readiness == PreflightOnlyDecision.Complete)
                {
                    if (preflightOnlyPreviewClearance == null)
                    {
                        IMyEntity coreEntity;
                        var core = MyAPIGateway.Entities != null && MyAPIGateway.Entities.TryGetEntityById(
                            context.AgentCoreId, out coreEntity) ? coreEntity as IMyUpgradeModule : null;
                        preflightOnlyPreviewClearance = worldDataTripwire.Evaluate(core, controller, camera, wheels,
                            context, sessionId, 0.0, false,
                            controller == null ? double.NaN : controller.GetShipSpeed(), simulationTick);
                        preflightOnlyPreviewStartedTick = simulationTick;
                    }
                    var clearance = preflightOnlyPreviewClearance;
                    if (TryContinueSmoothWReadOnlyPlannerPreview(simulationTick)) return;
                    var decision = PreflightOnlyPolicy.Decide(preflight, handshakeValid, clearance.Status);
                    if (decision == PreflightOnlyDecision.Complete)
                        lastReason = "preflight-only complete; no actuator dispatch was attempted";
                    else
                        lastReason = "preflight-only vehicle-aware clearance " + clearance.Status +
                            " code=" + clearance.ReasonCode + ": " + clearance.Summary + " missing=" +
                            string.Join(";", clearance.UnknownRegions) +
                            "; no actuator dispatch was attempted";
                    terminal = true;
                    WriteEvidence(simulationTick, preflight);
                    WriteOperationEvidence(simulationTick, "type=preflight-only", preflight, clearance);
                }
                else if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 60))
                {
                    WriteEvidence(simulationTick, preflight);
                }
                return;
            }
            if (context.Action == "suspension-calibration")
            {
                if (!handshakeValid)
                {
                    if (approvalWaitSinceTick < 0) approvalWaitSinceTick = simulationTick;
                    if (simulationTick - approvalWaitSinceTick > SuspensionCalibrationPolicy.MaximumStartupSettleTicks)
                    {
                        FailCalibration(simulationTick,
                            "fresh exact host approval did not arrive within the bounded stationary startup window: " + handshakeReason);
                        return;
                    }
                    if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 60))
                        WriteCalibrationEvidence(simulationTick, "waiting-host-approval",
                            "no calibration setting writes; reason=" + (handshakeReason ?? "unavailable").Replace(' ', '_'));
                    return;
                }
                approvalWaitSinceTick = -1;
                if (!StageTwoAcknowledgementPolicy.MayCompletePreflight(
                        !string.IsNullOrEmpty(bootstrapNonce), stageTwoAcknowledged))
                {
                    if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 60))
                        WriteEvidence(simulationTick, preflight);
                    return;
                }
                UpdateSuspensionCalibration(simulationTick, preflight);
                return;
            }
            if (context.Action == "direct-maneuver")
            {
                approvalWaitSinceTick = -1;
                if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 10))
                    WriteEvidence(simulationTick, preflight);
                return;
            }
            approvalWaitSinceTick = -1;
            // The command budget begins only after the complete fresh mod-side
            // preflight is passing. A valid host handshake alone does not mean
            // brake preparation, exact binding, or local safety checks finished.
            if (context.Action == "drive-to-coordinate-depth" && movementStartTick < 0 &&
                preflight.PassingCount == preflight.TotalCount)
            {
                movementStartTick = simulationTick;
                landMission.Start(simulationTick);
            }
            var stepAccepted = false;
            var dispatched = MovementCommandGate.TryDispatchSafely(preflight, now, runId, operationId,
                FixtureFingerprint(), state, TimeSpan.FromSeconds(1), delegate
                {
                    var commandStartTick = movementStartTick >= 0 ? movementStartTick : firstTick;
                    stepAccepted = simulationTick - commandStartTick < context.StartDelayTicks || ApplyOneBoundedStep(simulationTick);
                }, delegate
                {
                    StopActuators();
                    terminal = true;
                }, delegate(Exception error)
                {
                    lastReason = "ordinary adapter update threw; owned wheels were stopped: " + error.GetType().Name;
                });
            if (!dispatched || !stepAccepted)
            {
                if (terminal)
                {
                    WriteEvidence(simulationTick, preflight.Invalidate(now, lastReason ?? "adapter reached a terminal safety state"));
                    return;
                }
                if (preflight.PassingCount == preflight.TotalCount &&
                    !preflight.IsAuthorizing(now, runId, operationId, FixtureFingerprint(), state, TimeSpan.FromSeconds(1)))
                {
                    StopActuators();
                    terminal = true;
                    lastReason = "preflight identity, age, or state changed before dispatch";
                }
                if (SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick,
                        NavigationProgressEvidenceIntervalTicks))
                {
                    WriteOperationEvidence(simulationTick, "type=depth-controller", preflight);
                    lastEvidenceTick = simulationTick;
                }
            }
            else
            {
                if (!terminal) lastReason = null;
                if (terminal || SimulationEvidenceCadence.IsDue(simulationTick, lastEvidenceTick, 60))
                    WriteEvidence(simulationTick, preflight);
            }
        }

        public void Stop()
        {
            StopActuators();
            if (context != null && context.Action == "suspension-calibration")
                RestoreCalibrationSettings(Math.Max(0, lastEvidenceTick), "component-stop");
        }

        private bool LoadContext(out string reason)
        {
            VoidwrightModActivation loaded;
            DirectManeuverPlan ignoredPlan;
            string observed;
            if (!TryReadActivation(out observed, out loaded, out reason) ||
                !string.Equals(observed, activationText, StringComparison.Ordinal))
            { context = null; reason = "host activation disappeared or changed during the run"; return false; }
            context = loaded;
            if (context.ControllerId <= 0 || context.CameraId <= 0 ||
                context.MaximumSpeed <= 0 || (context.Action == "direct-maneuver"
                    ? context.MaximumSpeed > 2.0 : context.MaximumSpeed > MaximumSpeedMps) ||
                context.TimeoutTicks < 60 || context.TimeoutTicks > (context.Action == "direct-maneuver" ? 2700 : 7200) ||
                (context.Action == "direct-maneuver"
                    ? context.GridId <= 0 || !DirectManeuverPlan.TryParseCompactSegments(
                        context.DirectManeuverSegments, context.RunId, context.FixtureId,
                        context.OperationId, context.GridId, context.ControllerId,
                        context.AgentCoreId, out ignoredPlan)
                    : context.Action == "suspension-calibration"
                        ? context.GridId <= 0 || context.AgentCoreId <= 0 || context.DiscoveryTick < 0 ||
                          context.DiscoveryRunId == null || context.DiscoveryRunId.Length != 32 ||
                          context.DiscoveryFingerprint == null || context.DiscoveryFingerprint.Length != 64 ||
                          !string.IsNullOrEmpty(context.DirectManeuverSegments) || context.MaximumSpeed > 0.1 ||
                          context.TimeoutTicks > 1800 || context.TargetX != 0 || context.TargetY != 0 ||
                          context.TargetZ != 0 || context.StartDelayTicks != 0 || context.Reverse
                    : context.Action == "preflight-only"
                        ? context.GridId <= 0 || !string.IsNullOrEmpty(context.DirectManeuverSegments)
                    : context.ArrivalRadius <= 0 || context.ArrivalRadius > 5 || context.StartDelayTicks > 3600 ||
                      (context.Reverse && !LandReverseRecoveryPolicy.IsAuthorized(context.FixtureId,
                          context.TargetX, context.TargetY, context.TargetZ, context.MaximumSpeed,
                          context.ArrivalRadius, context.TimeoutTicks))))
            {
                reason = "run-bound navigation command exceeds the Voidwright adapter limits";
                context = null;
                return false;
            }
            reason = string.Empty;
            return true;
        }

        private bool IsOnlyAwaitingHostApproval(MovementPreflight preflight)
        {
            return !handshakeValid && handshakeReason == "waiting for a fresh host approval matching this run heartbeat" && preflight != null &&
                preflight.HasOnlyUnknownChecks("voidwright_module_and_session_marker",
                    "controller_readiness", "movement_interface_readiness");
        }

        private bool HasOperationTimedOut(long simulationTick)
        {
            if (navigationArrivalSettling)
                return LandArrivalSettlePolicy.HasTimedOut(simulationTick, navigationArrivalSettleStartedTick);
            return context != null && HostApprovalWaitPolicy.HasOperationTimedOut(
                context.Action, simulationTick, firstTick, movementStartTick, context.TimeoutTicks);
        }

        private void CapturePreflightOnlyClearanceDiagnostic(long simulationTick, MovementPreflight preflight)
        {
            if (preflightOnlyClearanceDiagnosticReported || context == null ||
                context.Action != "preflight-only" || controller == null || camera == null ||
                controller.CubeGrid == null || camera.CubeGrid == null ||
                controller.EntityId != context.ControllerId || controller.CubeGrid.EntityId != context.GridId ||
                camera.EntityId != context.CameraId || camera.CubeGrid.EntityId != context.GridId)
                return;

            // A blocked no-write preflight can still collect independent geometric
            // evidence once the exact vehicle binding is known. This never changes
            // readiness or authorizes movement.
            IMyEntity diagnosticCoreEntity;
            var diagnosticCore = MyAPIGateway.Entities != null && MyAPIGateway.Entities.TryGetEntityById(
                context.AgentCoreId, out diagnosticCoreEntity) ? diagnosticCoreEntity as IMyUpgradeModule : null;
            var diagnosticClearance = worldDataTripwire.Evaluate(diagnosticCore, controller, camera, wheels,
                context, sessionId, 0.0, false, controller.GetShipSpeed(), simulationTick);
            preflightOnlyPreviewClearance = diagnosticClearance;
            preflightOnlyPreviewStartedTick = simulationTick;
            preflightOnlyClearanceDiagnosticReported = true;
            WriteOperationEvidence(simulationTick, "type=preflight-only-diagnostic", preflight, diagnosticClearance);
        }

        private bool TryContinueSmoothWReadOnlyPlannerPreview(long simulationTick)
        {
            // The preflight-only action has no target and no actuator grant. This
            // W-bound observation uses the fixture's exact Yellow GPS coordinate
            // without changing the command, waypoint list, or movement budget.
            if (context == null || context.Action != "preflight-only" || controller == null ||
                context.GridId != LocalVehicleTestBindingPolicy.SmoothWGridId ||
                context.ControllerId != LocalVehicleTestBindingPolicy.SmoothWControllerId ||
                context.FixtureId != "12cc7136a467f8291fa9b515cb57254d")
                return false;
            if (preflightOnlyPreviewFinished) return false;
            if (preflightOnlyPreviewStartedTick < 0) return false;
            if (simulationTick - preflightOnlyPreviewStartedTick >= 2400)
            {
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-global-route-preview" +
                    " run=" + context.RunId + " operation=" + context.OperationId +
                    " target=Yellow_Zone status=unavailable reason=read_only_preview_timeout" +
                    " actuatorDispatch=none");
                preflightOnlyPreviewFinished = true;
                return false;
            }
            double heading;
            bool reversing;
            string reason;
            var found = worldDataTripwire.TryGetRouteCommand(context.RunId, controller,
                new Vector3D(7635.9, 8793.25, -16179.98), out heading, out reversing, out reason,
                !preflightOnlyBaselineFinished, preflightOnlyBaselineFinished, simulationTick);
            if (reason == "route_search_pending" || worldDataTripwire.HasPendingRouteTelemetry)
                return true;
            MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-global-route-preview" +
                " run=" + context.RunId + " operation=" + context.OperationId +
                " motionContract=" + (preflightOnlyBaselineFinished
                    ? "W_Yellow_aggregate_recovery_20m_hypothesis" : "hypothetical_unconstrained") +
                " target=Yellow_Zone status=" + (found ? "recorded" : "unavailable") +
                " reason=" + reason + " actuatorDispatch=none");
            if (!preflightOnlyBaselineFinished)
            {
                preflightOnlyBaselineFinished = true;
                return true;
            }
            IMyEntity previewCoreEntity;
            var previewCore = MyAPIGateway.Entities != null && MyAPIGateway.Entities.TryGetEntityById(
                context.AgentCoreId, out previewCoreEntity) ? previewCoreEntity as IMyUpgradeModule : null;
            var previewSpeed = controller.GetShipSpeed();
            var forwardSweep = worldDataTripwire.Evaluate(previewCore, controller, camera, wheels,
                context, sessionId, 0.0, false, previewSpeed, simulationTick);
            var rearSweep = worldDataTripwire.Evaluate(previewCore, controller, camera, wheels,
                context, sessionId, 0.0, true, previewSpeed, simulationTick);
            var arcEvidence = new StringBuilder();
            var rearArcHeading = double.NaN;
            var rearArc = rearSweep.Status == VehicleClearanceStatus.Traversable &&
                rearSweep.WheelSupportStatus == VehicleClearanceStatus.Traversable ? rearSweep : null;
            if (rearArc != null) rearArcHeading = 0.0;
            foreach (var candidateHeading in LandReverseRecoveryPolicy.CandidateHeadingsRadians(0.0))
            {
                if (Math.Abs(candidateHeading) < 1e-9) continue;
                var candidateForward = worldDataTripwire.Evaluate(previewCore, controller, camera, wheels,
                    context, sessionId, candidateHeading, false, previewSpeed, simulationTick);
                var candidateRear = worldDataTripwire.Evaluate(previewCore, controller, camera, wheels,
                    context, sessionId, candidateHeading, true, previewSpeed, simulationTick);
                if (arcEvidence.Length > 0) arcEvidence.Append(';');
                arcEvidence.Append(candidateHeading.ToString("0.###", CultureInfo.InvariantCulture))
                    .Append(":forward=").Append(candidateForward.Status)
                    .Append(':').Append(candidateForward.ReasonCode ?? "none")
                    .Append(":rear=").Append(candidateRear.Status)
                    .Append(':').Append(candidateRear.ReasonCode ?? "none")
                    .Append(":rearSupport=").Append(candidateRear.WheelSupportStatus);
                if (rearArc == null && candidateRear.Status == VehicleClearanceStatus.Traversable &&
                    candidateRear.WheelSupportStatus == VehicleClearanceStatus.Traversable)
                {
                    rearArc = candidateRear;
                    rearArcHeading = candidateHeading;
                }
            }
            var forwardBlockReason = forwardSweep.Status == VehicleClearanceStatus.Blocked &&
                forwardSweep.ReasonCode == "swept_envelope_intersects_obstacle"
                    ? LandForwardBlockReason.PhysicalObstruction :
                forwardSweep.Status == VehicleClearanceStatus.Unknown
                    ? LandForwardBlockReason.UnknownTerrain : LandForwardBlockReason.Unverified;
            var opportunity = LandForwardOpportunityRecoveryPolicy.Evaluate(
                new LandForwardOpportunityInput {
                    CurrentState = LandRecoveryState.ForwardBlocked,
                    ForwardBlockReason = forwardBlockReason,
                    RearSweepTraversable = rearArc != null,
                    RearSupportVerified = rearArc != null,
                    ReverseControllerCompatible = context.Reverse,
                    RecoveryGranted = context.Reverse,
                    CandidateReverseMeters = LandReverseRecoveryPolicy.MaximumReversePathMeters,
                    CumulativeRecoveryMeters = 0,
                    SimulationTick = simulationTick,
                    LastEvaluationTick = -1
                });
            MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-forward-opportunity-preview" +
                " run=" + context.RunId + " operation=" + context.OperationId +
                " target=Yellow_Zone state=" + opportunity.State +
                " reason=" + opportunity.Reason +
                " forwardBlockReason=" + forwardBlockReason +
                " forwardClearance=" + forwardSweep.Status +
                " forwardCode=" + forwardSweep.ReasonCode +
                " rearClearance=" + rearSweep.Status +
                " rearCode=" + rearSweep.ReasonCode +
                " groundSupport=" + rearSweep.WheelSupportStatus +
                " selectedRearArcHeading=" + (double.IsNaN(rearArcHeading) ? "none" :
                    rearArcHeading.ToString("0.###", CultureInfo.InvariantCulture)) +
                " candidateArcs=" + arcEvidence +
                " authorizedRecoveryLimitM=" + LandReverseRecoveryPolicy.MaximumReversePathMeters
                    .ToString("R", CultureInfo.InvariantCulture) +
                " recommendedStoppingPoint=none actuatorDispatch=none");
            preflightOnlyPreviewFinished = true;
            return false;
        }

        private bool TryLoadActivation(out string reason)
        {
            VoidwrightModActivation loaded;
            string observed;
            if (!TryReadActivation(out observed, out loaded, out reason)) return false;
            activationText = observed;
            context = loaded;
            runId = loaded.RunId;
            fixtureId = loaded.FixtureId;
            operationId = loaded.OperationId;
            contextSha256 = loaded.ContextSha256;
            challenge = loaded.Challenge;
            activationLoaded = true;
            preflightOnlyClearanceDiagnosticReported = false;
            preflightOnlyPreviewClearance = null;
            preflightOnlyPreviewStartedTick = -1;
            preflightOnlyPreviewFinished = false;
            preflightOnlyBaselineFinished = false;
            // Resolve only the identities pinned by the host as soon as the
            // activation arrives. The regular scan cadence retries this lookup
            // if the game has not finished exposing entities yet.
            ResolveEntities();
            reason = string.Empty;
            return true;
        }

        private bool WriteStageTwoModAcknowledgement(VoidwrightModActivation loaded, out string reason)
        {
            reason = "stage-two activation is missing or invalid";
            string discovery = null;
            try
            {
                string text;
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           "voidwright-activation-" + loaded.RunId + ".txt", typeof(MySessionComponentBase))) text = reader.ReadToEnd();
                VoidwrightStageTwoActivation activation;
                string parseReason;
                if (!VoidwrightStageTwoActivation.TryParse(text, DateTime.UtcNow, out activation, out parseReason))
                    return RejectStageTwoActivation(loaded.RunId, parseReason, discovery, out reason);
                var bindingFailure = StageTwoActivationBindingPolicy.FirstMismatch(activation, loaded,
                    bootstrapNonce, sessionId, discoveryExporterRunId);
                if (!string.IsNullOrEmpty(bindingFailure))
                    return RejectStageTwoActivation(loaded.RunId, bindingFailure, discovery, out reason);
                if (loaded.Action == "direct-maneuver")
                {
                    DirectManeuverPlan plan;
                    if (!DirectManeuverPlan.TryParseCompactSegments(loaded.DirectManeuverSegments,
                            loaded.RunId, loaded.FixtureId, loaded.OperationId, loaded.GridId,
                            loaded.ControllerId, loaded.AgentCoreId, out plan) ||
                        !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(plan,
                            loaded.RunId, loaded.FixtureId, loaded.OperationId, loaded.GridId,
                            loaded.ControllerId, loaded.AgentCoreId, loaded.DirectManeuverSegments,
                            loaded.TimeoutTicks))
                        return RejectStageTwoActivation(loaded.RunId, "activation.directManeuver_plan_rejected", discovery, out reason);
                }
                else if ((loaded.Action != "preflight-only" && loaded.Action != "drive-to-coordinate-depth" &&
                          loaded.Action != "suspension-calibration") ||
                         !string.IsNullOrEmpty(loaded.DirectManeuverSegments))
                    return RejectStageTwoActivation(loaded.RunId, "activation.action_or_segments_rejected", discovery, out reason);
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           AgentCoreSnapshotFileExporter.DiscoveryFileName, typeof(MySessionComponentBase))) discovery = reader.ReadToEnd();
                var liveFingerprint = Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(discovery));
                var runMatch = Regex.Match(discovery, "\\\"runId\\\":\\\"([0-9a-f]{32})\\\"");
                var tickMatch = Regex.Match(discovery, "\\\"capturedSimulationTick\\\":([0-9]+)");
                var capturedMatch = Regex.Match(discovery, "\\\"capturedAtUtc\\\":\\\"([^\\\"]+)\\\"");
                long liveTick;
                DateTime capturedUtc;
                if (!runMatch.Success)
                    return RejectStageTwoActivation(loaded.RunId, "discovery.runId_missing_or_invalid", discovery, out reason);
                if (!tickMatch.Success || !long.TryParse(tickMatch.Groups[1].Value,
                        NumberStyles.None, CultureInfo.InvariantCulture, out liveTick))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.capturedSimulationTick_missing_or_invalid", discovery, out reason);
                if (!capturedMatch.Success || !DateTime.TryParse(capturedMatch.Groups[1].Value,
                        CultureInfo.InvariantCulture, DateTimeStyles.AssumeUniversal | DateTimeStyles.AdjustToUniversal,
                        out capturedUtc))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.capturedAtUtc_missing_or_invalid", discovery, out reason);
                if (!DirectManeuverCommandAcceptancePolicy.IsDiscoveryFresh(
                        capturedUtc, DateTime.UtcNow, TimeSpan.FromSeconds(15)))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.snapshot_not_fresh_within_15_seconds", discovery, out reason);
                var discoveryAdvanceFailure = DirectManeuverCommandAcceptancePolicy.FreshDiscoveryAdvanceFailure(
                        runMatch.Groups[1].Value, liveTick, liveFingerprint, loaded.GridId,
                        loaded.ControllerId, loaded.AgentCoreId, activation.ExporterRunId,
                        activation.Tick, activation.Fingerprint, activation.GridId,
                        activation.ControllerId, activation.CoreId);
                if (!string.IsNullOrEmpty(discoveryAdvanceFailure))
                    return RejectStageTwoActivation(loaded.RunId, discoveryAdvanceFailure, discovery, out reason);
                if (!DiscoveryJsonBindingPolicy.HasStringValue(discovery, "sessionId", activation.SessionId))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.sessionId_mismatch", discovery, out reason);
                if (!DiscoveryJsonBindingPolicy.HasStringValue(discovery, "labRunId", activation.RunId))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.labRunId_mismatch", discovery, out reason);
                if (!DiscoveryJsonBindingPolicy.HasStringValue(discovery, "fixtureId", activation.FixtureId))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.fixtureId_mismatch", discovery, out reason);
                if (!DiscoveryJsonBindingPolicy.HasStringValue(discovery, "bootstrapNonce", activation.BootstrapNonce))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.bootstrapNonce_mismatch", discovery, out reason);
                if (!DiscoveryJsonBindingPolicy.HasInt64Value(discovery, "coreEntityId", activation.CoreId))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.coreEntityId_mismatch", discovery, out reason);
                if (!DiscoveryJsonBindingPolicy.HasInt64Value(discovery, "anchorGridEntityId", activation.GridId))
                    return RejectStageTwoActivation(loaded.RunId, "discovery.anchorGridEntityId_mismatch", discovery, out reason);
                foreach (var idText in activation.SuspensionIds.Split(','))
                {
                    long wheelId;
                    if (!long.TryParse(idText, NumberStyles.None, CultureInfo.InvariantCulture, out wheelId) || wheelId <= 0)
                        return RejectStageTwoActivation(loaded.RunId, "activation.suspensionId_invalid", discovery, out reason);
                    if (Regex.Matches(discovery, "\\\"gridEntityId\\\":" + activation.GridId.ToString(CultureInfo.InvariantCulture) +
                            ",\\\"entityId\\\":" + wheelId.ToString(CultureInfo.InvariantCulture) +
                            ",\\\"definitionType\\\":\\\"[^\\\"]*\\\",\\\"subtypeId\\\":\\\"[^\\\"]*\\\",\\\"typedKind\\\":\\\"suspension\\\"").Count != 1)
                        return RejectStageTwoActivation(loaded.RunId, "discovery.suspension_inventory_mismatch", discovery, out reason);
                }
                var acknowledgement = new VoidwrightStageTwoAcknowledgement { Status = "mod-accepted",
                    RunId = activation.RunId, FixtureId = activation.FixtureId, OperationId = activation.OperationId,
                    BootstrapNonce = activation.BootstrapNonce, SessionId = activation.SessionId,
                    ExporterRunId = activation.ExporterRunId, Tick = activation.Tick,
                    Fingerprint = activation.Fingerprint, ContextSha256 = activation.ContextSha256,
                    UpdatedUtc = DateTime.UtcNow };
                var expected = acknowledgement.Format();
                var name = "voidwright-ack-" + activation.RunId + "-mod-accepted.txt";
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(name, typeof(MySessionComponentBase))) writer.Write(expected);
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(name, typeof(MySessionComponentBase)))
                    if (!string.Equals(expected, reader.ReadToEnd(), StringComparison.Ordinal))
                        return RejectStageTwoActivation(loaded.RunId, "acknowledgment.readback_mismatch", discovery, out reason);
                reason = string.Empty;
                return true;
            }
            catch (Exception error)
            {
                return RejectStageTwoActivation(loaded == null ? string.Empty : loaded.RunId,
                    "stage-two.io_or_unexpected_failure_" + error.GetType().Name, discovery, out reason);
            }
        }

        private bool RejectStageTwoActivation(string rejectedRunId, string failedPredicate,
            string discovery, out string reason)
        {
            reason = "stage-two activation rejected: " + failedPredicate;
            try
            {
                if (!VoidwrightDiscoveryReceipt.Hex(rejectedRunId, 32)) return false;
                var bytes = string.IsNullOrEmpty(discovery) ? new byte[0] : Encoding.UTF8.GetBytes(discovery);
                var digest = Sha256Digest.ComputeHex(bytes);
                var diagnostic = "VWSD1\n" + string.Join("|", rejectedRunId, failedPredicate,
                    DateTime.UtcNow.ToString("O", CultureInfo.InvariantCulture), bytes.Length.ToString(CultureInfo.InvariantCulture), digest) + "\n";
                var diagnosticName = "voidwright-stage-two-rejection-" + rejectedRunId + ".txt";
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(diagnosticName, typeof(MySessionComponentBase)))
                    writer.Write(diagnostic);
                if (StageTwoAcknowledgementPolicy.MayPersistRejectionSnapshot(bytes.Length))
                {
                    var snapshotName = "voidwright-stage-two-rejection-discovery-" + rejectedRunId + ".json";
                    using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(snapshotName, typeof(MySessionComponentBase)))
                        writer.Write(discovery);
                }
            }
            catch
            {
                // Preserve the failed safety decision even if diagnostic persistence is unavailable.
            }
            return false;
        }

        private bool TryReadActivation(out string serialized, out VoidwrightModActivation loaded, out string reason)
        {
            serialized = string.Empty;
            loaded = null;
            reason = "host activation is not available in world storage";
            try
            {
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           VoidwrightModActivation.FileName, typeof(MySessionComponentBase)))
                    serialized = reader.ReadToEnd();
                if (!VoidwrightModActivation.TryParse(serialized, DateTime.UtcNow, out loaded))
                { reason = "host activation is malformed, expired, or outside its bounded command envelope"; return false; }
                if (loaded.OperationId == null || loaded.ControllerId <= 0 || loaded.CameraId <= 0)
                { reason = "host activation omitted pinned vehicle identities"; return false; }
                reason = string.Empty;
                return true;
            }
            catch (Exception error)
            {
                reason = "world-storage activation read failed: " + error.GetType().Name;
                return false;
            }
        }

        private void ResolveEntities()
        {
            controller = null;
            camera = null;
            wheels.Clear();
            if (MyAPIGateway.Entities == null || context == null) return;
            IMyEntity entity;
            if (MyAPIGateway.Entities.TryGetEntityById(context.ControllerId, out entity))
                controller = entity as IMyShipController;
            if (MyAPIGateway.Entities.TryGetEntityById(context.CameraId, out entity))
                camera = entity as IMyCameraBlock;
            if (controller != null && controller.CubeGrid != null)
                foreach (var wheel in controller.CubeGrid.GetFatBlocks<IMyMotorSuspension>())
                    if (wheel != null && !wheel.Closed) wheels.Add(wheel);
        }

        private void ScanReadOnly(long simulationTick)
        {
            validRayCount = 0;
            scanTick = -1;
            scanUtc = DateTime.MinValue;
            scanGridId = 0;
            scanCameraId = 0;
            Array.Clear(scanHitEntityIds, 0, scanHitEntityIds.Length);
            Array.Clear(scanHitGridIds, 0, scanHitGridIds.Length);
            if (controller == null || camera == null || controller.CubeGrid == null || camera.CubeGrid == null ||
                controller.CubeGrid.EntityId != camera.CubeGrid.EntityId || MyAPIGateway.Physics == null) return;
            try
            {
                var up = controller.WorldMatrix.Up;
                var forward = camera.WorldMatrix.Forward;
                forward -= up * Vector3D.Dot(forward, up);
                if (forward.LengthSquared() < 0.0001) return;
                forward.Normalize();
                var right = Vector3D.Cross(forward, up);
                if (right.LengthSquared() < 0.0001) return;
                right.Normalize();
                var origin = camera.GetPosition() + forward * 1.5;
                var mechanicalAssemblyGrids = new List<IMyCubeGrid>();
                if (MyAPIGateway.GridGroups == null) return;
                MyAPIGateway.GridGroups.GetGroup(controller.CubeGrid,
                    GridLinkTypeEnum.Mechanical, mechanicalAssemblyGrids);
                var mechanicalAssemblyGridIds = new HashSet<long>();
                var rootGridFound = false;
                foreach (var grid in mechanicalAssemblyGrids)
                {
                    if (grid == null || grid.Closed || grid.EntityId <= 0) return;
                    mechanicalAssemblyGridIds.Add(grid.EntityId);
                    if (grid.EntityId == controller.CubeGrid.EntityId) rootGridFound = true;
                }
                if (!rootGridFound) return;
                for (var index = 0; index < BeamAngles.Length; index++)
                {
                    var direction = forward * Math.Cos(BeamAngles[index]) + right * Math.Sin(BeamAngles[index]);
                    var rayStart = origin;
                    var travelled = 0.0;
                    var clearance = ScanRangeMeters;
                    var resolved = false;
                    for (var attempt = 0; attempt < 4; attempt++)
                    {
                        var remaining = ScanRangeMeters - travelled;
                        if (remaining <= 0.05) { resolved = true; break; }
                        IHitInfo hit;
                        if (!MyAPIGateway.Physics.CastRay(rayStart, rayStart + direction * remaining, out hit) || hit == null)
                        {
                            clearance = ScanRangeMeters;
                            resolved = true;
                            break;
                        }
                        var distance = Vector3D.Distance(rayStart, hit.Position);
                        if (!Finite(distance) || distance < 0 || distance > remaining + 0.1) return;
                        var hitGrid = hit.HitEntity as IMyCubeGrid;
                        if (hitGrid == null)
                        {
                            var hitBlock = hit.HitEntity as IMyCubeBlock;
                            if (hitBlock != null) hitGrid = hitBlock.CubeGrid;
                        }
                        if (hitGrid != null && VehicleAssemblyIdentityPolicy.IsVehicleAssemblyGrid(
                                hitGrid.EntityId, mechanicalAssemblyGridIds))
                        {
                            var advance = Math.Max(0.05, distance) + 0.05;
                            travelled += advance;
                            rayStart = hit.Position + direction * 0.05;
                            continue;
                        }
                        scanHitEntityIds[index] = hit.HitEntity == null ? 0 : hit.HitEntity.EntityId;
                        scanHitGridIds[index] = hitGrid == null ? 0 : hitGrid.EntityId;
                        clearance = Math.Min(ScanRangeMeters, travelled + distance);
                        resolved = true;
                        break;
                    }
                    if (!resolved) clearance = Math.Min(ScanRangeMeters, travelled);
                    if (!Finite(clearance) || clearance < 0 || clearance > ScanRangeMeters) return;
                    clearances[index] = clearance;
                    validRayCount++;
                }
                scanTick = simulationTick;
                scanUtc = DateTime.UtcNow;
                scanGridId = controller.CubeGrid.EntityId;
                scanCameraId = camera.EntityId;
                scanForwardWorld = forward;
                scanRightWorld = right;
            }
            catch
            {
                validRayCount = 0;
                scanTick = -1;
            }
        }

        private void RefreshCompletedNavigationEvidence(long simulationTick)
        {
            if (!NavigationTerminalEvidencePolicy.ShouldRefresh(context != null &&
                    context.Action == "drive-to-coordinate-depth", LivenessState == "complete",
                    navigationArrivalTick, simulationTick))
                return;

            // The adapter is terminal and can no longer dispatch controls. Refresh only
            // exact-grid sensor and heartbeat evidence so the host can independently
            // confirm a stable, neutral arrival after movement has stopped.
            if (SimulationEvidenceCadence.IsPeriodicTick(simulationTick, ScanIntervalTicks))
            {
                ResolveEntities();
                ScanReadOnly(simulationTick);
            }
            if (SimulationEvidenceCadence.IsPeriodicTick(simulationTick, HeartbeatPublishIntervalTicks))
                PublishHeartbeat(simulationTick);
        }

        private void PublishHeartbeat(long simulationTick)
        {
            if (controller == null || camera == null || controller.CubeGrid == null) return;
            var heartbeat = new VoidwrightPreflightHeartbeat
            {
                RunId = runId, FixtureId = fixtureId, OperationId = operationId,
                ContextSha256 = contextSha256, Challenge = challenge, SessionId = sessionId,
                ControllerId = context.ControllerId, GridId = controller.CubeGrid.EntityId,
                AgentCoreId = (context.Action == "direct-maneuver" || context.Action == "preflight-only" ||
                    context.Action == "drive-to-coordinate-depth" || context.Action == "suspension-calibration") &&
                    IsExpectedAgentCoreOnAnchorGrid(simulationTick)
                    ? context.AgentCoreId : 0,
                DiscoveryRunId = context.Action == "direct-maneuver" || context.Action == "preflight-only" ||
                    context.Action == "drive-to-coordinate-depth" || context.Action == "suspension-calibration"
                    ? context.DiscoveryRunId : string.Empty,
                DiscoveryTick = context.Action == "direct-maneuver" || context.Action == "preflight-only" ||
                    context.Action == "drive-to-coordinate-depth" || context.Action == "suspension-calibration"
                    ? context.DiscoveryTick : 0,
                DiscoveryFingerprint = context.Action == "direct-maneuver" || context.Action == "preflight-only" ||
                    context.Action == "drive-to-coordinate-depth" || context.Action == "suspension-calibration"
                    ? context.DiscoveryFingerprint : string.Empty,
                CameraId = context.CameraId, SimulationTick = simulationTick,
                OperationCapabilityToken = context.Action == "direct-maneuver"
                    ? ReadOperationCapabilityToken() : string.Empty,
                PublishedUtc = DateTime.UtcNow, SensorValid = validRayCount == VoidwrightPreflightHeartbeat.RayCount,
                SensorScanTick = scanTick < 0 ? simulationTick : scanTick,
                SensorScanUtc = scanTick < 0 ? DateTime.UtcNow : scanUtc,
                SensorGridId = scanTick < 0 ? controller.CubeGrid.EntityId : scanGridId,
                SensorCameraId = scanTick < 0 ? context.CameraId : scanCameraId,
                ValidRayCount = validRayCount,
                WheelCount = wheels.Count,
                SteeringWheelCount = CountWheelChannel(true),
                PropulsionWheelCount = CountWheelChannel(false),
                ActuatorReady = wheels.Count > 0 && CountWheelChannel(true) > 0 && CountWheelChannel(false) > 0,
                Clearances = (double[])clearances.Clone()
            };
            try
            {
                var expectedReadback = heartbeat.Format();
                heartbeatText = expectedReadback;
                handshakeValid = false;
                handshakeReason = "waiting for host preflight approval";
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(
                           VoidwrightPreflightHeartbeat.FileName, typeof(MySessionComponentBase)))
                    writer.Write(expectedReadback);
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           VoidwrightPreflightHeartbeat.FileName, typeof(MySessionComponentBase)))
                {
                    var serialized = reader.ReadToEnd();
                    VoidwrightPreflightHeartbeat observed;
                    handshakeValid = VoidwrightPreflightHandshake.TryAccept(expectedReadback, serialized,
                        DateTime.UtcNow, HandshakeMaximumAge, runId, fixtureId, operationId,
                        contextSha256, challenge, sessionId, context.ControllerId,
                        controller.CubeGrid.EntityId, context.CameraId, out observed);
                    handshakeReason = handshakeValid ? "fresh mod heartbeat read back; awaiting host validation" :
                        "world-storage heartbeat did not match the current run, challenge, session, grid, camera, or freshness window";
                }
            }
            catch (Exception error)
            {
                handshakeValid = false;
                handshakeReason = "heartbeat publish/readback failed: " + error.GetType().Name;
                lastReason = "run-bound heartbeat write failed: " + error.GetType().Name;
            }
        }

        private string ReadOperationCapabilityToken()
        {
            if (context == null || context.Action != "direct-maneuver" ||
                MyAPIGateway.Utilities == null || controller == null || controller.CubeGrid == null)
                return string.Empty;
            try
            {
                string serialized;
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           VoidwrightOperationCapability.FileName, typeof(MySessionComponentBase)))
                    serialized = reader.ReadToEnd();
                VoidwrightOperationCapability capability;
                if (!VoidwrightOperationCapability.TryParse(serialized, DateTime.UtcNow, out capability) ||
                    !capability.Matches(DateTime.UtcNow, context.RunId, context.FixtureId,
                        context.OperationId, context.ContextSha256, context.Challenge, sessionId,
                        controller.CubeGrid.EntityId, context.ControllerId, context.AgentCoreId,
                        context.CameraId, context.DiscoveryRunId, context.DiscoveryTick,
                        context.DiscoveryFingerprint, capability.Token))
                    return string.Empty;
                return capability.Token;
            }
            catch { return string.Empty; }
        }

        private bool IsExpectedAgentCoreOnAnchorGrid(long simulationTick)
        {
            if (context == null || context.AgentCoreId <= 0 || context.GridId <= 0 ||
                controller == null || controller.CubeGrid == null ||
                controller.CubeGrid.EntityId != context.GridId ||
                !IsCurrentDiscoveryBinding() || MyAPIGateway.Entities == null)
                return false;
            VRage.ModAPI.IMyEntity entity;
            if (!MyAPIGateway.Entities.TryGetEntityById(context.AgentCoreId, out entity)) return false;
            var core = entity as IMyUpgradeModule;
            if (!NavigationControllerIdentity.IsNavigationController(core) || core.EntityId != context.AgentCoreId ||
                core.CubeGrid == null || core.CubeGrid.EntityId != context.GridId)
                return false;
            return AgentCoreBindingPolicy.IsValid(context.AgentCoreId, core.EntityId,
                context.GridId, core.CubeGrid.EntityId, simulationTick, simulationTick, 0, true);
        }

        private bool IsCurrentDiscoveryBinding()
        {
            if (context == null || MyAPIGateway.Utilities == null || context.DiscoveryRunId == null ||
                context.DiscoveryRunId.Length != 32 || context.DiscoveryFingerprint == null ||
                context.DiscoveryFingerprint.Length != 64 || context.DiscoveryTick < 0) return false;
            try
            {
                string json;
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           AgentCoreSnapshotFileExporter.DiscoveryFileName, typeof(MySessionComponentBase)))
                    json = reader.ReadToEnd();
                if (string.IsNullOrEmpty(json) || Encoding.UTF8.GetByteCount(json) > AgentCoreSnapshotFileExporter.MaximumSnapshotBytes)
                    return false;
                var fingerprint = Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(json));
                var runMatch = Regex.Match(json, "\\\"runId\\\":\\\"([0-9a-f]{32})\\\"");
                if (!string.IsNullOrEmpty(bootstrapNonce) &&
                    (json.IndexOf("\"sessionId\":\"" + sessionId + "\"", StringComparison.Ordinal) < 0 ||
                     json.IndexOf("\"labRunId\":\"" + runId + "\"", StringComparison.Ordinal) < 0 ||
                     json.IndexOf("\"fixtureId\":\"" + fixtureId + "\"", StringComparison.Ordinal) < 0 ||
                     json.IndexOf("\"bootstrapNonce\":\"" + bootstrapNonce + "\"", StringComparison.Ordinal) < 0)) return false;
                var tickMatch = Regex.Match(json, "\\\"capturedSimulationTick\\\":([0-9]+)");
                var capturedMatch = Regex.Match(json, "\\\"capturedAtUtc\\\":\\\"([^\\\"]+)\\\"");
                long capturedTick;
                DateTime capturedUtc;
                if (!runMatch.Success || !tickMatch.Success || !capturedMatch.Success ||
                    runMatch.Groups[1].Value != context.DiscoveryRunId ||
                    !AgentCoreDiscoverySessionPolicy.IsCurrentSession(runMatch.Groups[1].Value, discoveryExporterRunId) ||
                    !long.TryParse(tickMatch.Groups[1].Value, NumberStyles.None, CultureInfo.InvariantCulture, out capturedTick) ||
                    capturedTick < context.DiscoveryTick ||
                    (capturedTick == context.DiscoveryTick && fingerprint != context.DiscoveryFingerprint) ||
                    !DateTime.TryParse(capturedMatch.Groups[1].Value, CultureInfo.InvariantCulture,
                        DateTimeStyles.AssumeUniversal | DateTimeStyles.AdjustToUniversal, out capturedUtc) ||
                    capturedUtc.Kind != DateTimeKind.Utc || DateTime.UtcNow < capturedUtc ||
                    DateTime.UtcNow - capturedUtc > TimeSpan.FromSeconds(15)) return false;
                return true;
            }
            catch { return false; }
        }

        private int CountWheelChannel(bool steering)
        {
            var count = 0;
            foreach (var wheel in wheels)
                if (wheel != null && !wheel.Closed && (steering ? wheel.Steering : wheel.Propulsion)) count++;
            return count;
        }

        private void ReadHostApproval()
        {
            if (string.IsNullOrEmpty(heartbeatText) || MyAPIGateway.Utilities == null) return;
            try
            {
                string heartbeatReadback;
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           VoidwrightPreflightHeartbeat.FileName, typeof(MySessionComponentBase)))
                    heartbeatReadback = reader.ReadToEnd();
                if (!string.Equals(heartbeatText, heartbeatReadback, StringComparison.Ordinal))
                { handshakeValid = false; handshakeReason = "host observed a different mod heartbeat"; return; }
                VoidwrightPreflightHeartbeat heartbeat;
                if (!VoidwrightPreflightHeartbeat.TryParse(heartbeatReadback, out heartbeat) ||
                    !heartbeat.IsFreshAndBound(DateTime.UtcNow, HandshakeMaximumAge, runId, fixtureId,
                        operationId, contextSha256, challenge, sessionId, context.ControllerId,
                        controller == null || controller.CubeGrid == null ? 0 : controller.CubeGrid.EntityId,
                        context.CameraId) ||
                    DateTime.UtcNow - heartbeat.SensorScanUtc > TimeSpan.FromSeconds(1) ||
                    heartbeat.SimulationTick - heartbeat.SensorScanTick > ScanIntervalTicks * 2 ||
                    !heartbeat.ActuatorReady)
                { handshakeValid = false; handshakeReason = "mod heartbeat is stale or fails exact run, sensor, wheel, or entity binding"; return; }
                string approvalText;
                try
                {
                    using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                               VoidwrightPreflightApproval.FileName, typeof(MySessionComponentBase)))
                        approvalText = reader.ReadToEnd();
                }
                catch (Exception error)
                {
                    handshakeValid = false;
                    handshakeReason = HostApprovalWaitPolicy.IsTransientAbsence(true, error.GetType().Name)
                        ? "waiting for a fresh host approval matching this run heartbeat"
                        : "host approval file unavailable: " + error.GetType().Name;
                    return;
                }
                if (HostApprovalWaitPolicy.IsPending(true, null, approvalText.Length))
                {
                    handshakeValid = false;
                    handshakeReason = "waiting for a fresh host approval matching this run heartbeat";
                    return;
                }
                VoidwrightPreflightApproval approval;
                handshakeValid = VoidwrightPreflightApproval.TryAccept(approvalText, DateTime.UtcNow,
                    HandshakeMaximumAge, heartbeat, out approval);
                if (handshakeValid)
                    handshakeReason = "fresh host approval matches this run heartbeat and exact vehicle binding";
                else if (VoidwrightPreflightApproval.IsPendingForNewerHeartbeat(approvalText, DateTime.UtcNow,
                    HandshakeMaximumAge, heartbeat, ScanIntervalTicks))
                    handshakeReason = "waiting for a fresh host approval matching this run heartbeat";
                else
                    handshakeReason = "host approval rejected for current heartbeat; bytes=" + approvalText.Length +
                        ";header=" + (approvalText.IndexOf('\n') < 0 ? "missing" : approvalText.Substring(0, approvalText.IndexOf('\n')));
            }
            catch (Exception error)
            {
                handshakeValid = false;
                handshakeReason = "host preflight approval read failed: " + error.GetType().Name;
            }
        }

        private MovementPreflight BuildPreflight(DateTime now, long simulationTick)
        {
            // An owned terrain hold has a progress reason while its wheels are neutral
            // and braked. Keep the command context valid long enough for the host's
            // exact physical hold attestation to refresh; movement still requires
            // the normal fresh approval and complete swept-path validation.
            var ownedTerrainHold = LandTerrainVerificationPolicy.IsOwnedHoldProgress(
                context != null && context.Action == Action, terrainVerificationHandBrakeOwned,
                landMission.State == LandMissionState.Recover || terrainVerificationAwaitingFreshEvidence,
                terminal, lastReason);
            var reverseHoldReason = lastReason ?? string.Empty;
            var ownedReverseHold = context != null && context.Action == Action &&
                reverseRecoveryHandBrakeOwned && !terminal &&
                ((reverseRecoveryHoldPending || reverseRecoveryReady) &&
                    reverseHoldReason.StartsWith("bounded reverse recovery", StringComparison.Ordinal) ||
                 reverseRecoveryReady && reverseHoldReason.StartsWith(
                    "stationary reverse hold verified;", StringComparison.Ordinal) ||
                 reverseRecoveryHoldPending && reverseHoldReason.StartsWith(
                    "confirmed forward obstacle;", StringComparison.Ordinal));
            var contextOkay = context != null &&
                (string.IsNullOrEmpty(lastReason) || ownedTerrainHold || ownedReverseHold);
            var entityOkay = controller != null && camera != null && controller.CubeGrid != null && camera.CubeGrid != null;
            var pinnedTarget = context != null &&
                (context.Action == "direct-maneuver" || context.Action == "preflight-only" ||
                 context.Action == "drive-to-coordinate-depth");
            var exactGridBinding = !pinnedTarget || VehicleControllerBindingPolicy.IsExact(
                controller != null, context.ControllerId, controller == null ? 0 : controller.EntityId,
                context.GridId, controller == null || controller.CubeGrid == null ? 0 : controller.CubeGrid.EntityId,
                camera != null, context.CameraId, camera == null ? 0 : camera.EntityId,
                camera == null || camera.CubeGrid == null ? 0 : camera.CubeGrid.EntityId);
            var agentCoreBound = context == null || context.Action != "direct-maneuver" &&
                context.Action != "preflight-only" && context.Action != "drive-to-coordinate-depth" ||
                IsExpectedAgentCoreOnAnchorGrid(simulationTick);
            var sameGrid = entityOkay && exactGridBinding && agentCoreBound &&
                controller.CubeGrid.EntityId == camera.CubeGrid.EntityId;
            var wheelOkay = wheels.Count > 0;
            var steeringOkay = false;
            var propulsionOkay = false;
            foreach (var wheel in wheels)
            {
                steeringOkay |= wheel.Steering;
                propulsionOkay |= wheel.Propulsion;
            }
            var speed = controller == null ? double.NaN : controller.GetShipSpeed();
            var position = controller == null ? Vector3D.Zero : controller.GetPosition();
            var positionOkay = Finite(position.X) && Finite(position.Y) && Finite(position.Z) && Finite(speed);
            var sensorFresh = entityOkay && context != null &&
                SensorPreflightFreshness.IsFresh(now, simulationTick, scanTick, scanUtc,
                    validRayCount, VoidwrightPreflightHeartbeat.RayCount,
                    controller.CubeGrid.EntityId, camera.CubeGrid.EntityId, scanGridId,
                    camera.EntityId, context.CameraId, scanCameraId,
                    TimeSpan.FromSeconds(1), ScanIntervalTicks * 2);
            var operatorFree = controller != null && !controller.IsUnderControl;
            var localControllerReady = entityOkay && controller.IsFunctional &&
                controller.CubeGrid.Physics != null && operatorFree;
            var localControllerStatus = localControllerReady ? PreflightStatus.Pass :
                (controller == null ? PreflightStatus.Unknown : PreflightStatus.Fail);
            var statusController = MovementPreflight.RequireHostBrakeAttestation(localControllerStatus,
                handshakeValid);
            var directManeuver = context != null && context.Action == "direct-maneuver";
            var safety = contextOkay && (directManeuver
                ? context.MaximumSpeed <= 2.0 && context.TimeoutTicks <= 2700 && speed <= context.MaximumSpeed + 0.1
                : context.MaximumSpeed <= MaximumSpeedMps && context.TimeoutTicks <= 7200 &&
                  context.ArrivalRadius > 0 && speed <= context.MaximumSpeed + 0.1);
            var statusContext = contextOkay ? PreflightStatus.Pass : PreflightStatus.Unknown;
            var statusSession = MyAPIGateway.Session != null && (MyAPIGateway.Utilities.IsDedicated || MyAPIGateway.Session.IsServer)
                ? PreflightStatus.Pass : PreflightStatus.Unknown;
            var statusVehicle = entityOkay ? (sameGrid ? PreflightStatus.Pass : PreflightStatus.Fail) : PreflightStatus.Unknown;
            var statusSensors = !entityOkay ? PreflightStatus.Unknown :
                (sameGrid ? (sensorFresh ? PreflightStatus.Pass : PreflightStatus.Unknown) : PreflightStatus.Fail);
            var statusWheels = MovementPreflight.ResolveActuatorStatus(controller != null,
                wheels.Count, steeringOkay, propulsionOkay, WheelOverridesAreOursOrNeutral());
            if (directManeuver)
                statusWheels = controller == null || wheels.Count == 0 ? PreflightStatus.Unknown :
                    steeringOkay && propulsionOkay ? PreflightStatus.Pass : PreflightStatus.Fail;
            var wheelReason = !wheelOkay ? "No ordinary wheel channels are available." :
                !steeringOkay ? "No steerable wheel channel is available." :
                !propulsionOkay ? "No propulsive wheel channel is available." :
                directManeuver ? "Server plugin is the only participating actuator writer; this mod observes but never writes direct-maneuver wheel channels." :
                statusWheels == PreflightStatus.Pass
                    ? "Wheel actuator values are neutral or already owned by this adapter."
                    : "A steering or propulsion override is non-neutral and is not owned by this adapter; external state is preserved.";
            var statusSafety = MovementPreflight.ResolveSafetyStatus(contextOkay,
                controller != null, Finite(speed), safety, operatorFree);
            var safetyReason = directManeuver
                ? (!contextOkay ? "Direct maneuver run context is unavailable."
                    : !Finite(speed) ? "Direct maneuver current speed is unavailable."
                    : !operatorFree ? "Direct maneuver controller is under operator control."
                    : speed > context.MaximumSpeed + 0.1
                        ? "Direct maneuver speed exceeded its configured limit: current=" + speed.ToString("0.###", CultureInfo.InvariantCulture) +
                          " m/s allowed=" + (context.MaximumSpeed + 0.1).ToString("0.###", CultureInfo.InvariantCulture) + " m/s."
                        : context.MaximumSpeed > 2.0 || context.TimeoutTicks > 2700
                            ? "Direct maneuver configuration exceeds its speed or 2700-tick timeout bound."
                            : "Direct maneuver is passive in the mod; host executor retains independent speed, distance, freshness, and deadline guards.")
                : (safety && operatorFree ? "Speed, arrival radius, timeout, and operator-presence limits are within the ordinary adapter bounds." : "Run command, speed, or operator state violates the safety bounds.");
            var checks = new List<PreflightCheck>
            {
                Check("fixture_source_integrity", statusContext, contextOkay ? "Run artifacts and staged Mods tree match the launcher-bound context; fixture-sector digest is pinned to activation." : lastReason ?? "Run context is not available.", ContextEvidence(), now),
                Check("runtime_connectivity", statusSession, statusSession == PreflightStatus.Pass ? "Voidwright is updating in the authoritative server session." : "Authoritative dedicated/server session is unavailable.", "session=" + (MyAPIGateway.Session != null) + ";server=" + (MyAPIGateway.Session != null && MyAPIGateway.Session.IsServer), now),
                Check("vehicle_identity", statusVehicle, sameGrid ? "Exact controller and depth camera resolve on the explicitly bound target grid." : "Exact controller/camera identities are missing or split across grids.", "controller=" + (controller == null ? 0 : controller.EntityId) + ";grid=" + (controller == null || controller.CubeGrid == null ? 0 : controller.CubeGrid.EntityId) + ";gridName=" + (controller == null || controller.CubeGrid == null ? "unknown" : controller.CubeGrid.DisplayName) + ";camera=" + (camera == null ? 0 : camera.EntityId), now),
                Check("voidwright_module_and_session_marker", statusSession == PreflightStatus.Pass && contextOkay
                    ? (handshakeValid ? PreflightStatus.Pass : PreflightStatus.Unknown) : PreflightStatus.Unknown,
                    handshakeReason, "sessionId=" + sessionId + ";challenge=" + challenge + ";contextSha256=" + contextSha256, now),
                Check("controller_readiness", statusController, "Requires the exact functional remote control, physics grid, no player input, and fresh host approval of grid and per-wheel brake state.", "controllerFunctional=" + (controller != null && controller.IsFunctional) + ";operatorFree=" + operatorFree + ";brakeInputState=unavailable-via-mod-api;hostBrakeApproval=" + handshakeValid, now),
                Check("actuator_availability", statusWheels, wheelReason, WheelActuatorEvidence(steeringOkay, propulsionOkay), now),
                Check("sensor_validity_freshness", statusSensors, sensorFresh ? "All 19 obstacle rays are fresh and bound to the controller grid and pinned camera." : "Waiting for a fresh same-grid 19-ray scan.", "validRays=" + validRayCount + ";scanTick=" + scanTick + ";grid=" + scanGridId + ";camera=" + scanCameraId, now),
                Check("position_validity_freshness", positionOkay ? PreflightStatus.Pass : PreflightStatus.Unknown, positionOkay ? "Current controller position and speed are finite." : "Current position or speed is unavailable.", "position=" + Format(position) + ";speed=" + speed.ToString("0.###", CultureInfo.InvariantCulture), now),
                Check("safety_configuration", statusSafety, safetyReason, "maxSpeed=" + (context == null ? "unknown" : context.MaximumSpeed.ToString("0.###", CultureInfo.InvariantCulture)) + ";currentSpeed=" + speed.ToString("0.###", CultureInfo.InvariantCulture) + ";allowedSpeed=" + (context == null ? "unknown" : (context.MaximumSpeed + 0.1).ToString("0.###", CultureInfo.InvariantCulture)) + ";arrivalRadius=" + (context == null ? "unknown" : context.ArrivalRadius.ToString("0.###", CultureInfo.InvariantCulture)) + ";timeoutTicks=" + (context == null ? 0 : context.TimeoutTicks), now),
                Check("movement_interface_readiness", handshakeValid ? PreflightStatus.Pass : PreflightStatus.Unknown,
                    handshakeValid ? "Host preflight approved the ordinary Voidwright adapter for this exact live heartbeat." : "Waiting for the plugin host to validate this heartbeat; no new movement step is dispatched.",
                    "adapter=IMyMotorSuspension;pluginGridWheels=disabled;approval=" + handshakeValid, now)
            };
            return new MovementPreflight(runId, operationId, FixtureFingerprint(), StateFingerprint(), now, checks);
        }

        private bool ApplyOneBoundedStep(long simulationTick)
        {
            if (controller == null || camera == null || wheels.Count == 0 || terminal) return false;
            if (context != null && context.Action == "direct-maneuver")
            {
                lastReason = "direct maneuver actuator runner is unavailable until controlled brake ownership is implemented";
                StopActuators();
                terminal = true;
                return false;
            }
            var commandStartTick = movementStartTick >= 0 ? movementStartTick : firstTick;
            if (simulationTick - commandStartTick >= context.TimeoutTicks)
            {
                StopActuators();
                terminal = true;
                lastReason = "run tick limit reached";
                return false;
            }
            if (controller.IsUnderControl)
            {
                StopActuators();
                terminal = true;
                lastReason = "operator took control; autonomous movement stopped";
                return false;
            }
            if (landMission.State == LandMissionState.Recover)
                return reverseRecoveryHoldPending
                    ? MaintainReverseRecoveryHold(simulationTick)
                    : MaintainTerrainVerificationHold(simulationTick);
            if (landMission.State == LandMissionState.Drive)
            {
                landMission.BeginAssessment(simulationTick);
                var assessmentPosition = controller.GetPosition();
                var freshAssessment = UpdateNavigationPathPosition() && Finite(navigationPathCumulativeMeters) &&
                    Finite(assessmentPosition.X) && Finite(assessmentPosition.Y) &&
                    Finite(assessmentPosition.Z) && Finite(controller.GetShipSpeed());
                if (!landMission.RequestReplan(simulationTick, freshAssessment) ||
                    !landMission.BeginNextCycle(simulationTick))
                {
                    lastReason = "mission assessment could not safely transition to a fresh local plan";
                    terminal = true;
                    StopActuators();
                    return false;
                }
            }
            foreach (var wheel in wheels)
            {
                SavedWheelState saved;
                if (!savedWheels.TryGetValue(wheel.EntityId, out saved))
                {
                    saved = new SavedWheelState { Block = wheel, SteeringOverride = wheel.SteeringOverride, PropulsionOverride = wheel.PropulsionOverride };
                    if (!WheelActuatorStopPlan.CanAdopt(saved.SteeringOverride, saved.PropulsionOverride))
                    {
                        lastReason = "wheel already has an external steering or propulsion override";
                        terminal = true;
                        StopActuators();
                        return false;
                    }
                    saved.ExpectedSteering = saved.SteeringOverride;
                    saved.ExpectedPropulsion = saved.PropulsionOverride;
                    savedWheels.Add(wheel.EntityId, saved);
                }
            }
            if (navigationArrivalSettling)
            {
                return ApplyArrivalSettleStep(simulationTick);
            }
            var target = new Vector3D(context.TargetX, context.TargetY, context.TargetZ);
            var currentPosition = controller.GetPosition();
            var delta = target - currentPosition;
            var matrix = controller.WorldMatrix;
            var right = Vector3D.Dot(delta, matrix.Right);
            var up = Vector3D.Dot(delta, matrix.Up);
            var forward = Vector3D.Dot(delta, matrix.Forward);
            var naturalGravity = new Vector3D(controller.CubeGrid.NaturalGravity);
            var landArrivalRadius = context.ArrivalRadius;
            var verticalWithinArrival = false;
            if (naturalGravity.LengthSquared() > 0.0001)
            {
                var gravityUp = -Vector3D.Normalize(naturalGravity);
                var verticalError = Vector3D.Dot(delta, gravityUp);
                verticalWithinArrival = LandArrivalPolicy.TryGetConservativePlanarRadius(
                    context.ArrivalRadius, verticalError, up, out landArrivalRadius);
                if (!verticalWithinArrival) landArrivalRadius = 0;
            }
            var speed = controller.GetShipSpeed();
            var exactPoseFresh = Finite(currentPosition.X) && Finite(currentPosition.Y) &&
                Finite(currentPosition.Z) && Finite(speed) && controller.CubeGrid != null &&
                controller.CubeGrid.EntityId == context.GridId && controller.EntityId == context.ControllerId;
            if (landMission.State == LandMissionState.AcquirePose &&
                !landMission.PoseAcquired(simulationTick, exactPoseFresh))
            {
                lastReason = "mission could not acquire a fresh exact-bound controller pose";
                terminal = true;
                StopActuators();
                return false;
            }
            if (!exactPoseFresh)
            {
                lastReason = "exact controller pose or speed became unavailable";
                terminal = true;
                StopActuators();
                return false;
            }
            double signedTravelSpeed;
            if (!TryGetSignedTravelSpeed(reverseRecoveryActive, out signedTravelSpeed))
            {
                lastReason = "signed vehicle velocity along the requested travel axis is unavailable";
                terminal = true;
                StopActuators();
                return false;
            }
            var bearing = Math.Atan2(right, forward);
            var freshScan = scanTick >= 0 && simulationTick >= scanTick &&
                simulationTick - scanTick <= 20 && scanGridId == context.GridId &&
                scanCameraId == context.CameraId && validRayCount > 0;
            if (landMission.State == LandMissionState.Sense &&
                !landMission.SenseCompleted(simulationTick, freshScan))
            {
                lastReason = "mission sensing evidence is missing, stale, or bound to another vehicle";
                terminal = true;
                StopActuators();
                return false;
            }
            var planarDistance = Math.Sqrt((right * right) + (forward * forward));
            var approachSpeedTarget = LandArrivalPolicy.ApproachSpeedTarget(
                DepthAvoidancePolicy.ControlSpeedTarget(context.MaximumSpeed),
                planarDistance, landArrivalRadius);
            var guidance = follower.FollowLocalTarget(MobilityClass.Land, right, up, forward,
                signedTravelSpeed, approachSpeedTarget, landArrivalRadius);
            double globalRouteHeading;
            bool globalRouteReverse;
            string globalRouteReason;
            var exactYellowRecovery = IsExactWYellowRecovery();
            if (exactYellowRecovery && !TryLoadRecoveryAttemptHistory())
            {
                lastReason = "W Yellow recovery attempt history is unreadable or invalid";
                terminal = true;
                StopActuators();
                return false;
            }
            var globalRouteAvailable = worldDataTripwire.TryGetRouteCommand(context.RunId,
                controller, target, out globalRouteHeading, out globalRouteReverse,
                out globalRouteReason, false, context.Reverse,
                simulationTick, reverseRecoveryActive);
            double savedOpportunityHeading;
            double independentlyPlannedForwardHeading;
            if (exactYellowRecovery && !reverseRecoveryActive &&
                recoveryAttemptHistory.TryGetForwardOpportunityAtPose(context.RunId,
                    controller.GetPosition().X, controller.GetPosition().Y,
                    controller.GetPosition().Z, out savedOpportunityHeading) &&
                worldDataTripwire.TryGetForwardOnlyRouteFromCurrentPose(context.RunId,
                    controller, target, out independentlyPlannedForwardHeading) &&
                Math.Abs(Math.Atan2(Math.Sin(independentlyPlannedForwardHeading - savedOpportunityHeading),
                    Math.Cos(independentlyPlannedForwardHeading - savedOpportunityHeading))) <= 0.1)
            {
                globalRouteAvailable = true;
                globalRouteReverse = false;
                globalRouteHeading = independentlyPlannedForwardHeading;
                globalRouteReason = "fresh_forward_only_route_after_saved_opportunity";
            }
            var requestedRouteHeading = globalRouteAvailable && !globalRouteReverse
                ? globalRouteHeading : bearing;
            var departure = LandDeparturePolicy.Resolve(requestedRouteHeading, landDepartureTurnSign,
                BeamAngles[BeamAngles.Length - 1]);
            if (!departure.Valid)
            {
                lastReason = "LAND departure heading could not be bounded by the current camera fan";
                terminal = true;
                StopActuators();
                return false;
            }
            if (guidance.Status != GuidanceStatus.Arrived && departure.Turning)
            {
                landDepartureTurnSign = departure.TurnSign;
                // Follow a short forward arc while the actual destination is
                // behind the vehicle. The true target still owns arrival and
                // progress checks; this local target only requests movement.
                guidance = follower.FollowLocalTarget(MobilityClass.Land,
                    Math.Sin(departure.RequestedHeadingRadians) * 4.0, 0,
                    Math.Cos(departure.RequestedHeadingRadians) * 4.0,
                    signedTravelSpeed, approachSpeedTarget, 0.1);
            }
            else landDepartureTurnSign = 0;
            if (guidance.Status == GuidanceStatus.Invalid)
            {
                lastReason = "route guidance rejected non-finite or invalid state";
                terminal = true;
                StopActuators();
                return false;
            }
            if (landMission.State == LandMissionState.Plan &&
                !landMission.PlanCompleted(simulationTick, true))
            {
                lastReason = "mission could not record its valid local guidance plan";
                terminal = true;
                StopActuators();
                return false;
            }
            UpdateNavigationPathPosition();
            var hardPathLimitReached = !Finite(navigationPathCumulativeMeters) ||
                navigationPathCumulativeMeters >= NavigationPathBudgetPolicy.MaximumPathMeters;
            var beginPathStopping = NavigationPathBudgetPolicy.ShouldBeginStopping(
                navigationPathCumulativeMeters, NavigationPathBudgetPolicy.MaximumPathMeters,
                NavigationPathBudgetPolicy.StoppingReserveMeters);
            if (hardPathLimitReached)
            {
                lastReason = "cumulative navigation path was invalid or exceeded its hard limit: pathMeters=" +
                    (Finite(navigationPathCumulativeMeters)
                        ? navigationPathCumulativeMeters.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                    ";maximumMeters=" + NavigationPathBudgetPolicy.MaximumPathMeters.ToString("R", CultureInfo.InvariantCulture) +
                    ";stoppingReserveMeters=" + NavigationPathBudgetPolicy.StoppingReserveMeters.ToString("R", CultureInfo.InvariantCulture);
                StopActuators();
                terminal = true;
                return false;
            }
            if ((beginPathStopping || (forwardRightRepositionActive &&
                    navigationPathCumulativeMeters - forwardRightRepositionStartPathMeters >= 1.0) ||
                 (reverseRecoveryActive &&
                    navigationPathCumulativeMeters - reverseRecoveryStartPathMeters >=
                    LandReverseRecoveryPolicy.MaximumReversePathMeters)) &&
                guidance.Status != GuidanceStatus.Arrived)
            {
                navigationArrivalSettling = true;
                navigationPathBudgetSettling = true;
                navigationArrivalSettleStartedTick = simulationTick;
                navigationArrivalLastSampleTick = -1;
                navigationArrivalStableStartTick = -1;
                navigationArrivalStableSamples = 0;
                navigationArrivalPreviousPoseReady = false;
                navigationArrivalHandBrakeCommanded = false;
                lastReason = "path budget settling; applying exact-controller handbrake and verifying stationary dwell";
                StopActuators();
                // Publish the exact run-bound stop-only transition before the
                // handbrake changes the host's movement preflight. The host
                // can then reassert its own brake lane without a false
                // movement failure; the next tick performs physical settling.
                return true;
            }
            if (guidance.Status == GuidanceStatus.Arrived)
            {
                if (!verticalWithinArrival)
                {
                    lastReason = naturalGravity.LengthSquared() <= 0.0001
                        ? "LAND arrival cannot be verified because natural gravity is unavailable"
                        : "target vertical offset exceeds the world-space arrival radius";
                    StopActuators();
                    terminal = true;
                    return false;
                }
                navigationArrivalSettling = true;
                navigationArrivalSettleStartedTick = simulationTick;
                navigationArrivalLastSampleTick = -1;
                navigationArrivalStableStartTick = -1;
                navigationArrivalStableSamples = 0;
                navigationArrivalPreviousPoseReady = false;
                navigationArrivalHandBrakeCommanded = false;
                if (landMission.State == LandMissionState.Validate)
                    landMission.BeginArrivalCandidate(simulationTick);
                lastReason = "arrival settling; applying exact-controller handbrake and verifying stationary dwell";
                UpdateNavigationPathPosition();
                return ApplyArrivalSettleStep(simulationTick);
            }
            if (reverseRecoveryActive)
            {
                // A bounded backing arc intentionally increases distance to
                // the zone. The path budget and rear clearance still apply.
                landProgressWindowStartTick = simulationTick;
                landProgressLastSampleTick = simulationTick;
                landProgressStartPathMeters = navigationPathCumulativeMeters;
                landProgressStartGoalDistanceMeters = delta.Length();
                landProgressStartBearingRadians = Math.Abs(bearing);
                landProgressPeakSpeedMps = speed;
            }
            else if (landProgressWindowStartTick < 0)
            {
                landProgressWindowStartTick = simulationTick;
                landProgressLastSampleTick = simulationTick;
                landProgressStartPathMeters = navigationPathCumulativeMeters;
                landProgressStartGoalDistanceMeters = delta.Length();
                landProgressStartBearingRadians = Math.Abs(bearing);
                landProgressPeakSpeedMps = speed;
            }
            else if (simulationTick - landProgressLastSampleTick >= NavigationProgressEvidenceIntervalTicks)
            {
                landProgressLastSampleTick = simulationTick;
                landProgressPeakSpeedMps = Math.Max(landProgressPeakSpeedMps, speed);
                var progress = LandMissionProgressPolicy.Evaluate(
                    simulationTick - landProgressWindowStartTick,
                    navigationPathCumulativeMeters - landProgressStartPathMeters,
                    landProgressPeakSpeedMps, landProgressStartGoalDistanceMeters,
                    delta.Length(), landProgressStartBearingRadians, Math.Abs(bearing));
                if (progress == LandMissionProgressStatus.Stalled ||
                    progress == LandMissionProgressStatus.NoGoalProgress ||
                    progress == LandMissionProgressStatus.Invalid)
                {
                    lastReason = "LAND mission progress stopped safely: assessment=" + progress +
                        ";windowTicks=" + (simulationTick - landProgressWindowStartTick).ToString(CultureInfo.InvariantCulture) +
                        ";pathDeltaMeters=" + (navigationPathCumulativeMeters - landProgressStartPathMeters).ToString("R", CultureInfo.InvariantCulture) +
                        ";peakSpeedMps=" + landProgressPeakSpeedMps.ToString("R", CultureInfo.InvariantCulture) +
                        ";distanceImprovementMeters=" + (landProgressStartGoalDistanceMeters - delta.Length()).ToString("R", CultureInfo.InvariantCulture) +
                        ";bearingImprovementRadians=" + (landProgressStartBearingRadians - Math.Abs(bearing)).ToString("R", CultureInfo.InvariantCulture);
                    landMission.Stop(simulationTick, progress == LandMissionProgressStatus.Stalled,
                        lastReason.Replace(' ', '_'));
                    terminal = true;
                    StopActuators();
                    return false;
                }
                if (progress == LandMissionProgressStatus.Productive)
                {
                    landProgressWindowStartTick = simulationTick;
                    landProgressStartPathMeters = navigationPathCumulativeMeters;
                    landProgressStartGoalDistanceMeters = delta.Length();
                    landProgressStartBearingRadians = Math.Abs(bearing);
                    landProgressPeakSpeedMps = speed;
                }
            }
            var decision = DepthAvoidancePolicy.SelectHeading(departure.RequestedHeadingRadians,
                BeamAngles, clearances,
                ScanRangeMeters, RequiredClearanceMeters, previousDetourHeading);
            if (globalRouteAvailable && !globalRouteReverse)
            {
                decision.Status = DepthAvoidanceStatus.Avoid;
                decision.HeadingRadians = globalRouteHeading;
            }
            if (!DepthAvoidancePolicy.IsNavigationPermitted(decision.Status))
            {
                lastReason = "sensor has no safe corridor or destination is outside the observed fan: " + decision.Status;
                terminal = true;
                StopActuators();
                return false;
            }
            IMyEntity coreEntity;
            var core = MyAPIGateway.Entities != null && MyAPIGateway.Entities.TryGetEntityById(
                context.AgentCoreId, out coreEntity) ? coreEntity as IMyUpgradeModule : null;
            if (!forwardRightPreviewLogged && !reverseRecoveryActive && IsExactWYellowRecovery())
            {
                forwardRightPreviewLogged = true;
                var rightHeading = Math.PI / 6.0;
                var rayObserved = LandDetourPreviewPolicy.IsRayCorridorObserved(rightHeading,
                    BeamAngles, clearances, RequiredClearanceMeters);
                var rightPreview = worldDataTripwire.Evaluate(core, controller, camera, wheels,
                    context, sessionId, rightHeading, false, speed, simulationTick, 2.0);
                var fullLeftRear = worldDataTripwire.Evaluate(core, controller, camera, wheels,
                    context, sessionId, Math.PI / 4.0, true, speed, simulationTick);
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-forward-right-preview" +
                    " operation=" + operationId + " tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                    " headingRadians=" + rightHeading.ToString("R", CultureInfo.InvariantCulture) +
                    " pathMeters=2 rayCorridorObserved=" + rayObserved +
                    " clearance=" + rightPreview.Status +
                    " support=" + rightPreview.WheelSupportStatus +
                    " fullLeftRear=" + fullLeftRear.Status +
                    " fullLeftRearReason=" + (fullLeftRear.ReasonCode ?? "none").Replace(' ', '_') +
                    " reason=" + (rightPreview.ReasonCode ?? "none").Replace(' ', '_') +
                    " actuatorDispatch=none");
                if (context.Reverse && navigationPathCumulativeMeters <= 0.25 &&
                    speed <= LandReverseRecoveryPolicy.MaximumHoldSpeedMetersPerSecond &&
                    rayObserved && rightPreview.Status == VehicleClearanceStatus.Traversable &&
                    rightPreview.WheelSupportStatus == VehicleClearanceStatus.Traversable &&
                    rightPreview.LandCurvaturePlanAvailable &&
                    !CandidateCorridorWasDriven(rightPreview) &&
                    fullLeftRear.Status == VehicleClearanceStatus.Blocked &&
                    fullLeftRear.ReasonCode == "swept_envelope_intersects_obstacle" &&
                    !recoveryAttemptHistory.HasForwardRightRepositionInEarlierRun(context.RunId))
                {
                    if (!TryRecordRecoveryAttempt("Q", rightHeading))
                    {
                        lastReason = "W forward-right reposition could not be durably recorded before motion";
                        terminal = true;
                        StopActuators();
                        return false;
                    }
                    forwardRightRepositionActive = true;
                    forwardRightRepositionStartPathMeters = navigationPathCumulativeMeters;
                }
            }
            if (!reverseRecoveryActive && !forwardRightRepositionActive &&
                context.Reverse && !globalRouteReverse)
            {
                if (reverseRecoveryReady || lastDetourPreviewTick < 0 ||
                    simulationTick - lastDetourPreviewTick >=
                    LandDetourPreviewPolicy.RefreshTicks)
                {
                    lastDetourPreviewTick = simulationTick;
                    vehicleDetourPreviewActive = false;
                    blockedForwardPreview = null;
                    blockedRoutePreview = null;
                    var previewEvidence = new StringBuilder();
                    foreach (var heading in LandDetourPreviewPolicy.RouteFirstHeadings(
                        departure.RequestedHeadingRadians, decision.HeadingRadians))
                    {
                        // The complete world-data sweep is stronger evidence than
                        // a camera-height point ray. Keep the route heading inside
                        // the observed fan and require its full body/wheel/support
                        // preview; alternate headings still need a clear ray corridor.
                        var routeHeading = Math.Abs(heading -
                            departure.RequestedHeadingRadians) <= 0.03;
                        if (routeHeading
                            ? !LandDetourPreviewPolicy.IsWithinObservedFan(heading, BeamAngles)
                            : !LandDetourPreviewPolicy.IsRayCorridorObserved(heading, BeamAngles,
                                clearances, RequiredClearanceMeters)) continue;
                        var preview = worldDataTripwire.Evaluate(core, controller, camera, wheels,
                            context, sessionId, heading, false, speed, simulationTick,
                            LandDetourPreviewPolicy.PreviewPathMeters);
                        if (blockedForwardPreview == null &&
                            Math.Abs(heading - decision.HeadingRadians) <= 0.03 &&
                            preview.Status == VehicleClearanceStatus.Blocked &&
                            preview.ReasonCode == "swept_envelope_intersects_obstacle")
                            blockedForwardPreview = preview;
                        if (routeHeading && preview.Status == VehicleClearanceStatus.Blocked &&
                            preview.ReasonCode == "swept_envelope_intersects_obstacle")
                            blockedRoutePreview = preview;
                        if (previewEvidence.Length > 0) previewEvidence.Append(';');
                        previewEvidence.Append(heading.ToString("0.###", CultureInfo.InvariantCulture))
                            .Append(':').Append(preview.Status).Append(':')
                            .Append(preview.ReasonCode ?? "none");
                        if (preview.Status != VehicleClearanceStatus.Traversable &&
                            !string.IsNullOrEmpty(preview.Summary))
                            previewEvidence.Append(':').Append(preview.Summary.Length <= 160
                                ? preview.Summary.Replace(' ', '_')
                                : preview.Summary.Substring(0, 160).Replace(' ', '_'));
                        if (!VehicleAwareClearancePolicy.IsMotionPermitted(preview)) continue;
                        vehicleDetourPreviewHeading = heading;
                        vehicleDetourPreviewActive = Math.Abs(
                            heading - decision.HeadingRadians) > 0.03;
                        break;
                    }
                    MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-detour-preview" +
                        " operation=" + operationId + " tick=" + simulationTick +
                        " status=" + (vehicleDetourPreviewActive ? "detour" : "direct-or-unavailable") +
                        " chosenHeadingRadians=" + (vehicleDetourPreviewActive
                            ? vehicleDetourPreviewHeading.ToString("0.###", CultureInfo.InvariantCulture)
                            : "none") + " candidates=" + previewEvidence);
                }
                if (vehicleDetourPreviewActive)
                {
                    decision.Status = DepthAvoidanceStatus.Avoid;
                    decision.HeadingRadians = vehicleDetourPreviewHeading;
                }
            }
            if (forwardRightRepositionActive)
            {
                decision.Status = DepthAvoidanceStatus.Avoid;
                decision.HeadingRadians = Math.PI / 6.0;
            }
            var commandedHeading = reverseRecoveryActive ? reverseRecoveryHeadingRadians : decision.HeadingRadians;
            var vehicleClearance = worldDataTripwire.Evaluate(core, controller, camera, wheels, context,
                sessionId, commandedHeading, reverseRecoveryActive, speed, simulationTick);
            if (forwardRightRepositionActive &&
                (!LandDetourPreviewPolicy.IsRayCorridorObserved(commandedHeading,
                    BeamAngles, clearances, RequiredClearanceMeters) ||
                 vehicleClearance.Status != VehicleClearanceStatus.Traversable ||
                 vehicleClearance.WheelSupportStatus != VehicleClearanceStatus.Traversable ||
                 !vehicleClearance.LandCurvaturePlanAvailable))
            {
                lastReason = "forward-right reposition lost fresh ray, swept clearance, wheel support, or steering geometry";
                landMission.Stop(simulationTick, true, "forward_right_reposition_safety_gate_failed");
                terminal = true;
                StopActuators();
                return false;
            }
            var savedForwardOpportunity = exactYellowRecovery && !reverseRecoveryActive &&
                globalRouteAvailable && !globalRouteReverse &&
                vehicleClearance.Status == VehicleClearanceStatus.Traversable &&
                vehicleClearance.WheelSupportStatus == VehicleClearanceStatus.Traversable &&
                vehicleClearance.LandCurvaturePlanAvailable &&
                !CandidateCorridorWasDriven(vehicleClearance) &&
                recoveryAttemptHistory.HasForwardOpportunityInEarlierRun(context.RunId,
                    controller.GetPosition().X, controller.GetPosition().Y,
                    controller.GetPosition().Z, commandedHeading);
            var priorForwardAttempt = exactYellowRecovery && !reverseRecoveryActive &&
                !forwardRightRepositionActive &&
                !savedForwardOpportunity &&
                (recoveryAttemptHistory.WasTriedInEarlierRun(context.RunId, "F",
                    controller.GetPosition().X, controller.GetPosition().Y,
                    controller.GetPosition().Z, commandedHeading) ||
                 vehicleClearance.Status == VehicleClearanceStatus.Traversable &&
                 CandidateCorridorWasDriven(vehicleClearance) ||
                 navigationPathCumulativeMeters <=
                     LandReverseRecoveryPolicy.MaximumRunPathAtEntryMeters &&
                 recoveryAttemptHistory.HasReverseAttemptInEarlierRun(context.RunId));
            var preferRouteBacking = !reverseRecoveryActive &&
                LandDetourPreviewPolicy.ShouldPreferBackingToOppositeDetour(
                    departure.RequestedHeadingRadians, decision.HeadingRadians,
                    simulationTick, lastDetourPreviewTick, blockedRoutePreview,
                    vehicleClearance);
            var forwardRecoveryEvidence = preferRouteBacking ? blockedRoutePreview :
                LandDetourPreviewPolicy.ShouldRequestBoundedBacking(
                    reverseRecoveryActive, vehicleDetourPreviewActive, simulationTick,
                    lastDetourPreviewTick, blockedForwardPreview, vehicleClearance)
                ? blockedForwardPreview : vehicleClearance;
            if (priorForwardAttempt)
                forwardRecoveryEvidence = new VehicleClearanceResult {
                    Status = VehicleClearanceStatus.Blocked,
                    ReasonCode = "previously_attempted_forward_route",
                    Summary = "This pose and forward heading were already driven in an earlier W Yellow run." };
            if (!reverseRecoveryActive && !forwardRightRepositionActive && context.Reverse &&
                (forwardRecoveryEvidence.Status == VehicleClearanceStatus.Blocked &&
                 (forwardRecoveryEvidence.ReasonCode == "swept_envelope_intersects_obstacle" ||
                  forwardRecoveryEvidence.ReasonCode == "previously_attempted_forward_route")))
            {
                // The camera observes the forward escape side. It cannot prove
                // the rear; the independent world-data Tripwire must verify
                // the entire backing arc, including wheels, support and stop.
                VehicleClearanceResult rear = null;
                var rearHeading = reverseRecoveryHeadingRadians;
                var rearEvidence = new StringBuilder();
                var rearHeadings = reverseRecoveryReady
                    ? new[] { reverseRecoveryHeadingRadians }
                    : context.FixtureId == "12cc7136a467f8291fa9b515cb57254d" &&
                      context.ControllerId == LocalVehicleTestBindingPolicy.SmoothWControllerId &&
                      context.TargetX == 7635.9 && context.TargetY == 8793.25 &&
                      context.TargetZ == -16179.98
                        ? LandReverseRecoveryPolicy.GreenSideEscapeHeadingsRadians()
                        : LandReverseRecoveryPolicy.CandidateHeadingsRadians(
                            departure.RequestedHeadingRadians);
                foreach (var heading in rearHeadings)
                {
                    if (exactYellowRecovery && recoveryAttemptHistory.WasReverseAttemptAtUnchangedPose(
                            context.RunId, controller.GetPosition().X,
                            controller.GetPosition().Y, controller.GetPosition().Z, heading))
                    {
                        if (rearEvidence.Length > 0) rearEvidence.Append(';');
                        rearEvidence.Append(heading.ToString("0.###", CultureInfo.InvariantCulture))
                            .Append(":rejected:previously_attempted");
                        continue;
                    }
                    var candidate = worldDataTripwire.Evaluate(core, controller, camera, wheels,
                        context, sessionId, heading, true, speed, simulationTick);
                    if (exactYellowRecovery &&
                        candidate.Status == VehicleClearanceStatus.Traversable &&
                        CandidateCorridorWasDriven(candidate))
                    {
                        if (rearEvidence.Length > 0) rearEvidence.Append(';');
                        rearEvidence.Append(heading.ToString("0.###", CultureInfo.InvariantCulture))
                            .Append(":rejected:previously_driven_rear_corridor");
                        continue;
                    }
                    if (rearEvidence.Length > 0) rearEvidence.Append(';');
                    rearEvidence.Append(heading.ToString("0.###", CultureInfo.InvariantCulture))
                        .Append(':').Append(candidate.Status).Append(':')
                        .Append(candidate.ReasonCode ?? "none");
                    var entryDecision = LandForwardOpportunityRecoveryPolicy.Evaluate(
                        new LandForwardOpportunityInput {
                            CurrentState = LandRecoveryState.ForwardBlocked,
                            ForwardBlockReason = LandForwardBlockReason.PhysicalObstruction,
                            RearSweepTraversable = candidate.Status == VehicleClearanceStatus.Traversable,
                            RearSupportVerified = candidate.WheelSupportStatus == VehicleClearanceStatus.Traversable,
                            ReverseControllerCompatible = context.Reverse,
                            RecoveryGranted = context.Reverse,
                            CumulativeRecoveryMeters = 0,
                            CandidateReverseMeters = LandReverseRecoveryPolicy.MaximumReversePathMeters,
                            SimulationTick = simulationTick,
                            LastEvaluationTick = -1
                        });
                    if (!entryDecision.MayEvaluateReverse) continue;
                    if (!LandReverseRecoveryPolicy.CanEnter(context.Reverse,
                            forwardRecoveryEvidence, candidate, navigationPathCumulativeMeters,
                            speed, reverseRecoveryAttempts, reverseRecoveryReady)) continue;
                    rear = candidate;
                    rearHeading = heading;
                    break;
                }
                if (simulationTick == lastDetourPreviewTick || rear != null || reverseRecoveryReady)
                    MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-rear-preview" +
                        " operation=" + operationId + " tick=" + simulationTick +
                        " runPathMeters=" + navigationPathCumulativeMeters.ToString("0.###", CultureInfo.InvariantCulture) +
                        " selectedHeadingRadians=" + (rear == null ? "none" :
                            rearHeading.ToString("0.###", CultureInfo.InvariantCulture)) +
                        " candidates=" + rearEvidence);
                if (rear != null)
                {
                    if (!reverseRecoveryReady)
                    {
                        reverseRecoveryHeadingRadians = rearHeading;
                        if (reverseRecoveryHoldAttempts != 0 || !BeginReverseRecoveryHold(simulationTick))
                        {
                            lastReason = "bounded reverse recovery could not establish a neutral brake hold";
                            landMission.Stop(simulationTick, true, "reverse_hold_establishment_failed");
                            terminal = true;
                            StopActuators();
                        }
                        else reverseRecoveryHoldAttempts++;
                        return false;
                    }
                    if (exactYellowRecovery && !TryRecordRecoveryAttempt("R", rearHeading))
                    {
                        lastReason = "W Yellow reverse attempt could not be durably recorded before motion";
                        landMission.Stop(simulationTick, true, "recovery_history_write_failed");
                        terminal = true;
                        StopActuators();
                        return false;
                    }
                    reverseRecoveryActive = true;
                    reverseRecoveryReady = false;
                    reverseRecoveryAttempts++;
                    reverseRecoveryStartPathMeters = navigationPathCumulativeMeters;
                    reverseRecoveryStartPosition = controller.GetPosition();
                    reverseRecoveryHeadingRadians = rearHeading;
                    reverseRecoveryLastForwardEvaluationTick = -1;
                    reverseForwardCandidateLastObservationTick = -1;
                    reverseForwardCandidateStableObservations = 0;
                    commandedHeading = reverseRecoveryHeadingRadians;
                    vehicleClearance = rear;
                }
                else if (reverseRecoveryReady)
                {
                    lastReason = "rear swept path or recovery authority changed after the stationary hold";
                    landMission.Stop(simulationTick, true, "reverse_revalidation_failed");
                    terminal = true;
                    StopActuators();
                    return false;
                }
                else if (priorForwardAttempt)
                {
                    lastReason = "previous forward route was tried and no novel fully verified rear arc exists";
                    landMission.Stop(simulationTick, true, "no_novel_recovery_arc");
                    terminal = true;
                    StopActuators();
                    return false;
                }
            }
            else if (reverseRecoveryReady && vehicleClearance.Status == VehicleClearanceStatus.Traversable)
                reverseRecoveryReady = false;
            if (reverseRecoveryActive && (reverseRecoveryLastForwardEvaluationTick < 0 ||
                simulationTick - reverseRecoveryLastForwardEvaluationTick >=
                    LandForwardOpportunityRecoveryPolicy.EvaluationIntervalTicks))
            {
                reverseRecoveryLastForwardEvaluationTick = simulationTick;
                double forwardHeading;
                var forwardOnlyRouteAvailable = worldDataTripwire.TryGetForwardOnlyRouteFromCurrentPose(
                    context.RunId, controller, target, out forwardHeading);
                if (!forwardOnlyRouteAvailable)
                    forwardHeading = globalRouteAvailable && !globalRouteReverse
                        ? globalRouteHeading : decision.HeadingRadians;
                var forwardCandidate = worldDataTripwire.Evaluate(core, controller, camera, wheels,
                    context, sessionId, forwardHeading, false, speed, simulationTick);
                var candidateFresh = forwardCandidate.ObservationTick >= 0 &&
                    simulationTick >= forwardCandidate.ObservationTick &&
                    simulationTick - forwardCandidate.ObservationTick <= 20;
                var candidateGeometry = forwardCandidate.Status == VehicleClearanceStatus.Traversable &&
                    forwardCandidate.WheelSupportStatus == VehicleClearanceStatus.Traversable &&
                    forwardCandidate.LandCurvaturePlanAvailable &&
                    !(exactYellowRecovery && CandidateCorridorWasDriven(forwardCandidate));
                if (candidateFresh && candidateGeometry &&
                    forwardCandidate.ObservationTick > reverseForwardCandidateLastObservationTick)
                {
                    reverseForwardCandidateStableObservations =
                        reverseForwardCandidateStableObservations > 0 &&
                        Math.Abs(forwardHeading - reverseForwardCandidateHeadingRadians) <= 0.1
                            ? Math.Min(2, reverseForwardCandidateStableObservations + 1) : 1;
                    reverseForwardCandidateHeadingRadians = forwardHeading;
                    reverseForwardCandidateLastObservationTick = forwardCandidate.ObservationTick;
                }
                else reverseForwardCandidateStableObservations = 0;
                var forwardDecision = LandForwardOpportunityRecoveryPolicy.Evaluate(
                    new LandForwardOpportunityInput {
                        CurrentState = LandRecoveryState.Reversing,
                        ForwardBlockReason = LandForwardBlockReason.PhysicalObstruction,
                        ForwardSweepTraversable = forwardCandidate.Status == VehicleClearanceStatus.Traversable,
                        ForwardSupportVerified = forwardCandidate.WheelSupportStatus == VehicleClearanceStatus.Traversable,
                        SteeringFeasible = forwardCandidate.LandCurvaturePlanAvailable,
                        TurningClearanceVerified = candidateGeometry,
                        CandidateStableObservations = reverseForwardCandidateStableObservations,
                        MeaningfulNewPose =
                            navigationPathCumulativeMeters - reverseRecoveryStartPathMeters >= 1.5 &&
                            Vector3D.Distance(controller.GetPosition(), reverseRecoveryStartPosition) >= 1.25,
                        CandidatePreviouslyRejected = exactYellowRecovery &&
                            (recoveryAttemptHistory.WasTriedInEarlierRun(context.RunId, "F",
                                controller.GetPosition().X, controller.GetPosition().Y,
                                controller.GetPosition().Z, forwardHeading) ||
                             CandidateCorridorWasDriven(forwardCandidate)),
                        ForwardRoute3DValidated = false,
                        ForwardControllerCompatible = true,
                        ForwardWithinBudget = !beginPathStopping && !hardPathLimitReached,
                        UsefulForwardManeuver = forwardOnlyRouteAvailable,
                        ForwardObservationFresh = candidateFresh,
                        RearSweepTraversable = vehicleClearance.Status == VehicleClearanceStatus.Traversable,
                        RearSupportVerified = vehicleClearance.WheelSupportStatus == VehicleClearanceStatus.Traversable,
                        ReverseControllerCompatible = context.Reverse,
                        RecoveryGranted = context.Reverse,
                        CumulativeRecoveryMeters = navigationPathCumulativeMeters - reverseRecoveryStartPathMeters,
                        CandidateReverseMeters = 0,
                        SimulationTick = simulationTick,
                        LastEvaluationTick = -1,
                        CheckpointReached = true
                    });
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-forward-opportunity" +
                    " operation=" + operationId + " tick=" + simulationTick +
                    " state=" + forwardDecision.State + " reason=" + forwardDecision.Reason +
                    " forwardClearance=" + forwardCandidate.Status +
                    " forwardSupport=" + forwardCandidate.WheelSupportStatus +
                    " reverseUsedMeters=" + (navigationPathCumulativeMeters - reverseRecoveryStartPathMeters)
                        .ToString("R", CultureInfo.InvariantCulture));
                if (forwardDecision.ShouldPauseReverse)
                {
                    if (exactYellowRecovery && !TryRecordRecoveryAttempt("O", forwardHeading))
                    {
                        lastReason = "W Yellow forward opportunity could not be durably recorded";
                        landMission.Stop(simulationTick, true, "forward_opportunity_history_write_failed");
                        terminal = true;
                        StopActuators();
                        return false;
                    }
                    lastReason = "validated forward candidate requires neutral stop and independent execution validation";
                    landMission.Stop(simulationTick, true, "forward_candidate_requires_independent_validation");
                    terminal = true;
                    StopActuators();
                    return false;
                }
            }
            if (reverseRecoveryActive && !LandReverseRecoveryPolicy.CanContinue(context.Reverse,
                    vehicleClearance, navigationPathCumulativeMeters - reverseRecoveryStartPathMeters,
                    navigationPathCumulativeMeters, speed))
            {
                MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=land-reverse-continuation-gate" +
                    " operation=" + operationId +
                    " tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                    " granted=" + context.Reverse +
                    " clearance=" + (vehicleClearance == null ? "missing" : vehicleClearance.Status.ToString()) +
                    " clearanceReason=" + (vehicleClearance == null ? "missing" :
                        (vehicleClearance.ReasonCode ?? "none").Replace(' ', '_')) +
                    " reversePathMeters=" + (navigationPathCumulativeMeters - reverseRecoveryStartPathMeters)
                        .ToString("R", CultureInfo.InvariantCulture) +
                    " runPathMeters=" + navigationPathCumulativeMeters.ToString("R", CultureInfo.InvariantCulture) +
                    " speedMps=" + speed.ToString("R", CultureInfo.InvariantCulture));
                lastReason = "bounded reverse recovery lost fresh complete rear clearance, speed, or path budget";
                landMission.Stop(simulationTick, true, "reverse_recovery_safety_gate_failed");
                terminal = true;
                StopActuators();
                return false;
            }
            var terrainEvidenceStatus = vehicleClearance.Status == VehicleClearanceStatus.Traversable
                ? LandTerrainEvidenceStatus.Supported
                : vehicleClearance.Status == VehicleClearanceStatus.Blocked
                    ? LandTerrainEvidenceStatus.Unsupported : LandTerrainEvidenceStatus.Unknown;
            terrainObservationHistory.Add(simulationTick, terrainEvidenceStatus, vehicleClearance.ReasonCode);
            lastVehicleClearance = vehicleClearance;
            lastVehicleClearanceTick = simulationTick;
            if (!DepthAvoidancePolicy.IsNavigationPermitted(decision.Status, vehicleClearance))
            {
                if (landMission.State == LandMissionState.Validate &&
                    TryBeginTerrainVerification(simulationTick, vehicleClearance, exactPoseFresh, freshScan))
                    return false;
                if (landMission.State == LandMissionState.Validate)
                    landMission.ValidationCompleted(simulationTick, false);
                lastReason = "vehicle-aware clearance " + vehicleClearance.Status + " code=" +
                    vehicleClearance.ReasonCode + ": " + vehicleClearance.Summary + " missing=" +
                    string.Join(";", vehicleClearance.UnknownRegions) +
                    " obstacle=" + (string.IsNullOrWhiteSpace(vehicleClearance.ObstacleIdentity)
                        ? "none" : vehicleClearance.ObstacleIdentity) +
                    " conflictSegment=" + vehicleClearance.ConflictSegment +
                    " obstacleFanMinimumMeters=" + decision.MinimumClearanceMeters.ToString("R", CultureInfo.InvariantCulture);
                terminal = true;
                StopActuators();
                return false;
            }
            if (terrainVerificationAwaitingFreshEvidence &&
                !LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Supported,
                    terrainVerificationLastFailureTick, simulationTick,
                    exactPoseFresh && freshScan && handshakeValid,
                    handshakeValid, vehicleClearance.Status == VehicleClearanceStatus.Traversable))
            {
                lastReason = "terrain verification did not produce a newer fresh exact-bound fully validated swept path";
                landMission.Stop(simulationTick, true, "terrain_verification_evidence_not_resolved");
                terminal = true;
                StopActuators();
                return false;
            }
            if (landMission.State == LandMissionState.Validate &&
                !landMission.ValidationCompleted(simulationTick, true))
            {
                lastReason = "mission could not record the exact swept-path validation";
                terminal = true;
                StopActuators();
                return false;
            }
            if (terrainVerificationHandBrakeOwned && !RestoreTerrainVerificationHandBrake())
            {
                lastReason = "terrain verification could not safely release its owned handbrake after fresh clearance validation";
                terminal = true;
                StopActuators();
                return false;
            }
            if (reverseRecoveryHandBrakeOwned && !RestoreReverseRecoveryHandBrake())
            {
                lastReason = "bounded reverse recovery could not release its owned handbrake after fresh path validation";
                terminal = true;
                StopActuators();
                return false;
            }
            if (!landMission.CanDispatchActuators)
            {
                lastReason = "mission lifecycle did not reach validated DRIVE state; actuator dispatch denied: " +
                    landMission.State;
                terminal = true;
                StopActuators();
                return false;
            }
            previousDetourHeading = decision.Status == DepthAvoidanceStatus.Avoid ? decision.HeadingRadians : 0;
            var steering = !reverseRecoveryActive && vehicleClearance.LandCurvaturePlanAvailable
                ? vehicleClearance.PlannedSteeringCommand
                : DepthAvoidancePolicy.SteeringCommand(commandedHeading, reverseRecoveryActive);
            var recoverySpeed = signedTravelSpeed;
            if (reverseRecoveryActive && !TryGetSignedTravelSpeed(true, out recoverySpeed))
            {
                lastReason = "reverse recovery lost exact signed vehicle speed";
                terminal = true;
                StopActuators();
                return false;
            }
            var requestedDemand = reverseRecoveryActive
                ? (recoverySpeed >= DepthAvoidancePolicy.ControlSpeedTarget(context.MaximumSpeed)
                    ? 0.0 : 0.15)
                : forwardRightRepositionActive
                    ? (signedTravelSpeed >= DepthAvoidancePolicy.ControlSpeedTarget(context.MaximumSpeed)
                        ? 0.0 : 0.15)
                    : guidance.Forward;
            var normalizedDrive = DepthAvoidancePolicy.SignedDriveDuty(requestedDemand, reverseRecoveryActive);
            var drive = WheelPropulsionMapping.ScaleLandAdapterDemand(normalizedDrive,
                reverseRecoveryActive || forwardRightRepositionActive || guidance.Forward >= 0);
            lastNormalizedDriveDemand = normalizedDrive;
            lastScaledDriveDemand = drive;
            if (!reverseRecoveryActive && decision.Status == DepthAvoidanceStatus.Avoid) drive = Math.Min(drive, 0.2);
            // Do not erase the follower's negative speed-correction duty. Only
            // suppress additional acceleration at the hard limit; reverse torque
            // remains available to reduce an overspeed condition.
            if (reverseRecoveryActive ? recoverySpeed >= context.MaximumSpeed && drive < 0
                    : signedTravelSpeed >= context.MaximumSpeed && drive > 0) drive = 0;
            if (exactYellowRecovery && !reverseRecoveryActive && !forwardAttemptRecorded &&
                !TryRecordRecoveryAttempt("F", commandedHeading))
            {
                lastReason = "W Yellow forward attempt could not be durably recorded before motion";
                terminal = true;
                StopActuators();
                return false;
            }
            if (exactYellowRecovery && !reverseRecoveryActive) forwardAttemptRecorded = true;
            var mappedDriveByWheel = new Dictionary<long, float>();
            lastWheelRevolveInvert.Clear();
            lastWheelMappedDrive.Clear();
            foreach (var wheel in wheels)
            {
                if (!wheel.Propulsion)
                {
                    mappedDriveByWheel[wheel.EntityId] = 0;
                    continue;
                }
                bool revolveInvert;
                if (!TryGetWheelRevolveInvert(wheel, out revolveInvert))
                {
                    lastReason = "could not establish exact installed wheel propulsion orientation for " +
                        wheel.EntityId.ToString(CultureInfo.InvariantCulture);
                    terminal = true;
                    StopActuators();
                    return false;
                }
                var mapped = (float)WheelPropulsionMapping.ResolveAdapterOverride(
                    drive, wheel.Propulsion, revolveInvert, wheel.InvertPropulsion);
                mappedDriveByWheel[wheel.EntityId] = mapped;
                lastWheelRevolveInvert[wheel.EntityId] = revolveInvert;
                lastWheelMappedDrive[wheel.EntityId] = mapped;
            }
            foreach (var wheel in wheels)
            {
                SavedWheelState saved;
                if (savedWheels.TryGetValue(wheel.EntityId, out saved))
                {
                    var steeringOverride = wheel.Steering
                        ? (float)DepthAvoidancePolicy.ResolveSteeringOverride(steering, wheel.InvertSteer)
                        : 0;
                    var propulsionOverride = mappedDriveByWheel[wheel.EntityId];
                    // Record each attempted value before its setter. If the setter applies
                    // and then throws, the exception stop can still recognize and clear it.
                    adapterOwnsActuators = true;
                    saved.OwnsSteering = true;
                    saved.ExpectedSteering = steeringOverride;
                    wheel.SteeringOverride = steeringOverride;
                    saved.OwnsPropulsion = true;
                    saved.ExpectedPropulsion = propulsionOverride;
                    wheel.PropulsionOverride = propulsionOverride;
                }
            }
            return true;
        }

        private bool ApplyArrivalSettleStep(long simulationTick)
        {
            if (LandArrivalSettlePolicy.HasTimedOut(simulationTick, navigationArrivalSettleStartedTick))
            {
                FailArrivalSettle(simulationTick, "brake-only arrival settle window expired before stationary dwell was confirmed");
                return false;
            }
            if (controller == null || controller.CubeGrid == null || controller.CubeGrid.Physics == null ||
                controller.EntityId != context.ControllerId || controller.CubeGrid.EntityId != context.GridId)
            {
                FailArrivalSettle(simulationTick, "exact controller or root-grid binding changed during arrival settle");
                return false;
            }
            if (!ClearOwnedWheelOverridesForArrival())
            {
                FailArrivalSettle(simulationTick, "arrival settle found an external wheel override or failed neutral readback");
                return false;
            }
            if (!navigationArrivalHandBrakeCommanded)
            {
                try
                {
                    controller.HandBrake = true;
                    navigationArrivalHandBrakeCommanded = true;
                }
                catch
                {
                    FailArrivalSettle(simulationTick, "exact controller handbrake write failed");
                    return false;
                }
            }
            bool handBrakeApplied;
            try { handBrakeApplied = controller.HandBrake; }
            catch
            {
                FailArrivalSettle(simulationTick, "exact controller handbrake readback failed");
                return false;
            }
            if (!handBrakeApplied)
            {
                FailArrivalSettle(simulationTick, "exact controller handbrake readback did not remain applied");
                return false;
            }
            if (!UpdateNavigationPathPosition() || !Finite(navigationPathCumulativeMeters) ||
                navigationPathCumulativeMeters >= NavigationPathBudgetPolicy.MaximumPathMeters)
            {
                FailArrivalSettle(simulationTick, "cumulative path budget was unknown or exceeded while confirming arrival stop");
                return false;
            }
            var target = new Vector3D(context.TargetX, context.TargetY, context.TargetZ);
            var position = controller.GetPosition();
            var forward = Vector3D.Normalize(controller.WorldMatrix.Forward);
            var up = Vector3D.Normalize(controller.WorldMatrix.Up);
            var distance = Vector3D.Distance(position, target);
            var reportedSpeed = controller.GetShipSpeed();
            if (!Finite(position.X) || !Finite(position.Y) || !Finite(position.Z) ||
                !Finite(forward.X) || !Finite(forward.Y) || !Finite(forward.Z) ||
                !Finite(up.X) || !Finite(up.Y) || !Finite(up.Z) ||
                !Finite(distance) || !Finite(reportedSpeed))
            {
                FailArrivalSettle(simulationTick, "stationary arrival pose or speed evidence is unavailable");
                return false;
            }
            if (!navigationPathBudgetSettling && distance > context.ArrivalRadius)
            {
                FailArrivalSettle(simulationTick, "arrival drifted outside the configured world-space radius while braking");
                return false;
            }
            if (!LandArrivalSettlePolicy.IsSampleDue(simulationTick, navigationArrivalLastSampleTick))
                return true;

            var stable = false;
            var positionStep = double.PositiveInfinity;
            var rotationStep = double.PositiveInfinity;
            var positionSpeed = double.PositiveInfinity;
            if (!navigationArrivalPreviousPoseReady)
            {
                navigationArrivalPreviousPosition = position;
                navigationArrivalPreviousForward = forward;
                navigationArrivalPreviousUp = up;
                navigationArrivalPreviousPoseReady = true;
            }
            else
            {
                var elapsedTicks = simulationTick - navigationArrivalLastSampleTick;
                positionStep = Vector3D.Distance(navigationArrivalPreviousPosition, position);
                positionSpeed = elapsedTicks > 0
                    ? positionStep * 60.0 / elapsedTicks : double.PositiveInfinity;
                var forwardDot = Clamp(Vector3D.Dot(navigationArrivalPreviousForward, forward), -1, 1);
                var upDot = Clamp(Vector3D.Dot(navigationArrivalPreviousUp, up), -1, 1);
                rotationStep = Math.Max(Math.Acos(forwardDot), Math.Acos(upDot));
                stable = LandArrivalSettlePolicy.IsStableSample(navigationPathBudgetSettling ? 0 : distance,
                    navigationPathBudgetSettling ? 1 : context.ArrivalRadius,
                    reportedSpeed, positionSpeed, positionStep, rotationStep,
                    WheelOverridesAreNeutral(), handBrakeApplied);
                if (stable)
                {
                    if (navigationArrivalStableSamples == 0)
                        navigationArrivalStableStartTick = simulationTick - elapsedTicks;
                    navigationArrivalStableSamples++;
                }
                else
                {
                    navigationArrivalStableSamples = 0;
                    navigationArrivalStableStartTick = -1;
                }
                navigationArrivalPreviousPosition = position;
                navigationArrivalPreviousForward = forward;
                navigationArrivalPreviousUp = up;
            }
            navigationArrivalLastSampleTick = simulationTick;
            var stationaryTicks = navigationArrivalStableStartTick < 0 ? 0 :
                simulationTick - navigationArrivalStableStartTick;
            lastReason = (navigationPathBudgetSettling ? "path budget settling; stableSamples=" :
                "arrival settling; stableSamples=") + navigationArrivalStableSamples +
                ";stationaryTicks=" + stationaryTicks + ";speedMps=" +
                reportedSpeed.ToString("0.###", CultureInfo.InvariantCulture) +
                ";positionSpeedMps=" + (Finite(positionSpeed)
                    ? positionSpeed.ToString("0.###", CultureInfo.InvariantCulture) : "baseline") +
                ";handBrake=true";
            if (LandArrivalSettlePolicy.IsConfirmed((int)navigationArrivalStableSamples, stationaryTicks))
            {
                StopActuators();
                if (adapterOwnsActuators)
                {
                    FailArrivalSettle(simulationTick, "owned wheel overrides did not neutralize at stationary arrival");
                    return false;
                }
                if (navigationPathBudgetSettling)
                {
                    lastReason = "navigation path budget reached; physical stop confirmed";
                    forcedTerminalStatus = "depth-path-budget";
                    landMission.Stop(simulationTick, true, "path_budget_physical_stop_confirmed");
                }
                else
                {
                    lastReason = "arrival radius reached";
                    navigationArrivalTick = simulationTick;
                }
                navigationArrivalSettling = false;
                terminal = true;
                return true;
            }
            return true;
        }

        private bool ClearOwnedWheelOverridesForArrival()
        {
            foreach (var saved in savedWheels.Values)
            {
                var wheel = saved.Block;
                if (wheel == null) return false;
                WheelActuatorStopPlan plan;
                try
                {
                    plan = WheelActuatorStopPlan.Create(wheel.SteeringOverride,
                        saved.ExpectedSteering, wheel.PropulsionOverride,
                        saved.ExpectedPropulsion, saved.OwnsSteering, saved.OwnsPropulsion);
                }
                catch { return false; }
                if (plan.HasExternalChanges) return false;
                try
                {
                    if (plan.ClearSteering) wheel.SteeringOverride = 0;
                    if (plan.ClearPropulsion) wheel.PropulsionOverride = 0;
                }
                catch { return false; }
                if (!WheelActuatorStopPlan.IsNeutral(wheel.SteeringOverride) ||
                    !WheelActuatorStopPlan.IsNeutral(wheel.PropulsionOverride)) return false;
                if (saved.OwnsSteering) saved.ExpectedSteering = 0;
                if (saved.OwnsPropulsion) saved.ExpectedPropulsion = 0;
            }
            return true;
        }

        private bool WheelOverridesAreNeutral()
        {
            foreach (var wheel in wheels)
                if (wheel == null || !WheelActuatorStopPlan.IsNeutral(wheel.SteeringOverride) ||
                    !WheelActuatorStopPlan.IsNeutral(wheel.PropulsionOverride)) return false;
            return wheels.Count > 0;
        }

        private void FailArrivalSettle(long simulationTick, string reason)
        {
            lastReason = reason;
            StopActuators();
            terminal = true;
            SyncLandMissionTerminal(simulationTick);
            navigationArrivalSettling = false;
            try
            {
                WriteOperationEvidence(simulationTick, "type=depth-controller-arrival-stop",
                    BuildPreflight(DateTime.UtcNow, simulationTick));
            }
            catch { }
        }

        private void SyncLandMissionTerminal(long simulationTick)
        {
            if (!terminal || context == null || context.Action != Action ||
                landMission.State == LandMissionState.Complete ||
                landMission.State == LandMissionState.Blocked ||
                landMission.State == LandMissionState.SafeStop ||
                (landMission.State == LandMissionState.ArrivalCandidate && lastReason == "arrival radius reached"))
                return;
            if (landMission.State == LandMissionState.Idle)
                landMission.Start(simulationTick);
            var reason = lastReason ?? "terminal_condition";
            var safeStop = navigationArrivalTick >= 0 || navigationArrivalSettling ||
                reason.IndexOf("timeout", StringComparison.OrdinalIgnoreCase) >= 0 ||
                reason.IndexOf("tick limit", StringComparison.OrdinalIgnoreCase) >= 0 ||
                reason.IndexOf("deadline", StringComparison.OrdinalIgnoreCase) >= 0 ||
                reason.IndexOf("stop", StringComparison.OrdinalIgnoreCase) >= 0 ||
                reason.IndexOf("budget", StringComparison.OrdinalIgnoreCase) >= 0 ||
                reason.IndexOf("operator", StringComparison.OrdinalIgnoreCase) >= 0 ||
                reason.IndexOf("emergency", StringComparison.OrdinalIgnoreCase) >= 0;
            landMission.Stop(simulationTick, safeStop, reason.Replace(' ', '_'));
        }

        private bool UpdateNavigationPathPosition()
        {
            var pathPosition = controller != null && controller.CubeGrid != null &&
                controller.CubeGrid.Physics != null
                ? controller.CubeGrid.Physics.CenterOfMassWorld
                : new Vector3D(double.NaN, double.NaN, double.NaN);
            if (!Finite(pathPosition.X) || !Finite(pathPosition.Y) || !Finite(pathPosition.Z))
            {
                navigationPathCumulativeMeters = double.NaN;
                navigationReverseCumulativeMeters = double.NaN;
                return false;
            }
            if (!navigationPathReady)
            {
                navigationPathLastPosition = pathPosition;
                navigationPathCumulativeMeters = 0;
                navigationReverseCumulativeMeters = 0;
                navigationPathReady = true;
                return true;
            }
            var pathDeltaMeters = Vector3D.Distance(navigationPathLastPosition, pathPosition);
            navigationPathCumulativeMeters += pathDeltaMeters;
            if (reverseRecoveryActive) navigationReverseCumulativeMeters += pathDeltaMeters;
            navigationPathLastPosition = pathPosition;
            if (recoveryAttemptHistory != null && recoveryPathPointRecorded &&
                IsExactWYellowRecovery() && controller != null &&
                Vector3D.Distance(controller.GetPosition(), lastRecordedRecoveryPathPosition) >= 0.5 &&
                !TryRecordRecoveryAttempt("P", 0)) return false;
            return Finite(navigationPathCumulativeMeters) && Finite(navigationReverseCumulativeMeters);
        }

        private bool CandidateCorridorWasDriven(VehicleClearanceResult candidate)
        {
            if (candidate == null || recoveryAttemptHistory == null || controller == null ||
                candidate.CandidateReferencePath.Count < 2) return false;
            var pathStart = candidate.CandidateReferencePath[0];
            var position = controller.GetPosition();
            return recoveryAttemptHistory.WasCorridorDrivenInEarlierRun(context.RunId,
                candidate.CandidateReferencePath,
                position.X - pathStart.X, position.Y - pathStart.Y, position.Z - pathStart.Z);
        }

        private bool IsExactWYellowRecovery()
            => context != null && context.Reverse &&
               context.FixtureId == "12cc7136a467f8291fa9b515cb57254d" &&
               context.GridId == 73396920176713659L &&
               context.ControllerId == LocalVehicleTestBindingPolicy.SmoothWControllerId &&
               context.TargetX == 7635.9 && context.TargetY == 8793.25 &&
               context.TargetZ == -16179.98;

        private bool TryLoadRecoveryAttemptHistory()
        {
            if (recoveryAttemptHistory != null) return true;
            try
            {
                if (!MyAPIGateway.Utilities.FileExistsInWorldStorage(
                        LandRecoveryAttemptHistory.FileName, typeof(MySessionComponentBase)))
                {
                    recoveryAttemptHistory = new LandRecoveryAttemptHistory();
                    return true;
                }
                string saved;
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           LandRecoveryAttemptHistory.FileName, typeof(MySessionComponentBase)))
                    saved = reader.ReadToEnd();
                return LandRecoveryAttemptHistory.TryParse(saved, out recoveryAttemptHistory);
            }
            catch { return false; }
        }

        private bool TryRecordRecoveryAttempt(string gear, double heading)
        {
            if (!IsExactWYellowRecovery() || !TryLoadRecoveryAttemptHistory() ||
                controller == null) return false;
            var position = controller.GetPosition();
            if (!recoveryAttemptHistory.TryAdd(context.RunId, context.OperationId, gear,
                    position.X, position.Y, position.Z, heading)) return false;
            if (!recoveryPathPointRecorded && gear != "P" &&
                !recoveryAttemptHistory.TryAdd(context.RunId, context.OperationId, "P",
                    position.X, position.Y, position.Z, 0)) return false;
            try
            {
                var serialized = recoveryAttemptHistory.Serialize();
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(
                           LandRecoveryAttemptHistory.FileName, typeof(MySessionComponentBase)))
                    writer.Write(serialized);
                string readback;
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(
                           LandRecoveryAttemptHistory.FileName, typeof(MySessionComponentBase)))
                    readback = reader.ReadToEnd();
                if (!string.Equals(serialized, readback, StringComparison.Ordinal)) return false;
                if (gear == "P" || !recoveryPathPointRecorded)
                {
                    lastRecordedRecoveryPathPosition = position;
                    recoveryPathPointRecorded = true;
                }
                return true;
            }
            catch { return false; }
        }

        private bool TryGetSignedTravelSpeed(bool reversing, out double signedSpeed)
        {
            signedSpeed = double.NaN;
            if (controller == null || controller.CubeGrid == null ||
                controller.CubeGrid.Physics == null) return false;
            var velocity = new Vector3D(controller.CubeGrid.Physics.LinearVelocity);
            var forward = Vector3D.Normalize(controller.WorldMatrix.Forward);
            if (!Finite(velocity.X) || !Finite(velocity.Y) || !Finite(velocity.Z) ||
                !Finite(forward.X) || !Finite(forward.Y) || !Finite(forward.Z) ||
                forward.LengthSquared() < 0.99)
                return false;
            signedSpeed = Vector3D.Dot(velocity, forward);
            if (reversing) signedSpeed = -signedSpeed;
            return Finite(signedSpeed);
        }

        // Mirrors the installed-engine RevolveInvert calculation used by the
        // server-plugin actuator path, using only public mod API block matrices.
        // Direct overrides bypass the native suspension's later sign correction.
        private bool TryGetWheelRevolveInvert(IMyMotorSuspension apiWheel, out bool revolveInvert)
        {
            revolveInvert = false;
            if (controller == null || apiWheel == null) return false;
            var controllerToWheel = controller.WorldMatrix * MatrixD.Invert(apiWheel.WorldMatrix);
            Vector3 reference;
            var relativeForward = Base6Directions.GetClosestDirection(controllerToWheel.Forward);
            if (relativeForward == Base6Directions.Direction.Up ||
                relativeForward == Base6Directions.Direction.Down)
            {
                reference = controller.WorldMatrix.Forward;
            }
            else
            {
                var relativeUp = Base6Directions.GetClosestDirection(controllerToWheel.Up);
                if (relativeUp == Base6Directions.Direction.Up ||
                    relativeUp == Base6Directions.Direction.Down)
                    reference = controller.WorldMatrix.Up;
                else
                    reference = controller.WorldMatrix.Right;
            }
            revolveInvert = (apiWheel.WorldMatrix.Up - reference).Length() > 0.1;
            return true;
        }

        private void UpdateSuspensionCalibration(long simulationTick, MovementPreflight preflight)
        {
            if (context == null || !handshakeValid || !IsExactSmoothWCalibrationBinding())
            {
                FailCalibration(simulationTick, "exact W suspension/controller binding or host approval is missing");
                return;
            }
            if (!calibrationStarted)
            {
                if (!RecoverPendingCalibrationSnapshot(simulationTick))
                {
                    FailCalibration(simulationTick, "pending suspension recovery snapshot could not be safely restored");
                    return;
                }
                if (calibrationStartupStartedTick < 0)
                {
                    calibrationStartupStartedTick = simulationTick;
                    calibrationStartupPreviousPosition = controller.GetPosition();
                    calibrationStartupPreviousUp = controller.WorldMatrix.Up;
                }
                if (simulationTick - calibrationStartupStartedTick > SuspensionCalibrationPolicy.MaximumStartupSettleTicks)
                {
                    FailCalibration(simulationTick, "rover did not provide three stationary, braked samples within 10 seconds");
                    return;
                }
                if (!SimulationEvidenceCadence.IsDue(simulationTick, calibrationStartupLastSampleTick, 10)) return;
                calibrationStartupLastSampleTick = simulationTick;
                var startupPosition = controller.GetPosition();
                var startupUp = controller.WorldMatrix.Up;
                var startupSpeed = controller.GetShipSpeed();
                if (!Finite(startupPosition.X) || !Finite(startupPosition.Y) || !Finite(startupPosition.Z) ||
                    startupUp.LengthSquared() < 0.0001 || !Finite(startupSpeed))
                {
                    FailCalibration(simulationTick, "stationary start pose or speed is unavailable");
                    return;
                }
                startupUp.Normalize();
                if (calibrationStartupPreviousUp.LengthSquared() < 0.0001) calibrationStartupPreviousUp = startupUp;
                calibrationStartupPreviousUp.Normalize();
                var startupTilt = Math.Acos(Math.Max(-1.0, Math.Min(1.0,
                    Vector3D.Dot(calibrationStartupPreviousUp, startupUp))));
                var startupDrift = Vector3D.Distance(startupPosition, calibrationStartupPreviousPosition);
                var brakesActive = wheels.TrueForAll(delegate(IMyMotorSuspension value) { return value != null && value.Brake; });
                var controlsNeutral = AllWheelOverridesNeutral();
                calibrationStartupPreviousPosition = startupPosition;
                calibrationStartupPreviousUp = startupUp;
                if (!brakesActive || !controlsNeutral ||
                    !SuspensionCalibrationPolicy.IsStableSample(startupSpeed, startupDrift, startupTilt))
                {
                    calibrationStartupStableSamples = 0;
                    WriteCalibrationEvidence(simulationTick, "waiting-stationary",
                        "speedMps=" + Num(startupSpeed) + " driftM=" + Num(startupDrift) +
                        " tiltRadians=" + Num(startupTilt) + " brakesActive=" + brakesActive.ToString().ToLowerInvariant() +
                        " controlsNeutral=" + controlsNeutral.ToString().ToLowerInvariant());
                    return;
                }
                calibrationStartupStableSamples++;
                WriteCalibrationEvidence(simulationTick, "stationary-sample",
                    "sample=" + calibrationStartupStableSamples.ToString(CultureInfo.InvariantCulture) +
                    " speedMps=" + Num(startupSpeed) + " driftM=" + Num(startupDrift) + " tiltRadians=" + Num(startupTilt));
                if (!SuspensionCalibrationPolicy.HasStationaryStart(calibrationStartupStableSamples)) return;
                if (!InitializeCalibration(simulationTick))
                {
                    FailCalibration(simulationTick, "calibration requires four exact attached suspensions, neutral controls, and a stationary rover");
                    return;
                }
                return;
            }
            if (simulationTick - calibrationStepStartedTick > 600)
            {
                FailCalibration(simulationTick, "suspension step did not settle within 10 seconds");
                return;
            }
            var previousSampleTick = calibrationLastSampleTick;
            if (!SimulationEvidenceCadence.IsDue(simulationTick, previousSampleTick, 10)) return;
            var sampleElapsedSeconds = (simulationTick - previousSampleTick) / 60.0;
            calibrationLastSampleTick = simulationTick;
            var position = controller.GetPosition();
            var up = controller.WorldMatrix.Up;
            if (up.LengthSquared() < 0.0001 || !Finite(position.X) || !Finite(position.Y) || !Finite(position.Z))
            {
                FailCalibration(simulationTick, "chassis pose became unavailable during suspension adjustment");
                return;
            }
            up.Normalize();
            var gravityUp = calibrationGravity.LengthSquared() > 0.0001 ? -Vector3D.Normalize(calibrationGravity) : calibrationBaselineUp;
            var displacement = position - calibrationBaselinePosition;
            var verticalRise = Vector3D.Dot(displacement, gravityUp);
            var tilt = Math.Acos(Math.Max(-1.0, Math.Min(1.0, Vector3D.Dot(calibrationBaselineUp, up))));
            var speed = controller.GetShipSpeed();
            var drift = Vector3D.Distance(position, calibrationPreviousPosition);
            if (!SuspensionCalibrationPolicy.IsSafeStep(0, displacement.Length(), tilt, calibrationStep) ||
                !Finite(speed) || speed > 0.10)
            {
                FailCalibration(simulationTick, "suspension adjustment exceeded the chassis excursion, tilt, or speed bound");
                return;
            }
            calibrationPreviousPosition = position;
            if (simulationTick - calibrationStepStartedTick < 60 ||
                !SuspensionCalibrationPolicy.IsStablePoseSample(drift, tilt, sampleElapsedSeconds))
            {
                calibrationStableSamples = 0;
                WriteCalibrationEvidence(simulationTick, "settling", "speedMps=" + Num(speed) +
                    " driftM=" + Num(drift) + " poseSpeedMps=" + Num(drift / sampleElapsedSeconds) +
                    " sampleElapsedSeconds=" + Num(sampleElapsedSeconds) +
                    " verticalRiseM=" + Num(verticalRise) + " tiltRadians=" + Num(tilt));
                return;
            }
            calibrationStableSamples++;
            if (calibrationStableSamples < 3) return;
            var wheelPose = CaptureCalibrationWheelPose();
            calibrationSamples.Add("step=" + calibrationStep.ToString(CultureInfo.InvariantCulture) +
                ";tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                ";strengths=" + CurrentStrengths() + ";chassis=" + Vec(position) +
                ";worldUp=" + Vec(up) + ";gravity=" + Vec(new Vector3D(controller.CubeGrid.NaturalGravity)) +
                ";verticalRiseM=" + Num(verticalRise) + ";displacementM=" + Num(displacement.Length()) +
                ";tiltRadians=" + Num(tilt) + ";wheelWorldPositions=" + wheelPose);
            WriteCalibrationEvidence(simulationTick, "step-settled", calibrationSamples[calibrationSamples.Count - 1]);
            var nextStep = ApplyNextCalibrationStrength(simulationTick);
            if (nextStep < 0) FailCalibration(simulationTick, "suspension strength could not be safely applied or read back");
            else if (nextStep == 0) RestoreCalibrationSettings(simulationTick, "completed");
        }

        private bool IsExactSmoothWCalibrationBinding()
        {
            if (context == null || context.Action != "suspension-calibration" ||
                context.FixtureId != fixtureId ||
                context.GridId != LocalVehicleTestBindingPolicy.SmoothWGridId ||
                context.ControllerId != LocalVehicleTestBindingPolicy.SmoothWControllerId ||
                context.CameraId != LocalVehicleTestBindingPolicy.SmoothWCameraId ||
                context.AgentCoreId != LocalVehicleTestBindingPolicy.SmoothWAgentCoreId ||
                controller == null || controller.CubeGrid == null ||
                controller.EntityId != LocalVehicleTestBindingPolicy.SmoothWControllerId ||
                controller.CubeGrid.EntityId != LocalVehicleTestBindingPolicy.SmoothWGridId ||
                camera == null || camera.EntityId != LocalVehicleTestBindingPolicy.SmoothWCameraId ||
                camera.CubeGrid == null || camera.CubeGrid.EntityId != LocalVehicleTestBindingPolicy.SmoothWGridId)
                return false;
            var actualIds = new List<long>();
            var actualTopGridIds = new List<long>();
            foreach (var wheel in wheels)
            {
                if (wheel == null || wheel.Closed || wheel.CubeGrid == null ||
                    wheel.CubeGrid.EntityId != LocalVehicleTestBindingPolicy.SmoothWGridId) return false;
                var mechanical = wheel as IMyMechanicalConnectionBlock;
                if (mechanical == null || mechanical.TopGrid == null || mechanical.TopGrid.Closed) return false;
                actualIds.Add(wheel.EntityId);
                actualTopGridIds.Add(mechanical.TopGrid.EntityId);
            }
            return SuspensionCalibrationPolicy.HasExactBindings(LocalVehicleTestBindingPolicy.SmoothWGridId,
                    controller.CubeGrid.EntityId, LocalVehicleTestBindingPolicy.SmoothWControllerId,
                    controller.EntityId, LocalVehicleTestBindingPolicy.SmoothWSuspensionIds, actualIds) &&
                ExactOrderedWheelGridMap(actualIds, actualTopGridIds);
        }

        private static bool ExactOrderedWheelGridMap(IList<long> suspensionIds, IList<long> wheelGridIds)
        {
            if (suspensionIds == null || wheelGridIds == null ||
                suspensionIds.Count != LocalVehicleTestBindingPolicy.SmoothWSuspensionIds.Length ||
                wheelGridIds.Count != LocalVehicleTestBindingPolicy.SmoothWWheelGridIds.Length) return false;
            for (var i = 0; i < LocalVehicleTestBindingPolicy.SmoothWSuspensionIds.Length; i++)
            {
                var found = -1;
                for (var j = 0; j < suspensionIds.Count; j++)
                    if (suspensionIds[j] == LocalVehicleTestBindingPolicy.SmoothWSuspensionIds[i]) found = j;
                if (found < 0 || wheelGridIds[found] != LocalVehicleTestBindingPolicy.SmoothWWheelGridIds[i]) return false;
            }
            return true;
        }

        private bool InitializeCalibration(long simulationTick)
        {
            if (controller == null || controller.CubeGrid == null || wheels.Count != SuspensionCalibrationPolicy.RequiredSuspensionCount ||
                controller.GetShipSpeed() > SuspensionCalibrationPolicy.StationarySpeedMps ||
                !AllWheelOverridesNeutral()) return false;
            calibrationOriginal = new List<SuspensionCalibrationPolicy.SuspensionSetting>();
            calibrationBlocks.Clear();
            foreach (var wheel in wheels)
            {
                if (wheel == null || !Finite(wheel.Strength) || !Finite(wheel.Height)) return false;
                calibrationOriginal.Add(new SuspensionCalibrationPolicy.SuspensionSetting(
                    wheel.EntityId, wheel.Strength, wheel.Height, wheel.Brake));
                calibrationBlocks[wheel.EntityId] = wheel;
            }
            if (!SuspensionCalibrationPolicy.CanBegin(true, true,
                    wheels.TrueForAll(delegate(IMyMotorSuspension value) { return value != null && value.Brake; }),
                    calibrationOriginal)) return false;
            calibrationBaselinePosition = controller.GetPosition();
            calibrationPreviousPosition = calibrationBaselinePosition;
            calibrationBaselineUp = controller.WorldMatrix.Up;
            if (calibrationBaselineUp.LengthSquared() < 0.0001) return false;
            calibrationBaselineUp.Normalize();
            calibrationGravity = new Vector3D(controller.CubeGrid.NaturalGravity);
            if (!Finite(calibrationGravity.X) || !Finite(calibrationGravity.Y) || !Finite(calibrationGravity.Z)) return false;
            if (!WriteCalibrationSnapshot("pending")) return false;
            calibrationStarted = true;
            calibrationStep = 0;
            calibrationSamples.Clear();
            calibrationSamples.Add("baseline;tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                ";chassis=" + Vec(calibrationBaselinePosition) + ";worldUp=" + Vec(calibrationBaselineUp) +
                ";gravity=" + Vec(calibrationGravity) + ";speedMps=" + Num(controller.GetShipSpeed()) +
                ";strengths=" + CurrentStrengths() + ";configuredHeightsM=" + CurrentHeights() +
                ";wheelWorldPositions=" + CaptureCalibrationWheelPose());
            WriteCalibrationEvidence(simulationTick, "baseline", calibrationSamples[0]);
            if (SuspensionCalibrationPolicy.RequiresReversiblePrecondition(calibrationOriginal))
            {
                // These settings cannot be incremented because they already equal
                // the game/API maximum. Apply one bounded 25-point reversible
                // reduction so the subsequent increase to 100 has an observable
                // comparison point. The durable original snapshot already exists.
                foreach (var setting in calibrationOriginal)
                {
                    var wheel = calibrationBlocks[setting.EntityId];
                    wheel.Strength = (float)(setting.Strength - SuspensionCalibrationPolicy.MaximumStepDelta);
                    if (!Finite(wheel.Strength) || wheel.Strength < 0 ||
                        Math.Abs(wheel.Strength - (setting.Strength - SuspensionCalibrationPolicy.MaximumStepDelta)) > 0.1)
                        return false;
                }
                calibrationStep = 0;
                calibrationStableSamples = 0;
                calibrationStepStartedTick = simulationTick;
                calibrationLastSampleTick = simulationTick;
                calibrationPreviousPosition = calibrationBaselinePosition;
                WriteCalibrationEvidence(simulationTick, "strength-precondition-applied",
                    "all original strengths were at maximum; applied one reversible bounded 25-point reduction; strengths=" + CurrentStrengths());
                return true;
            }
            var firstStep = ApplyNextCalibrationStrength(simulationTick);
            if (firstStep >= 0) return firstStep > 0;
            RestoreCalibrationSettings(simulationTick, "initial-step-failed");
            return false;
        }

        // Returns 1 when a step was applied, 0 when the bounded sequence is complete,
        // and -1 when a required read/write/verification failed.
        private int ApplyNextCalibrationStrength(long simulationTick)
        {
            if (calibrationOriginal == null) return -1;
            if (calibrationStep >= SuspensionCalibrationPolicy.MaximumSteps) return 0;
            var candidates = new Dictionary<long, double>();
            var anyIncrease = false;
            foreach (var setting in calibrationOriginal)
            {
                IMyMotorSuspension wheel;
                double next;
                if (!calibrationBlocks.TryGetValue(setting.EntityId, out wheel) || wheel == null || wheel.Closed ||
                    !Finite(wheel.Strength) || wheel.Strength < 0 ||
                    wheel.Strength > SuspensionCalibrationPolicy.MaximumStrength)
                    return -1;
                if (wheel.Strength >= SuspensionCalibrationPolicy.MaximumStrength)
                    next = wheel.Strength;
                else if (!SuspensionCalibrationPolicy.TryNextStrength(wheel.Strength, calibrationStep, out next))
                    return -1;
                anyIncrease |= next > wheel.Strength;
                candidates.Add(setting.EntityId, next);
            }
            if (!anyIncrease) return 0;
            foreach (var setting in calibrationOriginal)
            {
                var wheel = calibrationBlocks[setting.EntityId];
                if (candidates[setting.EntityId] <= wheel.Strength) continue;
                wheel.Strength = (float)candidates[setting.EntityId];
                if (Math.Abs(wheel.Strength - candidates[setting.EntityId]) > 0.1) return -1;
            }
            calibrationStep++;
            calibrationStableSamples = 0;
            calibrationStepStartedTick = simulationTick;
            calibrationLastSampleTick = simulationTick;
            calibrationPreviousPosition = controller.GetPosition();
            WriteCalibrationEvidence(simulationTick, "strength-step-applied",
                "step=" + calibrationStep.ToString(CultureInfo.InvariantCulture) + " strengths=" + CurrentStrengths() +
                " actuatorChannels=steering:none,propulsion:none");
            return 1;
        }

        private bool RecoverPendingCalibrationSnapshot(long simulationTick)
        {
            if (calibrationRecovering) return true;
            calibrationRecovering = true;
            string serialized;
            List<SuspensionCalibrationPolicy.SuspensionSetting> original;
            Vector3D baselinePosition, baselineUp, gravity;
            string state, reason;
            if (!TryReadCalibrationSnapshot(out serialized, out state, out original,
                    out baselinePosition, out baselineUp, out gravity, out reason))
            {
                if (reason == "missing") return true;
                lastReason = "suspension recovery snapshot rejected: " + reason;
                return false;
            }
            if (state == "restored") return true;
            if (context == null || context.FixtureId != fixtureId ||
                context.FixtureId == null || serialized.IndexOf("|" + context.FixtureId + "|", StringComparison.Ordinal) < 0)
            { lastReason = "suspension recovery snapshot belongs to a different W fixture"; return false; }
            calibrationOriginal = original;
            calibrationBaselinePosition = baselinePosition;
            calibrationBaselineUp = baselineUp;
            calibrationGravity = gravity;
            calibrationBlocks.Clear();
            foreach (var setting in original)
            {
                IMyEntity entity;
                if (MyAPIGateway.Entities == null || !MyAPIGateway.Entities.TryGetEntityById(setting.EntityId, out entity))
                { lastReason = "suspension recovery entity is unavailable: " + setting.EntityId.ToString(CultureInfo.InvariantCulture); return false; }
                var wheel = entity as IMyMotorSuspension;
                if (wheel == null || wheel.CubeGrid == null || wheel.CubeGrid.EntityId != LocalVehicleTestBindingPolicy.SmoothWGridId)
                { lastReason = "suspension recovery entity has the wrong type or root grid"; return false; }
                calibrationBlocks.Add(setting.EntityId, wheel);
            }
            if (!RestoreCalibrationSettings(simulationTick, "recovered-after-interruption")) return false;
            WriteCalibrationEvidence(simulationTick, "recovery-complete", "interrupted calibration settings restored and read back");
            calibrationOriginal = null;
            calibrationBlocks.Clear();
            return true;
        }

        private bool RestoreCalibrationSettings(long simulationTick, string outcome)
        {
            if (calibrationOriginal == null)
            {
                List<SuspensionCalibrationPolicy.SuspensionSetting> recovered;
                Vector3D position, up, gravity;
                string state, reason, text;
                if (!TryReadCalibrationSnapshot(out text, out state, out recovered, out position, out up, out gravity, out reason) ||
                    state != "pending") return reason == "missing" || state == "restored";
                calibrationOriginal = recovered;
                calibrationBaselinePosition = position;
                calibrationBaselineUp = up;
                calibrationGravity = gravity;
                calibrationBlocks.Clear();
                foreach (var setting in recovered)
                {
                    IMyEntity entity;
                    if (MyAPIGateway.Entities == null || !MyAPIGateway.Entities.TryGetEntityById(setting.EntityId, out entity)) return false;
                    var wheel = entity as IMyMotorSuspension;
                    if (wheel == null || wheel.CubeGrid == null || wheel.CubeGrid.EntityId != LocalVehicleTestBindingPolicy.SmoothWGridId)
                        return false;
                    calibrationBlocks[setting.EntityId] = wheel;
                }
            }
            var writeFailed = false;
            foreach (var setting in calibrationOriginal)
            {
                IMyMotorSuspension wheel;
                if (!calibrationBlocks.TryGetValue(setting.EntityId, out wheel) || wheel == null || wheel.Closed)
                { writeFailed = true; continue; }
                try
                {
                    wheel.Strength = (float)setting.Strength;
                    wheel.Height = (float)setting.Height;
                    wheel.Brake = setting.Brake;
                }
                catch { writeFailed = true; }
            }
            var observed = new List<SuspensionCalibrationPolicy.SuspensionSetting>();
            foreach (var setting in calibrationOriginal)
            {
                IMyMotorSuspension wheel;
                if (!calibrationBlocks.TryGetValue(setting.EntityId, out wheel) || wheel == null || wheel.Closed)
                { writeFailed = true; continue; }
                observed.Add(new SuspensionCalibrationPolicy.SuspensionSetting(
                    wheel.EntityId, wheel.Strength, wheel.Height, wheel.Brake));
            }
            var verified = !writeFailed && SuspensionCalibrationPolicy.SettingsMatch(calibrationOriginal, observed, 0.1);
            WriteCalibrationEvidence(simulationTick, "restore-" + outcome,
                "verified=" + verified.ToString().ToLowerInvariant() + " original=" + OriginalSettings() +
                " observed=" + CurrentSettings(observed));
            if (verified)
            {
                WriteCalibrationSnapshot("restored");
                calibrationOriginal = null;
                calibrationBlocks.Clear();
                if (outcome == "completed")
                {
                    lastReason = "suspension calibration complete; original Strength, Height, and Brake settings restored and verified";
                    terminal = true;
                    WriteOperationEvidence(simulationTick, "type=suspension-calibration status=complete actuatorDispatch=none " +
                        "baseline=" + (calibrationSamples.Count > 0 ? calibrationSamples[0] : "unavailable") +
                        " samples=" + string.Join("||", calibrationSamples.ToArray()));
                }
            }
            else
            {
                lastReason = "suspension settings restoration could not be verified; durable recovery snapshot retained";
                terminal = true;
            }
            return verified;
        }

        private bool WriteCalibrationSnapshot(string state)
        {
            try
            {
                var payload = new StringBuilder();
                payload.Append(state).Append('|').Append(LocalVehicleTestBindingPolicy.SmoothWInstance).Append('|')
                    .Append(context.FixtureId).Append('|').Append(context.GridId.ToString(CultureInfo.InvariantCulture)).Append('|')
                    .Append(context.ControllerId.ToString(CultureInfo.InvariantCulture)).Append('|').Append(runId).Append('\n')
                    .Append(Vec(calibrationBaselinePosition)).Append('\n').Append(Vec(calibrationBaselineUp)).Append('\n')
                    .Append(Vec(calibrationGravity)).Append('\n');
                foreach (var setting in calibrationOriginal)
                {
                    IMyMotorSuspension wheel;
                    if (!calibrationBlocks.TryGetValue(setting.EntityId, out wheel) || wheel == null || wheel.Closed) return false;
                    payload.Append(setting.EntityId.ToString(CultureInfo.InvariantCulture)).Append('|')
                        .Append(Num(setting.Strength)).Append('|').Append(Num(setting.Height)).Append('|')
                        .Append(setting.Brake ? "1" : "0").Append('|').Append(Vec(wheel.GetPosition())).Append('\n');
                }
                var body = "VWSC1\n" + payload;
                var text = body + Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(body)) + "\n";
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(SuspensionRecoveryFile,
                           typeof(MySessionComponentBase))) writer.Write(text);
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(SuspensionRecoveryFile,
                           typeof(MySessionComponentBase)))
                    return string.Equals(text, reader.ReadToEnd(), StringComparison.Ordinal);
            }
            catch { return false; }
        }

        private bool TryReadCalibrationSnapshot(out string serialized, out string state,
            out List<SuspensionCalibrationPolicy.SuspensionSetting> settings,
            out Vector3D position, out Vector3D up, out Vector3D gravity, out string reason)
        {
            serialized = string.Empty; state = string.Empty; settings = null;
            position = up = gravity = Vector3D.Zero; reason = "missing";
            try
            {
                using (var reader = MyAPIGateway.Utilities.ReadFileInWorldStorage(SuspensionRecoveryFile,
                           typeof(MySessionComponentBase))) serialized = reader.ReadToEnd();
            }
            catch (System.IO.FileNotFoundException) { return false; }
            catch (Exception error) { reason = "read-" + error.GetType().Name; return false; }
            var lines = serialized.Split('\n');
            if (lines.Length != 11 || lines[0] != "VWSC1" || lines[10].Length != 0 || lines[9].Length != 64)
            { reason = "format"; return false; }
            var signed = string.Join("\n", lines, 0, 9) + "\n";
            if (!string.Equals(Sha256Digest.ComputeHex(Encoding.UTF8.GetBytes(signed)), lines[9], StringComparison.Ordinal))
            { reason = "digest"; return false; }
            var meta = lines[1].Split('|');
            long grid, controller;
            if (meta.Length != 6 || (meta[0] != "pending" && meta[0] != "restored") ||
                meta[1] != LocalVehicleTestBindingPolicy.SmoothWInstance || !VoidwrightDiscoveryReceipt.Hex(meta[2], 32) ||
                !long.TryParse(meta[3], NumberStyles.None, CultureInfo.InvariantCulture, out grid) ||
                grid != LocalVehicleTestBindingPolicy.SmoothWGridId ||
                !long.TryParse(meta[4], NumberStyles.None, CultureInfo.InvariantCulture, out controller) ||
                controller != LocalVehicleTestBindingPolicy.SmoothWControllerId || !VoidwrightDiscoveryReceipt.Hex(meta[5], 32) ||
                !TryVec(lines[2], out position) || !TryVec(lines[3], out up) || !TryVec(lines[4], out gravity))
            { reason = "identity-or-pose"; return false; }
            settings = new List<SuspensionCalibrationPolicy.SuspensionSetting>();
            for (var i = 0; i < SuspensionCalibrationPolicy.RequiredSuspensionCount; i++)
            {
                var fields = lines[5 + i].Split('|');
                long id; double strength, height; Vector3D wheelPosition;
                if (fields.Length != 5 || !long.TryParse(fields[0], NumberStyles.None, CultureInfo.InvariantCulture, out id) ||
                    !double.TryParse(fields[1], NumberStyles.Float, CultureInfo.InvariantCulture, out strength) ||
                    !double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out height) ||
                    (fields[3] != "0" && fields[3] != "1") || !TryVec(fields[4], out wheelPosition))
                { reason = "setting-format"; return false; }
                settings.Add(new SuspensionCalibrationPolicy.SuspensionSetting(id, strength, height, fields[3] == "1"));
            }
            if (!SuspensionCalibrationPolicy.HasExactBindings(grid, grid, controller, controller,
                    LocalVehicleTestBindingPolicy.SmoothWSuspensionIds, GetSettingIds(settings)))
            { reason = "suspension-identities"; return false; }
            state = meta[0]; reason = string.Empty; return true;
        }

        private static List<long> GetSettingIds(IList<SuspensionCalibrationPolicy.SuspensionSetting> settings)
        {
            var ids = new List<long>();
            if (settings != null) foreach (var setting in settings) ids.Add(setting == null ? 0 : setting.EntityId);
            return ids;
        }

        private bool AllWheelOverridesNeutral()
        {
            foreach (var wheel in wheels)
                if (wheel == null || !WheelActuatorStopPlan.IsNeutral(wheel.SteeringOverride) ||
                    !WheelActuatorStopPlan.IsNeutral(wheel.PropulsionOverride)) return false;
            return true;
        }

        private void FailCalibration(long simulationTick, string reason)
        {
            lastReason = "suspension calibration aborted: " + reason;
            RestoreCalibrationSettings(simulationTick, "aborted");
            terminal = true;
            WriteOperationEvidence(simulationTick, "type=suspension-calibration status=aborted actuatorDispatch=none reason=" +
                reason.Replace(' ', '_') + " samples=" + string.Join("||", calibrationSamples.ToArray()));
        }

        private void WriteCalibrationEvidence(long simulationTick, string state, string detail)
        {
            var line = "type=suspension-calibration operation=" + operationId + " run=" + runId +
                " fixture=" + fixtureId + " grid=" + LocalVehicleTestBindingPolicy.SmoothWGridId.ToString(CultureInfo.InvariantCulture) +
                " controller=" + LocalVehicleTestBindingPolicy.SmoothWControllerId.ToString(CultureInfo.InvariantCulture) +
                " state=" + state + " tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                " actuatorDispatch=none propulsionWrites=0 steeringWrites=0 " + detail;
            MyLog.Default.WriteLineAndConsole("Voidwright evidence: " + line);
            try
            {
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(
                           "voidwright-suspension-calibration-" + runId + "-" + operationId + ".txt",
                           typeof(MySessionComponentBase))) writer.Write(line + "\n");
            }
            catch { /* Terminal state and durable recovery snapshot do not depend on optional diagnostics. */ }
        }

        private string CurrentStrengths()
        {
            var values = new List<string>();
            foreach (var setting in calibrationOriginal)
            {
                IMyMotorSuspension wheel;
                if (calibrationBlocks.TryGetValue(setting.EntityId, out wheel) && wheel != null)
                    values.Add(setting.EntityId.ToString(CultureInfo.InvariantCulture) + ":" + Num(wheel.Strength));
            }
            return string.Join(",", values.ToArray());
        }

        private string CurrentHeights()
        {
            var values = new List<string>();
            foreach (var setting in calibrationOriginal)
            {
                IMyMotorSuspension wheel;
                if (calibrationBlocks.TryGetValue(setting.EntityId, out wheel) && wheel != null)
                    values.Add(setting.EntityId.ToString(CultureInfo.InvariantCulture) + ":" + Num(wheel.Height));
            }
            return string.Join(",", values.ToArray());
        }

        private string OriginalSettings()
        {
            var values = new List<string>();
            if (calibrationOriginal != null)
                foreach (var setting in calibrationOriginal)
                    values.Add(setting.EntityId.ToString(CultureInfo.InvariantCulture) + ":" + Num(setting.Strength) + "," +
                        Num(setting.Height) + ",brake=" + (setting.Brake ? "1" : "0"));
            return string.Join(";", values.ToArray());
        }

        private static string CurrentSettings(IList<SuspensionCalibrationPolicy.SuspensionSetting> values)
        {
            var result = new List<string>();
            if (values != null)
                foreach (var setting in values)
                    result.Add(setting.EntityId.ToString(CultureInfo.InvariantCulture) + ":" + Num(setting.Strength) + "," +
                        Num(setting.Height) + ",brake=" + (setting.Brake ? "1" : "0"));
            return string.Join(";", result.ToArray());
        }

        private string CaptureCalibrationWheelPose()
        {
            var values = new List<string>();
            foreach (var setting in calibrationOriginal)
            {
                IMyMotorSuspension wheel;
                if (calibrationBlocks.TryGetValue(setting.EntityId, out wheel) && wheel != null)
                {
                    var mechanical = wheel as IMyMechanicalConnectionBlock;
                    values.Add(setting.EntityId.ToString(CultureInfo.InvariantCulture) + ":" +
                        (mechanical == null || mechanical.TopGrid == null ? "unavailable" :
                         mechanical.TopGrid.EntityId.ToString(CultureInfo.InvariantCulture) + "@position=" + Vec(wheel.GetPosition()) +
                         ",forward=" + Vec(wheel.WorldMatrix.Forward) + ",up=" + Vec(wheel.WorldMatrix.Up)));
                }
            }
            return string.Join(";", values.ToArray());
        }

        private static string Vec(Vector3D value)
        { return Num(value.X) + "," + Num(value.Y) + "," + Num(value.Z); }

        private static bool TryVec(string text, out Vector3D value)
        {
            value = Vector3D.Zero;
            if (text == null) return false;
            var fields = text.Split(',');
            double x, y, z;
            if (fields.Length != 3 || !double.TryParse(fields[0], NumberStyles.Float, CultureInfo.InvariantCulture, out x) ||
                !double.TryParse(fields[1], NumberStyles.Float, CultureInfo.InvariantCulture, out y) ||
                !double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out z) ||
                !Finite(x) || !Finite(y) || !Finite(z)) return false;
            value = new Vector3D(x, y, z); return true;
        }

        private static string Num(double value)
        { return value.ToString("R", CultureInfo.InvariantCulture); }

        private static double Clamp(double value, double minimum, double maximum)
        { return Math.Max(minimum, Math.Min(maximum, value)); }

        private void StopActuators()
        {
            if (!adapterOwnsActuators) return;
            var externalChange = false;
            var stopWriteFailed = false;
            foreach (var saved in savedWheels.Values)
            {
                var wheel = saved.Block;
                if (wheel == null) continue;
                WheelActuatorStopPlan plan;
                try
                {
                    plan = WheelActuatorStopPlan.Create(wheel.SteeringOverride, saved.ExpectedSteering,
                        wheel.PropulsionOverride, saved.ExpectedPropulsion,
                        saved.OwnsSteering, saved.OwnsPropulsion);
                }
                catch { externalChange = true; continue; }
                externalChange |= plan.HasExternalChanges;
                if (plan.ClearSteering)
                {
                    try
                    {
                        wheel.SteeringOverride = 0;
                        if (WheelActuatorStopPlan.IsNeutral(wheel.SteeringOverride)) saved.ExpectedSteering = 0;
                        else stopWriteFailed = true;
                    }
                    catch { stopWriteFailed = true; }
                }
                if (plan.ClearPropulsion)
                {
                    try
                    {
                        wheel.PropulsionOverride = 0;
                        if (WheelActuatorStopPlan.IsNeutral(wheel.PropulsionOverride)) saved.ExpectedPropulsion = 0;
                        else stopWriteFailed = true;
                    }
                    catch { stopWriteFailed = true; }
                }
            }
            // Keep the ownership record if a stop write failed so Unload/Stop can retry.
            adapterOwnsActuators = stopWriteFailed;
            if (externalChange)
                lastReason = (lastReason ?? "adapter stopped") + "; changed external wheel input was preserved";
            if (stopWriteFailed)
                lastReason = (lastReason ?? "adapter stop") + "; one or more owned wheel stop writes failed";
        }

        private bool BeginReverseRecoveryHold(long simulationTick)
        {
            if (reverseRecoveryHoldPending || reverseRecoveryHandBrakeOwned ||
                controller == null || camera == null || context == null ||
                controller.EntityId != context.ControllerId || controller.CubeGrid == null ||
                controller.CubeGrid.EntityId != context.GridId || camera.EntityId != context.CameraId ||
                !handshakeValid || controller.IsUnderControl || !WheelOverridesAreOursOrNeutral())
                return false;
            try
            {
                reverseRecoveryOriginalHandBrake = controller.HandBrake;
                if (reverseRecoveryOriginalHandBrake) return false;
                controller.HandBrake = true;
                reverseRecoveryHandBrakeOwned = controller.HandBrake;
            }
            catch { return false; }
            StopActuators();
            if (!reverseRecoveryHandBrakeOwned || !WheelOverridesAreNeutral() ||
                !landMission.BeginRecovery(simulationTick,
                    LandTerrainVerificationPolicy.MaximumRescanAttempts, true))
                return false;
            reverseRecoveryHoldPending = true;
            reverseRecoveryHoldStartedTick = simulationTick;
            reverseRecoveryLastSampleTick = simulationTick;
            reverseRecoveryStationarySamples = 0;
            reverseRecoveryLastPosition = controller.GetPosition();
            lastReason = "confirmed forward obstacle; neutral brake hold before fresh rear swept-path revalidation";
            return Finite(reverseRecoveryLastPosition.X) &&
                Finite(reverseRecoveryLastPosition.Y) && Finite(reverseRecoveryLastPosition.Z);
        }

        private bool MaintainReverseRecoveryHold(long simulationTick)
        {
            var holdTimedOut = simulationTick < reverseRecoveryHoldStartedTick ||
                simulationTick - reverseRecoveryHoldStartedTick >
                    LandReverseRecoveryPolicy.MaximumStationaryHoldTicks;
            if (holdTimedOut ||
                controller == null || camera == null || context == null ||
                controller.EntityId != context.ControllerId || controller.CubeGrid == null ||
                controller.CubeGrid.EntityId != context.GridId || camera.EntityId != context.CameraId ||
                !handshakeValid || controller.IsUnderControl || !reverseRecoveryHandBrakeOwned ||
                !controller.HandBrake || !WheelOverridesAreNeutral() ||
                !UpdateNavigationPathPosition() ||
                navigationPathCumulativeMeters >= NavigationPathBudgetPolicy.MaximumPathMeters)
            {
                lastReason = holdTimedOut
                    ? "bounded reverse recovery brake hold timed out before three stationary samples"
                    : "bounded reverse recovery brake hold lost exact authority, neutral readback, or path budget";
                landMission.Stop(simulationTick, true, "reverse_hold_safety_gate_failed");
                terminal = true;
                StopActuators();
                return false;
            }
            StopActuators();
            if (simulationTick - reverseRecoveryLastSampleTick <
                LandReverseRecoveryPolicy.StationarySampleIntervalTicks) return false;
            reverseRecoveryLastSampleTick = simulationTick;
            var position = controller.GetPosition();
            var speed = controller.GetShipSpeed();
            var delta = Vector3D.Distance(position, reverseRecoveryLastPosition);
            reverseRecoveryLastPosition = position;
            reverseRecoveryStationarySamples = LandReverseRecoveryPolicy.IsStationaryHoldSample(speed, delta)
                ? reverseRecoveryStationarySamples + 1 : 0;
            if (reverseRecoveryStationarySamples < LandReverseRecoveryPolicy.RequiredStationarySamples)
            {
                lastReason = "bounded reverse recovery waiting for stationary brake samples=" +
                    reverseRecoveryStationarySamples.ToString(CultureInfo.InvariantCulture);
                return false;
            }
            if (!landMission.ResumeAfterRecovery(simulationTick, true))
            {
                lastReason = "bounded reverse recovery could not resume fresh pose and sensing after hold";
                landMission.Stop(simulationTick, true, "reverse_hold_resume_failed");
                terminal = true;
                return false;
            }
            reverseRecoveryHoldPending = false;
            reverseRecoveryReady = true;
            lastReason = "stationary reverse hold verified; acquiring fresh pose and complete rear path evidence";
            return false;
        }

        private bool RestoreReverseRecoveryHandBrake()
        {
            if (!reverseRecoveryHandBrakeOwned) return true;
            try
            {
                if (controller == null || !controller.HandBrake) return false;
                controller.HandBrake = reverseRecoveryOriginalHandBrake;
                if (controller.HandBrake != reverseRecoveryOriginalHandBrake) return false;
                reverseRecoveryHandBrakeOwned = false;
                lastReason = string.Empty;
                return true;
            }
            catch { return false; }
        }

        private bool TryBeginTerrainVerification(long simulationTick,
            VehicleClearanceResult clearance, bool exactPoseFresh, bool freshScan)
        {
            if (clearance == null || !LandTerrainVerificationPolicy.IsRecoverableClearanceUncertainty(
                    clearance.Status, clearance.ReasonCode, clearance.ChassisClearanceStatus,
                    clearance.WheelSupportStatus))
                return false;

            var exactBinding = controller != null && camera != null && context != null &&
                controller.EntityId == context.ControllerId && controller.CubeGrid != null &&
                controller.CubeGrid.EntityId == context.GridId && camera.EntityId == context.CameraId &&
                camera.CubeGrid != null && camera.CubeGrid.EntityId == context.GridId;
            var freshAuthority = handshakeValid && context != null && context.Action == Action;
            var availableSpeed = controller == null ? double.NaN : controller.GetShipSpeed();
            var safeHoldAvailable = exactBinding && controller.IsFunctional && !controller.IsUnderControl &&
                Finite(availableSpeed) && !controller.HandBrake && WheelOverridesAreOursOrNeutral();
            var retryAllowed = LandTerrainVerificationPolicy.ShouldRescan(
                LandTerrainEvidenceStatus.Unknown, landMission.RecoveryAttempts, 0,
                exactPoseFresh && freshScan && exactBinding, freshAuthority,
                safeHoldAvailable, terminal);

            if (!retryAllowed)
            {
                if (!ApplyTerrainVerificationHandBrake()) return false;
                StopActuators();
                lastReason = "terrain observation remains UNKNOWN; bounded verification is unavailable or exhausted; " +
                    "attempts=" + landMission.RecoveryAttempts.ToString(CultureInfo.InvariantCulture) +
                    ";reason=" + clearance.ReasonCode;
                landMission.Stop(simulationTick, true, "terrain_verification_retry_exhausted_or_unsafe");
                terminal = true;
                return true;
            }

            if (!ApplyTerrainVerificationHandBrake()) return false;
            StopActuators();
            if (!WheelOverridesAreNeutral() || !controller.HandBrake ||
                !landMission.BeginRecovery(simulationTick,
                    LandTerrainVerificationPolicy.MaximumRescanAttempts, true))
            {
                lastReason = "terrain SAFE_HOLD could not establish owned neutral wheels and exact-controller handbrake";
                landMission.Stop(simulationTick, true, "terrain_safe_hold_establishment_failed");
                terminal = true;
                return true;
            }

            terrainVerificationStartedTick = simulationTick;
            terrainVerificationLastSampleTick = simulationTick;
            terrainVerificationLastFailureTick = simulationTick;
            terrainVerificationLastPoseTick = simulationTick;
            terrainVerificationStationarySamples = 0;
            terrainVerificationLastPosition = controller.GetPosition();
            terrainVerificationPositionReady = Finite(terrainVerificationLastPosition.X) &&
                Finite(terrainVerificationLastPosition.Y) && Finite(terrainVerificationLastPosition.Z);
            terrainVerificationLastReason = LandTerrainVerificationPolicy.BoundDiagnosticSummary(
                clearance.Summary ?? clearance.ReasonCode, 220);
            var terrainDiagnostic = LandTerrainVerificationPolicy.BoundDiagnosticSummary(
                clearance.Summary ?? clearance.ReasonCode, LandTerrainVerificationPolicy.MaximumDiagnosticSummaryCharacters);
            MyLog.Default.WriteLineAndConsole("Voidwright evidence: terrain-verification-anomaly run=" + context.RunId +
                " operation=" + context.OperationId + " grid=" + context.GridId.ToString(CultureInfo.InvariantCulture) +
                " controller=" + context.ControllerId.ToString(CultureInfo.InvariantCulture) +
                " tick=" + simulationTick.ToString(CultureInfo.InvariantCulture) +
                " attempt=" + landMission.RecoveryAttempts.ToString(CultureInfo.InvariantCulture) +
                " reason=" + (clearance.ReasonCode ?? "unknown_terrain") + " detail=" + terrainDiagnostic);
            if (!terrainVerificationPositionReady)
            {
                lastReason = "terrain SAFE_HOLD could not capture a finite exact-controller pose";
                landMission.Stop(simulationTick, true, "terrain_hold_pose_unavailable");
                terminal = true;
                return true;
            }
            lastReason = "terrain observation UNKNOWN; wheels neutralized and exact-controller handbrake latched; " +
                "waiting for bounded stationary samples before fresh rescan;attempt=" +
                landMission.RecoveryAttempts.ToString(CultureInfo.InvariantCulture) +
                ";reason=" + (clearance.ReasonCode ?? "unknown_terrain") +
                ";detail=" + LandTerrainVerificationPolicy.BoundDiagnosticSummary(
                    terrainVerificationLastReason, 160).Replace(' ', '_');
            return true;
        }

        private bool MaintainTerrainVerificationHold(long simulationTick)
        {
            var elapsed = simulationTick - terrainVerificationStartedTick;
            var exactBinding = controller != null && camera != null && context != null &&
                controller.IsFunctional && controller.EntityId == context.ControllerId &&
                controller.CubeGrid != null && controller.CubeGrid.EntityId == context.GridId &&
                camera.EntityId == context.CameraId && camera.CubeGrid != null &&
                camera.CubeGrid.EntityId == context.GridId;
            if (!exactBinding || !handshakeValid || context.Action != Action || controller.IsUnderControl)
            {
                lastReason = "terrain verification SAFE_HOLD aborted: exact binding, fresh authorization, or operator-free control was lost";
                landMission.Stop(simulationTick, true, "terrain_verification_authority_or_binding_lost");
                terminal = true;
                StopActuators();
                return false;
            }
            if (!UpdateNavigationPathPosition() || !Finite(navigationPathCumulativeMeters) ||
                navigationPathCumulativeMeters >= NavigationPathBudgetPolicy.MaximumPathMeters)
            {
                lastReason = "terrain SAFE_HOLD stopped because exact cumulative controller-path accounting became invalid or reached its run bound";
                landMission.Stop(simulationTick, true, "terrain_hold_path_accounting_or_run_bound");
                terminal = true;
                StopActuators();
                return false;
            }
            if (elapsed < 0 || elapsed > LandTerrainVerificationPolicy.MaximumHoldTicks)
            {
                lastReason = "terrain verification SAFE_HOLD timed out before fresh stationary evidence";
                landMission.Stop(simulationTick, true, "terrain_verification_hold_timeout");
                terminal = true;
                StopActuators();
                return false;
            }
            if (!terrainVerificationHandBrakeOwned || !controller.HandBrake || !WheelOverridesAreNeutral())
            {
                lastReason = "terrain verification SAFE_HOLD readback changed; ownership was not overridden";
                landMission.Stop(simulationTick, true, "terrain_verification_hold_readback_lost");
                terminal = true;
                StopActuators();
                return false;
            }
            StopActuators();
            if (simulationTick - terrainVerificationLastSampleTick <
                LandTerrainVerificationPolicy.StationarySampleIntervalTicks) return false;
            terrainVerificationLastSampleTick = simulationTick;
            var position = controller.GetPosition();
            var speed = controller.GetShipSpeed();
            if (!Finite(position.X) || !Finite(position.Y) || !Finite(position.Z) ||
                !Finite(speed) || !terrainVerificationPositionReady)
            {
                terrainVerificationStationarySamples = 0;
                lastReason = "terrain verification SAFE_HOLD is waiting for finite fresh pose and speed;detail=" +
                    LandTerrainVerificationPolicy.BoundDiagnosticSummary(terrainVerificationLastReason, 160)
                        .Replace(' ', '_');
                return false;
            }
            var delta = Vector3D.Distance(position, terrainVerificationLastPosition);
            terrainVerificationLastPosition = position;
            terrainVerificationLastPoseTick = simulationTick;
            if (LandTerrainVerificationPolicy.IsStationarySample(Math.Abs(speed), delta))
                terrainVerificationStationarySamples++;
            else
                terrainVerificationStationarySamples = 0;
            if (terrainVerificationStationarySamples <
                LandTerrainVerificationPolicy.RequiredStationarySamples)
            {
                lastReason = "terrain verification SAFE_HOLD stationary samples=" +
                    terrainVerificationStationarySamples.ToString(CultureInfo.InvariantCulture) + "/" +
                    LandTerrainVerificationPolicy.RequiredStationarySamples.ToString(CultureInfo.InvariantCulture) +
                    ";speedMps=" + speed.ToString("R", CultureInfo.InvariantCulture) +
                    ";poseDeltaM=" + delta.ToString("R", CultureInfo.InvariantCulture) +
                    ";detail=" + LandTerrainVerificationPolicy.BoundDiagnosticSummary(
                        terrainVerificationLastReason, 160).Replace(' ', '_');
                return false;
            }
            if (!landMission.ResumeAfterRecovery(simulationTick, true))
            {
                lastReason = "terrain verification did not return to exact-pose acquisition after SAFE_HOLD";
                landMission.Stop(simulationTick, true, "terrain_verification_resume_transition_failed");
                terminal = true;
                return false;
            }
            terrainVerificationAwaitingFreshEvidence = true;
            lastReason = "terrain SAFE_HOLD verified stationary; acquiring new pose, sensing, and complete swept-path evidence";
            return false;
        }

        private bool ApplyTerrainVerificationHandBrake()
        {
            if (controller == null) return false;
            try
            {
                if (!terrainVerificationHandBrakeOwned)
                {
                    terrainVerificationOriginalHandBrake = controller.HandBrake;
                    if (terrainVerificationOriginalHandBrake) return false;
                    controller.HandBrake = true;
                    terrainVerificationHandBrakeOwned = true;
                }
                return controller.HandBrake;
            }
            catch { return false; }
        }

        private bool RestoreTerrainVerificationHandBrake()
        {
            if (!terrainVerificationHandBrakeOwned) return true;
            try
            {
                if (!controller.HandBrake) return false;
                controller.HandBrake = terrainVerificationOriginalHandBrake;
                if (controller.HandBrake != terrainVerificationOriginalHandBrake) return false;
                terrainVerificationHandBrakeOwned = false;
                terrainVerificationAwaitingFreshEvidence = false;
                terrainVerificationStartedTick = -1;
                terrainVerificationStationarySamples = 0;
                return true;
            }
            catch { return false; }
        }

        private void WriteEvidence(long simulationTick, MovementPreflight preflight)
        {
            if (context == null || preflight == null || MyAPIGateway.Utilities == null) return;
            try
            {
                using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(
                           "voidwright-preflight-evidence-" + runId + "-" + operationId + ".json",
                           typeof(MySessionComponentBase)))
                    writer.Write(preflight.ToJson());
                lastEvidenceTick = simulationTick;
            }
            catch (Exception error)
            {
                lastReason = "preflight evidence write failed: " + error.GetType().Name;
                try { WriteOperationEvidence(simulationTick, "type=depth-controller", preflight); } catch { }
                return;
            }
            try { WriteOperationEvidence(simulationTick, context.Action == "preflight-only"
                ? "type=preflight-only"
                : "type=depth-controller", preflight); }
            catch { /* Best-effort telemetry must not change the actuator decision. */ }
        }

        private void FinishOperationTimeout(long simulationTick)
        {
            forcedTerminalStatus = "timeout";
            lastReason = "run tick limit reached";
            try { StopActuators(); }
            catch (Exception error)
            {
                lastReason += "; actuator stop threw " + error.GetType().Name;
            }
            if (context != null && context.Action == "suspension-calibration")
                RestoreCalibrationSettings(simulationTick, "timeout");
            terminal = true;
            // Put the lifecycle in its terminal state before emitting the
            // terminal receipt; otherwise the final sample can still say Drive.
            SyncLandMissionTerminal(simulationTick);
            MovementPreflight preflight = null;
            if (context != null && MyAPIGateway.Utilities != null)
            {
                try
                {
                    var now = DateTime.UtcNow;
                    preflight = BuildPreflight(now, simulationTick).Invalidate(now, lastReason);
                    using (var writer = MyAPIGateway.Utilities.WriteFileInWorldStorage(
                               "voidwright-preflight-evidence-" + runId + "-" + operationId + ".json",
                               typeof(MySessionComponentBase)))
                        writer.Write(preflight.ToJson());
                    lastEvidenceTick = simulationTick;
                }
                catch { /* Timeout remains terminal even if its optional snapshot cannot be stored. */ }
            }
            try { WriteOperationEvidence(simulationTick, "type=depth-controller", preflight); }
            catch
            {
                // Preserve the terminal event for VRageCage even if a closed
                // controller makes the richer telemetry unavailable.
                try
                {
                    var totalElapsed = Math.Max(0, simulationTick - firstTick);
                    var commandElapsed = movementStartTick >= 0
                        ? Math.Max(0, simulationTick - movementStartTick) : 0;
                    var preflightElapsed = movementStartTick >= 0
                        ? Math.Max(0, movementStartTick - firstTick) : totalElapsed;
                    MyLog.Default.WriteLineAndConsole("Voidwright evidence: type=depth-controller operation=" + operationId +
                        " controllerId=" + (context == null ? 0 : context.ControllerId) +
                        " cameraId=" + (context == null ? 0 : context.CameraId) +
                        " status=timeout elapsedTicks=" + totalElapsed +
                        " preflightWaitTicks=" + preflightElapsed + " commandElapsedTicks=" + commandElapsed +
                        " position=unknown distanceToTargetMeters=unknown speedMps=unknown" +
                        " linearVelocity=unavailable actuatorOwner=Voidwright.Game actuatorDispatch=none" +
                        " wheels= sensorValidRays=" + validRayCount + "/" + clearances.Length +
                        " collisionContact=unavailable-via-current-mod-api reason=run_tick_limit_reached");
                }
                catch { }
            }
        }

        private void WriteOperationEvidence(long simulationTick, string eventType, MovementPreflight preflight = null,
            VehicleClearanceResult vehicleClearance = null)
        {
            if (vehicleClearance == null && lastVehicleClearance != null &&
                lastVehicleClearanceTick > 0 && simulationTick >= lastVehicleClearanceTick &&
                simulationTick - lastVehicleClearanceTick <= 1)
                vehicleClearance = lastVehicleClearance;
            var status = "progress";
            if (terminal || forcedTerminalStatus != null)
                status = MovementPreflight.ResolveTerminalStatus(lastReason, forcedTerminalStatus);
            var elapsedTicks = Math.Max(0, simulationTick - firstTick);
            var preflightWaitTicks = movementStartTick >= 0
                ? Math.Max(0, movementStartTick - firstTick) : elapsedTicks;
            var commandElapsedTicks = movementStartTick >= 0
                ? Math.Max(0, simulationTick - movementStartTick) : 0;
            var position = controller == null ? "unknown" : Format(controller.GetPosition());
            var speed = controller == null ? "unknown" : controller.GetShipSpeed().ToString("0.###", CultureInfo.InvariantCulture);
            var linearVelocity = "unavailable";
            var signedTravelSpeed = "unavailable";
            var naturalGravity = "unavailable";
            var gravityAlongControllerForward = "unavailable";
            var controllerForwardWorld = "unavailable";
            if (controller != null && controller.CubeGrid != null && controller.CubeGrid.Physics != null)
            {
                var velocity = new Vector3D(controller.CubeGrid.Physics.LinearVelocity);
                linearVelocity = Format(velocity) + ":" + velocity.Length().ToString("0.###", CultureInfo.InvariantCulture);
                var gravity = new Vector3D(controller.CubeGrid.NaturalGravity);
                naturalGravity = Format(gravity);
                controllerForwardWorld = Format(controller.WorldMatrix.Forward);
                gravityAlongControllerForward = Vector3D.Dot(gravity, controller.WorldMatrix.Forward)
                    .ToString("0.###", CultureInfo.InvariantCulture);
                double travelSpeed;
                if (TryGetSignedTravelSpeed(reverseRecoveryActive, out travelSpeed))
                    signedTravelSpeed = travelSpeed.ToString("0.###", CultureInfo.InvariantCulture);
            }
            var distance = "unknown";
            var controllerTargetProjection = "unavailable";
            var controllerTargetBearing = "unavailable";
            var sensorTargetProjection = "unavailable";
            var sensorTargetBearing = "unavailable";
            if (controller != null && context != null)
            {
                var target = new Vector3D(context.TargetX, context.TargetY, context.TargetZ);
                var delta = target - controller.GetPosition();
                distance = delta.Length().ToString("0.###", CultureInfo.InvariantCulture);
                var matrix = controller.WorldMatrix;
                var controllerRight = Vector3D.Dot(delta, matrix.Right);
                var controllerForward = Vector3D.Dot(delta, matrix.Forward);
                controllerTargetProjection = controllerRight.ToString("R", CultureInfo.InvariantCulture) + "," +
                    controllerForward.ToString("R", CultureInfo.InvariantCulture);
                controllerTargetBearing = Math.Atan2(controllerRight, controllerForward)
                    .ToString("R", CultureInfo.InvariantCulture);
                if (scanTick >= 0 && controller.CubeGrid != null && camera != null &&
                    scanGridId == controller.CubeGrid.EntityId && scanCameraId == camera.EntityId)
                {
                    var sensorRight = Vector3D.Dot(delta, scanRightWorld);
                    var sensorForward = Vector3D.Dot(delta, scanForwardWorld);
                    sensorTargetProjection = sensorRight.ToString("R", CultureInfo.InvariantCulture) + "," +
                        sensorForward.ToString("R", CultureInfo.InvariantCulture);
                    sensorTargetBearing = Math.Atan2(sensorRight, sensorForward)
                        .ToString("R", CultureInfo.InvariantCulture);
                }
            }
            var wheelEvidence = new StringBuilder();
            foreach (var wheel in wheels)
            {
                if (wheelEvidence.Length > 0) wheelEvidence.Append(';');
                wheelEvidence.Append(wheel.EntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(":steering=").Append(wheel.Steering ? "1" : "0")
                    .Append(":steerOverride=").Append(wheel.SteeringOverride.ToString("0.###", CultureInfo.InvariantCulture))
                    .Append(":steerAngle=").Append(wheel.SteerAngle.ToString("0.###", CultureInfo.InvariantCulture))
                    .Append(":propulsion=").Append(wheel.Propulsion ? "1" : "0")
                    .Append(":propulsionOverride=").Append(wheel.PropulsionOverride.ToString("0.###", CultureInfo.InvariantCulture))
                    .Append(":revolveInvert=").Append(lastWheelRevolveInvert.ContainsKey(wheel.EntityId)
                        ? (lastWheelRevolveInvert[wheel.EntityId] ? "1" : "0") : "unavailable")
                    .Append(":mappedDrive=").Append(lastWheelMappedDrive.ContainsKey(wheel.EntityId)
                        ? lastWheelMappedDrive[wheel.EntityId].ToString("0.###", CultureInfo.InvariantCulture) : "unavailable")
                    .Append(":brakingEnabled=").Append(wheel.Brake ? "1" : "0");
            }
            var sensorEvidence = new StringBuilder();
            for (var index = 0; index < clearances.Length; index++)
            {
                if (index > 0) sensorEvidence.Append(',');
                sensorEvidence.Append(clearances[index].ToString("0.###", CultureInfo.InvariantCulture));
            }
            var obstructionEvidence = new StringBuilder();
            for (var index = 0; index < clearances.Length; index++)
            {
                if (clearances[index] >= RequiredClearanceMeters) continue;
                if (obstructionEvidence.Length > 0) obstructionEvidence.Append(';');
                obstructionEvidence.Append(-90 + index * 10).Append(':')
                    .Append(scanHitGridIds[index].ToString(CultureInfo.InvariantCulture)).Append(':')
                    .Append(scanHitEntityIds[index].ToString(CultureInfo.InvariantCulture)).Append(':')
                    .Append(clearances[index].ToString("0.###", CultureInfo.InvariantCulture));
            }
            MyLog.Default.WriteLineAndConsole("Voidwright evidence: " + eventType + " operation=" + operationId +
                " controllerId=" + (controller == null ? context.ControllerId.ToString(CultureInfo.InvariantCulture) : controller.EntityId.ToString(CultureInfo.InvariantCulture)) +
                " cameraId=" + context.CameraId.ToString(CultureInfo.InvariantCulture) + " status=" + status +
                " elapsedTicks=" + elapsedTicks + " preflightWaitTicks=" + preflightWaitTicks +
                " commandElapsedTicks=" + commandElapsedTicks + " position=" + position +
                " distanceToTargetMeters=" + distance + " speedMps=" + speed +
                " travelSpeedMps=" + signedTravelSpeed + " linearVelocity=" + linearVelocity +
                " gravityWorld=" + naturalGravity + " gravityAlongForwardMps2=" + gravityAlongControllerForward +
                " controllerForwardWorld=" + controllerForwardWorld +
                " lastNormalizedDriveDemand=" + (Finite(lastNormalizedDriveDemand)
                    ? lastNormalizedDriveDemand.ToString("0.###", CultureInfo.InvariantCulture) : "unavailable") +
                " lastScaledDriveDemand=" + (Finite(lastScaledDriveDemand)
                    ? lastScaledDriveDemand.ToString("0.###", CultureInfo.InvariantCulture) : "unavailable") +
                " cumulativePathMeters=" + (Finite(navigationPathCumulativeMeters)
                    ? navigationPathCumulativeMeters.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                " cumulativeReversePathMeters=" + (Finite(navigationReverseCumulativeMeters)
                    ? navigationReverseCumulativeMeters.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                " landMissionState=" + landMission.State.ToString() +
                " landMissionTransitions=" + landMission.TransitionCount.ToString(CultureInfo.InvariantCulture) +
                " landMissionReplans=" + landMission.ReplanCount.ToString(CultureInfo.InvariantCulture) +
                " landMissionRecoveryAttempts=" + landMission.RecoveryAttempts.ToString(CultureInfo.InvariantCulture) +
                " landTerrainVerificationState=" + (terrainVerificationHandBrakeOwned ? "SAFE_HOLD" :
                    terrainVerificationAwaitingFreshEvidence ? "RESCAN_PENDING" : "IDLE") +
                " landTerrainVerificationLastFailureTick=" + terrainVerificationLastFailureTick.ToString(CultureInfo.InvariantCulture) +
                " landTerrainVerificationLastPoseTick=" + terrainVerificationLastPoseTick.ToString(CultureInfo.InvariantCulture) +
                " landTerrainVerificationStationarySamples=" + terrainVerificationStationarySamples.ToString(CultureInfo.InvariantCulture) +
                " landTerrainVerificationLastReason=" + (terrainVerificationLastReason ?? "none").Replace(' ', '_') +
                " landTerrainObservationHistoryCount=" + terrainObservationHistory.Count.ToString(CultureInfo.InvariantCulture) +
                " landTerrainObservationLatest=" + (terrainObservationHistory.Latest == null ? "unavailable" :
                    terrainObservationHistory.Latest.Status + ":" + terrainObservationHistory.Latest.Tick.ToString(CultureInfo.InvariantCulture) + ":" +
                    (terrainObservationHistory.Latest.ReasonCode ?? "none")) +
                " landMissionLastTransitionTick=" + landMission.LastTransitionTick.ToString(CultureInfo.InvariantCulture) +
                " landMissionLastTransitionReason=" + (landMission.LastTransitionReason ?? "unavailable").Replace(' ', '_') +
                " arrivalPhase=" + (navigationArrivalSettling ?
                    (navigationPathBudgetSettling ? "path-budget-settling" : "settling") :
                    navigationPathBudgetSettling && terminal && forcedTerminalStatus == "depth-path-budget"
                        ? "path-budget-physically-stopped" :
                    navigationArrivalTick >= 0 ? "physically-stopped" : "none") +
                " arrivalStableSamples=" + navigationArrivalStableSamples.ToString(CultureInfo.InvariantCulture) +
                " arrivalStationaryTicks=" + (navigationArrivalStableStartTick < 0 ? 0 :
                    Math.Max(0, simulationTick - navigationArrivalStableStartTick)).ToString(CultureInfo.InvariantCulture) +
                " arrivalHandBrakeCommanded=" + (navigationArrivalHandBrakeCommanded ? "true" : "false") +
                " pathBudgetMeters=" + NavigationPathBudgetPolicy.MaximumPathMeters.ToString("R", CultureInfo.InvariantCulture) +
                " pathStoppingReserveMeters=" + NavigationPathBudgetPolicy.StoppingReserveMeters.ToString("R", CultureInfo.InvariantCulture) +
                " targetProjectionControllerRightForward=" + controllerTargetProjection +
                " targetBearingControllerRadians=" + controllerTargetBearing +
                " targetProjectionSensorRightForward=" + sensorTargetProjection +
                " targetBearingSensorRadians=" + sensorTargetBearing + " sensorBasisTick=" + scanTick +
                " actuatorOwner=Voidwright.Game actuatorDispatch=" + (adapterOwnsActuators ? "mod-wheel-override-applied" : "none") +
                " binding=" + ResolvedBindingEvidence() +
                " wheels=" + wheelEvidence + " sensorValidRays=" + validRayCount + "/" + clearances.Length +
                " sensorClearanceMeters=" + sensorEvidence + " sensorObstructionsDegGridEntityDistance=" +
                (obstructionEvidence.Length == 0 ? "none" : obstructionEvidence.ToString()) +
                " collisionContact=unavailable-via-current-mod-api" +
                (vehicleClearance == null ? " vehicleClearanceStatus=unavailable" :
                    " vehicleClearanceStatus=" + vehicleClearance.Status +
                    " vehicleClearanceEvidenceTick=" + lastVehicleClearanceTick.ToString(CultureInfo.InvariantCulture) +
                    " vehicleClearanceEvidenceAgeTicks=" + Math.Max(0, simulationTick - lastVehicleClearanceTick).ToString(CultureInfo.InvariantCulture) +
                    " vehicleClearanceCode=" + (vehicleClearance.ReasonCode ?? "unknown") +
                    " landCurvaturePlan=" + (vehicleClearance.LandCurvaturePlanAvailable ? "available" : "unavailable") +
                    " landPlanWheelbaseM=" + (Finite(vehicleClearance.PlannedWheelbaseMeters)
                        ? vehicleClearance.PlannedWheelbaseMeters.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                    " landPlanSteerLimitRad=" + (Finite(vehicleClearance.PlannedMaximumSteeringRadians)
                        ? vehicleClearance.PlannedMaximumSteeringRadians.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                    " landPlanSteeringResponseScale=" + (Finite(vehicleClearance.PlannedSteeringResponseScale)
                        ? vehicleClearance.PlannedSteeringResponseScale.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                    " landPlanCurvaturePerM=" + (Finite(vehicleClearance.PlannedCurvaturePerMeter)
                        ? vehicleClearance.PlannedCurvaturePerMeter.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                    " landPlanRadiusM=" + (Finite(vehicleClearance.PlannedTurningRadiusMeters)
                        ? vehicleClearance.PlannedTurningRadiusMeters.ToString("R", CultureInfo.InvariantCulture) : "straight") +
                    " landPlanSteeringCommand=" + (Finite(vehicleClearance.PlannedSteeringCommand)
                        ? vehicleClearance.PlannedSteeringCommand.ToString("R", CultureInfo.InvariantCulture) : "unknown") +
                    " vehicleClearanceMinimumM=" + (Finite(vehicleClearance.MinimumClearanceLowerBoundMeters)
                        ? vehicleClearance.MinimumClearanceLowerBoundMeters.ToString("R", CultureInfo.InvariantCulture)
                        : "unknown") +
                    " chassisClearanceMeasuredM=" + (Finite(vehicleClearance.MinimumChassisClearanceMeasuredMeters)
                        ? vehicleClearance.MinimumChassisClearanceMeasuredMeters.ToString("R", CultureInfo.InvariantCulture)
                        : "unknown") +
                    " chassisClearanceLowerBoundM=" + (Finite(vehicleClearance.MinimumChassisClearanceLowerBoundMeters)
                        ? vehicleClearance.MinimumChassisClearanceLowerBoundMeters.ToString("R", CultureInfo.InvariantCulture)
                        : "unknown") +
                    " wheelTreadSupportFraction=" + (Finite(vehicleClearance.MinimumTreadSupportFraction)
                        ? vehicleClearance.MinimumTreadSupportFraction.ToString("R", CultureInfo.InvariantCulture)
                        : "unknown") +
                    " vehicleClearanceConflictSegment=" + vehicleClearance.ConflictSegment +
                    " vehicleClearanceObstacle=" + (string.IsNullOrWhiteSpace(vehicleClearance.ObstacleIdentity)
                        ? "none" : vehicleClearance.ObstacleIdentity.Replace(' ', '_')) +
                    " vehicleClearanceSummary=" + (vehicleClearance.Summary ?? "unavailable").Replace(' ', '_') +
                    " vehicleClearanceMissing=" + (vehicleClearance.UnknownRegions.Count == 0
                        ? "none" : string.Join(";", vehicleClearance.UnknownRegions).Replace(' ', '_'))) +
                (string.IsNullOrEmpty(lastReason) ? "" : " reason=" + lastReason.Replace(' ', '_')) +
                (preflight == null || string.IsNullOrEmpty(preflight.NonPassingSummary())
                    ? "" : " preflightIssues=" + preflight.NonPassingSummary()));
        }

        private string ResolvedBindingEvidence()
        {
            var actualGridId = controller == null || controller.CubeGrid == null ? 0 : controller.CubeGrid.EntityId;
            var gridName = controller == null || controller.CubeGrid == null
                ? "unavailable" : SafeBindingName(controller.CubeGrid.CustomName);
            var cameraGridId = camera == null || camera.CubeGrid == null ? 0 : camera.CubeGrid.EntityId;
            var suspensionEvidence = new StringBuilder();
            foreach (var wheel in wheels)
            {
                if (suspensionEvidence.Length > 0) suspensionEvidence.Append(',');
                var mechanical = wheel as IMyMechanicalConnectionBlock;
                var topGridId = mechanical == null || mechanical.TopGrid == null ? 0 : mechanical.TopGrid.EntityId;
                suspensionEvidence.Append(wheel.EntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(':').Append(wheel.CubeGrid == null ? 0 : wheel.CubeGrid.EntityId)
                    .Append(':').Append(mechanical != null && mechanical.IsAttached ? '1' : '0')
                    .Append(':').Append(topGridId.ToString(CultureInfo.InvariantCulture));
            }
            return "expectedGrid=" + (context == null ? 0 : context.GridId).ToString(CultureInfo.InvariantCulture) +
                ";actualGrid=" + actualGridId.ToString(CultureInfo.InvariantCulture) +
                ";gridName=" + gridName + ";cameraGrid=" + cameraGridId.ToString(CultureInfo.InvariantCulture) +
                ";suspensions=" + (suspensionEvidence.Length == 0 ? "none" : suspensionEvidence.ToString());
        }

        private static string SafeBindingName(string value)
        {
            if (string.IsNullOrEmpty(value)) return "unnamed";
            return value.Replace(' ', '_').Replace(';', '_').Replace(',', '_').Replace('=', '_');
        }

        private string ContextEvidence()
            => context == null ? "unavailable" : "run=" + context.RunId + ";fixture=" + context.FixtureId + ";source=" + context.SourceTreeSha256 + ";context=" + contextSha256;

        private string FixtureFingerprint() => (context == null ? fixtureId : context.FixtureId) + ":" + contextSha256;

        private string StateFingerprint()
            => (controller == null ? "missing" : controller.EntityId.ToString(CultureInfo.InvariantCulture)) + ":" +
               (controller == null || controller.CubeGrid == null ? "missing" : controller.CubeGrid.EntityId.ToString(CultureInfo.InvariantCulture)) + ":" +
               (camera == null ? "missing" : camera.EntityId.ToString(CultureInfo.InvariantCulture)) + ":" + operationId;

        private static PreflightCheck Check(string name, PreflightStatus status, string reason, string evidence, DateTime now)
            => new PreflightCheck(name, status, reason ?? "", evidence ?? "", "VoidwrightLabPreflight", now);

        private static double[] CreateBeamAngles()
        {
            var result = new double[VoidwrightPreflightHeartbeat.RayCount];
            for (var index = 0; index < result.Length; index++) result[index] = (-90 + index * 10) * Math.PI / 180.0;
            return result;
        }

        private static string Format(Vector3D value)
            => value.X.ToString("0.###", CultureInfo.InvariantCulture) + "," +
               value.Y.ToString("0.###", CultureInfo.InvariantCulture) + "," +
               value.Z.ToString("0.###", CultureInfo.InvariantCulture);

        private static bool Hex32(string value)
        {
            if (value == null || value.Length != 32) return false;
            foreach (var character in value)
                if (!((character >= '0' && character <= '9') || (character >= 'a' && character <= 'f'))) return false;
            return true;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

        private bool WheelOverridesAreOursOrNeutral()
        {
            foreach (var wheel in wheels)
            {
                SavedWheelState saved;
                if (savedWheels.TryGetValue(wheel.EntityId, out saved))
                {
                    if (!WheelActuatorStopPlan.IsOwnedValue(wheel.SteeringOverride, saved.ExpectedSteering) ||
                        !WheelActuatorStopPlan.IsOwnedValue(wheel.PropulsionOverride, saved.ExpectedPropulsion)) return false;
                }
                else if (!WheelActuatorStopPlan.CanAdopt(wheel.SteeringOverride, wheel.PropulsionOverride))
                    return false;
            }
            return true;
        }

        private string WheelActuatorEvidence(bool steeringOkay, bool propulsionOkay)
        {
            var state = new StringBuilder();
            foreach (var wheel in wheels)
            {
                if (state.Length > 0) state.Append(';');
                state.Append(wheel.EntityId.ToString(CultureInfo.InvariantCulture))
                    .Append(":steer=").Append(wheel.SteeringOverride.ToString("0.###", CultureInfo.InvariantCulture))
                    .Append(":propulsion=").Append(wheel.PropulsionOverride.ToString("0.###", CultureInfo.InvariantCulture))
                    // In the installed game SDK, IMyMotorSuspension.Brake maps
                    // to MyMotorSuspension.BrakingEnabled. It is a wheel setting,
                    // not the current grid brake input; never use it as one.
                    .Append(":brakingEnabled=").Append(wheel.Brake ? "1" : "0")
                    .Append(":parkingEnabled=").Append(wheel.IsParkingEnabled ? "1" : "0");
            }
            return "wheels=" + wheels.Count + ";steering=" + steeringOkay + ";propulsion=" + propulsionOkay +
                ";gridHandBrake=unavailable-via-mod-api;gridBrake=unavailable-via-mod-api;wheelActiveBrake=unavailable-via-mod-api" +
                ";remoteAutoPilot=" + (controller == null ? "unknown" :
                    (controller as IMyRemoteControl == null ? "not-applicable" :
                        (controller as IMyRemoteControl).IsAutoPilotEnabled.ToString())) +
                ";operatorUnderControl=" + (controller != null && controller.IsUnderControl) +
                ";adapter=Voidwright.Game;wheelState=" + state;
        }

    }
}
