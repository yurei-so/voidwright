using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Xml.Linq;
using Voidwright.Core;
using Voidwright.PlayerSessionPlugin;
using Voidwright.ServerPlugin;

static class Program
{
    private static int passed;
    private static int total;
    private const long TestAgentCoreId = 987654321;

    private static DirectManeuverPlan Plan(string runId, string fixtureId, string operationId,
        long gridId, long controllerId, IList<DirectManeuverSegment> segments)
        => new DirectManeuverPlan(runId, fixtureId, operationId, gridId, controllerId, segments, TestAgentCoreId);

    private static DirectManeuverEvidence Evidence(string runId, string fixtureId, string operationId,
        long gridId, long controllerId, long sensorGridId, double clearance,
        DateTime hostUtc, bool hostPass, DateTime modUtc, bool modPass,
        DateTime scanUtc, bool sensorValid, bool obstacleClear, bool ownsActuators,
        bool brakeKnown, bool brakeAvailable, bool controlledStop = false)
        => new DirectManeuverEvidence(runId, fixtureId, operationId, gridId, controllerId,
            sensorGridId, clearance, hostUtc, hostPass, modUtc, modPass, scanUtc, sensorValid,
            obstacleClear, ownsActuators, brakeKnown, brakeAvailable, controlledStop, TestAgentCoreId);

    private static DirectManeuverOperationIdentity OperationIdentity(string runId, string fixtureId,
        string operationId, long gridId, long controllerId)
        => new DirectManeuverOperationIdentity(runId, fixtureId, operationId, gridId, controllerId, TestAgentCoreId);

    static void Main()
    {
        Run("land routes around vehicle-sized obstruction", LandRoutesAroundObstacle);
        Run("directional awareness follows route gear and keeps geometry unknown", DirectionalAwarenessFollowsRoute);
        Run("hybrid route respects supported reverse and path primitives", LandRouteMotionContractIsEnforced);
        Run("forward opportunity recovery stays within verified authority", ForwardOpportunityRecoveryFailsClosed);
        Run("full route validation rejects missing segment evidence", LandRoute3DValidationRejectsGaps);
        Run("land rejects excessive step", LandRejectsStep);
        Run("air routes over wall in 3D", AirRoutesOverWall);
        Run("air respects vehicle clearance", AirRespectsClearance);
        Run("planner reports budget exhaustion", BudgetIsBounded);
        Run("planner preserves approach heading", PlannerPreservesApproachHeading);
        Run("invalid input fails closed", InvalidInputFailsClosed);
        Run("mobility classification is conservative", MobilityClassificationIsConservative);
        Run("land guidance points toward target", LandGuidancePointsTowardTarget);
        Run("land guidance turns before accelerating", LandGuidanceTurnsBeforeAccelerating);
        Run("air guidance preserves three-dimensional intent", AirGuidanceIsThreeDimensional);
        Run("land arrival ignores unreachable vertical offset", LandArrivalIgnoresVerticalOffset);
        Run("land approach ignores unreachable vertical offset", LandApproachIgnoresVerticalOffset);
        Run("air arrival remains three-dimensional", AirArrivalRemainsThreeDimensional);
        Run("guidance rejects non-finite input", GuidanceRejectsNonFiniteInput);
        Run("guidance fuzz remains bounded and deterministic", GuidanceFuzzIsBoundedAndDeterministic);
        Run("depth steering preserves clear target heading", DepthSteeringPreservesClearTarget);
        Run("depth ray filtering ignores only the exact vehicle mechanical assembly", DepthRayFilteringUsesExactMechanicalAssembly);
        Run("depth steering retains a safe detour through intermittent clear scans", DepthSteeringRetainsDetourThroughIntermittentClearScans);
        Run("startup settling trusts fresh measured displacement with a reported-speed bound", DepthStartupSettlingUsesFreshPositionTelemetry);
        Run("LAND startup settling remains actuator-free and bounded", LandStartupSettlingIsBoundedAndConservative);
        Run("depth steering chooses a clear corridor", DepthSteeringAvoidsBlockedCenter);
        Run("depth navigation pins the exact resolved controller and same-grid camera", DepthGridBindingPinsExactGrid);
        Run("cockpit ship controller is accepted only on the exact activated grid and camera", CockpitControllerBindingIsExact);
        Run("preflight-only routes to host review without trusting motion-owner environment", PreflightOnlyRoutingDoesNotDependOnOwnerEnvironment);
        Run("stage-two navigation restores mod motion ownership after discovery bootstrap", StageTwoNavigationRestoresModMotionOwnership);
        Run("bootstrapped activation wait covers staged discovery without weakening receipt checks", LabActivationWaitCoversDiscoveryStage);
        Run("stage-two acknowledgment precedes preflight terminal success", StageTwoAcknowledgmentPrecedesTerminalSuccess);
        Run("missing host approval stays in the bounded wait only for a valid heartbeat", MissingHostApprovalRemainsBoundedHandshakeWait);
        Run("depth steering commits to the corridor with more clearance", DepthSteeringPrefersClearerDetour);
        Run("depth steering picks the observed side away from a blocked target", DepthSteeringPicksOpenOppositeSide);
        Run("depth steering falls back to the only verified clear side", DepthSteeringFallsBackToOnlyClearSide);
        Run("depth steering stops when all corridors are blocked", DepthSteeringStopsWhenBlocked);
        Run("W run 0738 sensor fan selects an extreme side corridor and rejects its rearward GPS target", WRun0738ObstacleGeometryFailsClosed);
        Run("depth steering stops when target leaves camera fan", DepthSteeringStopsOutOfView);
        Run("depth steering fails closed on malformed scan", DepthSteeringRejectsInvalidScan);
        Run("depth propulsion preserves saved power within a safe cap", DepthPowerIsBounded);
        Run("depth drive duty stays inside its bounded pulse envelope", DepthDriveDutyIsBounded);
        Run("depth navigation keeps command speed below the configured hard cap", DepthNavigationUsesSpeedControlHeadroom);
        Run("depth steering uses available low-speed wheel angle", DepthSteeringUsesAvailableWheelAngle);
        Run("W steering saturation matches physical angle limits and bearing progress is measured", WSteeringSaturationAndBearingProgressAreMeasured);
        Run("W LAND steering polarity and per-wheel inversion are applied consistently", WLandSteeringPolarityIsConsistent);
        Run("depth arrival shrinks planar radius for vertical offset", DepthArrivalShrinksPlanarRadius);
        Run("LAND arrival radius uses gravity-relative world-sphere geometry", LandArrivalUsesWorldSphere);
        Run("LAND arrival bounds its controller plane and tapers speed near the world radius", LandArrivalBoundsControllerPlaneAndTapersSpeed);
        Run("post-arrival host verification has a bounded brake-only grace window", ArrivalVerificationGraceIsBounded);
        Run("depth arrival requires stable neutral live evidence", DepthArrivalRequiresStableNeutralEvidence);
        Run("depth arrival cross-checks reported speed against fresh position motion", DepthArrivalCrossChecksPositionMotion);
        Run("depth arrival keeps braking until three-dimensional motion is stationary", DepthArrivalBrakesUntilStationary);
        Run("LAND arrival waits for exact-bound stationary dwell with applied brake", LandArrivalRequiresStationaryDwell);
        Run("read-only LAND observation distinguishes drift from stable sampled instants", LandObservationMotionIsFailClosedAndNonAuthoritative);
        Run("depth arrival requires a sustained stationary pose window", DepthArrivalRequiresStationaryPoseWindow);
        Run("depth navigation stops before its cumulative path budget", DepthNavigationPathBudgetIsBounded);
        Run("LAND mission lifecycle replans from fresh exact evidence and never self-confirms arrival", LandMissionLifecycleIsFailClosed);
        Run("LAND terrain uncertainty rescans are bounded and never override fresh hazards", LandTerrainVerificationIsBoundedAndFailClosed);
        Run("LAND mission distinguishes turning progress, stall, and route divergence", LandMissionProgressIsBounded);
        Run("depth arrival settles on distinct host samples after the mod terminal heartbeat", DepthArrivalCountsDistinctHostSamples);
        Run("completed navigation publishes only bounded read-only final evidence", NavigationTerminalEvidenceIsBounded);
        Run("depth arrival rejects a point outside the world-space radius", DepthArrivalRequiresWorldRadius);
        Run("depth arrival rejects impossible or invalid vertical offsets", DepthArrivalFailsClosed);
        Run("agent enrollment wireframe includes seven standardized views", WireframeProvidesThreeProfilesAndColors);
        Run("vehicle geometry tripwire keeps body wheel and ground evidence independent", VehicleGeometryEvidenceCombinesAllChannels);
        Run("detailed sweep excludes only separated exact blocks", DetailedSweepRequiresCompleteSeparation);
        Run("W raised-block fan selects an early side corridor", WRaisedBlockFanDetoursEarly);
        Run("bounded reverse recovery requires exact W and a verified rear sweep", BoundedReverseRecoveryFailsClosed);
        Run("W world-data clearance permits exact read-only preflight and navigation actions only", VehicleClearanceActionBinding);
        Run("suspension calibration binds exact four-wheel identity and bounded reversible settings", SuspensionCalibrationIsBoundedAndReversible);
        Run("wheel footprint dimensions and dynamic bounds remain explicitly unknown", WheelFootprintRequiresVerifiedBounds);
        Run("measured wheel layout reports wheelbase tracks and actual steering configuration", LandVehicleGeometryMeasuresWheelLayout);
        Run("LAND curvature planner respects finite wheel turning geometry", LandCurvaturePlannerRespectsTurningGeometry);
        Run("LAND detour preview screens the observed side and uses a real turning arc", LandDetourPreviewScreensObservedSide);
        Run("LAND hybrid route planner routes around a barrier with finite turning radius", LandHybridRoutePlannerRoutesAroundBarrier);
        Run("LAND planner result converts to a verified evaluator world trajectory", LandPlannerTrajectoryAdapterBindsWorldPath);
        Run("LAND planner-to-evaluator synthetic loop detects occupancy disagreement", LandPlannerEvaluatorLoopDetectsOccupancyDisagreement);
        Run("LAND planner retries around known evaluator obstacles and keeps UNKNOWN fail-closed", LandEvaluatorGuidedPlannerReroutesKnownObstacle);
        Run("LAND evaluator-guided planner stops when support remains UNKNOWN", LandEvaluatorGuidedPlannerStopsOnUnknownSupport);
        Run("LAND evaluator-guided planner does not retry an obstacle without identity", LandEvaluatorGuidedPlannerRejectsUnidentifiedObstacle);
        Run("LAND route search trace captures bounded exact planner inputs", LandRouteSearchInputTraceIsBoundedAndDeterministic);
        Run("full route validation rejects mixed or discontinuous segment evidence", LandRoute3DValidationRejectsMixedSegments);
        Run("LAND planner candidate alignment is exact-bound and diagnostic only", LandPlannerCandidateAlignmentIsBounded);
        Run("LAND curvature planner rejects a behind target without reverse", LandCurvaturePlannerRejectsBehindTarget);
        Run("LAND departure selects a bounded forward arc for a rear destination", LandDepartureSelectsForwardArc);
        Run("LAND curvature planner fails closed when steering geometry is unknown", LandCurvaturePlannerRejectsUnknownGeometry);
        Run("vehicle tripwire blocks a passage that fits the body but not the tires", TripwireIncludesSeparateWheelFootprints);
        Run("scan-down evidence must cover the exact candidate and wheel support", ScanDownEvidenceRequiresCandidateCoverage);
        Run("ground clearance reports sampled terrain separation but keeps ray gaps unknown", GroundClearanceKeepsSampleGapsUnknown);
        Run("LandGeometryTapeMeasure refines actual sphere boundary and radius correction", LandGeometryTapeMeasureRefinesBoundary);
        Run("failed chassis clearance still collects independent stationary wheel support", ClearanceDiagnosticsRemainIndependent);
        Run("ground clearance underside projection selects the gravity-facing block side", GroundClearanceSelectsGravityFacingUnderside);
        Run("exact underbody clearance subtracts spatial coverage uncertainty", ExactUnderbodyClearanceRequiresConservativeMargin);
        Run("exact body diagnostic scans a fresh bounded batch when grid data is available", ExactBodySurfaceProbeWaitsForUsableSample);
        Run("ground clearance rejects pose, gravity, geometry and stale-query mismatches", GroundClearanceRejectsMismatches);
        Run("ground clearance distinguishes terrain from grid obstacles", GroundClearanceClassifiesTerrainSeparately);
        Run("wheel support accepts only exact stable terrain or static-grid collision surfaces", WheelSupportRequiresVerifiedStableSurface);
        Run("direct terrain physics hit remains valid when entity sphere omits voxel proxy", WheelSupportVoxelRayDoesNotRequireEntitySphere);
        Run("wheel support ray skips only exact vehicle assembly hits", WheelSupportRaySkipsExactAssemblyHits);
        Run("wheel placement collider matches installed game cylinder dimensions", WheelPlacementColliderMatchesEngineGeometry);
        Run("ground clearance trajectory requires intermediate and stopping poses plus interval bounds", GroundClearanceTrajectoryIsBounded);
        Run("assembly classification excludes docked grids and requires trailer participation", VehicleAssemblyClassificationIsTyped);
        Run("agent wireframe escapes metadata and rejects unsafe selectors", WireframeValidatesAndEscapesInput);
        Run("agent wireframe caps block geometry and reports truncation", WireframeCapsGeometry);
        Run("tripwire blocks a narrow passage that centerline clearance misses", TripwireBlocksNarrowPassage);
        Run("tripwire blocks obstacles between ray samples when volume geometry is known", TripwireBlocksBetweenRays);
        Run("tripwire uses exact rotated collision-cell bounds without weakening margins", TripwireUsesRotatedCollisionCellBounds);
        Run("tripwire segment-to-box distances match deterministic dense geometry references", TripwireSegmentBoxDistanceMatchesDenseReference);
        Run("tripwire uses an orientation-independent envelope for turning overhang", TripwireCoversTurningOverhang);
        Run("tripwire keeps unobserved reverse space unknown", TripwireReverseNeedsObservedSpace);
        Run("wheel support needs central contact and a conservative tread majority", WheelSupportCoverageIsConservative);
        Run("wheel center seam miss requires two same-surface bracketing probes", WheelSupportCenterSeamRequiresBracketedEvidence);
        Run("wheel support lanes include the exact tread center within the spacing bound", WheelSupportLanesIncludeExactCenter);
        Run("wheel support retries one exact missing ray and remains fail closed", WheelSupportRayRetryIsBounded);
        Run("tripwire reports wheel support separately from chassis clearance", TripwireRequiresWheelSupport);
        Run("tripwire rejects unbounded wheel and suspension articulation", TripwireRejectsUnboundedArticulation);
        Run("tripwire rejects stale or mismatched observations", TripwireRejectsStaleAndMismatchedEvidence);
        Run("corridor profiler fixtures preserve evaluator classifications", CorridorProfilerDecisionFixtures);
        Run("clearance traces carry package provenance with explicit source overrides", ClearanceTraceCarriesBuildProvenance);
        Run("clearance traces retain observation age and evaluator gate inputs", ClearanceTraceRetainsGateInputs);
        Run("clearance traces cap captured geometry and preserve truncation receipts", ClearanceTraceCaptureBoundsEvidence);
        Run("clearance trace recorder samples changes and bounds run output", ClearanceTraceRecorderIsBounded);
        Run("tripwire marks fully observed supported path traversable", TripwireAllowsVerifiedPath);
        Run("tripwire checks intermediate path configurations continuously", TripwireChecksIntermediatePath);
        Run("tripwire includes the bounded stopping trajectory", TripwireChecksStoppingDistance);
        Run("underbody footprint uses exact rotated body corners without AABB yaw inflation", UnderbodyFootprintProjectionUsesExactCorners);
        Run("underbody samples follow individual block footprints and local bottoms", UnderbodyFootprintSamplingPreservesBlockUnion);
        Run("underbody surface uses exact collision hit instead of grid-cell corner", UnderbodyExactSurfaceOffsetIsValidated);
        Run("underbody gravity-plane basis handles vehicle pitch and roll", GravityPlaneBasisHandlesVehicleTilt);
        Run("W 0.482 meter point-ray obstruction remains unknown without obstacle volume", TripwireW0738RayEvidenceRemainsUnknown);
        Run("tripwire envelope builder requires complete conservative extension bounds", TripwireEnvelopeBuildRequiresDeclaredBounds);
        Run("movement preflight authorizes only fresh all-pass evidence bound to one run", MovementPreflightRequiresAllPasses);
        Run("preflight-only retries unknown startup evidence and completes only after host approval", PreflightOnlyWaitsForFinalEvidence);
        Run("preflight-only terminal completion is reported as success", PreflightOnlyTerminalStatusIsComplete);
        Run("preflight safety remains unknown until controller and speed are observable", PreflightSafetyWaitsForControllerEvidence);
        Run("preflight entity retry uses production cadence and waits on unknown startup evidence", PreflightStartupRetryUsesProductionCadence);
        Run("simulated shared storage heartbeat and exact approval use production codecs", PreflightHandshakeRoundTripsSimulatedWorldStorage);
        Run("actuator and brake readiness distinguish unknown from externally active state", ActuatorAndBrakeReadinessClassifyOwnership);
        Run("operation deadline terminates while actuator dispatch remains gated", MovementOperationDeadlineIsBounded);
        Run("timeout remains the terminal receipt outcome when stopping reports an error", TimeoutReceiptStatusSurvivesStopError);
        Run("movement preflight fails closed for missing, unknown, failed, or stale evidence", MovementPreflightFailsClosed);
        Run("movement preflight invalidates on run, fixture, and state changes", MovementPreflightInvalidatesChangedContext);
        Run("failed movement preflight does not dispatch a movement command", FailedPreflightDoesNotDispatch);
        Run("movement callback exceptions stop owned actuators and fail closed", MovementCallbackExceptionStopsAndFailsClosed);
        Run("wheel stop preserves externally changed actuators", WheelStopPreservesExternalChanges);
        Run("missing ordinary actuator availability prevents all dispatch", ActuatorFailureDoesNotDispatch);
        Run("movement preflight emits machine-readable per-check evidence", MovementPreflightEmitsEvidence);
        Run("host preflight snapshots remain immutable while latest view advances", MovementPreflightSnapshotsAreImmutable);
        Run("simulation evidence cadence handles first write and tick boundaries", SimulationEvidenceCadenceHandlesBoundaries);
        Run("VRageCage context binds run fixture command and immutable source hashes", PreflightContextBindsRunAndSources);
        Run("Voidwright heartbeat rejects stale and cross-grid sensor evidence", PreflightHeartbeatBindsFreshSensor);
        Run("mod session liveness advances after finite preflight denial", SessionLivenessAdvancesAfterTerminalPreflight);
        Run("mod-owned depth liveness and safe-hold handoff are exact-run bound", ModOwnedDepthTerminalOutcomesAreRunBound);
        Run("world-storage activation is bounded and run-command bound", ModActivationIsBoundedAndStrict);
        Run("host approval acknowledges only the exact live mod heartbeat", HostApprovalBindsHeartbeat);
        Run("stage-two discovery binding matches emitted JSON fields and rejects mismatches", StageTwoDiscoveryJsonFieldsMatchSerializedJson);
        Run("movement sensor gate binds fresh scans to the current grid and pinned camera", SensorPreflightBindsCurrentGridAndCamera);
        Run("direct maneuvers validate bounded planner-independent segments and fresh exact gates", DirectManeuversAreBoundedAndFailClosed);
        Run("host accepts only exact zero-only stationary hold plans with fresh matching discovery", DirectManeuverCommandAcceptanceIsNarrow);
        Run("direct maneuver telemetry keeps command response and terminal outcome separate", DirectManeuverTelemetrySeparatesCommandAndResponse);
        Run("wheel propulsion polarity follows controller/grid alignment and inversion", WheelPropulsionPolarityUsesMountedFrame);
        Run("LAND adapter propulsion preserves per-wheel native direction", LandAdapterUsesPerWheelPropulsionMapping);
        Run("LAND speed demand scales acceleration proportionally while preserving bounded braking", LandAdapterDemandScalesProportionally);
        Run("direct steering override compensates installed suspension inversion", WheelSteeringOverrideCompensatesInvertSteer);
        Run("direct wheel overrides preserve native per-wheel propulsion direction", DirectWheelOverrideSignsMatchNativeDrive);
        Run("direct command acceptance matches all mapped wheel values and rejects conflicts", DirectWheelCommandAcceptanceMatchesMappedValues);
        Run("direct maneuver enforces speed, authority, and excursion stops on every host sample", DirectManeuverImmediateSafetyStop);
        Run("C8 speed denial retains its failed safety check and measured bound", C8PreflightDenialRetainsReason);
        Run("direct maneuver host sample sequence advances independently of frozen mod tick", DirectManeuverSeparatesHostAndModTicks);
        Run("direct maneuver cancellation and completion wait for distinct stationary samples", DirectManeuverLifecycleRequiresStationaryHold);
        Run("direct maneuver lease waits for three fresh samples inside strict startup rest bounds", DirectManeuverStartupStationaryGateIsStrict);
        Run("direct maneuver executor bounds segments, stop confirmation, cancellation, and owned cleanup", DirectManeuverExecutorIsBoundedAndFailClosed);
        Run("direct maneuver throttle tapers near speed cap and stop confirmation rejects cumulative drift", DirectManeuverFeedbackAndStationaryWindowAreBounded);
        Run("operation lease rejects stale, competing, wrong-vehicle/controller, takeover, partial, and external writes", DirectManeuverOperationLeaseIsFailClosed);
        Run("offline broker rejects unknown writers and generic fallback and binds stop failure", DirectManeuverBrokerContractIsFailClosed);
        Run("direct maneuver broker requires audited cooperative writers and operation-scoped stop", DirectManeuverBrokerRequiresCompleteCapabilities);
        Run("cached LAND actuator session rejects grid, controller, operation, inventory, and expiry changes", DirectActuatorSessionBindingIsExactAndExpiring);
        Run("stop-only capability survives movement expiry and funnels emergency writes", DirectManeuverStopCapabilityFencesExpiredMovement);
        Run("run-bound world-storage capability grants exact direct operation token and revokes on stop", DirectManeuverCapabilityArtifactRoundTripsExactLease);
        Run("direct maneuver controller lease fails closed on takeover or unknown main cockpit", DirectManeuverControllerTakeoverIsFailClosed);
        Run("local test control binds explicit authorization, fresh exact-grid wheels, bounded commands, and stop paths", LocalVehicleTestControlIsFailClosed);
        Run("local test adds only the exact W grid controller and wheel-subgrid binding", LocalVehicleTestWBindingIsExact);
        Run("W stage-two navigation leaves discovery-only routing only for exact host review", SmoothWStageTwoNavigationEntersHostReview);
        Run("W brake preparation is run-bound, supported, writer-audited, and propulsion-neutral", BrakePreparationRequiresSafeExactState);
        Run("local test adaptive obstacle scan stops on hits and fails closed on incomplete evidence", LocalVehicleTestObstacleStopIsFailClosed);
        Run("local test baseline requires exact q identity, wheel subgrids, camera clearance, physics, and stable samples", LocalVehicleTestBaselineIsFailClosed);
        Run("local test wire codec stays compatible with the game's C# 6 mod compiler", LocalVehicleTestWireUsesCSharp6Syntax);
        Run("PlayerSession join gate only rejects otherwise-accepted joins when closed", PlayerSessionJoinGateIsFailClosed);
        Run("PlayerSession worker-plugin wire is exact, bounded, and identity-bound", PlayerSessionAdmissionWireIsExact);
        Run("local steering proof carries forward only after exact live neutral stop-ready checks", LocalVehicleTestDirectionProofCarryIsFailClosed);
        Run("local test displacement baseline is run-scoped and fail-closed", LocalVehicleTestDisplacementIsFailClosed);
        Run("stage-two handshake rejects run replay, session mismatch, duplicate wheels, and expiry", DiscoveryHandshakeWireRejectsReplayAndSessionMismatch);
        Run("direct maneuver Agent Core binding rejects missing, wrong, moved, stale, or incomplete discovery", DirectManeuverAgentCoreBindingIsFailClosed);
        Run("Agent Core discovery rejects prior-session export replay", AgentCoreDiscoveryRejectsPriorSessionReplay);
        Run("preflight-only activation binds exact grid and cannot carry maneuver segments", PreflightOnlyActivationBindsExactGrid);
        Run("block lifecycle diagnostic enforces schema, run binding, target, and observed identities", BlockLifecycleDiagnosticBindingIsFailClosed);
        Console.WriteLine($"Voidwright core: {passed}/{total} checks passed.");
    }

    private static void AgentCoreDiscoveryRejectsPriorSessionReplay()
    {
        var currentSession = new string('a', 32);
        var previousSession = new string('b', 32);
        Check(AgentCoreDiscoverySessionPolicy.IsCurrentSession(currentSession, currentSession),
            "current-session discovery export was rejected");
        Check(!AgentCoreDiscoverySessionPolicy.IsCurrentSession(previousSession, currentSession),
            "fresh-looking prior-session discovery export was accepted");
        Check(!AgentCoreDiscoverySessionPolicy.IsCurrentSession("not-a-run-id", currentSession),
            "malformed discovery run ID was accepted");
    }

    private static void WheelPropulsionPolarityUsesMountedFrame()
    {
        Check(WheelPropulsionMapping.ResolvePolarity(-1, false) == -1 &&
              WheelPropulsionMapping.ResolvePolarity(1, false) == 1 &&
              WheelPropulsionMapping.ResolvePolarity(-1, true) == 1 &&
              WheelPropulsionMapping.ResolvePolarity(1, true) == -1,
            "controller/grid direction and wheel inversion combine into the propulsion sign");
        Check(WheelPropulsionMapping.ResolvePolarity(0, false) == 0 &&
              WheelPropulsionMapping.ResolvePolarity(double.NaN, false) == 0,
            "ambiguous or invalid frame alignment fails closed");
    }

    private static void WheelSteeringOverrideCompensatesInvertSteer()
    {
        Check(WheelSteeringMapping.ResolveDirectOverride(0.15, true) == 0.15 &&
              WheelSteeringMapping.ResolveDirectOverride(0.15, false) == -0.15 &&
              WheelSteeringMapping.ResolveDirectOverride(-0.15, true) == -0.15 &&
              WheelSteeringMapping.ResolveDirectOverride(-0.15, false) == 0.15,
            "direct steering override did not match MyMotorSuspension.Steer inversion behavior");
        Check(WheelSteeringMapping.ResolveDirectOverride(double.NaN, true) == 0 &&
              WheelSteeringMapping.ResolveDirectOverride(double.PositiveInfinity, false) == 0,
            "non-finite direct steering input was not neutralized");
    }

    private static void WLandSteeringPolarityIsConsistent()
    {
        var rightCorrection = DepthAvoidancePolicy.SteeringCommand(Math.PI / 12.0, false);
        var leftCorrection = DepthAvoidancePolicy.SteeringCommand(-Math.PI / 12.0, false);
        Check(Math.Abs(rightCorrection + 1.0) < 1e-9 && Math.Abs(leftCorrection - 1.0) < 1e-9,
            "W's measured steering sign or 15-degree normalization changed");
        Check(DepthAvoidancePolicy.SteeringCommand(Math.PI / 12.0, true) == 1.0 &&
              DepthAvoidancePolicy.SteeringCommand(-Math.PI / 12.0, true) == -1.0,
            "reverse steering did not swap the forward map");
        Check(DepthAvoidancePolicy.ResolveSteeringOverride(rightCorrection, true) == rightCorrection &&
              DepthAvoidancePolicy.ResolveSteeringOverride(rightCorrection, false) == -rightCorrection,
            "suspension inversion was not composed with the W heading map");
    }

    private static void DirectWheelOverrideSignsMatchNativeDrive()
    {
        var wheels = new[]
        {
            new { Id = 104326076815143335L, RevolveInvert = true },
            new { Id = 137181966790677954L, RevolveInvert = false },
            new { Id = 102601932682680356L, RevolveInvert = false },
            new { Id = 141177257262231226L, RevolveInvert = true }
        };
        foreach (var input in new[] { -0.05, 0.05 })
        foreach (var wheel in wheels)
        foreach (var invertPropulsion in new[] { false, true })
        {
            var nativeInputForward = input > 0;
            var nativeAccelerateForward = nativeInputForward != invertPropulsion;
            var expectedWheelUp = wheel.RevolveInvert == nativeAccelerateForward;
            var direct = WheelPropulsionMapping.ResolveDirectOverride(input,
                wheel.RevolveInvert, invertPropulsion);
            var overrideAccelerateForward = (direct > 0) != invertPropulsion;
            Check(direct != 0 && (overrideAccelerateForward == expectedWheelUp),
                "wheel " + wheel.Id + " direct sign matches the native " +
                (input > 0 ? "forward" : "reverse") + " impulse for inversion=" + invertPropulsion);
        }
        var forwardSigns = new[] { 1.0, -1.0, -1.0, 1.0 };
        var reverseSigns = new[] { -1.0, 1.0, 1.0, -1.0 };
        for (var index = 0; index < wheels.Length; index++)
        {
            var forward = WheelPropulsionMapping.ResolveDirectOverride(0.05,
                wheels[index].RevolveInvert, false);
            var reverse = WheelPropulsionMapping.ResolveDirectOverride(-0.05,
                wheels[index].RevolveInvert, false);
            Check(Math.Sign(forward) == forwardSigns[index] && Math.Sign(reverse) == reverseSigns[index],
                "wheel " + wheels[index].Id + " has the audited alternating forward/reverse override signs");
        }
        Check(WheelPropulsionMapping.ResolveDirectOverride(0, true, false) == 0 &&
              WheelPropulsionMapping.ResolveDirectOverride(double.NaN, false, false) == 0,
            "zero or invalid controller input does not create a wheel override");
    }

    private static void LandAdapterUsesPerWheelPropulsionMapping()
    {
        var revolveInvert = new[] { true, false, false, true };
        var expected = new[] { 1, -1, -1, 1 };
        for (var index = 0; index < revolveInvert.Length; index++)
        {
            var mapped = WheelPropulsionMapping.ResolveAdapterOverride(0.05, true,
                revolveInvert[index], false);
            Check(Math.Sign(mapped) == expected[index] && Math.Abs(mapped) <= 0.02 + 1e-9,
                "LAND adapter propulsion must use the audited W wheel signs and conservative 0.02 duty limit");
            Check(WheelPropulsionMapping.ResolveAdapterOverride(0.05, false,
                    revolveInvert[index], false) == 0,
                "a non-propulsive wheel must always receive neutral propulsion");
        }
        Check(Math.Abs(WheelPropulsionMapping.ResolveAdapterOverride(0.4, true, true, false) - 0.02) < 1e-9 &&
              Math.Abs(WheelPropulsionMapping.ResolveAdapterOverride(-0.4, true, true, false) + 0.02) < 1e-9,
            "the W adapter must cap large controller requests to the conservative 0.02 duty");
    }

    private static void LandAdapterDemandScalesProportionally()
    {
        Check(Math.Abs(WheelPropulsionMapping.ScaleLandAdapterDemand(1, true) - 0.012) < 1e-9 &&
              Math.Abs(WheelPropulsionMapping.ScaleLandAdapterDemand(0.5, true) - 0.006) < 1e-9 &&
              Math.Abs(WheelPropulsionMapping.ScaleLandAdapterDemand(-0.5, false) + 0.01) < 1e-9 &&
              Math.Abs(WheelPropulsionMapping.ScaleLandAdapterDemand(-1, false) + 0.02) < 1e-9,
            "forward acceleration must scale proportionally to 60 percent of validated duty while braking retains the full 0.02 cap");
        Check(Math.Abs(WheelPropulsionMapping.ScaleLandAdapterDemand(-1, true) + 0.012) < 1e-9 &&
              WheelPropulsionMapping.ScaleLandAdapterDemand(double.NaN, true) == 0 &&
              Math.Abs(WheelPropulsionMapping.ScaleLandAdapterDemand(2, true) - 0.012) < 1e-9,
            "reverse acceleration remains proportional, invalid input fails closed, and normalized demands remain bounded");
    }

    private static void DirectWheelCommandAcceptanceMatchesMappedValues()
    {
        var wheels = new[]
        {
            new { Id = 104326076815143335L, RevolveInvert = true, InvertPropulsion = false },
            new { Id = 137181966790677954L, RevolveInvert = false, InvertPropulsion = false },
            new { Id = 102601932682680356L, RevolveInvert = false, InvertPropulsion = false },
            new { Id = 141177257262231226L, RevolveInvert = true, InvertPropulsion = false }
        };
        foreach (var input in new[] { -0.1, 0.1 })
        {
            var mapped = new Dictionary<long, double>();
            foreach (var wheel in wheels)
                mapped.Add(wheel.Id, WheelPropulsionMapping.ResolveDirectOverride(input,
                    wheel.RevolveInvert, wheel.InvertPropulsion));
            foreach (var wheel in wheels)
            {
                var expected = mapped[wheel.Id];
                Check(DirectManeuverExecutor.IsCommandValueExpected(
                          DirectManeuverActuatorChannel.PropulsionOverride, wheel.Id, expected,
                          0, input, false, mapped),
                    "wheel " + wheel.Id + " accepted its individually mapped " + input + " propulsion value");
                Check(!DirectManeuverExecutor.IsCommandValueExpected(
                          DirectManeuverActuatorChannel.PropulsionOverride, wheel.Id, -expected,
                          0, input, false, mapped),
                    "wheel " + wheel.Id + " rejected a conflicting uniform-sign expectation");
            }
        }
        var incomplete = new Dictionary<long, double> { [wheels[0].Id] = 0.1 };
        Check(!DirectManeuverExecutor.IsCommandValueExpected(
                  DirectManeuverActuatorChannel.PropulsionOverride, wheels[1].Id, 0.1,
                  0, 0.1, false, incomplete),
            "a missing wheel mapping was not rejected");
        Check(DirectManeuverExecutor.IsCommandValueExpected(
                  DirectManeuverActuatorChannel.PropulsionOverride, wheels[1].Id, 0,
                  0, 0.1, true, new Dictionary<long, double> { [wheels[1].Id] = 0 }),
            "controlled stop did not accept the mapped neutral wheel value");
    }

    private static void DirectManeuverImmediateSafetyStop()
    {
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(false,
                  DirectManeuverKind.ForwardDistance, 0.1, 0.2, 0, 7.5, out _),
            "stale run-bound authority did not request an immediate stop");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true,
                  DirectManeuverKind.ForwardDistance, 0.201, 0.2, 0, 7.5, out _),
            "forward overspeed did not request a stop on the current host sample");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true,
                  DirectManeuverKind.ReverseDistance, -0.201, 0.2, 0, 7.5, out _),
            "reverse overspeed did not request a stop on the current host sample");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true,
                  DirectManeuverKind.ForwardDistance, 0.2, 0.2, 7.5, 7.5, out _),
            "7.5-meter pre-boundary hard stop was not enforced");
        Check(!DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true,
                   DirectManeuverKind.ForwardDistance, 0.2, 0.2, 7.49, 7.5, out _) &&
              !DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true,
                   DirectManeuverKind.StationaryHold, 0.2, 0, 0, 7.5, out _),
            "safe movement below the cap or a stationary-hold settling sample was misclassified");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true,
                  DirectManeuverKind.ForwardDistance, double.NaN, 0.2, 0, 7.5, out _),
            "invalid speed telemetry did not fail closed");
        var started = new DateTime(2026, 10, 19, 12, 0, 0, DateTimeKind.Utc);
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true, started,
                  started.AddSeconds(45), started.AddSeconds(45), DirectManeuverKind.ForwardDistance,
                  0, 0.2, 0, 7.5, out _),
            "frozen simulation time bypassed the wall-clock deadline");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true, started,
                  started.AddMilliseconds(1100), started, DirectManeuverKind.ForwardDistance,
                  0, 0.2, 0, 7.5, out _),
            "stale host capture was accepted while simulation time was frozen");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(true, started,
                  started.AddMilliseconds(100), started.AddMilliseconds(100), DirectManeuverKind.ForwardDistance,
                  0, 0.2, 7.5, 7.5, out _),
            "host-time excursion guard missed the hard distance boundary");
    }

    private static void C8PreflightDenialRetainsReason()
    {
        var now = DateTime.UtcNow;
        var names = new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
            "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
            "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
            "movement_interface_readiness" };
        var checks = new List<PreflightCheck>();
        foreach (var name in names)
            checks.Add(new PreflightCheck(name,
                name == "safety_configuration" ? PreflightStatus.Fail : PreflightStatus.Pass,
                name == "safety_configuration"
                    ? "Direct maneuver speed or timeout bound failed; measured speed exceeded allowed speed."
                    : "ok",
                name == "safety_configuration"
                    ? "maxSpeed=0.2;currentSpeed=0.359;allowedSpeed=0.3;timeoutTicks=1440"
                    : "ok", "VoidwrightLabPreflight", now));
        var preflight = new MovementPreflight(PreflightRunId, PreflightOperationId,
            PreflightFixture, PreflightState, now, checks);
        var summary = preflight.NonPassingSummary();
        Check(MovementPreflight.MustStopAfterHostApproval(preflight, true),
            "C8-style host-approved failed speed check did not become a terminal denial");
        Check(summary.Contains("safety_configuration:FAIL") && summary.Contains("currentSpeed_0.359") &&
              summary.Contains("allowedSpeed_0.3"),
            "terminal diagnostic lost the failed C8 check or measured speed bound");
    }

    private static void DirectManeuverSeparatesHostAndModTicks()
    {
        var captured = new DateTime(2026, 10, 19, 21, 58, 30, DateTimeKind.Utc);
        DirectManeuverExecutionSample Sample(long hostSequence, long modTick, DateTime at) =>
            new DirectManeuverExecutionSample(PreflightRunId, PreflightFixture, PreflightOperationId,
                456, 123, 456, hostSequence, at, at, 0, 0, 0, 90, 0, null,
                true, true, 4, true, true, false, null, null,
                1, 0, 0, 0, 1, 1, modTick);
        var first = Sample(61, 60, captured);
        var second = Sample(62, 60, captured.AddMilliseconds(16));
        var heartbeatLost = Sample(63, -1, captured.AddMilliseconds(32));
        Check(second.HostSampleSequence > first.HostSampleSequence &&
              second.ModSimulationTick == first.ModSimulationTick,
            "repeated mod heartbeat tick froze the host's independent sample sequence");
        Check(heartbeatLost.HostSampleSequence > second.HostSampleSequence &&
              heartbeatLost.ModSimulationTick == -1 && heartbeatLost.CapturedUtc > second.CapturedUtc,
            "host telemetry could not continue with an unavailable mod heartbeat");
        Check(DirectManeuverExecutor.TryGetImmediateSafetyStopReason(false,
                  DirectManeuverKind.ForwardDistance, 0.25, 0.2, 0, 7.5, out _),
            "host speed safety stopped running when mod heartbeat authority was lost");
    }

    private static void DirectManeuverBrokerRequiresCompleteCapabilities()
    {
        Check(DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, true, true, true, true, true),
            "all shared broker capabilities authorize the policy gate");
        Check(!DirectManeuverBrokerDispatchGate.CanDispatch(false, true, true, true, true, true, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, false, true, true, true, true, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, false, true, true, true, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, false, true, true, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, true, false, true, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, true, true, false, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, true, true, true, false, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, true, true, true, true, false),
            "each missing lease, attestation, operator, writer audit, readback, stop, or stable-priority capability denies dispatch");
    }

    private static void DirectActuatorSessionBindingIsExactAndExpiring()
    {
        var now = new DateTime(2026, 10, 21, 12, 0, 0, DateTimeKind.Utc);
        var expiry = now.AddSeconds(45);
        Check(DirectManeuverActuatorSessionBindingPolicy.IsValid(now, expiry,
                  456, 123, PreflightOperationId, 456, 123, PreflightOperationId, 4, 4, 4),
            "fresh cache for the exact operation, controller, grid, and wheel inventory was rejected");
        Check(!DirectManeuverActuatorSessionBindingPolicy.IsValid(now, expiry,
                  456, 123, PreflightOperationId, 789, 123, PreflightOperationId, 4, 4, 4) &&
              !DirectManeuverActuatorSessionBindingPolicy.IsValid(now, expiry,
                  456, 123, PreflightOperationId, 456, 124, PreflightOperationId, 4, 4, 4) &&
              !DirectManeuverActuatorSessionBindingPolicy.IsValid(now, expiry,
                  456, 123, PreflightOperationId, 456, 123, "22222222222222222222222222222222", 4, 4, 4),
            "cache remained usable after its grid, controller, or operation binding changed");
        Check(!DirectManeuverActuatorSessionBindingPolicy.IsValid(now, expiry,
                  456, 123, PreflightOperationId, 456, 123, PreflightOperationId, 4, 3, 4) &&
              !DirectManeuverActuatorSessionBindingPolicy.IsValid(now, expiry,
                  456, 123, PreflightOperationId, 456, 123, PreflightOperationId, 4, 4, 3),
            "cache remained usable after wheel inventory changed or became incomplete");
        Check(!DirectManeuverActuatorSessionBindingPolicy.IsValid(expiry, expiry,
                  456, 123, PreflightOperationId, 456, 123, PreflightOperationId, 4, 4, 4),
            "expired actuator references remained valid at their expiry boundary");
    }

    private static void DirectManeuverAgentCoreBindingIsFailClosed()
    {
        Check(AgentCoreBindingPolicy.IsValid(TestAgentCoreId, TestAgentCoreId, 456, 456, 100, 100, 0, true),
            "fresh exact Core on the anchor grid was rejected");
        Check(!AgentCoreBindingPolicy.IsValid(0, TestAgentCoreId, 456, 456, 100, 100, 0, true) &&
              !AgentCoreBindingPolicy.IsValid(TestAgentCoreId, TestAgentCoreId + 1, 456, 456, 100, 100, 0, true),
            "missing or wrong Agent Core identity was accepted");
        Check(!AgentCoreBindingPolicy.IsValid(TestAgentCoreId, TestAgentCoreId, 456, 789, 100, 100, 0, true),
            "Agent Core moved to a different anchor grid without revoking the binding");
        Check(!AgentCoreBindingPolicy.IsValid(TestAgentCoreId, TestAgentCoreId, 456, 456, 98, 100, 1, true) &&
              !AgentCoreBindingPolicy.IsValid(TestAgentCoreId, TestAgentCoreId, 456, 456, 100, 100, 0, false),
            "stale or incomplete Core discovery was accepted");
        Check(!DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, false, true, true, true, true) &&
              !DirectManeuverBrokerDispatchGate.CanDispatch(true, true, true, true, true, true, true, false),
            "operator takeover or controller-priority change did not revoke dispatch");
        Check(!DirectManeuverBrokerDispatchGate.CanDispatch(false, true, true, true, true, true, true, true),
            "WorldStorage transport availability was treated as independently verified lease authority");
    }

    private static void DirectManeuversAreBoundedAndFailClosed()
    {
        var now = DateTime.UtcNow;
        var plan = Plan(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, new[]
            {
                new DirectManeuverSegment(DirectManeuverKind.SteerAngle, 35, 0, 60),
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 1.5, 0.25, 300),
                new DirectManeuverSegment(DirectManeuverKind.Stop, 0, 0, 120),
                new DirectManeuverSegment(DirectManeuverKind.SteerAngle, -35, 0, 60),
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 1, 0.25, 300),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 120),
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 1.5, 0.25, 300),
                new DirectManeuverSegment(DirectManeuverKind.Stop, 0, 0, 120),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 120)
            });
        Check(plan.IsValid(out _), "composable three-point-turn segments did not validate");
        var zeroOnlyPlan = Plan(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, new[]
            {
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 60)
            });
        Check(zeroOnlyPlan.IsValid(out _) && zeroOnlyPlan.IsZeroActuationOnly &&
              zeroOnlyPlan.ToCompactSegments() == "W,0,0,60" &&
              zeroOnlyPlan.AllowsActuatorValues(0, 0) &&
              !zeroOnlyPlan.AllowsActuatorValues(0.000001, 0) &&
              !zeroOnlyPlan.AllowsActuatorValues(0, -0.000001) &&
              !zeroOnlyPlan.AllowsActuatorValues(double.NaN, 0) &&
              !plan.IsZeroActuationOnly,
            "zero-only stationary hold accepted a nonzero or nonfinite actuator value");
        Check(DirectManeuverPlan.TryParseCompactSegments(plan.ToCompactSegments(), PreflightRunId,
                "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", PreflightOperationId, 456, 123, TestAgentCoreId, out var reparsed) &&
              reparsed.Segments.Count == plan.Segments.Count,
            "serialized direct segments did not round-trip through the strict bounded parser");
        Check(!DirectManeuverPlan.TryParseCompactSegments(plan.ToCompactSegments() + "|bad", PreflightRunId,
                "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", PreflightOperationId, 456, 123, TestAgentCoreId, out _),
            "compact direct-segment parser accepted malformed trailing data");

        var evidence = Evidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 3.4, now, true, now, true, now, true, true,
            true, true, true, true);
        Check(plan.CanDispatch(evidence, now.AddMilliseconds(10), out _), "fresh exact host/mod/sensor and ownership evidence did not authorize dispatch");
        var noParticipatingWriterPath = Evidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 5, now, true, now, true, now, true, true,
            false, true, true, true);
        Check(!plan.CanDispatch(noParticipatingWriterPath, now, out _),
            "unavailable participating-writer path authorized movement");
        var missingCoreEvidence = new DirectManeuverEvidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 4.0, now, true, now, true, now, true, true,
            true, true, true, true, 0);
        var wrongCoreEvidence = new DirectManeuverEvidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 4.0, now, true, now, true, now, true, true,
            true, true, true, true, TestAgentCoreId + 1);
        Check(!plan.CanDispatch(missingCoreEvidence, now, out _) &&
              !plan.CanDispatch(wrongCoreEvidence, now, out _) &&
              !new DirectManeuverPlan(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", PreflightOperationId,
                  456, 123, plan.Segments).CanDispatch(evidence, now, out _),
            "missing or mismatched plan/evidence Agent Core ID authorized dispatch");
        Check(!plan.CanDispatch(evidence, now.AddSeconds(2), out _), "stale preflight evidence authorized dispatch");
        var blockedBrake = Evidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 3.4, now, true, now, true, now, true, true,
            true, false, false);
        Check(!plan.CanDispatch(blockedBrake, now, out _), "unknown brake ownership authorized dispatch");
        var noSafeStop = Evidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 3.4, now, true, now, true, now, true, true,
            true, true, true, false);
        Check(!plan.CanDispatch(noSafeStop, now, out _), "available brake setter without a guaranteed controlled stop authorized dispatch");
        var mismatchedSensor = Evidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 457, 3.4, now, true, now, true, now, true, true,
            true, true, true);
        Check(!plan.CanDispatch(mismatchedSensor, now, out _), "cross-grid sensor evidence authorized dispatch");
        var blocked = Plan(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 3.01, 0.25, 300) });
        Check(!blocked.IsValid(out _), "reverse distance exceeded the existing three-meter limit");
        var tinyReverse = Plan(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 0.1, 0.1, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        Check(tinyReverse.IsValid(out _), "bounded 0.1-meter reverse direction probe was rejected");
        var fastReverse = Plan(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 1, 0.51, 300) });
        Check(!fastReverse.IsValid(out _), "reverse speed exceeded the existing 0.5 m/s limit");
        var blockedSensor = Evidence(PreflightRunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            PreflightOperationId, 456, 123, 456, 2.0, now, true, now, true, now, true, true,
            true, true, true);
        Check(!plan.CanDispatch(blockedSensor, now, out _), "obstacle clearance below the existing threshold authorized dispatch");
    }

    private static void DirectManeuverCommandAcceptanceIsNarrow()
    {
        var run = PreflightRunId;
        var fixture = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        var operation = PreflightOperationId;
        const long grid = 456, controller = 123, core = 789;
        const string compact = "W,0,0,60";
        Check(DirectManeuverPlan.TryParseCompactSegments(compact, run, fixture, operation,
                  grid, controller, core, out var accepted) &&
              DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  accepted, run, fixture, operation, grid, controller, core, compact, 180),
            "exact one-segment stationary hold with its stop budget was rejected");

        Check(!DirectManeuverPlan.TryParseCompactSegments("W,0,0,60|bad", run, fixture,
                  operation, grid, controller, core, out _) &&
              DirectManeuverPlan.TryParseCompactSegments(compact, run, fixture, operation,
                  grid, controller, core, out var wrongGridPlan) &&
              !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  wrongGridPlan, run, fixture, operation, grid + 1, controller, core, compact, 180) &&
              !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  accepted, run + "1", fixture, operation, grid, controller, core, compact, 180) &&
              !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  accepted, run, fixture + "1", operation, grid, controller, core, compact, 180) &&
              !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  accepted, run, fixture, operation + "1", grid, controller, core, compact, 180) &&
              !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  accepted, run, fixture, operation, grid, controller, core, compact, 179),
            "malformed, wrong-grid, or unbudgeted hold command was accepted");

        Check(DirectManeuverPlan.TryParseCompactSegments("F,0.25,0.1,60;W,0,0,60", run,
                  fixture, operation, grid, controller, core, out var nonzero) &&
              !DirectManeuverCommandAcceptancePolicy.IsZeroOnlyStationaryHold(
                  nonzero, run, fixture, operation, grid, controller, core,
                  "F,0.25,0.1,60;W,0,0,60", 240) &&
              !DirectManeuverPlan.TryParseCompactSegments("W,0.001,0,60", run, fixture,
                  operation, grid, controller, core, out _),
            "nonzero actuation was accepted as a zero-only hold");

        var now = DateTime.UtcNow;
        Check(DirectManeuverCommandAcceptancePolicy.IsDiscoveryFresh(now.AddSeconds(-14), now,
                  TimeSpan.FromSeconds(15)) &&
              !DirectManeuverCommandAcceptancePolicy.IsDiscoveryFresh(now.AddSeconds(-16), now,
                  TimeSpan.FromSeconds(15)) &&
              !DirectManeuverCommandAcceptancePolicy.IsDiscoveryFresh(now.AddSeconds(1), now,
                  TimeSpan.FromSeconds(15)),
            "stale or future discovery snapshot passed freshness policy");
        Check(DirectManeuverCommandAcceptancePolicy.MatchesDiscoveryIdentity(run, 44,
                  grid, controller, core, run, 44, grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesDiscoveryIdentity(run, 44,
                  grid + 1, controller, core, run, 44, grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesDiscoveryIdentity(run, 44,
                  grid, controller + 1, core, run, 44, grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesDiscoveryIdentity(run, 44,
                  grid, controller, core + 1, run, 44, grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesDiscoveryIdentity(run, 45,
                  grid, controller, core, run, 44, grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesDiscoveryIdentity(run + "1", 44,
                  grid, controller, core, run, 44, grid, controller, core),
            "cross-run, stale-tick, wrong-grid, controller, or Agent Core discovery was accepted");
        Check(DirectManeuverCommandAcceptancePolicy.MatchesFreshDiscoveryAdvance(
                  run, 45, "b".PadLeft(64, '2'), grid, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesFreshDiscoveryAdvance(
                  run, 43, "b".PadLeft(64, '2'), grid, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesFreshDiscoveryAdvance(
                  run, 45, "b".PadLeft(64, '2'), grid + 1, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core) &&
              !DirectManeuverCommandAcceptancePolicy.MatchesFreshDiscoveryAdvance(
                  run, 44, "b".PadLeft(64, '2'), grid, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core),
            "fresh tick advancement did not preserve exact run, tick monotonicity, fingerprint, and entity identity rules");
        Check(DirectManeuverCommandAcceptancePolicy.FreshDiscoveryAdvanceFailure(
                  run, 43, "a".PadLeft(64, '1'), grid, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core) == "discovery.simulationTick_regressed" &&
              DirectManeuverCommandAcceptancePolicy.FreshDiscoveryAdvanceFailure(
                  run, 44, "b".PadLeft(64, '2'), grid, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core) == "discovery.fingerprint_changed_without_tick_advance" &&
              DirectManeuverCommandAcceptancePolicy.FreshDiscoveryAdvanceFailure(
                  run, 45, "b".PadLeft(64, '2'), grid + 1, controller, core,
                  run, 44, "a".PadLeft(64, '1'), grid, controller, core) == "discovery.gridId_mismatch",
            "fresh-discovery rejection did not identify the exact failed binding");
    }

    private static void DirectManeuverTelemetrySeparatesCommandAndResponse()
    {
        var accepted = new DirectManeuverTelemetry(-1, 0, 0, -25, -2, 0, 0, true, true,
            DirectManeuverOutcome.Running, "command accepted; wheel response not yet observed");
        Check(accepted.CommandedSteeringSign == -1 && accepted.ActualSteeringSign == 0,
            "commanded steering sign was conflated with observed steering response");
        Check(!accepted.HasSteeringResponse && accepted.Outcome == DirectManeuverOutcome.Running,
            "command acceptance was reported as steering response or terminal completion");
        var responded = new DirectManeuverTelemetry(-1, -1, -0.2, -25, -21, 1.2, 0.2, true, true,
            DirectManeuverOutcome.Complete, "stationary hold telemetry confirmed completion");
        Check(responded.HasSteeringResponse && responded.Outcome == DirectManeuverOutcome.Complete,
            "actual wheel response and terminal completion were not independently recorded");
    }

    private static void DirectManeuverLifecycleRequiresStationaryHold()
    {
        var lifecycle = new DirectManeuverLifecycle(true);
        Check(lifecycle.Acceptance == DirectManeuverAcceptance.Accepted &&
              lifecycle.Outcome == DirectManeuverOutcome.NotStarted,
            "acceptance was conflated with execution or completion");
        Check(lifecycle.Start(), "accepted maneuver did not enter the running state");
        Check(lifecycle.RequestCancellation() && lifecycle.StopDispatchRequired &&
              lifecycle.Outcome == DirectManeuverOutcome.StopRequested,
            "cancellation did not request an owned stop before terminal status");
        Check(!lifecycle.ObserveStationaryTelemetry(20, 0, 0), "one stationary sample was reported terminal");
        Check(!lifecycle.ObserveStationaryTelemetry(20, 0, 0), "duplicate tick counted as independent stationary evidence");
        Check(!lifecycle.ObserveStationaryTelemetry(21, 0.1, 0), "moving telemetry counted as stationary evidence");
        Check(!lifecycle.ObserveStationaryTelemetry(22, 0, 0), "stationary evidence resumed without a complete fresh hold");
        Check(!lifecycle.ObserveStationaryTelemetry(23, 0, 0), "two samples were reported terminal");
        Check(lifecycle.ObserveStationaryTelemetry(24, 0, 0) && !lifecycle.StopDispatchRequired &&
              lifecycle.Outcome == DirectManeuverOutcome.Cancelled,
            "cancellation did not require three distinct stationary samples");

        var emergency = new DirectManeuverLifecycle(true);
        Check(emergency.Start() && emergency.RequestEmergencyStop(), "emergency stop request was not accepted");
        emergency.ObserveStationaryTelemetry(1, 0, 0);
        emergency.ObserveStationaryTelemetry(2, 0, 0);
        Check(emergency.ObserveStationaryTelemetry(3, 0, 0) &&
              emergency.Outcome == DirectManeuverOutcome.EmergencyStopped,
            "emergency-stop terminal status was not telemetry-confirmed");
    }

    private static void DirectManeuverStartupStationaryGateIsStrict()
    {
        var gate = new DirectManeuverStationaryGate();
        Check(!gate.Observe(10, 0.053, 0, 0, 0) && gate.StationarySampleCount == 0,
            "startup stationary gate accepted a speed above the strict rest bound");
        Check(!gate.Observe(20, 0.049, 0, 0, 0) && gate.StationarySampleCount == 1,
            "first in-bound startup sample was not counted");
        Check(!gate.Observe(20, 0.049, 0, 0, 0) && gate.StationarySampleCount == 1,
            "duplicate startup telemetry tick was counted twice");
        Check(!gate.Observe(30, 0.049, 0.005, 0, 0) && gate.StationarySampleCount == 2 &&
              gate.Observe(40, 0.049, 0.010, 0, 0),
            "startup gate did not require three distinct stationary samples within the displacement bound");

        var moving = new DirectManeuverStationaryGate();
        moving.Observe(10, 0.049, 0, 0, 0);
        Check(!moving.Observe(20, 0.049, 0.03, 0, 0) && moving.StationarySampleCount == 0,
            "startup stationary gate accepted displacement beyond the existing bound");
    }

    private static void DirectManeuverExecutorIsBoundedAndFailClosed()
    {
        var now = DateTime.UtcNow;
        const string fixture = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        const long grid = 456;
        const long controller = 123;
        var tickTime = now;
        var currentSteering = 0.0;
        var currentPropulsion = 0.0;
        var currentBrake = false;
        DirectManeuverEvidence Evidence(DateTime captured, bool safeStop = true) =>
            Program.Evidence(PreflightRunId, fixture, PreflightOperationId,
                grid, controller, grid, 4.0, captured, true, captured, true, captured, true, true,
                true, true, true, safeStop);
        DirectManeuverExecutionSample Sample(DateTime captured, long tick, double x = 0,
            double heading = 90, double speed = 0, double? steering = null,
            long sampleGrid = grid, bool sensorValid = true, DateTime? scanAt = null,
            bool externalBrake = false, double y = 0, double forwardX = 1,
            double forwardY = 0, double forwardZ = 0,
            double? longitudinalSpeed = null, double propulsionPolarity = 1,
            double minimumPropulsionWheelPower = 1) => new DirectManeuverExecutionSample(
                PreflightRunId, fixture, PreflightOperationId, sampleGrid, controller, grid,
                tick, captured, scanAt ?? captured, x, y, 0, heading, speed, steering,
                sensorValid, true, 4.0, true, true, externalBrake,
                WheelStates(captured, currentSteering, currentPropulsion, externalBrake || currentBrake),
                new DirectManeuverBrakeState(true, externalBrake || currentBrake, true,
                    externalBrake || currentBrake, captured), forwardX, forwardY, forwardZ,
                longitudinalSpeed, propulsionPolarity, minimumPropulsionWheelPower);
        IList<DirectManeuverWheelState> WheelStates(DateTime captured, double steering = 0,
            double propulsion = 0, bool brakeActive = false) =>
            new[] { new DirectManeuverWheelState(9001, steering, propulsion, true, brakeActive, captured) };
        DirectManeuverExecutor Executor(DirectManeuverPlan plan, DateTime at)
        {
            currentSteering = 0;
            currentPropulsion = 0;
            currentBrake = false;
            if (!DirectManeuverOperationLease.TryAcquire(plan, Evidence(at), WheelStates(at),
                    new DirectManeuverBrakeState(true, false, true, false, at),
                    new DirectManeuverOperationLeaseAuthority(), at,
                    TimeSpan.FromSeconds(2), out var lease, out var leaseReason))
                throw new InvalidOperationException("test lease setup failed: " + leaseReason);
            return new DirectManeuverExecutor(plan, lease);
        }
        bool Ack(DirectManeuverExecutor executor, DirectManeuverStep commandStep,
            bool accepted = true, string runId = null)
        {
            var commandIdentity = OperationIdentity(
                runId ?? PreflightRunId, fixture, PreflightOperationId, grid, controller);
            if (accepted && runId == null)
            {
                var steering = commandStep.Command.Steering;
                var propulsion = commandStep.Command.Propulsion;
                var setBrake = commandStep.Command.Kind == DirectManeuverDispatchKind.ControlledStop;
                if (currentBrake != setBrake)
                {
                    var target = setBrake ? 1.0 : 0.0;
                    var observed = currentBrake ? 1.0 : 0.0;
                    if (executor.RecordAcceptedChannelWrite(commandStep.Command.CommandId, 0,
                            DirectManeuverActuatorChannel.GridBrake, observed, target, target, tickTime) != DirectManeuverLeaseWriteResult.Accepted ||
                        executor.RecordAcceptedChannelWrite(commandStep.Command.CommandId, 0,
                            DirectManeuverActuatorChannel.HandBrake, observed, target, target, tickTime) != DirectManeuverLeaseWriteResult.Accepted)
                        return false;
                    currentBrake = setBrake;
                }
                if (executor.RecordAcceptedChannelWrite(commandStep.Command.CommandId, 9001,
                        DirectManeuverActuatorChannel.SteeringOverride, currentSteering,
                        steering, steering, tickTime) != DirectManeuverLeaseWriteResult.Accepted ||
                    executor.RecordAcceptedChannelWrite(commandStep.Command.CommandId, 9001,
                        DirectManeuverActuatorChannel.PropulsionOverride, currentPropulsion,
                        propulsion, propulsion, tickTime,
                        new Dictionary<long, double> { [9001] = propulsion }) != DirectManeuverLeaseWriteResult.Accepted)
                    return false;
                currentSteering = steering;
                currentPropulsion = propulsion;
            }
            return executor.AcknowledgeCommand(new DirectManeuverCommandAcceptance(
                commandIdentity, commandStep.Command.CommandId, accepted, tickTime));
        }

        var forwardPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var tinyReversePlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 0.1, 0.1, 600),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var unpoweredReverse = Executor(tinyReversePlan, now);
        var unpoweredStep = unpoweredReverse.Start(Evidence(now),
            Sample(now, 1, minimumPropulsionWheelPower: 0), now);
        Check(unpoweredStep.Dispatch == DirectManeuverDispatchKind.None &&
              unpoweredStep.Outcome == DirectManeuverOutcome.PreflightBlocked,
            "reverse maneuver dispatched with zero saved propulsion-wheel power");
        var poweredReverse = Executor(tinyReversePlan, now);
        tickTime = now;
        var reverseStep = poweredReverse.Start(Evidence(now),
            Sample(now, 1, minimumPropulsionWheelPower: 0.15), now);
        Check(reverseStep.Command != null && reverseStep.Command.Propulsion < 0 &&
              Math.Abs(reverseStep.Command.Propulsion) <= DirectManeuverExecutor.MaximumReversePropulsionInput,
            "powered tiny reverse did not produce the bounded reverse command");
        Check(Ack(poweredReverse, reverseStep), "bounded tiny reverse command was not accepted");
        tickTime = now.AddMilliseconds(50);
        reverseStep = poweredReverse.Step(Evidence(tickTime), Sample(tickTime, 2,
            x: -0.0158, speed: 0.048, longitudinalSpeed: -0.048,
            minimumPropulsionWheelPower: 0.15), tickTime);
        Check(!reverseStep.MovementObserved && poweredReverse.Outcome == DirectManeuverOutcome.Running,
            "15.8 mm of excursion below the executor threshold was promoted to movement confirmation");

        var lateralMotion = Executor(forwardPlan, now);
        var lateralStep = lateralMotion.Start(Evidence(now),
            Sample(now, 1, speed: 0.20, longitudinalSpeed: 0), now);
        Check(lateralStep.Command != null && Math.Abs(lateralStep.Command.Propulsion - 0.1) < 0.000001,
            "off-axis speed prematurely tapered forward propulsion");
        var forwardMotion = Executor(forwardPlan, now);
        var forwardStep = forwardMotion.Start(Evidence(now),
            Sample(now, 1, speed: 0.20, longitudinalSpeed: 0.20,
                propulsionPolarity: -1), now);
        Check(forwardStep.Command != null && forwardStep.Command.Propulsion < 0 &&
              forwardStep.Command.Propulsion > -0.1,
            "controller-forward speed or the reversed grid-frame propulsion sign was ignored");
        var reverseFeedbackPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var reverseFeedback = Executor(reverseFeedbackPlan, now);
        var reverseFeedbackStep = reverseFeedback.Start(Evidence(now),
            Sample(now, 1, speed: 0.20, longitudinalSpeed: 0.20,
                propulsionPolarity: -1), now);
        Check(reverseFeedbackStep.Command != null && reverseFeedbackStep.Command.Propulsion > 0 &&
              Math.Abs(reverseFeedbackStep.Command.Propulsion - DirectManeuverExecutor.MaximumReversePropulsionInput) < 0.000001,
            "reverse propulsion tapered away while motion was still forward");
        var forward = Executor(forwardPlan, now);
        tickTime = now;
        var step = forward.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.WheelInputs && step.Command.Propulsion > 0 &&
              step.LastCommandAccepted == null && !step.MovementObserved && !step.CompletionConfirmed,
            "forward command was not separated from acceptance, observed movement, and completion");
        Check(!Ack(forward, step, runId: "different-run"),
            "command acceptance from a different run was accepted");
        Check(Ack(forward, step), "forward wheel command acceptance was not recorded");
        tickTime = now.AddMilliseconds(50);
        step = forward.Step(Evidence(tickTime), Sample(tickTime, 2, x: 0.3, speed: 0.1), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop && step.MovementObserved &&
              !step.CompletionConfirmed,
            "forward distance completion did not request a stop after observed movement");
        Check(Ack(forward, step), "controlled stop acceptance was not recorded");
        for (var tick = 3; tick <= 6; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = forward.Step(Evidence(tickTime), Sample(tickTime, tick, x: 0.3), tickTime);
        }
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop && forward.SegmentIndex == 1,
            "forward segment did not require three distinct stationary samples before hold");
        Ack(forward, step);
        for (var tick = 7; tick <= 9; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = forward.Step(Evidence(tickTime), Sample(tickTime, tick, x: 0.3), tickTime);
        }
        Check(step.CompletionConfirmed && step.Outcome == DirectManeuverOutcome.Complete,
            "final stationary hold did not complete after three distinct samples");

        var rotatedWorldPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var rotatedWorld = Executor(rotatedWorldPlan, now);
        tickTime = now;
        step = rotatedWorld.Start(Evidence(tickTime), Sample(tickTime, 1,
            forwardX: 0, forwardY: 1, forwardZ: 0), tickTime);
        Ack(rotatedWorld, step);
        tickTime = now.AddMilliseconds(50);
        step = rotatedWorld.Step(Evidence(tickTime), Sample(tickTime, 2,
            y: 0.3, forwardX: 0, forwardY: 1, forwardZ: 0, speed: 0.1), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "distance completion ignored forward displacement on a rotated-world vertical axis");

        var reversePlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var reverse = Executor(reversePlan, now);
        tickTime = now;
        step = reverse.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Check(Math.Abs(step.Command.Propulsion + DirectManeuverExecutor.MaximumReversePropulsionInput) < 0.000001,
            "reverse segment did not use the bounded low-power probe input");
        Ack(reverse, step);
        tickTime = now.AddMilliseconds(50);
        step = reverse.Step(Evidence(tickTime), Sample(tickTime, 2, x: -0.3, speed: 0.1), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "reverse progress was not projected in the commanded direction");

        var wrongWayReversePlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var wrongWayReverse = Executor(wrongWayReversePlan, now);
        tickTime = now;
        step = wrongWayReverse.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Ack(wrongWayReverse, step);
        tickTime = now.AddMilliseconds(50);
        step = wrongWayReverse.Step(Evidence(tickTime), Sample(tickTime, 2,
            speed: 0.15, longitudinalSpeed: 0.15), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.WheelInputs &&
              Math.Abs(Math.Abs(step.Command.Propulsion) - DirectManeuverExecutor.MaximumReversePropulsionInput) < 0.000001,
            "reverse propulsion tapered away while longitudinal motion was still forward");

        var steerPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.SteerAngle, 20, 0, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var steer = Executor(steerPlan, now);
        tickTime = now;
        step = steer.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Check(step.Command.Steering > 0 && step.Command.Steering <= 1 && step.Command.Propulsion == 0,
            "steering-angle segment exceeded its normalized steering-only envelope");
        Ack(steer, step);
        tickTime = now.AddMilliseconds(50);
        step = steer.Step(Evidence(tickTime), Sample(tickTime, 2, steering: 20), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "steering angle completed without a matching observed wheel angle");

        var threePointPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.ReverseDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var threePoint = Executor(threePointPlan, now);
        tickTime = now;
        step = threePoint.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Ack(threePoint, step);
        var position = 0.0;
        for (var segment = 0; segment < 3; segment++)
        {
            var kind = threePointPlan.Segments[segment].Kind;
            position += kind == DirectManeuverKind.ReverseDistance ? -0.3 : 0.3;
            tickTime = tickTime.AddMilliseconds(50);
            step = threePoint.Step(Evidence(tickTime), Sample(tickTime, segment * 10 + 2,
                x: position, speed: 0.1), tickTime);
            Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
                "three-point turn segment did not stop at its bounded distance");
            Ack(threePoint, step);
            for (var stationary = 0; stationary < 4; stationary++)
            {
                tickTime = tickTime.AddMilliseconds(50);
                step = threePoint.Step(Evidence(tickTime), Sample(tickTime,
                    segment * 10 + 3 + stationary, x: position), tickTime);
            }
            if (segment < 2)
            {
                Check(step.Dispatch == DirectManeuverDispatchKind.WheelInputs &&
                      threePoint.SegmentIndex == segment + 1,
                    "three-point turn advanced without a stop-confirmed next segment");
                Ack(threePoint, step);
            }
        }
        Check(threePoint.SegmentIndex == 3,
            "bounded forward/reverse/forward sequence did not reach its final stationary hold");

        var cancellable = Executor(forwardPlan, now);
        tickTime = now;
        step = cancellable.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Ack(cancellable, step);
        var identity = OperationIdentity(PreflightRunId, fixture,
            PreflightOperationId, grid, controller);
        var wrongStop = cancellable.RequestCancellation(new DirectManeuverStopRequest(
            OperationIdentity("different-run", fixture, PreflightOperationId, grid, controller),
            "wrong-run-cancel", DirectManeuverStopKind.Cancellation, tickTime), tickTime);
        Check(!wrongStop.Accepted && cancellable.Outcome == DirectManeuverOutcome.Running,
            "cancel request for a different run changed this operation");
        var cancelAcceptance = cancellable.RequestCancellation(new DirectManeuverStopRequest(
            identity, "cancel-request-01", DirectManeuverStopKind.Cancellation, tickTime), tickTime);
        Check(cancelAcceptance.Accepted && cancelAcceptance.Identity.Matches(identity) &&
              cancelAcceptance.RequestId == "cancel-request-01",
            "run-bound cancellation request was rejected or returned a mismatched acceptance");
        tickTime = now.AddMilliseconds(50);
        step = cancellable.Step(Evidence(tickTime), Sample(tickTime, 2), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop && !step.CompletionConfirmed,
            "cancellation was reported before controlled-stop acceptance");
        Ack(cancellable, step);
        for (var tick = 3; tick <= 5; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = cancellable.Step(Evidence(tickTime), Sample(tickTime, tick), tickTime);
        }
        Check(step.Outcome == DirectManeuverOutcome.Cancelled && step.StationarySampleCount == 3 &&
              !step.CompletionConfirmed && step.TerminalReceipt != null &&
              step.TerminalReceipt.StationaryConfirmed && step.TerminalReceipt.Identity.Matches(identity) &&
              step.TerminalReceipt.RequestId == "cancel-request-01",
            "cancellation did not wait for stop acceptance and three stationary samples");

        var emergency = Executor(forwardPlan, now);
        tickTime = now;
        step = emergency.Start(Evidence(now), Sample(now, 1), now);
        Ack(emergency, step);
        var emergencyAcceptance = emergency.RequestEmergencyStop(new DirectManeuverStopRequest(
            identity, "emergency-request-01", DirectManeuverStopKind.EmergencyStop, now), now);
        Check(emergencyAcceptance.Accepted && emergencyAcceptance.Identity.Matches(identity),
            "run-bound emergency-stop request was rejected");
        tickTime = now.AddMilliseconds(50);
        step = emergency.Step(Evidence(tickTime), Sample(tickTime, 2), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "emergency stop did not request the controlled-stop command");
        Ack(emergency, step);
        for (var tick = 3; tick <= 5; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = emergency.Step(Evidence(tickTime), Sample(tickTime, tick), tickTime);
        }
        Check(step.Outcome == DirectManeuverOutcome.EmergencyStopped && step.StationarySampleCount == 3 &&
              step.TerminalReceipt != null && step.TerminalReceipt.StationaryConfirmed &&
              step.TerminalReceipt.RequestId == "emergency-request-01",
            "emergency-stop completion was not held for fresh stationary telemetry");

        var noisyStop = Executor(forwardPlan, now);
        tickTime = now;
        step = noisyStop.Start(Evidence(tickTime), Sample(tickTime, 1), tickTime);
        Ack(noisyStop, step);
        var noisyStopAcceptance = noisyStop.RequestCancellation(new DirectManeuverStopRequest(
            identity, "noise-stop-01", DirectManeuverStopKind.Cancellation, tickTime), tickTime);
        Check(noisyStopAcceptance.Accepted, "stationary-noise stop request was rejected");
        tickTime = now.AddMilliseconds(50);
        step = noisyStop.Step(Evidence(tickTime), Sample(tickTime, 2, x: 0.001, speed: 0.054), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop && Ack(noisyStop, step),
            "stationary-noise stop command was not explicitly accepted");
        var noisySpeeds = new[] { 0.052, 0.055, 0.053 };
        for (var i = 0; i < noisySpeeds.Length; i++)
        {
            tickTime = now.AddMilliseconds((i + 3) * 50);
            step = noisyStop.Step(Evidence(tickTime),
                Sample(tickTime, i + 3, x: 0.002 + i * 0.001, speed: noisySpeeds[i]), tickTime);
        }
        Check(step.Outcome == DirectManeuverOutcome.Cancelled && step.TerminalReceipt != null &&
              step.TerminalReceipt.StationaryConfirmed && step.StationarySampleCount == 3,
            "executor did not issue a verified stationary receipt for low-speed jitter with bounded total drift");

        var explicitStopPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.Stop, 0, 0, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var explicitStop = Executor(explicitStopPlan, now);
        step = explicitStop.Start(Evidence(now), Sample(now, 1, speed: 0.1), now);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop && step.Command.Propulsion == 0,
            "explicit stop segment did not dispatch zero wheel input through the controlled-stop gate");

        var timeoutPlan = Plan(PreflightRunId, fixture, PreflightOperationId,
            grid, controller, new[] {
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 1, 0.25, 2),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var timeout = Executor(timeoutPlan, now);
        tickTime = now;
        step = timeout.Start(Evidence(now), Sample(now, 1), now);
        Ack(timeout, step);
        tickTime = now.AddMilliseconds(50);
        step = timeout.Step(Evidence(tickTime), Sample(tickTime, 3), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "segment timeout did not request a bounded stop");
        Ack(timeout, step);
        for (var tick = 4; tick <= 6; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = timeout.Step(Evidence(tickTime), Sample(tickTime, tick), tickTime);
        }
        Check(step.Outcome == DirectManeuverOutcome.TimedOut && step.StationarySampleCount == 3 &&
              !step.CompletionConfirmed && step.TerminalReceipt != null &&
              step.TerminalReceipt.StationaryConfirmed,
            "timeout became terminal before stop confirmation or lost its terminal status");

        var frozenTick = Executor(forwardPlan, now);
        tickTime = now;
        step = frozenTick.Start(Evidence(now), Sample(now, 20), now);
        Ack(frozenTick, step);
        tickTime = now.AddMilliseconds(50);
        step = frozenTick.Step(Evidence(tickTime), Sample(tickTime, 20, speed: 0.251, x: 0.1), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop &&
              step.Outcome == DirectManeuverOutcome.StopRequested,
            "a repeated simulation tick with a new host sample bypassed the strict speed guard");
        Check(Ack(frozenTick, step), "frozen-tick safety stop was not acknowledged");
        for (var i = 1; i <= 52; i++)
        {
            tickTime = now.AddMilliseconds(50 + i * 100);
            step = frozenTick.Step(Evidence(tickTime), Sample(tickTime, 20, x: 0.1, speed: 0.251), tickTime);
        }
        Check(step.TerminalReceipt != null && !step.TerminalReceipt.StationaryConfirmed &&
              step.TerminalReceipt.StationarySamples == 0 && step.TerminalReceipt.ServerTerminationRequired &&
              step.TerminalReceipt.NeutralizationConfirmed &&
              step.TerminalReceipt.FinalHostSampleSequence == 20 &&
              step.TerminalReceipt.FinalModSimulationTick == -1,
            "stop timeout without stationary evidence did not require explicit server termination");

        var deadlineJoin = Executor(timeoutPlan, now);
        tickTime = now;
        step = deadlineJoin.Start(Evidence(now), Sample(now, 1), now);
        Ack(deadlineJoin, step);
        tickTime = now.AddMilliseconds(50);
        step = deadlineJoin.Step(Evidence(tickTime), Sample(tickTime, 3), tickTime);
        Check(step.Outcome == DirectManeuverOutcome.StopRequested &&
              step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "segment deadline did not start the executor's controlled stop");
        var deadlineIdentity = OperationIdentity(PreflightRunId, fixture,
            PreflightOperationId, grid, controller);
        var externalDeadline = new DirectManeuverStopRequest(deadlineIdentity,
            "deadline-join-external-01", DirectManeuverStopKind.EmergencyStop, tickTime);
        var joined = deadlineJoin.RequestEmergencyStop(externalDeadline, tickTime);
        Check(joined.Accepted && joined.RequestId == externalDeadline.RequestId,
            "operation-scoped external deadline could not join an executor stop already in progress");
        Check(Ack(deadlineJoin, step), "joined deadline stop was not acknowledged");
        for (var tick = 4; tick <= 6; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = deadlineJoin.Step(Evidence(tickTime), Sample(tickTime, tick), tickTime);
        }
        Check(step.Outcome == DirectManeuverOutcome.TimedOut && step.TerminalReceipt != null &&
              step.TerminalReceipt.StationaryConfirmed &&
              step.TerminalReceipt.RequestId == externalDeadline.RequestId,
            "deadline join lost the original timeout outcome, exact external request ID, or stationary confirmation");

        var unacknowledged = Executor(timeoutPlan, now);
        unacknowledged.Start(Evidence(now), Sample(now, 10), now);
        tickTime = now.AddMilliseconds(50);
        step = unacknowledged.Step(Evidence(tickTime), Sample(tickTime, 12), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop &&
              step.Outcome == DirectManeuverOutcome.StopRequested,
            "missing command acceptance escaped the segment tick deadline without requesting stop");
        Check(Ack(unacknowledged, step), "timeout stop acceptance was not recorded");

        var partiallyApplied = Executor(timeoutPlan, now);
        tickTime = now;
        step = partiallyApplied.Start(Evidence(now), Sample(now, 1), now);
        Check(partiallyApplied.RecordAcceptedChannelWrite(step.Command.CommandId, 9001,
                  DirectManeuverActuatorChannel.SteeringOverride, 0, step.Command.Steering,
                  step.Command.Steering, tickTime) == DirectManeuverLeaseWriteResult.Accepted &&
              partiallyApplied.AcknowledgeCommand(new DirectManeuverCommandAcceptance(identity,
                  step.Command.CommandId, true, tickTime)) &&
              partiallyApplied.Outcome == DirectManeuverOutcome.StopRequested,
            "executor accepted a command whose propulsion channel had no verified per-channel write receipt");
        tickTime = now.AddMilliseconds(50);
        step = partiallyApplied.Step(Evidence(tickTime), Sample(tickTime, 2), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "partially applied command did not move into stop handling");

        var cancelTimeout = Executor(forwardPlan, now);
        tickTime = now;
        step = cancelTimeout.Start(Evidence(now), Sample(now, 1), now);
        Ack(cancelTimeout, step);
        var cancelTimedAcceptance = cancelTimeout.RequestCancellation(new DirectManeuverStopRequest(
            identity, "cancel-timeout-01", DirectManeuverStopKind.Cancellation, tickTime), tickTime);
        Check(cancelTimedAcceptance.Accepted, "cancellation-timeout request was not accepted");
        for (var tick = 2; tick <= DirectManeuverPlan.MaximumStopConfirmationTicks + 1; tick++)
        {
            tickTime = now.AddMilliseconds(tick * 50);
            step = cancelTimeout.Step(Evidence(tickTime), Sample(tickTime, tick), tickTime);
        }
        Check(step.Outcome == DirectManeuverOutcome.Failed && step.TerminalReceipt != null &&
              !step.TerminalReceipt.StationaryConfirmed && step.TerminalReceipt.RequestId == "cancel-timeout-01",
            "cancellation timeout produced no run-bound unconfirmed terminal receipt");

        var blocked = new DirectManeuverExecutor(forwardPlan, null);
        step = blocked.Start(Evidence(now, safeStop: false), Sample(now, 1), now);
        Check(step.Outcome == DirectManeuverOutcome.PreflightBlocked &&
              step.Dispatch == DirectManeuverDispatchKind.None,
            "missing safe controlled-stop proof authorized wheel dispatch");
        var staleSensor = Executor(forwardPlan, now);
        tickTime = now;
        step = staleSensor.Start(Evidence(now), Sample(now, 1), now);
        Ack(staleSensor, step);
        tickTime = now.AddMilliseconds(50);
        step = staleSensor.Step(Evidence(tickTime), Sample(tickTime, 2, sensorValid: false), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.ControlledStop,
            "stale/invalid sensor evidence did not fail into the owned controlled-stop path");
        var wrongIdentity = Executor(forwardPlan, now);
        step = wrongIdentity.Start(Evidence(now), Sample(now, 1), now);
        Ack(wrongIdentity, step);
        tickTime = now.AddMilliseconds(50);
        step = wrongIdentity.Step(Evidence(tickTime), Sample(tickTime, 2, sampleGrid: grid + 1), tickTime);
        Check(step.Dispatch == DirectManeuverDispatchKind.None && step.Outcome == DirectManeuverOutcome.Failed,
            "grid identity change continued dispatch to a different entity");

    }

    private static void DirectManeuverFeedbackAndStationaryWindowAreBounded()
    {
        Check(Math.Abs(DirectManeuverExecutor.PropulsionForSpeed(0.25, 0) - 0.1) < 0.000001 &&
              Math.Abs(DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.05) - 0.1) < 0.000001 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.125) > 0 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.125) < 0.1 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.20) <
                  DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.125) &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, -0.125) == 0.1 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, -0.20) == 0.1 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.25) == 0 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, 0.304) == 0 &&
              DirectManeuverExecutor.PropulsionForSpeed(0.25, double.NaN) == 0,
            "propulsion input did not taper only as speed toward the commanded direction approaches its cap");

        var lifecycle = new DirectManeuverLifecycle(true);
        Check(lifecycle.Start() && lifecycle.RequestCancellation(),
            "stationary-window lifecycle setup failed");
        Check(!lifecycle.ObserveStationaryTelemetry(10, 0.054, 0.001) &&
              !lifecycle.ObserveStationaryTelemetry(20, 0.052, 0.001) &&
              lifecycle.ObserveStationaryTelemetry(30, 0.055, 0.001) &&
              lifecycle.Outcome == DirectManeuverOutcome.Cancelled,
            "bounded velocity jitter with stable cumulative position did not confirm a stationary hold");

        var drifting = new DirectManeuverLifecycle(true);
        Check(drifting.Start() && drifting.RequestCancellation(),
            "drift-window lifecycle setup failed");
        Check(!drifting.ObserveStationaryTelemetry(10, 0.054, 0.009) &&
              !drifting.ObserveStationaryTelemetry(20, 0.052, 0.009) &&
              !drifting.ObserveStationaryTelemetry(30, 0.055, 0.009) &&
              drifting.Outcome == DirectManeuverOutcome.StopRequested,
            "cumulative position drift was hidden by individually small sample deltas");
    }

    private static void DirectManeuverOperationLeaseIsFailClosed()
    {
        var now = DateTime.UtcNow;
        var run = PreflightRunId;
        const string fixture = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        const long grid = 456, controller = 123, wheel = 9001;
        var identity = OperationIdentity(run, fixture, PreflightOperationId, grid, controller);
        var plan = Plan(run, fixture, PreflightOperationId, grid, controller,
            new[] {
                new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
                new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20)
            });
        var evidence = Evidence(run, fixture, PreflightOperationId, grid, controller, grid,
            4.0, now, true, now, true, now, true, true, true, true, true, true);
        DirectManeuverBrakeState Brakes(DateTime at) => new DirectManeuverBrakeState(true, false, true, false, at);
        IList<DirectManeuverWheelState> State(double steering, double propulsion, DateTime at, bool brake = false) =>
            new[] { new DirectManeuverWheelState(wheel, steering, propulsion, true, brake, at) };
        DirectManeuverOperationLease Acquire(DateTime at) =>
            DirectManeuverOperationLease.TryAcquire(plan, evidence, State(0, 0, at), Brakes(at),
                new DirectManeuverOperationLeaseAuthority(), at, TimeSpan.FromSeconds(1), out var lease, out _) ? lease : null;

        var sharedAuthority = new DirectManeuverOperationLeaseAuthority();
        Check(DirectManeuverOperationLease.TryAcquire(plan, evidence, State(0, 0, now), Brakes(now),
                  sharedAuthority, now, TimeSpan.FromSeconds(1), out var firstGridLease, out _) && firstGridLease != null &&
              !DirectManeuverOperationLease.TryAcquire(plan, evidence, State(0, 0, now), Brakes(now),
                  sharedAuthority, now, TimeSpan.FromSeconds(1), out _, out _),
            "two competing operations acquired the same grid lease from one authority");

        var competitor = Acquire(now);
        Check(competitor != null && competitor.RecordAcceptedChannelWrite(identity, wheel,
                  DirectManeuverActuatorChannel.SteeringOverride, 0, 0.4, 0.4, now) ==
              DirectManeuverLeaseWriteResult.Accepted &&
              competitor.RecordAcceptedChannelWrite(identity, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0, 0.3, 0.3, now) ==
              DirectManeuverLeaseWriteResult.Accepted,
            "per-channel accepted writes did not establish lease ownership");
        Check(competitor.Heartbeat(identity, State(0.8, 0.3, now.AddMilliseconds(10)), Brakes(now.AddMilliseconds(10)), now.AddMilliseconds(10)) ==
              DirectManeuverLeaseCheck.ExternalChange && !competitor.IsActive,
            "competing writer change did not revoke dispatch authority");
        Check(competitor.TryCreateCleanup(identity, State(0.8, 0.3, now.AddMilliseconds(10)), now.AddMilliseconds(10), out var competitorCleanup) &&
              competitorCleanup.Count == 1 &&
              competitorCleanup[0].Channel == DirectManeuverActuatorChannel.PropulsionOverride &&
              competitorCleanup[0].ExpectedOwnedValue == 0.3 && competitorCleanup[0].OriginalValue == 0,
            "cleanup did not preserve competing steering while releasing the still-owned propulsion value");

        var stale = Acquire(now);
        Check(stale != null && !stale.IsDispatchAuthorized(identity, now.AddSeconds(2)) &&
              stale.RecordAcceptedChannelWrite(identity, wheel, DirectManeuverActuatorChannel.SteeringOverride,
                  0, 0.2, 0.2, now.AddSeconds(2)) == DirectManeuverLeaseWriteResult.LeaseExpired,
            "expired operation lease still authorized a channel write");

        var wrongIdentity = Acquire(now);
        var wrong = OperationIdentity(run, fixture, "ffffffffffffffffffffffffffffffff", grid, controller);
        Check(wrongIdentity.RecordAcceptedChannelWrite(wrong, wheel,
                  DirectManeuverActuatorChannel.SteeringOverride, 0, 0.2, 0.2, now) ==
              DirectManeuverLeaseWriteResult.IdentityMismatch &&
              wrongIdentity.Heartbeat(wrong, State(0, 0, now), Brakes(now), now) == DirectManeuverLeaseCheck.IdentityMismatch,
            "lease accepted a write or heartbeat for another operation identity");
        var wrongCoreIdentity = new DirectManeuverOperationIdentity(run, fixture,
            PreflightOperationId, grid, controller, TestAgentCoreId + 1);
        Check(wrongIdentity.Heartbeat(wrongCoreIdentity, State(0, 0, now), Brakes(now), now) ==
              DirectManeuverLeaseCheck.IdentityMismatch,
            "lease accepted a heartbeat bound to a different Agent Core");
        var wrongGridIdentity = OperationIdentity(run, fixture, PreflightOperationId, grid + 1, controller);
        var wrongControllerIdentity = OperationIdentity(run, fixture, PreflightOperationId, grid, controller + 1);
        Check(wrongIdentity.RecordAcceptedChannelWrite(wrongGridIdentity, wheel,
                  DirectManeuverActuatorChannel.SteeringOverride, 0, 0.2, 0.2, now) ==
              DirectManeuverLeaseWriteResult.IdentityMismatch &&
              wrongIdentity.RecordAcceptedChannelWrite(wrongControllerIdentity, wheel,
                  DirectManeuverActuatorChannel.SteeringOverride, 0, 0.2, 0.2, now) ==
              DirectManeuverLeaseWriteResult.IdentityMismatch &&
              wrongIdentity.Heartbeat(wrongGridIdentity, State(0, 0, now), Brakes(now), now) ==
              DirectManeuverLeaseCheck.IdentityMismatch &&
              wrongIdentity.Heartbeat(wrongControllerIdentity, State(0, 0, now), Brakes(now), now) ==
              DirectManeuverLeaseCheck.IdentityMismatch,
            "lease accepted a different vehicle grid or controller identity");

        var takeoverAuthority = new DirectManeuverOperationLeaseAuthority();
        var shortLeaseDuration = TimeSpan.FromMilliseconds(100);
        Check(DirectManeuverOperationLease.TryAcquire(plan, evidence, State(0, 0, now), Brakes(now),
                  takeoverAuthority, now, shortLeaseDuration, out var expiredLease, out _) &&
              expiredLease != null,
            "takeover test could not establish the first grid claim");
        var takeoverTime = now.AddMilliseconds(101);
        const string takeoverOperationId = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
        var takeoverPlan = Plan(run, fixture, takeoverOperationId, grid, controller,
            new[] { new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var takeoverEvidence = Evidence(run, fixture, takeoverOperationId, grid, controller, grid,
            4.0, takeoverTime, true, takeoverTime, true, takeoverTime, true, true, true, true, true, true);
        Check(DirectManeuverOperationLease.TryAcquire(takeoverPlan, takeoverEvidence,
                  State(0, 0, takeoverTime), Brakes(takeoverTime), takeoverAuthority,
                  takeoverTime, TimeSpan.FromSeconds(1), out var takeoverLease, out _) &&
              takeoverLease != null && !expiredLease.IsDispatchAuthorized(identity, takeoverTime),
            "expired grid lease was not revoked before a new operation took ownership");
        Check(expiredLease.TryCreateCleanup(identity, State(0, 0, takeoverTime), takeoverTime, out _) &&
              takeoverLease.IsDispatchAuthorized(takeoverLease.Identity, takeoverTime.AddMilliseconds(1)),
            "stale lease cleanup revoked or disabled the newer operation's authority token");
        var competingPlan = Plan(run, fixture, "cccccccccccccccccccccccccccccccc", grid, controller,
            new[] { new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var competingEvidence = Evidence(run, fixture, competingPlan.OperationId, grid, controller, grid,
            4.0, takeoverTime, true, takeoverTime, true, takeoverTime, true, true, true, true, true, true);
        Check(!DirectManeuverOperationLease.TryAcquire(competingPlan, competingEvidence,
                  State(0, 0, takeoverTime), Brakes(takeoverTime), takeoverAuthority,
                  takeoverTime, TimeSpan.FromSeconds(1), out _, out _) &&
              takeoverLease.IsDispatchAuthorized(takeoverLease.Identity, takeoverTime.AddMilliseconds(2)),
            "a concurrent takeover acquired the grid while the current token remained valid");

        var partial = Acquire(now);
        Check(partial.RecordAcceptedChannelWrite(identity, wheel, DirectManeuverActuatorChannel.SteeringOverride,
                  0, 0.5, 0.5, now) == DirectManeuverLeaseWriteResult.Accepted &&
              partial.RecordAcceptedChannelWrite(identity, wheel, DirectManeuverActuatorChannel.PropulsionOverride,
                  0, 0.4, 0.1, now) == DirectManeuverLeaseWriteResult.ExternalChange && partial.SafetyLost,
            "partial write/readback mismatch did not fail closed");
        Check(partial.TryCreateCleanup(identity, State(0.5, 0.1, now), now, out var partialCleanup) &&
              partialCleanup.Count == 1 && partialCleanup[0].Channel == DirectManeuverActuatorChannel.SteeringOverride,
            "partial-write cleanup touched an unaccepted propulsion value");

        var changed = Acquire(now);
        Check(changed.RecordAcceptedChannelWrite(identity, wheel, DirectManeuverActuatorChannel.SteeringOverride,
                  0, 0.6, 0.6, now) == DirectManeuverLeaseWriteResult.Accepted &&
              changed.TryCreateCleanup(identity, State(-0.2, 0, now), now, out var changedCleanup) && changedCleanup.Count == 0,
            "cleanup overwrote a value changed externally after the operation write");

        var badBrake = Acquire(now);
        Check(badBrake.Heartbeat(identity, State(0, 0, now.AddMilliseconds(1), brake: true), Brakes(now.AddMilliseconds(1)), now.AddMilliseconds(1)) ==
              DirectManeuverLeaseCheck.ExternalChange,
            "active wheel brake change did not invalidate the operation lease");
        Check(!DirectManeuverOperationLease.TryAcquire(plan, evidence, State(0, 0, now),
                  new DirectManeuverBrakeState(false, false, true, false, now),
                  new DirectManeuverOperationLeaseAuthority(), now,
                  TimeSpan.FromSeconds(1), out _, out _),
            "lease acquisition accepted unknown controller/grid brake state");
    }

    private static void DirectManeuverBrokerContractIsFailClosed()
    {
        var now = DateTime.UtcNow;
        var run = PreflightRunId;
        const string fixture = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        var operationId = PreflightOperationId;
        const long grid = 456, controller = 123, wheel = 9001;
        var identity = OperationIdentity(run, fixture, operationId, grid, controller);
        var plan = Plan(run, fixture, operationId, grid, controller, new[] {
            new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
            new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var evidence = Evidence(run, fixture, operationId, grid, controller, grid,
            4.0, now, true, now, true, now, true, true, true, true, true, true);
        IList<DirectManeuverWheelState> states = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, false, now) };
        var brakes = new DirectManeuverBrakeState(true, false, true, false, now);
        var unknown = new DirectManeuverActuatorBroker(new[] { "host", "mod" }, DirectManeuverExternalWriterState.Unknown);
        Check(!unknown.TryAcquire(plan, evidence, states, brakes, now, TimeSpan.FromSeconds(1), true, out _) &&
              !unknown.TryAcquire(plan, evidence, states, brakes, now, TimeSpan.FromSeconds(1), false, out _),
            "broker acquired while external-writer state or runtime capability was unavailable");
        Check(DirectManeuverBrokerRoutePolicy.Resolve("direct-maneuver", false, true) == DirectManeuverBrokerRoute.DirectBroker &&
              DirectManeuverBrokerRoutePolicy.Resolve("direct-maneuver", false, false) == DirectManeuverBrokerRoute.Reject &&
              DirectManeuverBrokerRoutePolicy.Resolve("direct-maneuver", true, false) != DirectManeuverBrokerRoute.LegacyCommand &&
              DirectManeuverBrokerRoutePolicy.Resolve("drive-distance", true, true) == DirectManeuverBrokerRoute.Reject,
            "direct maneuver could reach generic drive fallback or another command entered during a lease");
        var broker = new DirectManeuverActuatorBroker(new[] { "host", "mod" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        Check(!broker.SamplingRequired &&
              !DirectManeuverHostSamplingPolicy.ShouldContinue(true, false, false, false) &&
              DirectManeuverHostSamplingPolicy.ShouldContinue(true, false, true, false) &&
              DirectManeuverHostSamplingPolicy.ShouldContinue(true, false, false, true) &&
              DirectManeuverHostSamplingPolicy.ShouldContinue(true, true, false, false),
            "terminal sampling policy did not distinguish a read-only preflight from an active command, lease, or unresolved stop");
        Check(broker.TryAcquire(plan, evidence, states, brakes, now, TimeSpan.FromSeconds(1), true, out _),
            "offline test contract did not acquire with explicit scoped writer attestation");
        Check(broker.SamplingRequired,
            "active actuator lease did not keep host sampling required");
        var staleRunIdentity = OperationIdentity(
            "ffffffffffffffffffffffffffffffff", fixture, operationId, grid, controller);
        Check(!broker.TryRunParticipatingTransaction("host", staleRunIdentity, now, () => true),
            "stale run identity reached a participating writer transaction");
        var inside = 0;
        var maximumInside = 0;
        Action<string> transaction = writer => broker.TryRunParticipatingTransaction(writer, identity, now, () => {
            var concurrent = System.Threading.Interlocked.Increment(ref inside);
            int prior;
            do { prior = maximumInside; if (prior >= concurrent) break; }
            while (System.Threading.Interlocked.CompareExchange(ref maximumInside, concurrent, prior) != prior);
            System.Threading.Thread.Sleep(20);
            System.Threading.Interlocked.Decrement(ref inside);
            return true;
        });
        System.Threading.Tasks.Parallel.Invoke(() => transaction("host"), () => transaction("mod"));
        Check(maximumInside == 1, "participating broker transactions overlapped instead of serializing");
        Check(broker.TryWrite("host", identity, wheel, DirectManeuverActuatorChannel.SteeringOverride,
                  0, 0.2, 0.2, now) == DirectManeuverLeaseWriteResult.Accepted &&
              broker.TryWrite("mod", identity, wheel, DirectManeuverActuatorChannel.SteeringOverride,
                  0.2, 0.3, 0.3, now) == DirectManeuverLeaseWriteResult.Accepted &&
              broker.TryWrite("unregistered", identity, wheel, DirectManeuverActuatorChannel.PropulsionOverride,
                  0, 0.2, 0.2, now) != DirectManeuverLeaseWriteResult.Accepted,
            "participating writers did not share one serialized ownership record");
        Check(!broker.TryRunParticipatingTransaction("unregistered", identity, now, () => true),
            "unregistered writer entered the participating transaction lock");
        var request = new DirectManeuverStopRequest(identity, "stop-timeout-01",
            DirectManeuverStopKind.EmergencyStop, now);
        var timeout = broker.CompleteStop(request, true, false, states, brakes, now.AddSeconds(2));
        Check(!timeout.Succeeded && timeout.Identity.Matches(identity) &&
              timeout.RequestId == request.RequestId && timeout.Reason.Contains("timed out"),
            "stop timeout did not produce an identity-bound failed receipt");
        Check(broker.TryWrite("host", identity, wheel, DirectManeuverActuatorChannel.SteeringOverride,
                  0.3, 0.4, 0.4, now.AddSeconds(3)) != DirectManeuverLeaseWriteResult.Accepted,
            "expired or stop-pending lease permitted a non-neutral participating writer call");

        var pendingBroker = new DirectManeuverActuatorBroker(new[] { "host", "mod" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        Check(pendingBroker.TryAcquire(plan, evidence, states, brakes, now, TimeSpan.FromSeconds(1), true, out _) &&
              pendingBroker.RequestStop(new DirectManeuverStopRequest(identity, "stop-pending-01",
                  DirectManeuverStopKind.EmergencyStop, now)),
            "operation-scoped stop request was not registered with its exact operation identity");
        Check(!pendingBroker.TryRunParticipatingTransaction("host", identity, now, () => true) &&
              pendingBroker.TryRunParticipatingTransaction("host", identity, now, () => true, controlledStop: true) &&
              pendingBroker.TryWrite("host", identity, wheel, DirectManeuverActuatorChannel.PropulsionOverride,
                  0, 0.2, 0.2, now) == DirectManeuverLeaseWriteResult.IdentityMismatch,
            "pending stop did not block new movement while allowing only the controlled-stop transaction");
        Check(!pendingBroker.TryRunParticipatingTransaction("host", identity, now,
                  () => false, controlledStop: true) && pendingBroker.SamplingRequired &&
              pendingBroker.StopPending &&
              !pendingBroker.TryRunParticipatingTransaction("host", identity, now, () => true),
            "failed or delayed stop acknowledgement released sampling or reopened propulsion");
        Check(!pendingBroker.CompleteStop(
                  new DirectManeuverStopRequest(identity, "stop-pending-01", DirectManeuverStopKind.EmergencyStop, now),
                  false, true, states, brakes, now.AddMilliseconds(90)).Succeeded && pendingBroker.SamplingRequired,
            "stationary telemetry alone released a lease without neutral readback and active brakes");
        var pendingTimeout = pendingBroker.CompleteStop(
            new DirectManeuverStopRequest(identity, "stop-pending-01", DirectManeuverStopKind.EmergencyStop, now),
            true, false, states, brakes, now.AddMilliseconds(100));
        Check(!pendingTimeout.Succeeded && pendingBroker.LeaseActive(now.AddMilliseconds(120)) &&
              pendingBroker.SamplingRequired && pendingBroker.StopPending &&
              !pendingBroker.TryRunParticipatingTransaction("host", identity, now.AddMilliseconds(120), () => true),
            "timed-out stop did not retain the active ownership claim while preventing new movement");

        var stopBroker = new DirectManeuverActuatorBroker(new[] { "host", "mod" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        Check(stopBroker.TryAcquire(plan, evidence, states, brakes, now, TimeSpan.FromSeconds(1), true, out _),
            "stop-release contract could not acquire a fresh operation");
        var mismatchedStop = new DirectManeuverStopRequest(staleRunIdentity, "stop-wrong-run",
            DirectManeuverStopKind.Cancellation, now);
        IList<DirectManeuverWheelState> stoppedStates = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, true, now.AddMilliseconds(50)) };
        var stoppedBrakes = new DirectManeuverBrakeState(true, true, true, true, now.AddMilliseconds(50));
        var mismatchReceipt = stopBroker.CompleteStop(mismatchedStop, false, true, stoppedStates, stoppedBrakes, now.AddMilliseconds(50));
        Check(!mismatchReceipt.Succeeded && mismatchReceipt.Identity.Matches(staleRunIdentity) &&
              stopBroker.LeaseActive(now.AddMilliseconds(60)),
            "mismatched stop receipt released the active operation");
        Check(stopBroker.TryWrite("host", identity, 0, DirectManeuverActuatorChannel.GridBrake,
                  0, 1, 1, now.AddMilliseconds(70)) == DirectManeuverLeaseWriteResult.Accepted &&
              stopBroker.TryWrite("host", identity, 0, DirectManeuverActuatorChannel.HandBrake,
                  0, 1, 1, now.AddMilliseconds(80)) == DirectManeuverLeaseWriteResult.Accepted,
            "broker did not record controlled brake writes for stop confirmation");
        var successfulStop = new DirectManeuverStopRequest(identity, "stop-confirmed-01",
            DirectManeuverStopKind.Cancellation, now.AddMilliseconds(70));
        Check(stopBroker.RequestStop(successfulStop), "confirmed stop request was not bound before brake writes");
        stoppedStates = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, true, now.AddMilliseconds(100)) };
        stoppedBrakes = new DirectManeuverBrakeState(true, true, true, true, now.AddMilliseconds(100));
        var missingStationary = stopBroker.CompleteStop(successfulStop, false, false,
            stoppedStates, stoppedBrakes, now.AddMilliseconds(90));
        var nonNeutralReadback = stopBroker.CompleteStop(successfulStop, false, true,
            new[] { new DirectManeuverWheelState(wheel, 0.2, 0, true, true, now.AddMilliseconds(95)) },
            stoppedBrakes, now.AddMilliseconds(95));
        Check(!missingStationary.Succeeded && !nonNeutralReadback.Succeeded &&
              stopBroker.SamplingRequired && stopBroker.StopPending,
            "stop receipt released ownership without stationary evidence and neutral channel readback");
        var successReceipt = stopBroker.CompleteStop(successfulStop, false, true, stoppedStates, stoppedBrakes, now.AddMilliseconds(100));
        Check(successReceipt.Succeeded && successReceipt.Identity.Matches(identity) &&
              successReceipt.RequestId == successfulStop.RequestId &&
              successReceipt.Reason == "stop confirmed" &&
              !stopBroker.LeaseActive(now.AddMilliseconds(110)) && !stopBroker.SamplingRequired,
            "confirmed operation-scoped stop did not release its lease with a verifiable receipt");
    }

    private static void DirectManeuverStopCapabilityFencesExpiredMovement()
    {
        var now = DateTime.UtcNow;
        var run = PreflightRunId;
        const string fixture = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        var operation = PreflightOperationId;
        const long grid = 456, controller = 123, wheel = 9001;
        var identity = OperationIdentity(run, fixture, operation, grid, controller);
        var plan = Plan(run, fixture, operation, grid, controller, new[] {
            new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
            new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var evidence = Evidence(run, fixture, operation, grid, controller, grid,
            4.0, now, true, now, true, now, true, true, true, true, true, true);
        var broker = new DirectManeuverActuatorBroker(new[] { "vragecage-server-plugin", "voidwright-mod" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        var original = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, false, now) };
        var initialBrakes = new DirectManeuverBrakeState(true, false, true, false, now);
        Check(broker.TryAcquire(plan, evidence, original, initialBrakes, now,
                  TimeSpan.FromSeconds(1), true, out _),
            "could not acquire movement lease for stop-only capability test");
        Check(broker.TryWrite("vragecage-server-plugin", identity, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0, 0.25, 0.25, now) ==
              DirectManeuverLeaseWriteResult.Accepted,
            "movement write did not establish the owned pre-stop value");

        var expiredAt = now.AddSeconds(1.1);
        Check(!broker.LeaseActive(expiredAt), "movement authorization did not expire at its deadline");
        var wrongRun = OperationIdentity("ffffffffffffffffffffffffffffffff", fixture, operation, grid, controller);
        var wrongGrid = OperationIdentity(run, fixture, operation, grid + 1, controller);
        var wrongController = OperationIdentity(run, fixture, operation, grid, controller + 1);
        var wrongOperation = OperationIdentity(run, fixture, "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", grid, controller);
        foreach (var wrong in new[] { wrongRun, wrongGrid, wrongController, wrongOperation })
            Check(!broker.RequestStop(new DirectManeuverStopRequest(wrong, "wrong-stop", DirectManeuverStopKind.EmergencyStop, expiredAt), out _),
                "stop-only capability was minted for a mismatched operation identity");

        var request = new DirectManeuverStopRequest(identity, "expired-lease-stop",
            DirectManeuverStopKind.EmergencyStop, expiredAt);
        Check(broker.RequestStop(request, out var capability) && capability != null &&
              capability.Identity.Matches(identity) && capability.RequestId == request.RequestId,
            "exact operation did not receive a broker-minted stop-only capability after movement expiry");

        var propulsion = 0.25;
        var steering = 0.0;
        var gridBrake = 0.0;
        var handBrake = 0.0;
        var setterCalls = 0;
        Check(broker.TryWriteStopChannel("unregistered", capability, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0,
                  () => propulsion, value => { setterCalls++; propulsion = value; }, expiredAt) != DirectManeuverLeaseWriteResult.Accepted &&
              setterCalls == 0,
            "unregistered writer reached the emergency-stop setter funnel");
        Check(broker.TryWriteStopChannel("vragecage-server-plugin", capability, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0.2,
                  () => propulsion, value => { setterCalls++; propulsion = value; }, expiredAt) == DirectManeuverLeaseWriteResult.InvalidValue &&
              setterCalls == 0,
            "stop-only capability accepted non-neutral propulsion");
        Check(broker.TryWriteStopChannel("vragecage-server-plugin", capability, wheel,
                  DirectManeuverActuatorChannel.SteeringOverride, 0,
                  () => steering, _ => throw new InvalidOperationException("setter failed"), expiredAt) ==
              DirectManeuverLeaseWriteResult.WriteNotApplied && setterCalls == 0,
            "setter exception was reported as a successful stop write");
        Check(broker.TryWriteStopChannel("vragecage-server-plugin", capability, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0,
                  () => propulsion, _ => { }, expiredAt) == DirectManeuverLeaseWriteResult.WriteNotApplied,
            "failed readback was accepted as a neutralized propulsion channel");

        Check(broker.TryWriteStopChannel("vragecage-server-plugin", capability, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0,
                  () => propulsion, value => { setterCalls++; propulsion = value; }, expiredAt) == DirectManeuverLeaseWriteResult.Accepted &&
              broker.TryWriteStopChannel("vragecage-server-plugin", capability, wheel,
                  DirectManeuverActuatorChannel.SteeringOverride, 0,
                  () => steering, value => { setterCalls++; steering = value; }, expiredAt) == DirectManeuverLeaseWriteResult.Accepted &&
              broker.TryWriteStopChannel("vragecage-server-plugin", capability, 0,
                  DirectManeuverActuatorChannel.GridBrake, 1,
                  () => gridBrake, value => { setterCalls++; gridBrake = value; }, expiredAt) == DirectManeuverLeaseWriteResult.Accepted &&
              broker.TryWriteStopChannel("vragecage-server-plugin", capability, 0,
                  DirectManeuverActuatorChannel.HandBrake, 1,
                  () => handBrake, value => { setterCalls++; handBrake = value; }, expiredAt) == DirectManeuverLeaseWriteResult.Accepted &&
              setterCalls == 4 && propulsion == 0 && steering == 0 && gridBrake == 1 && handBrake == 1,
            "emergency neutralization/braking did not pass through the capability-checked readback funnel");

        var stoppedStates = new[] { new DirectManeuverWheelState(wheel, steering, propulsion,
            true, true, expiredAt.AddMilliseconds(10)) };
        var stoppedBrakes = new DirectManeuverBrakeState(true, true, true, true, expiredAt.AddMilliseconds(10));
        var missingStationary = broker.CompleteStop(request, false, false, stoppedStates,
            stoppedBrakes, expiredAt.AddMilliseconds(10));
        Check(!missingStationary.Succeeded && broker.StopPending,
            "neutral readback and active brakes released stop capability without stationary proof");
        var receipt = broker.CompleteStop(request, false, true, stoppedStates,
            stoppedBrakes, expiredAt.AddMilliseconds(20));
        Check(receipt.Succeeded && !broker.StopPending && !broker.SamplingRequired,
            "expired movement lease was not released after capability-bound neutralization and stationary proof");
        Check(broker.TryWriteStopChannel("vragecage-server-plugin", capability, wheel,
                  DirectManeuverActuatorChannel.PropulsionOverride, 0,
                  () => propulsion, value => propulsion = value, expiredAt.AddMilliseconds(31)) !=
              DirectManeuverLeaseWriteResult.Accepted,
            "revoked stop capability remained usable after lease release and takeover");

        var takeoverBroker = new DirectManeuverActuatorBroker(new[] { "vragecage-server-plugin" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        Check(takeoverBroker.TryAcquire(plan, evidence, original, initialBrakes, now,
                  TimeSpan.FromSeconds(1), true, out _) && !takeoverBroker.LeaseActive(expiredAt),
            "takeover fixture did not establish an expired first operation");
        var takeoverOperation = "cccccccccccccccccccccccccccccccc";
        var takeoverPlan = Plan(run, fixture, takeoverOperation, grid, controller, new[] {
            new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
            new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var takeoverEvidence = Evidence(run, fixture, takeoverOperation, grid, controller, grid,
            4.0, expiredAt, true, expiredAt, true, expiredAt, true, true, true, true, true, true);
        var takeoverStates = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, false, expiredAt) };
        var takeoverBrakes = new DirectManeuverBrakeState(true, false, true, false, expiredAt);
        Check(takeoverBroker.TryAcquire(takeoverPlan, takeoverEvidence, takeoverStates, takeoverBrakes,
                  expiredAt, TimeSpan.FromSeconds(1), true, out _),
            "new operation could not acquire the grid after the movement lease expired");
        Check(!takeoverBroker.RequestStop(request, out _),
            "stale stop request survived takeover by a new operation on the same grid");
    }

    private static void DirectManeuverCapabilityArtifactRoundTripsExactLease()
    {
        var now = DateTime.UtcNow;
        var run = PreflightRunId;
        var fixture = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        var operation = PreflightOperationId;
        const long grid = 456, controller = 123, wheel = 9001, camera = 333;
        const long discoveryTick = 12;
        var contextSha = new string('a', 64);
        var challenge = new string('b', 32);
        var session = new string('c', 32);
        var fingerprint = new string('d', 64);
        var identity = OperationIdentity(run, fixture, operation, grid, controller);
        var plan = Plan(run, fixture, operation, grid, controller, new[] {
            new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
            new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var evidence = Evidence(run, fixture, operation, grid, controller, grid,
            4.0, now, true, now, true, now, true, true, true, true, true, true);
        var state = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, false, now) };
        var brakes = new DirectManeuverBrakeState(true, false, true, false, now);
        var broker = new DirectManeuverActuatorBroker(new[] { "vragecage-server-plugin" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        Check(broker.TryAcquire(plan, evidence, state, brakes, now, TimeSpan.FromSeconds(1), true, out _),
            "host did not create the exact operation lease");
        var hostToken = broker.GetMovementCapabilityToken(identity, now);
        Check(VoidwrightOperationCapability.IsToken(hostToken) &&
              broker.TryRunCapabilityTransaction("vragecage-server-plugin", identity, hostToken,
                  now, () => true),
            "host-minted capability did not authorize its exact operation");
        Check(!broker.TryRunCapabilityTransaction("vragecage-server-plugin", identity,
                  new string('f', 32), now, () => true) &&
              !broker.TryRunCapabilityTransaction("wrong-writer", identity, hostToken, now, () => true),
            "wrong capability or writer crossed the host dispatch gate");
        Check(!broker.TryAcquire(plan, evidence, state, brakes, now,
                  TimeSpan.FromSeconds(1), true, out _),
            "a competing operation acquired the grid while the capability lease was live");

        var artifact = new VoidwrightOperationCapability
        {
            RunId = run, FixtureId = fixture, OperationId = operation,
            ContextSha256 = contextSha, Challenge = challenge, SessionId = session,
            GridId = grid, ControllerId = controller, AgentCoreId = TestAgentCoreId,
            CameraId = camera, DiscoveryRunId = run, DiscoveryTick = discoveryTick,
            DiscoveryFingerprint = fingerprint, Token = hostToken,
            IssuedUtc = now, ExpiresUtc = now.Add(VoidwrightOperationCapability.MaximumLifetime)
        };
        var serializedCapability = artifact.Format();
        Check(VoidwrightOperationCapability.TryParse(serializedCapability, now, out var parsedCapability) &&
              parsedCapability.Matches(now, run, fixture, operation, contextSha, challenge, session,
                  grid, controller, TestAgentCoreId, camera, run, discoveryTick, fingerprint, hostToken) &&
              !parsedCapability.Matches(now, run, fixture, operation, contextSha, challenge,
                  new string('e', 32), grid, controller, TestAgentCoreId, camera, run, discoveryTick,
                  fingerprint, hostToken) &&
              !parsedCapability.Matches(now, run, fixture, operation, contextSha, challenge, session,
                  grid + 1, controller, TestAgentCoreId, camera, run, discoveryTick, fingerprint, hostToken),
            "world-storage capability did not enforce its complete session and entity binding");
        Check(!VoidwrightOperationCapability.TryParse(serializedCapability,
                  now.Add(VoidwrightOperationCapability.MaximumLifetime), out _) &&
              !VoidwrightOperationCapability.TryParse(serializedCapability.Replace(hostToken, new string('z', 32)),
                  now, out _),
            "expired or malformed world-storage capability was accepted");

        var heartbeat = new VoidwrightPreflightHeartbeat
        {
            RunId = run, FixtureId = fixture, OperationId = operation,
            ContextSha256 = contextSha, Challenge = challenge,
            SessionId = session, ControllerId = controller, GridId = grid,
            AgentCoreId = TestAgentCoreId, DiscoveryRunId = run, DiscoveryTick = 12,
            DiscoveryFingerprint = fingerprint, CameraId = camera, SimulationTick = 15,
            PublishedUtc = now, SensorValid = true, SensorScanTick = 15, SensorScanUtc = now,
            SensorGridId = grid, SensorCameraId = 333, ValidRayCount = VoidwrightPreflightHeartbeat.RayCount,
            WheelCount = 4, SteeringWheelCount = 2, PropulsionWheelCount = 4, ActuatorReady = true,
            OperationCapabilityToken = parsedCapability.Token,
            Clearances = Enumerable.Repeat(8.0, VoidwrightPreflightHeartbeat.RayCount).ToArray()
        };
        var wire = heartbeat.Format();
        Check(wire.StartsWith("VWPF5\n", StringComparison.Ordinal) &&
              VoidwrightPreflightHeartbeat.TryParse(wire, out var parsed) &&
              parsed.OperationCapabilityToken == hostToken &&
              parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), run, fixture, operation,
                  heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
                  controller, grid, heartbeat.CameraId, TestAgentCoreId, run,
                  heartbeat.DiscoveryTick, heartbeat.DiscoveryFingerprint) &&
              !parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), "ffffffffffffffffffffffffffffffff",
                  fixture, operation, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
                  controller, grid, heartbeat.CameraId, TestAgentCoreId, run,
                  heartbeat.DiscoveryTick, heartbeat.DiscoveryFingerprint) &&
              !parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), run, fixture, operation,
                  heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
                  controller + 1, grid, heartbeat.CameraId, TestAgentCoreId, run,
                  heartbeat.DiscoveryTick, heartbeat.DiscoveryFingerprint),
            "heartbeat did not round-trip an exact run-bound operation capability");

        var wrongGrid = OperationIdentity(run, fixture, operation, grid + 1, controller);
        var wrongController = OperationIdentity(run, fixture, operation, grid, controller + 1);
        var wrongOperation = OperationIdentity(run, fixture, "eeeeeeeeeeeeeeeeeeeeeeeeeeeeeeee", grid, controller);
        Check(broker.GetMovementCapabilityToken(wrongGrid, now) == string.Empty &&
              broker.GetMovementCapabilityToken(wrongController, now) == string.Empty &&
              broker.GetMovementCapabilityToken(wrongOperation, now) == string.Empty,
            "capability token was returned for a wrong grid, controller, or operation");

        var expiryBroker = new DirectManeuverActuatorBroker(new[] { "vragecage-server-plugin" },
            DirectManeuverExternalWriterState.LocalParticipatingWriterAuditPassed);
        Check(expiryBroker.TryAcquire(plan, evidence, state, brakes, now, TimeSpan.FromSeconds(1), true, out _),
            "expiry fixture could not acquire its first operation");
        var expiringToken = expiryBroker.GetMovementCapabilityToken(identity, now);
        Check(VoidwrightOperationCapability.IsToken(expiringToken) &&
              expiryBroker.GetMovementCapabilityToken(identity, now.AddMilliseconds(1100)) == string.Empty &&
              !expiryBroker.TryRunCapabilityTransaction("vragecage-server-plugin", identity,
                  expiringToken, now.AddMilliseconds(1100), () => true),
            "expired capability remained available to the mod or host writer");
        var takeoverTime = now.AddMilliseconds(1100);
        var takeoverOperation = "dddddddddddddddddddddddddddddddd";
        var takeoverPlan = Plan(run, fixture, takeoverOperation, grid, controller, new[] {
            new DirectManeuverSegment(DirectManeuverKind.ForwardDistance, 0.25, 0.25, 20),
            new DirectManeuverSegment(DirectManeuverKind.StationaryHold, 0, 0, 20) });
        var takeoverEvidence = Evidence(run, fixture, takeoverOperation, grid, controller, grid,
            4.0, takeoverTime, true, takeoverTime, true, takeoverTime, true, true, true, true, true, true);
        var takeoverState = new[] { new DirectManeuverWheelState(wheel, 0, 0, true, false, takeoverTime) };
        var takeoverBrakes = new DirectManeuverBrakeState(true, false, true, false, takeoverTime);
        var takeoverIdentity = OperationIdentity(run, fixture, takeoverOperation, grid, controller);
        Check(expiryBroker.TryAcquire(takeoverPlan, takeoverEvidence, takeoverState, takeoverBrakes,
                  takeoverTime, TimeSpan.FromSeconds(1), true, out _) &&
              !expiryBroker.TryRunCapabilityTransaction("vragecage-server-plugin", identity,
                  expiringToken, takeoverTime, () => true) &&
              VoidwrightOperationCapability.IsToken(
                  expiryBroker.GetMovementCapabilityToken(takeoverIdentity, takeoverTime)),
            "takeover failed to revoke the previous operation capability");

        Check(broker.RequestStop(new DirectManeuverStopRequest(identity, "bridge-revoke",
                  DirectManeuverStopKind.EmergencyStop, now), out var stopCapability) &&
              stopCapability != null && broker.GetMovementCapabilityToken(identity, now) == string.Empty &&
              !broker.TryRunCapabilityTransaction("vragecage-server-plugin", identity, hostToken,
                  now, () => true),
            "stop request did not revoke movement token while preserving the stop-only path");
    }

    private static void DirectManeuverControllerTakeoverIsFailClosed()
    {
        bool Ready(bool resolved = true, bool info = true, bool main = true, bool selected = true,
            bool controlled = false, long identity = 0, bool pilot = false, bool other = false,
            bool transition = false) =>
            DirectManeuverControllerTakeoverPolicy.IsStable(resolved, info, main, selected,
                controlled, identity, pilot, other, transition);

        Check(Ready(), "known free main cockpit was not recognized as stable");
        Check(!Ready(resolved: false) && !Ready(info: false) && !Ready(main: false) &&
              !Ready(selected: false) && !Ready(other: true),
            "unknown or changed main-cockpit selection did not fail closed");
        Check(!Ready(controlled: true) && !Ready(identity: 44) && !Ready(pilot: true),
            "player acquisition of the main cockpit did not revoke the stable controller state");
        Check(!Ready(transition: true),
            "a latched ControlAcquired/ControlReleased event did not revoke the operation");
        Check(Ready(controlled: true, identity: 44) == false && Ready(controlled: false, identity: 0),
            "controller release did not restore the observable free state");
    }

    private static void MovementOperationDeadlineIsBounded()
    {
        Check(!MovementPreflight.HasOperationTimedOut(99, 100, 60), "a pre-start tick timed out the operation");
        Check(!MovementPreflight.HasOperationTimedOut(159, 100, 60), "operation timed out before its limit");
        Check(MovementPreflight.HasOperationTimedOut(160, 100, 60), "operation was not terminal at its tick limit");
        Check(MovementPreflight.HasOperationTimedOut(161, 100, 60), "deadline stopped applying after the limit");
        Check(!MovementPreflight.HasOperationTimedOut(160, 100, 0), "zero timeout was treated as a deadline");
        Check(!MovementPreflight.HasOperationTimedOut(160, 100, -1), "negative timeout was treated as a deadline");
        Check(!MovementPreflight.HasOperationTimedOut(160, -1, 60), "unset start tick was treated as an active operation");
    }

    private static void TimeoutReceiptStatusSurvivesStopError()
    {
        Check(MovementPreflight.ResolveTerminalStatus("run tick limit reached; actuator stop threw InvalidOperationException", "timeout") == "timeout",
            "stop failure replaced the terminal timeout outcome");
        Check(MovementPreflight.ResolveTerminalStatus("run tick limit reached", null) == "timeout",
            "ordinary timeout did not produce a timeout receipt");
        Check(MovementPreflight.ResolveTerminalStatus("mod-side movement preflight denied dispatch after host approval", null) == "preflight-blocked",
            "failed preflight did not produce an explicit terminal status");
        Check(MovementPreflight.ResolveTerminalStatus("arrival radius reached", null) == "complete",
            "arrival status mapping changed");
        Check(MovementPreflight.ResolveTerminalStatus("operator took control; autonomous movement stopped", null) == "human-connected",
            "operator interruption status mapping changed");
    }

    private static void SimulationEvidenceCadenceHandlesBoundaries()
    {
        Check(SimulationEvidenceCadence.IsDue(1, long.MinValue, 60),
            "first evidence write was suppressed by sentinel arithmetic");
        Check(!SimulationEvidenceCadence.IsDue(59, 0, 60), "evidence wrote before its interval");
        Check(SimulationEvidenceCadence.IsDue(60, 0, 60), "evidence did not write at its interval");
        Check(!SimulationEvidenceCadence.IsDue(59, 60, 60), "a backwards simulation tick was accepted");
        Check(!SimulationEvidenceCadence.IsDue(60, 0, 0), "zero interval was accepted");
        Check(!SimulationEvidenceCadence.IsDue(60, 0, -1), "negative interval was accepted");
    }

    private static readonly string PreflightRunId = "0123456789abcdef0123456789abcdef";
    private static readonly string PreflightOperationId = "abcdef0123456789abcdef0123456789";
    private static readonly string PreflightFixture = "fixture-sha256-a";
    private static readonly string PreflightState = "controller:123:grid:456";

    private static MovementPreflight CreatePreflight(DateTime now, PreflightStatus? overrideStatus = null,
        bool includeChecks = true)
    {
        var checks = new List<PreflightCheck>();
        if (includeChecks)
            foreach (var name in new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
                         "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
                         "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
                         "movement_interface_readiness" })
                checks.Add(new PreflightCheck(name, overrideStatus ?? PreflightStatus.Pass,
                    "verified", "fixture evidence", "test signal", now));
        return new MovementPreflight(PreflightRunId, PreflightOperationId, PreflightFixture,
            PreflightState, now, checks);
    }

    private static MovementPreflight CreatePreflightWithUnknownChecks(DateTime now,
        string failedCheckName, params string[] unknownCheckNames)
    {
        var checks = new List<PreflightCheck>();
        foreach (var name in new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
                     "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
                     "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
                     "movement_interface_readiness" })
        {
            var status = name == failedCheckName ? PreflightStatus.Fail :
                (Array.IndexOf(unknownCheckNames, name) >= 0 ? PreflightStatus.Unknown : PreflightStatus.Pass);
            checks.Add(new PreflightCheck(name, status, "verified", "fixture evidence", "test signal", now));
        }
        return new MovementPreflight(PreflightRunId, PreflightOperationId, PreflightFixture,
            PreflightState, now, checks);
    }

    private static bool CanDispatch(MovementPreflight preflight, DateTime now, string runId = null,
        string operationId = null, string fixture = null, string state = null, Action movement = null)
    {
        return MovementCommandGate.TryDispatch(preflight, now,
            runId ?? PreflightRunId, operationId ?? PreflightOperationId,
            fixture ?? PreflightFixture, state ?? PreflightState,
            TimeSpan.FromSeconds(1), movement ?? delegate { });
    }

    private static void MovementPreflightRequiresAllPasses()
    {
        var now = DateTime.UtcNow;
        var preflight = CreatePreflight(now);
        var dispatched = 0;
        Check(preflight.PassingCount == 10, "all-pass candidate did not count ten verified checks");
        Check(CanDispatch(preflight, now.AddMilliseconds(1), movement: () => dispatched++),
            "fresh, run-bound all-pass evidence did not authorize the movement boundary");
        Check(dispatched == 1, "authorized movement callback did not run exactly once");
    }

    private static void PreflightOnlyWaitsForFinalEvidence()
    {
        var now = DateTime.UtcNow;
        Check(PreflightOnlyPolicy.ReadinessDecision(CreatePreflight(now, PreflightStatus.Unknown), false) == PreflightOnlyDecision.Wait,
            "preflight-only should keep collecting while startup evidence is unknown");
        Check(PreflightOnlyPolicy.ReadinessDecision(CreatePreflight(now), false) == PreflightOnlyDecision.Wait,
            "all mod checks should still wait for the run-bound host approval");
        Check(PreflightOnlyPolicy.Decide(CreatePreflight(now), true, VehicleClearanceStatus.Traversable) == PreflightOnlyDecision.Complete,
            "preflight-only should complete after all checks and host approval pass");
        Check(PreflightOnlyPolicy.Decide(CreatePreflight(now), true, VehicleClearanceStatus.Unknown) == PreflightOnlyDecision.Failed,
            "unknown vehicle-aware clearance must fail preflight-only closed");
        Check(PreflightOnlyPolicy.Decide(CreatePreflight(now), true, VehicleClearanceStatus.Blocked) == PreflightOnlyDecision.Failed,
            "blocked vehicle-aware clearance must fail preflight-only closed");
        var awaitingHost = CreatePreflightWithUnknownChecks(now, null,
            "voidwright_module_and_session_marker", "controller_readiness", "movement_interface_readiness");
        Check(awaitingHost.HasOnlyUnknownChecks("voidwright_module_and_session_marker",
                "controller_readiness", "movement_interface_readiness"),
            "fresh heartbeat awaiting host brake approval did not match the exact three-check wait state");
        Check(!CreatePreflightWithUnknownChecks(now, null,
                "voidwright_module_and_session_marker", "movement_interface_readiness")
                .HasOnlyUnknownChecks("voidwright_module_and_session_marker",
                    "controller_readiness", "movement_interface_readiness"),
            "an unrelated unresolved controller check was treated as host-approval-only");
        Check(!CreatePreflightWithUnknownChecks(now, "actuator_availability",
                "voidwright_module_and_session_marker", "controller_readiness", "movement_interface_readiness")
                .HasOnlyUnknownChecks("voidwright_module_and_session_marker",
                    "controller_readiness", "movement_interface_readiness"),
            "a failed actuator check was hidden by the host-approval wait state");
        Check(CreatePreflightWithUnknownChecks(now, "controller_readiness")
                .HasOnlyFailedChecks("controller_readiness"),
            "W brake-release preparation should admit only the exact single controller-brake failure");
        Check(!CreatePreflightWithUnknownChecks(now, "controller_readiness", "sensor_validity_freshness")
                .HasOnlyFailedChecks("controller_readiness"),
            "W brake-release preparation must reject any unresolved sensor check");
        Check(!CreatePreflightWithUnknownChecks(now, "controller_readiness", "actuator_availability")
                .HasOnlyFailedChecks("controller_readiness"),
            "W brake-release preparation must reject any unrelated actuator failure");
        Check(PreflightOnlyPolicy.ReadinessDecision(CreatePreflight(now, PreflightStatus.Fail), false) == PreflightOnlyDecision.Failed,
            "a definite failed safety check should terminate preflight-only without waiting");
        Check(PreflightOnlyPolicy.Decide(CreatePreflight(now).Invalidate(now.AddMilliseconds(1), "fixture changed"), true,
                  VehicleClearanceStatus.Traversable) ==
              PreflightOnlyDecision.Failed, "invalidated preflight must never report completion");
    }

    private static void PreflightOnlyTerminalStatusIsComplete()
    {
        Check(MovementPreflight.ResolveTerminalStatus(
                "preflight-only complete; no actuator dispatch was attempted", null) == "complete",
            "a successful no-dispatch preflight was mislabeled as preflight-blocked");
        Check(MovementPreflight.ResolveTerminalStatus(
                "preflight-only found a failed or incomplete safety check; no actuator dispatch was attempted", null) == "preflight-blocked",
            "a failed no-dispatch preflight was mislabeled as successful");
    }

    private static void PreflightSafetyWaitsForControllerEvidence()
    {
        Check(MovementPreflight.ResolveSafetyStatus(true, false, false, false, false) == PreflightStatus.Unknown,
            "missing controller and speed evidence was treated as a definite safety failure");
        Check(MovementPreflight.ResolveSafetyStatus(true, true, false, false, false) == PreflightStatus.Unknown,
            "unavailable speed evidence was treated as a definite safety failure");
        Check(MovementPreflight.ResolveSafetyStatus(true, true, true, false, true) == PreflightStatus.Fail,
            "known unsafe command configuration did not fail");
        Check(MovementPreflight.ResolveSafetyStatus(true, true, true, true, false) == PreflightStatus.Fail,
            "known operator control did not fail");
        Check(MovementPreflight.ResolveSafetyStatus(true, true, true, true, true) == PreflightStatus.Pass,
            "fully observed safe state did not pass");
    }

    private static void PreflightStartupRetryUsesProductionCadence()
    {
        // Simulation boundary: entity availability is represented by a boolean because the
        // game entity registry cannot run in this offline test. Cadence and terminal policy
        // are the production helpers called by VoidwrightLabPreflight.UpdateCore.
        var lookupAttempts = 0;
        var controllerAvailable = false;
        for (var tick = 0; tick <= 10; tick++)
        {
            if (!SimulationEvidenceCadence.IsPeriodicTick(tick, 10)) continue;
            lookupAttempts++;
            if (tick == 10) controllerAvailable = true;
            var safety = MovementPreflight.ResolveSafetyStatus(true, controllerAvailable,
                controllerAvailable, true, controllerAvailable);
            if (tick == 0)
            {
                Check(safety == PreflightStatus.Unknown, "unresolved first lookup became a definite safety result");
                Check(PreflightOnlyPolicy.ReadinessDecision(CreatePreflight(DateTime.UtcNow, PreflightStatus.Unknown), false) ==
                      PreflightOnlyDecision.Wait, "unknown first sample terminalized preflight-only");
            }
            else
            {
                Check(safety == PreflightStatus.Pass, "resolved controller did not produce observed safety evidence");
                Check(PreflightOnlyPolicy.ReadinessDecision(CreatePreflight(DateTime.UtcNow), false) ==
                      PreflightOnlyDecision.Wait, "all-pass sample completed before host approval");
                Check(PreflightOnlyPolicy.Decide(CreatePreflight(DateTime.UtcNow), true,
                          VehicleClearanceStatus.Traversable) ==
                      PreflightOnlyDecision.Complete, "fresh host approval did not complete read-only preflight");
            }
        }
        Check(lookupAttempts == 2, "production 10-tick retry cadence did not attempt at tick 0 and tick 10");
        Check(!SimulationEvidenceCadence.IsPeriodicTick(-1, 10) &&
              !SimulationEvidenceCadence.IsPeriodicTick(10, 0), "invalid retry cadence was accepted");
    }

    private static void PreflightHandshakeRoundTripsSimulatedWorldStorage()
    {
        var now = new DateTime(2026, 10, 19, 16, 18, 10, DateTimeKind.Utc);
        var heartbeat = new VoidwrightPreflightHeartbeat
        {
            RunId = PreflightRunId, FixtureId = "11111111111111111111111111111111",
            OperationId = PreflightOperationId, ContextSha256 = new string('a', 64),
            Challenge = "33333333333333333333333333333333",
            SessionId = "44444444444444444444444444444444", ControllerId = 12345,
            GridId = 456, CameraId = 67890, SimulationTick = 100, PublishedUtc = now,
            SensorValid = true, SensorScanTick = 100, SensorScanUtc = now,
            SensorGridId = 456, SensorCameraId = 67890,
            ValidRayCount = VoidwrightPreflightHeartbeat.RayCount, WheelCount = 4,
            SteeringWheelCount = 2, PropulsionWheelCount = 4, ActuatorReady = true,
            Clearances = Enumerable.Repeat(8.0, VoidwrightPreflightHeartbeat.RayCount).ToArray()
        };

        // Simulation boundary: these strings stand in for the shared game WorldStorage
        // stream. Parsing, freshness, identity, echo, and approval checks are production code.
        var simulatedModWorldStorage = heartbeat.Format();
        bool HostAccept(string serialized, DateTime observedAt, long resolvedControllerGrid,
            long resolvedCameraGrid, string expectedRun = null)
        {
            VoidwrightPreflightHeartbeat observed;
            if (resolvedControllerGrid <= 0 || resolvedControllerGrid != resolvedCameraGrid ||
                !VoidwrightPreflightHeartbeat.TryParse(serialized, out observed)) return false;
            return observed.IsFreshAndBound(observedAt, TimeSpan.FromSeconds(1),
                expectedRun ?? heartbeat.RunId, heartbeat.FixtureId, heartbeat.OperationId,
                heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
                heartbeat.ControllerId, resolvedControllerGrid, heartbeat.CameraId);
        }

        VoidwrightPreflightHeartbeat hostObserved;
        Check(HostAccept(simulatedModWorldStorage, now, 456, 456),
            "host rejected the exact fresh same-grid mod heartbeat");
        Check(VoidwrightPreflightHandshake.TryAccept(simulatedModWorldStorage, simulatedModWorldStorage,
                now, TimeSpan.FromSeconds(1), heartbeat.RunId, heartbeat.FixtureId,
                heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge,
                heartbeat.SessionId, heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId,
                out hostObserved), "mod rejected byte-exact heartbeat readback");

        var approval = new VoidwrightPreflightApproval
        {
            RunId = hostObserved.RunId, FixtureId = hostObserved.FixtureId,
            OperationId = hostObserved.OperationId, ContextSha256 = hostObserved.ContextSha256,
            Challenge = hostObserved.Challenge, SessionId = hostObserved.SessionId,
            ControllerId = hostObserved.ControllerId, GridId = hostObserved.GridId,
            CameraId = hostObserved.CameraId, SimulationTick = hostObserved.SimulationTick,
            SensorScanTick = hostObserved.SensorScanTick, PublishedUtc = now.AddMilliseconds(100)
        };
        var simulatedHostWorldStorage = approval.Format();
        Check(VoidwrightPreflightApproval.TryAccept(simulatedHostWorldStorage, now.AddMilliseconds(200),
                TimeSpan.FromSeconds(1), hostObserved, out _),
            "mod rejected the exact fresh host acknowledgement");
        Check(!HostAccept("malformed", now, 456, 456), "host accepted malformed heartbeat bytes");
        Check(!HostAccept(simulatedModWorldStorage, now, 456, 456,
                "66666666666666666666666666666666"), "host accepted a heartbeat from the wrong run");
        Check(!HostAccept(simulatedModWorldStorage, now, 456, 457),
            "host accepted controller and camera resolved on different grids");
        Check(!HostAccept(simulatedModWorldStorage, now.AddSeconds(2), 456, 456),
            "host accepted a stale heartbeat");

        var wrongGridHeartbeat = new VoidwrightPreflightHeartbeat
        {
            RunId = heartbeat.RunId, FixtureId = heartbeat.FixtureId, OperationId = heartbeat.OperationId,
            ContextSha256 = heartbeat.ContextSha256, Challenge = heartbeat.Challenge,
            SessionId = heartbeat.SessionId, ControllerId = heartbeat.ControllerId, GridId = 457,
            CameraId = heartbeat.CameraId, SimulationTick = heartbeat.SimulationTick,
            PublishedUtc = heartbeat.PublishedUtc, SensorValid = heartbeat.SensorValid,
            SensorScanTick = heartbeat.SensorScanTick, SensorScanUtc = heartbeat.SensorScanUtc,
            SensorGridId = heartbeat.SensorGridId, SensorCameraId = heartbeat.SensorCameraId,
            ValidRayCount = heartbeat.ValidRayCount, WheelCount = heartbeat.WheelCount,
            SteeringWheelCount = heartbeat.SteeringWheelCount, PropulsionWheelCount = heartbeat.PropulsionWheelCount,
            ActuatorReady = heartbeat.ActuatorReady, Clearances = (double[])heartbeat.Clearances.Clone()
        };
        Check(!HostAccept(wrongGridHeartbeat.Format(), now, 456, 456),
            "host accepted heartbeat grid identity that differed from its resolved entities");
    }

    private static void ActuatorAndBrakeReadinessClassifyOwnership()
    {
        Check(MovementPreflight.ResolveActuatorStatus(false, 0, false, false, false) == PreflightStatus.Unknown,
            "unresolved actuator discovery was treated as a definite failure");
        Check(MovementPreflight.ResolveActuatorStatus(true, 0, false, false, false) == PreflightStatus.Unknown,
            "empty startup wheel discovery was treated as a definite failure");
        Check(MovementPreflight.ResolveActuatorStatus(true, 4, false, true, true) == PreflightStatus.Fail,
            "missing steering channel passed actuator readiness");
        Check(MovementPreflight.ResolveActuatorStatus(true, 4, true, true, false) == PreflightStatus.Fail,
            "externally changed steering/propulsion override was treated as owned");
        Check(MovementPreflight.ResolveActuatorStatus(true, 4, true, true, true) == PreflightStatus.Pass,
            "available channels with neutral or adapter-owned overrides did not pass");

        Check(MovementPreflight.ResolveBrakeStatus(false, false, false, false, false) == PreflightStatus.Unknown,
            "unavailable brake telemetry was treated as brake-clear");
        Check(MovementPreflight.ResolveBrakeStatus(true, false, false, false, false) == PreflightStatus.Unknown,
            "missing per-wheel brake telemetry was treated as brake-clear");
        Check(MovementPreflight.ResolveBrakeStatus(true, true, false, true, false) == PreflightStatus.Fail,
            "active grid brake did not fail readiness");
        Check(MovementPreflight.ResolveBrakeStatus(true, false, true, true, false) == PreflightStatus.Fail,
            "active grid handbrake did not fail readiness");
        Check(MovementPreflight.ResolveBrakeStatus(true, false, false, true, true) == PreflightStatus.Fail,
            "active per-wheel brake/handbrake did not fail readiness");
        Check(MovementPreflight.ResolveBrakeStatus(true, false, false, true, false) == PreflightStatus.Pass,
            "observed-neutral grid and wheel brake state did not pass");
        Check(MovementPreflight.RequireHostBrakeAttestation(PreflightStatus.Pass, false) == PreflightStatus.Unknown,
            "mod treated unobservable grid/wheel brake inputs as locally owned or clear");
        Check(MovementPreflight.RequireHostBrakeAttestation(PreflightStatus.Pass, true) == PreflightStatus.Pass,
            "fresh host brake-state approval did not satisfy the mod's controller gate");
        Check(MovementPreflight.RequireHostBrakeAttestation(PreflightStatus.Fail, true) == PreflightStatus.Fail,
            "host approval overrode a locally observed controller failure");
    }

    private static void MovementPreflightFailsClosed()
    {
        var now = DateTime.UtcNow;
        Check(!CanDispatch(CreatePreflight(now, includeChecks: false), now), "missing checks authorized movement");
        var incompleteSet = new List<PreflightCheck>();
        foreach (var name in new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
                     "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
                     "sensor_validity_freshness", "position_validity_freshness", "safety_configuration", "unexpected_check" })
            incompleteSet.Add(new PreflightCheck(name, PreflightStatus.Pass, "ok", "evidence", "source", now));
        Check(!CanDispatch(new MovementPreflight(PreflightRunId, PreflightOperationId, PreflightFixture,
            PreflightState, now, incompleteSet), now), "ten arbitrary checks replaced the required contract");
        Check(!CanDispatch(CreatePreflight(now, PreflightStatus.Unknown), now), "unknown check authorized movement");
        Check(!CanDispatch(CreatePreflight(now, PreflightStatus.Fail), now), "failed check authorized movement");
        Check(!CanDispatch(CreatePreflight(now), now.AddSeconds(2)), "stale preflight authorized movement");
        Check(!MovementPreflight.MustStopAfterHostApproval(CreatePreflight(now), true),
            "a current all-pass preflight was treated as a host-approved denial");
        Check(!MovementPreflight.MustStopAfterHostApproval(CreatePreflight(now, PreflightStatus.Fail), false),
            "a missing host approval was treated as a terminal mod-side denial");
        var oneFailedCheck = new List<PreflightCheck>();
        foreach (var name in new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
                     "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
                     "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
                     "movement_interface_readiness" })
            oneFailedCheck.Add(new PreflightCheck(name,
                name == "actuator_availability" ? PreflightStatus.Fail : PreflightStatus.Pass,
                "fixture", "fixture", "test", now));
        Check(MovementPreflight.MustStopAfterHostApproval(new MovementPreflight(PreflightRunId,
                PreflightOperationId, PreflightFixture, PreflightState, now, oneFailedCheck), true),
            "a fresh host approval with one failed mod-side check did not terminate safely");
        Check(MovementPreflight.MustStopAfterHostApproval(CreatePreflight(now, includeChecks: false), true),
            "a fresh host approval with an incomplete mod-side contract did not terminate safely");
        var staleChecks = new List<PreflightCheck>();
        var names = new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
            "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
            "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
            "movement_interface_readiness" };
        for (var index = 0; index < names.Length; index++)
            staleChecks.Add(new PreflightCheck(names[index], PreflightStatus.Pass, "ok", "evidence", "source",
                index == 4 ? now.AddSeconds(-2) : now));
        var staleOne = new MovementPreflight(PreflightRunId, PreflightOperationId, PreflightFixture,
            PreflightState, now, staleChecks);
        Check(!CanDispatch(staleOne, now), "one stale check did not invalidate the whole preflight");
        var invalidated = CreatePreflight(now).Invalidate(now.AddMilliseconds(1), "fixture changed");
        Check(!CanDispatch(invalidated, now.AddMilliseconds(2)), "explicitly invalidated success remained authorizing");
        using (var document = JsonDocument.Parse(invalidated.ToJson()))
            Check(document.RootElement.GetProperty("summary").GetProperty("success").GetBoolean() == false,
                "invalidated preflight remained reported as successful");
    }

    private static void MovementPreflightInvalidatesChangedContext()
    {
        var now = DateTime.UtcNow;
        var preflight = CreatePreflight(now);
        Check(!CanDispatch(preflight, now, runId: "11111111111111111111111111111111"), "new run reused old preflight");
        Check(!CanDispatch(preflight, now, fixture: "changed-fixture"), "fixture change reused old preflight");
        Check(!CanDispatch(preflight, now, state: "changed-controller-state"), "state change reused old preflight");
        Check(!CanDispatch(preflight, now, operationId: "22222222222222222222222222222222"), "new movement operation reused old preflight");
    }

    private static void FailedPreflightDoesNotDispatch()
    {
        var now = DateTime.UtcNow;
        var movementCalls = 0;
        var dispatched = CanDispatch(CreatePreflight(now, PreflightStatus.Unknown), now,
            movement: () => movementCalls++);
        Check(!dispatched && movementCalls == 0, "blocked preflight invoked the movement command");
    }

    private static void MovementCallbackExceptionStopsAndFailsClosed()
    {
        var now = DateTime.UtcNow;
        var movementCalls = 0;
        var stopCalls = 0;
        var failureType = string.Empty;
        var dispatched = MovementCommandGate.TryDispatchSafely(CreatePreflight(now), now,
            PreflightRunId, PreflightOperationId, PreflightFixture, PreflightState,
            TimeSpan.FromSeconds(1),
            () => { movementCalls++; throw new InvalidOperationException("synthetic actuator failure"); },
            () => stopCalls++, error => failureType = error.GetType().Name);
        Check(!dispatched, "throwing movement callback reported successful dispatch");
        Check(movementCalls == 1 && stopCalls == 1, "movement exception did not attempt emergency stop exactly once");
        Check(failureType == nameof(InvalidOperationException), "movement exception type was not reported");

        movementCalls = 0;
        stopCalls = 0;
        var blocked = MovementCommandGate.TryDispatchSafely(
            CreatePreflight(now, PreflightStatus.Unknown), now, PreflightRunId, PreflightOperationId,
            PreflightFixture, PreflightState, TimeSpan.FromSeconds(1), () => movementCalls++,
            () => stopCalls++, error => { });
        Check(!blocked && movementCalls == 0 && stopCalls == 0,
            "unknown preflight invoked movement or emergency-stop callback before adapter ownership");
    }

    private static void WheelStopPreservesExternalChanges()
    {
        var owned = WheelActuatorStopPlan.Create(0.2f, 0.2f, 0.4f, 0.4f);
        Check(owned.ClearSteering && owned.ClearPropulsion && !owned.HasExternalChanges,
            "unchanged adapter-owned wheel state was not eligible for a safety stop");

        var externalSteering = WheelActuatorStopPlan.Create(-0.6f, 0.2f, 0.4f, 0.4f);
        Check(!externalSteering.ClearSteering && externalSteering.ClearPropulsion &&
              externalSteering.HasExternalChanges, "external steering change was not isolated from owned channels");

        var externalPropulsion = WheelActuatorStopPlan.Create(0.2f, 0.2f, -0.3f, 0.4f);
        Check(externalPropulsion.ClearSteering && !externalPropulsion.ClearPropulsion,
            "external propulsion change was overwritten instead of preserved");

        var partialWriteApplied = WheelActuatorStopPlan.Create(0.2f, 0.2f, 0.4f, 0.4f);
        Check(partialWriteApplied.ClearSteering && partialWriteApplied.ClearPropulsion,
            "a setter that applied before throwing could not be recognized for cleanup");
        var setterDidNotApply = WheelActuatorStopPlan.Create(0, 0.2f, 0.4f, 0.4f);
        Check(!setterDidNotApply.ClearSteering && setterDidNotApply.ClearPropulsion,
            "a failed setter caused an unchanged external baseline to be overwritten");

        var nonFinite = WheelActuatorStopPlan.Create(float.NaN, 0.2f, 0.4f, 0.4f);
        Check(!nonFinite.ClearSteering && nonFinite.ClearPropulsion,
            "non-finite external actuator state was treated as owned");
        var neverOwned = WheelActuatorStopPlan.Create(0.5f, 0.5f, -0.4f, -0.4f,
            ownsSteering: false, ownsPropulsion: false);
        Check(!neverOwned.ClearSteering && !neverOwned.ClearPropulsion &&
              !neverOwned.HasExternalChanges,
            "stop plan attempted to change properties the adapter never owned");
        var partiallyOwned = WheelActuatorStopPlan.Create(0.2f, 0.2f, -0.4f, -0.4f,
            ownsSteering: true, ownsPropulsion: false);
        Check(partiallyOwned.ClearSteering && !partiallyOwned.ClearPropulsion &&
              !partiallyOwned.HasExternalChanges,
            "stop plan changed unowned propulsion while clearing owned steering");
        Check(!WheelActuatorStopPlan.IsNeutral(float.NaN) && !WheelActuatorStopPlan.IsNeutral(float.PositiveInfinity),
            "non-finite unowned actuator inputs were treated as neutral");
        Check(WheelActuatorStopPlan.CanAdopt(0, 0),
            "neutral unowned wheel state could not be adopted");
        Check(!WheelActuatorStopPlan.CanAdopt(float.NaN, 0),
            "a non-finite unowned override was accepted for autonomous control");
    }

    private static void MovementPreflightEmitsEvidence()
    {
        var now = DateTime.UtcNow;
        var json = CreatePreflight(now, PreflightStatus.Unknown).ToJson();
        using (var document = JsonDocument.Parse(json))
        {
            var root = document.RootElement;
            Check(root.GetProperty("schema").GetString() == "vragecage.movement-preflight.v1", "wrong preflight schema");
            Check(root.GetProperty("run_id").GetString() == PreflightRunId, "run identity is not bound into the result");
            Check(root.GetProperty("operation_id").GetString() == PreflightOperationId, "operation identity is not bound into the result");
            var checks = root.GetProperty("checks");
            Check(checks.GetArrayLength() == 10, "result does not include all ten checks");
            foreach (var check in checks.EnumerateArray())
            {
                Check(check.TryGetProperty("status", out _) && check.TryGetProperty("reason", out _) &&
                    check.TryGetProperty("evidence", out _) && check.TryGetProperty("source", out _) &&
                    check.TryGetProperty("timestamp_utc", out _), "check record is missing required provenance");
            }
            Check(root.GetProperty("summary").GetProperty("success").GetBoolean() == false,
                "unknown checks were reported as successful");
            Check(checks[5].GetProperty("status").GetString() == "UNKNOWN",
                "unknown actuator evidence was not preserved as UNKNOWN");
        }

        var nowFailed = DateTime.UtcNow;
        var failedChecks = new List<PreflightCheck>();
        foreach (var name in new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
                     "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
                     "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
                     "movement_interface_readiness" })
            failedChecks.Add(new PreflightCheck(name,
                name == "actuator_availability" ? PreflightStatus.Fail : PreflightStatus.Pass,
                "synthetic result", "test", "test", nowFailed));
        using (var failedDocument = JsonDocument.Parse(new MovementPreflight(PreflightRunId,
            PreflightOperationId, PreflightFixture, PreflightState, nowFailed, failedChecks).ToJson()))
        {
            var failedRoot = failedDocument.RootElement;
            Check(!failedRoot.GetProperty("summary").GetProperty("success").GetBoolean(),
                "failed evidence was reported as success");
            Check(failedRoot.GetProperty("checks")[5].GetProperty("status").GetString() == "FAIL",
                "failed actuator evidence was not preserved as FAIL");
        }
    }

    private static void MovementPreflightSnapshotsAreImmutable()
    {
        var root = Path.Combine(Path.GetTempPath(), "voidwright-preflight-snapshots-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(root);
        try
        {
            var created = new DateTime(2026, 10, 19, 17, 1, 36, DateTimeKind.Utc);
            MovementPreflightSnapshotStore.Write(root, PreflightRunId, PreflightOperationId, created, "first-pass");
            MovementPreflightSnapshotStore.Write(root, PreflightRunId, PreflightOperationId, created.AddSeconds(1), "later-stale");
            var snapshots = Directory.GetFiles(Path.Combine(root, "movement-preflight-snapshots"), "*.json").OrderBy(path => path, StringComparer.Ordinal).ToArray();
            var latest = Path.Combine(root, "movement-preflight-" + PreflightRunId + "-" + PreflightOperationId + ".json");
            Check(snapshots.Length == 2, "host preflight snapshots were not archived immutably");
            Check(File.ReadAllText(snapshots[0]) == "first-pass" && File.ReadAllText(snapshots[1]) == "later-stale",
                "an immutable host preflight snapshot was overwritten");
            Check(File.ReadAllText(latest) == "later-stale", "latest host preflight view did not advance");
        }
        finally
        {
            if (Directory.Exists(root)) Directory.Delete(root, true);
        }
    }

    private static void PreflightContextBindsRunAndSources()
    {
        var root = Path.Combine(Path.GetTempPath(), "vw-preflight-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(root);
        try
        {
            var run = "0123456789abcdef0123456789abcdef";
            var fixture = "11111111111111111111111111111111";
            var operation = "22222222222222222222222222222222";
            var instance = Path.Combine(root, "instance");
            var runDirectory = Path.Combine(instance, "Quarantine", run);
            var modsPath = Path.Combine(instance, "Mods");
            var fixtureWorld = Path.Combine(instance, "World");
            Directory.CreateDirectory(runDirectory);
            Directory.CreateDirectory(Path.Combine(modsPath, "Voidwright", "Data", "Scripts"));
            Directory.CreateDirectory(fixtureWorld);
            var modAssembly = Path.Combine(modsPath, "Voidwright", "Data", "Scripts", "Voidwright.dll");
            File.WriteAllText(modAssembly, "test staged mod", Encoding.UTF8);
            var fixtureSectorPath = Path.Combine(fixtureWorld, "SANDBOX_0_0_0_.sbs");
            File.WriteAllText(fixtureSectorPath, "fixture sector", Encoding.UTF8);
            var artifactPaths = new Dictionary<string, string>();
            foreach (var name in new[] { "contract", "import", "active", "receipt", "command", "ledger" })
            {
                var path = Path.Combine(instance, name + ".json");
                File.WriteAllText(path, "artifact-" + name, Encoding.UTF8);
                artifactPaths[name] = path;
            }
            var fields = new Dictionary<string, string>
            {
                ["schema"] = "vragecage.preflight-context.v1", ["run_id"] = run,
                ["fixture_id"] = fixture, ["instance"] = "test-v4", ["operation_id"] = operation,
                ["action"] = "drive-to-coordinate-depth", ["controller_id"] = "12345",
                ["depth_camera_id"] = "67890", ["grid_id"] = "456", ["agent_core_id"] = TestAgentCoreId.ToString(CultureInfo.InvariantCulture), ["maneuver_segments"] = "",
                ["discovery_run_id"] = new string('d', 32), ["discovery_tick"] = "900", ["discovery_fingerprint"] = new string('e', 64),
                ["target_x"] = "1", ["target_y"] = "2",
                ["target_z"] = "3", ["max_speed"] = "0.25", ["timeout_ticks"] = "900",
                ["zone"] = "Red", ["target_offset_left_m"] = "0",
                ["arrival_radius"] = "2", ["start_delay_ticks"] = "0", ["reverse"] = "false",
                ["source_tree_sha256"] = new string('a', 64),
                ["fixture_sector_path"] = fixtureSectorPath, ["fixture_sector_sha256"] = FileSha(fixtureSectorPath),
                ["mods_path"] = modsPath, ["mods_tree_sha256"] = TreeSha(modsPath),
                ["contract_path"] = artifactPaths["contract"], ["contract_sha256"] = FileSha(artifactPaths["contract"]),
                ["import_receipt_path"] = artifactPaths["import"], ["import_receipt_sha256"] = FileSha(artifactPaths["import"]),
                ["active_run_path"] = artifactPaths["active"], ["active_run_sha256"] = FileSha(artifactPaths["active"]),
                ["run_receipt_path"] = artifactPaths["receipt"], ["run_receipt_sha256"] = FileSha(artifactPaths["receipt"]),
                ["command_path"] = artifactPaths["command"], ["command_sha256"] = FileSha(artifactPaths["command"]),
                ["edit_ledger_path"] = artifactPaths["ledger"], ["edit_ledger_sha256"] = FileSha(artifactPaths["ledger"]),
                ["created_at_utc"] = DateTime.UtcNow.ToString("o", CultureInfo.InvariantCulture)
            };
            var contextPath = Path.Combine(runDirectory, "preflight-context-v1.txt");
            File.WriteAllText(contextPath, string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            var digest = FileSha(contextPath);
            PreflightRunContext context;
            string reason;
            Check(PreflightRunContext.TryLoad(contextPath, digest, run, fixture, operation,
                "drive-to-coordinate-depth", out context, out reason), "valid context was rejected: " + reason);
            Check(context != null && context.ControllerId == 12345 && context.DepthCameraId == 67890 && context.MaximumSpeed == 0.25,
                "verified context values were not retained");
            Check(context.ModsTreeSha256 == fields["mods_tree_sha256"] && context.FixtureSectorSha256 == fields["fixture_sector_sha256"],
                "fixture or staged mod digest was not retained");
            Check(context.NavigationZone == "Red" && context.TargetOffsetLeftMeters == 0,
                "current worker navigation context metadata was not retained");
            Check(PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d",
                "Green", 7575.6, 8731.18, -16204.47, 0.1, 3000),
                "exact W Green 3000-tick command was rejected");
            Check(PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Yellow", 7635.9, 8793.25, -16179.98, 0.1, 3600) &&
                PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Red", 7693.85, 8728.5, -16156.82, 0.1, 3600) &&
                PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Blue", 7633.4, 8665.83, -16181.37, 0.1, 3600),
                "an exact W named zone extension was rejected");
            Check(!PreflightRunContext.IsExtendedWZoneCommand("other", "Green", 7575.6, 8731.18, -16204.47, 0.1, 3000) &&
                !PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Red", 7575.6, 8731.18, -16204.47, 0.1, 3000) &&
                !PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Green", 7575.7, 8731.18, -16204.47, 0.1, 3000) &&
                !PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Green", 7575.6, 8731.18, -16204.47, 0.2, 3000) &&
                !PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Green", 7575.6, 8731.18, -16204.47, 0.1, 3001) &&
                !PreflightRunContext.IsExtendedWZoneCommand("12cc7136a467f8291fa9b515cb57254d", "Yellow", 7635.9, 8793.25, -16179.98, 0.1, 3601),
                "W Green extension accepted a changed binding or exceeded its ceiling");
            fields["grid_id"] = "0";
            File.WriteAllText(contextPath, string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            Check(!PreflightRunContext.TryLoad(contextPath, FileSha(contextPath), run, fixture, operation,
                "drive-to-coordinate-depth", out context, out reason),
                "navigation context without exact grid binding was accepted");
            fields["grid_id"] = "456";
            File.WriteAllText(contextPath, string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            var zone = fields["zone"];
            fields.Remove("zone");
            File.WriteAllText(contextPath, string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            Check(!PreflightRunContext.TryLoad(contextPath, FileSha(contextPath), run, fixture, operation,
                "drive-to-coordinate-depth", out context, out reason),
                "context without the current worker's navigation metadata was accepted");
            fields["zone"] = zone;
            File.WriteAllText(contextPath, string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            digest = FileSha(contextPath);
            Check(!PreflightRunContext.TryLoad(contextPath, digest, "33333333333333333333333333333333", fixture,
                operation, "drive-to-coordinate-depth", out context, out reason), "context was reusable under a different run");
            Check(!PreflightRunContext.TryLoad(contextPath, digest, run, "44444444444444444444444444444444",
                operation, "drive-to-coordinate-depth", out context, out reason), "context was reusable under a different fixture");
            Check(!PreflightRunContext.TryLoad(contextPath, digest, run, fixture,
                "55555555555555555555555555555555", "drive-to-coordinate-depth", out context, out reason),
                "context was reusable under a different operation");
            Check(!PreflightRunContext.TryLoad(contextPath, digest, run, fixture, operation,
                "drive-to-coordinate", out context, out reason), "depth context was reusable for another action");
            foreach (var name in new[] { "contract", "import", "active", "receipt", "command", "ledger" })
            {
                var original = File.ReadAllBytes(artifactPaths[name]);
                File.AppendAllText(artifactPaths[name], "tampered", Encoding.UTF8);
                Check(!PreflightRunContext.TryLoad(contextPath, digest, run, fixture, operation,
                    "drive-to-coordinate-depth", out context, out reason),
                    "changed " + name + " artifact retained authority");
                File.WriteAllBytes(artifactPaths[name], original);
            }
            File.AppendAllText(modAssembly, "changed", Encoding.UTF8);
            Check(!PreflightRunContext.TryLoad(contextPath, digest, run, fixture, operation,
                "drive-to-coordinate-depth", out context, out reason), "changed staged Voidwright source retained authority");
            File.WriteAllText(modAssembly, "test staged mod", Encoding.UTF8);
            fields["mods_tree_sha256"] = TreeSha(modsPath);
            Check(!PreflightRunContext.TryLoad(contextPath, new string('b', 64), run, fixture, operation,
                "drive-to-coordinate-depth", out context, out reason), "wrong context digest was accepted");

            fields["action"] = "direct-maneuver";
            fields["grid_id"] = "456";
            fields["agent_core_id"] = TestAgentCoreId.ToString(CultureInfo.InvariantCulture);
            fields["discovery_run_id"] = new string('d', 32);
            fields["discovery_tick"] = "900";
            fields["discovery_fingerprint"] = new string('e', 64);
            fields["maneuver_segments"] = "F,1,0.25,240;W,0,0,120";
            fields["max_speed"] = "0.25";
            fields["timeout_ticks"] = "360";
            fields["arrival_radius"] = "0.5";
            File.WriteAllText(contextPath,
                string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            digest = FileSha(contextPath);
            Check(!PreflightRunContext.TryLoad(contextPath, digest, run, fixture, operation,
                "direct-maneuver", out context, out reason),
                "direct-maneuver context omitted the controlled-stop confirmation budget");
            fields["timeout_ticks"] = "480";
            File.WriteAllText(contextPath,
                string.Join("", fields.Select(pair => pair.Key + "=" + pair.Value + "\n")), new UTF8Encoding(false));
            digest = FileSha(contextPath);
            Check(PreflightRunContext.TryLoad(contextPath, digest, run, fixture, operation,
                "direct-maneuver", out context, out reason),
                "direct-maneuver context rejected segment time plus stop-confirmation budget: " + reason);
            Check(context.AgentCoreId == TestAgentCoreId && context.DirectManeuverPlan.AgentCoreId == TestAgentCoreId &&
                  context.DiscoveryRunId == new string('d', 32) && context.DiscoveryTick == 900 &&
                  context.DiscoveryFingerprint == new string('e', 64),
                "verified run context did not preserve the Agent Core discovery binding into its plan");
        }
        finally
        {
            Directory.Delete(root, true);
        }
    }

    private static void PreflightHeartbeatBindsFreshSensor()
    {
        var now = DateTime.UtcNow;
        var heartbeat = new VoidwrightPreflightHeartbeat
        {
            RunId = "0123456789abcdef0123456789abcdef",
            FixtureId = "11111111111111111111111111111111",
            OperationId = "22222222222222222222222222222222",
            ContextSha256 = new string('a', 64),
            Challenge = "33333333333333333333333333333333",
            SessionId = "44444444444444444444444444444444",
            ControllerId = 12345, GridId = 456, CameraId = 67890,
            SimulationTick = 100, PublishedUtc = now,
            SensorValid = true, SensorScanTick = 99, SensorScanUtc = now,
            SensorGridId = 456, SensorCameraId = 67890, ValidRayCount = VoidwrightPreflightHeartbeat.RayCount,
            WheelCount = 6, SteeringWheelCount = 2, PropulsionWheelCount = 4, ActuatorReady = true,
            Clearances = Enumerable.Repeat(8.0, VoidwrightPreflightHeartbeat.RayCount).ToArray()
        };
        VoidwrightPreflightHeartbeat parsed;
        var serializedHeartbeat = heartbeat.Format();
        Check(VoidwrightPreflightHandshake.IsValidChallenge(heartbeat.Challenge),
            "valid lowercase launcher challenge was rejected");
        Check(!VoidwrightPreflightHandshake.IsValidChallenge(null) &&
              !VoidwrightPreflightHandshake.IsValidChallenge(string.Empty) &&
              !VoidwrightPreflightHandshake.IsValidChallenge("g" + new string('0', 31)) &&
              !VoidwrightPreflightHandshake.IsValidChallenge(new string('0', 31)),
            "absent or malformed launcher challenge was accepted");
        Check(heartbeat.MatchesSerializedReadback(serializedHeartbeat), "exact sensor heartbeat readback was rejected");
        Check(VoidwrightPreflightHeartbeat.TryParse(serializedHeartbeat, out parsed), "valid heartbeat failed to parse");
        bool Accept(string readback, string expectedRun = null, DateTime? acceptedAt = null,
            string expectedReadback = null)
        {
            VoidwrightPreflightHeartbeat accepted;
            return VoidwrightPreflightHandshake.TryAccept(expectedReadback ?? serializedHeartbeat, readback,
                acceptedAt ?? now, TimeSpan.FromSeconds(1), expectedRun ?? heartbeat.RunId,
                heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256,
                heartbeat.Challenge, heartbeat.SessionId, heartbeat.ControllerId,
                heartbeat.GridId, heartbeat.CameraId, out accepted);
        }
        Check(Accept(serializedHeartbeat), "production handshake acceptance rejected the exact fresh marker");
        Check(!Accept(null) && !Accept(string.Empty), "missing heartbeat marker passed the readback handshake");
        Check(!Accept("not-a-VWPF1-marker"), "malformed heartbeat marker passed the readback handshake");
        Check(!VoidwrightPreflightHeartbeat.TryParse("not-a-VWPF1-marker", out parsed),
            "malformed heartbeat marker parsed as evidence");
        Check(!VoidwrightPreflightHeartbeat.TryParse(null, out parsed),
            "absent heartbeat marker parsed as evidence");
        Check(!Accept(serializedHeartbeat.Replace(heartbeat.Challenge, "not-a-valid-challenge")),
            "malformed challenge marker passed the readback handshake");
        VoidwrightPreflightHeartbeat nextHeartbeat;
        Check(VoidwrightPreflightHeartbeat.TryParse(serializedHeartbeat, out nextHeartbeat),
            "valid heartbeat could not seed the replay test");
        nextHeartbeat.SimulationTick++;
        nextHeartbeat.PublishedUtc = now.AddMilliseconds(10);
        nextHeartbeat.SensorScanTick = nextHeartbeat.SimulationTick;
        nextHeartbeat.SensorScanUtc = nextHeartbeat.PublishedUtc;
        Check(!Accept(serializedHeartbeat, acceptedAt: now.AddMilliseconds(20),
                expectedReadback: nextHeartbeat.Format()),
            "previously read heartbeat was replayed instead of the current response");
        Check(!Accept(serializedHeartbeat, "66666666666666666666666666666666"),
            "replaying the same challenge and marker under another run was accepted");
        Check(!Accept(serializedHeartbeat, acceptedAt: now.AddSeconds(2)),
            "an expired readback passed the production handshake acceptance rule");
        var alteredSensorReadback = serializedHeartbeat.Replace("|8\n", "|7\n");
        Check(VoidwrightPreflightHeartbeat.TryParse(alteredSensorReadback, out parsed) &&
              !heartbeat.MatchesSerializedReadback(alteredSensorReadback),
            "well-formed but altered clearance telemetry passed readback equality");
        Check(!Accept(alteredSensorReadback), "altered but well-formed marker passed the production readback rule");
        Check(VoidwrightPreflightHeartbeat.TryParse(serializedHeartbeat, out parsed), "valid heartbeat failed to reparse");
        Check(parsed.IsFreshAndBound(now.AddMilliseconds(20), TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "fresh same-grid handshake was rejected");
        Check(!parsed.IsFreshAndBound(now.AddSeconds(2), TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "stale handshake authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), "66666666666666666666666666666666",
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "heartbeat from a different run authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            "77777777777777777777777777777777", heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "heartbeat from a different fixture authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, "88888888888888888888888888888888", heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "heartbeat from a different operation authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId + 1, heartbeat.CameraId), "cross-grid telemetry authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, new string('b', 64), heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "wrong context hash authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, new string('5', 32), heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "wrong challenge authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
            heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId + 1), "wrong camera binding authorized movement");
        Check(!parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
            heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge,
            "55555555555555555555555555555555", heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId),
            "previous-session handshake was reused after a mod restart");
        heartbeat.SensorGridId++;
        Check(VoidwrightPreflightHeartbeat.TryParse(heartbeat.Format(), out parsed) &&
              !parsed.IsFreshAndBound(now, TimeSpan.FromSeconds(1), heartbeat.RunId,
                  heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge, heartbeat.SessionId,
                  heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId), "sensor scan from another grid was accepted");
    }

    private static void SessionLivenessAdvancesAfterTerminalPreflight()
    {
        var now = new DateTime(2026, 10, 19, 21, 58, 30, DateTimeKind.Utc);
        const string sessionId = "44444444444444444444444444444444";
        var terminal = new VoidwrightSessionLiveness
        {
            SessionId = sessionId,
            RunId = "11111111111111111111111111111111",
            OperationId = "22222222222222222222222222222222",
            SimulationTick = 62,
            PublishedUtc = now,
            PreflightState = "preflight-blocked",
            TerminalReason = "mod-side movement preflight denied dispatch after host approval"
        };
        VoidwrightSessionLiveness parsedTerminal;
        Check(VoidwrightSessionLiveness.TryParse(terminal.Format(), out parsedTerminal) &&
              parsedTerminal.PreflightState == "preflight-blocked" &&
              parsedTerminal.RunId == terminal.RunId && parsedTerminal.OperationId == terminal.OperationId &&
              parsedTerminal.TerminalReason == terminal.TerminalReason &&
              parsedTerminal.IsFresh(now, TimeSpan.FromSeconds(1.25), sessionId),
            "terminal preflight result was not preserved in the independent session-liveness record");
        var laterSessionBeat = new VoidwrightSessionLiveness
        {
            SessionId = sessionId,
            RunId = terminal.RunId,
            OperationId = terminal.OperationId,
            SimulationTick = 72,
            PublishedUtc = now.AddMilliseconds(167),
            PreflightState = "preflight-blocked",
            TerminalReason = terminal.TerminalReason
        };
        VoidwrightSessionLiveness parsedLater;
        Check(VoidwrightSessionLiveness.TryParse(laterSessionBeat.Format(), out parsedLater) &&
              parsedLater.SimulationTick > parsedTerminal.SimulationTick &&
              parsedLater.PreflightState == parsedTerminal.PreflightState,
            "session callback liveness stopped advancing when preflight reached its terminal state");
        Check(!parsedLater.IsFresh(now.AddSeconds(2), TimeSpan.FromSeconds(1.25), sessionId) &&
              !parsedLater.IsFresh(now, TimeSpan.FromSeconds(1.25), "55555555555555555555555555555555"),
            "stale or cross-session liveness was accepted as proof of a live callback");
    }

    private static void ModOwnedDepthTerminalOutcomesAreRunBound()
    {
        var now = DateTime.UtcNow;
        var liveness = new VoidwrightSessionLiveness
        {
            SessionId = "44444444444444444444444444444444",
            RunId = "11111111111111111111111111111111",
            OperationId = "22222222222222222222222222222222",
            SimulationTick = 62,
            PublishedUtc = now,
            PreflightState = "preflight-blocked",
            TerminalReason = "measured speed exceeded the configured maximum"
        };
        var expectedSession = liveness.SessionId;
        var expectedRun = liveness.RunId;
        var expectedOperation = liveness.OperationId;
        Check(ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(liveness, true, expectedSession,
                  expectedRun, expectedOperation, 61, out var status) && status == "preflight-blocked",
            "fresh same-operation terminal failure was not propagated");
        Check(!ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(liveness, true, expectedSession,
                  expectedRun, expectedOperation, 63, out _) &&
              !ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(liveness, false, expectedSession,
                  expectedRun, expectedOperation, 61, out _) &&
              !ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(liveness, true, expectedSession,
                  "33333333333333333333333333333333", expectedOperation, 61, out _) &&
              !ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(liveness, true, expectedSession,
                  expectedRun, "55555555555555555555555555555555", 61, out _),
            "stale, cross-run, or older liveness was allowed to terminate the current operation");
        liveness.PreflightState = "complete";
        Check(!ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(liveness, true, expectedSession,
                  expectedRun, expectedOperation, 61, out _) &&
              ModOwnedDepthLivenessPolicy.IsExactOperationCompletion(liveness, true, expectedSession,
                  expectedRun, expectedOperation, 61) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationCompletion(liveness, true, expectedSession,
                  "33333333333333333333333333333333", expectedOperation, 61),
            "arrival completion was not kept distinct from failure or exact operation binding");
        liveness.PreflightState = "running";
        liveness.TerminalReason = string.Empty;
        Check(ModOwnedDepthLivenessPolicy.IsExactOperationArrivalSettling(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationArrivalSettling(liveness, false,
                  expectedSession, expectedRun, expectedOperation, 61) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationArrivalSettling(liveness, true,
                  expectedSession, expectedRun, "55555555555555555555555555555555", 61),
            "arrival settle transition was recognized without fresh exact operation identity");
        Check(!ModOwnedDepthLivenessPolicy.ShouldReapplyNavigationBrakesForArrivalSettle(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, true),
              "host arrival brake reassertion triggered on a generic running heartbeat");
        liveness.TerminalReason = "arrival settling; applying exact-controller handbrake";
        Check(ModOwnedDepthLivenessPolicy.ShouldReapplyNavigationBrakesForArrivalSettle(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, true) &&
              !ModOwnedDepthLivenessPolicy.ShouldReapplyNavigationBrakesForArrivalSettle(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, false) &&
              !ModOwnedDepthLivenessPolicy.ShouldReapplyNavigationBrakesForArrivalSettle(liveness, false,
                  expectedSession, expectedRun, expectedOperation, 61, true) &&
              !ModOwnedDepthLivenessPolicy.ShouldReapplyNavigationBrakesForArrivalSettle(liveness, true,
                  expectedSession, "33333333333333333333333333333333", expectedOperation, 61, true),
            "host arrival brake reassertion escaped exact, fresh arrival-settle scope");
        liveness.TerminalReason = "path budget settling; stableSamples=2;handBrake=true";
        Check(ModOwnedDepthLivenessPolicy.IsExactOperationArrivalSettling(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61) &&
              ModOwnedDepthLivenessPolicy.ShouldReapplyNavigationBrakesForArrivalSettle(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, true),
            "exact path-budget settle did not retain host brake handoff");
        liveness.PreflightState = "depth-path-budget";
        liveness.TerminalReason = "navigation path budget reached; physical stop confirmed";
        Check(VoidwrightSessionLiveness.TryParse(liveness.Format(), out var pathBudgetLiveness) &&
              ModOwnedDepthLivenessPolicy.TryGetTerminalFailure(pathBudgetLiveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, out var pathBudgetStatus) &&
              pathBudgetStatus == "depth-path-budget" &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationCompletion(pathBudgetLiveness, true,
                  expectedSession, expectedRun, expectedOperation, 61),
            "path-budget stop was lost or misreported as Green arrival");
        liveness.PreflightState = "running";
        liveness.TerminalReason = "terrain observation UNKNOWN; wheels neutralized and exact-controller handbrake latched; waiting for bounded stationary samples";
        Check(ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, false,
                  expectedSession, expectedRun, expectedOperation, 61) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, true,
                  expectedSession, expectedRun, "55555555555555555555555555555555", 61),
            "terrain safe-hold attestation was accepted without fresh exact session/run/operation evidence");
        liveness.TerminalReason = "terrain verification SAFE_HOLD stationary samples=1/3;speedMps=0.025;poseDeltaM=0.001";
        Check(ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 73),
            "bounded terrain safe-hold progress or heartbeat ordering was not enforced");
        liveness.TerminalReason = "bounded reverse recovery waiting for stationary brake samples=2";
        Check(ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 72) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 73) &&
              !ModOwnedDepthLivenessPolicy.IsExactOperationTerrainVerificationHold(liveness, false,
                  expectedSession, expectedRun, expectedOperation, 61),
            "reverse recovery brake hold escaped fresh exact liveness binding");
        Check(ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(true,
                  true, true, true, true, true, true, true, 0.025, 0.025, 0.1) &&
              ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(true,
                  true, true, true, true, true, true, true, 0.167, 0.167, 0.1, true) &&
              !ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(true,
                  true, true, true, true, true, true, true, 0.201, 0.167, 0.1, true) &&
              !ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(false,
                  true, true, true, true, true, true, true, 0.025, 0.025, 0.1) &&
              !ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(true,
                  true, true, true, true, false, true, true, 0.025, 0.025, 0.1) &&
              !ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(true,
                  true, true, true, true, true, true, true, 0.121, 0.025, 0.1) &&
              !ModOwnedDepthLivenessPolicy.IsSafeWNavigationTerrainHoldPhysicalState(true,
                  true, true, true, true, true, true, true, 0.025, double.NaN, 0.1),
            "host terrain-hold brake handoff accepted an unbound, actuated, over-speed, or non-finite state");
        var requiredChecks = new[]
        {
            "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
            "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
            "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
            "movement_interface_readiness"
        };
        var hostChecks = new List<PreflightCheck>();
        foreach (var name in requiredChecks)
            hostChecks.Add(new PreflightCheck(name,
                name == "controller_readiness" ? PreflightStatus.Fail : PreflightStatus.Pass,
                "fixture evidence", "observed", "test", now));
        var terrainHoldHostPreflight = new MovementPreflight(expectedRun, expectedOperation,
            "66666666666666666666666666666666", "77777777777777777777777777777777", now, hostChecks);
        Check(ModOwnedDepthLivenessPolicy.CanUseTerrainVerificationHostHandoff(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, terrainHoldHostPreflight, true) &&
              !ModOwnedDepthLivenessPolicy.CanUseTerrainVerificationHostHandoff(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, terrainHoldHostPreflight, false),
            "terrain safe-hold handoff did not require its complete preflight and physical proof");
        hostChecks[6] = new PreflightCheck("sensor_validity_freshness", PreflightStatus.Unknown,
            "sensor evidence unavailable", "unknown", "test", now);
        var failedOtherGate = new MovementPreflight(expectedRun, expectedOperation,
            "66666666666666666666666666666666", "77777777777777777777777777777777", now, hostChecks);
        Check(!ModOwnedDepthLivenessPolicy.CanUseTerrainVerificationHostHandoff(liveness, true,
                  expectedSession, expectedRun, expectedOperation, 61, failedOtherGate, true),
            "terrain safe-hold handoff authorized while another preflight gate was unknown");
        var legacy = "VWLS1\n" + expectedSession + "|62|" + now.ToString("O", CultureInfo.InvariantCulture) +
            "|preflight-blocked|" + Convert.ToBase64String(Encoding.UTF8.GetBytes("legacy")) + "\n";
        Check(VoidwrightSessionLiveness.TryParse(legacy, out var legacyParsed) &&
              !legacyParsed.IsBoundToOperation(expectedSession, expectedRun, expectedOperation, 0),
            "legacy session-only liveness was incorrectly treated as run-bound terminal evidence");
    }

    private static void ModActivationIsBoundedAndStrict()
    {
        var now = DateTime.UtcNow;
        var activation = new VoidwrightModActivation
        {
            RunId = "0123456789abcdef0123456789abcdef",
            FixtureId = "11111111111111111111111111111111",
            OperationId = "22222222222222222222222222222222",
            ContextSha256 = new string('a', 64), Challenge = "33333333333333333333333333333333",
            ControllerId = 12345, CameraId = 67890, TargetX = 10, TargetY = 2, TargetZ = -4,
            MaximumSpeed = 0.5, TimeoutTicks = 900, ArrivalRadius = 2, StartDelayTicks = 30,
            Reverse = false, SourceTreeSha256 = new string('b', 64),
            IssuedUtc = now, ExpiresUtc = now.AddMinutes(2)
        };
        var serialized = activation.Format();
        VoidwrightModActivation parsed;
        Check(VoidwrightModActivation.TryParse(serialized, now.AddSeconds(1), out parsed),
            "fresh bounded host activation did not parse");
        Check(parsed != null && parsed.RunId == activation.RunId && parsed.FixtureId == activation.FixtureId &&
              parsed.OperationId == activation.OperationId && parsed.ContextSha256 == activation.ContextSha256 &&
              parsed.ControllerId == activation.ControllerId && parsed.CameraId == activation.CameraId &&
              parsed.TargetX == activation.TargetX && parsed.MaximumSpeed == activation.MaximumSpeed,
            "activation lost a pinned run, vehicle, or command field");
        Check(!VoidwrightModActivation.TryParse(serialized, now.AddMinutes(3), out parsed),
            "expired activation remained usable");
        Check(!VoidwrightModActivation.TryParse(serialized.Replace("|12345|", "|0|"), now, out parsed),
            "activation with an unbound controller was accepted");
        Check(!VoidwrightModActivation.TryParse(serialized.Replace("|0.5|", "|4.0|"), now, out parsed),
            "activation above the low-speed lab bound was accepted");
        Check(!VoidwrightModActivation.TryParse(serialized.Replace("|22222222222222222222222222222222|", "|../../escape|"), now, out parsed),
            "activation with an unsafe identity field was accepted");
        Check(!VoidwrightModActivation.TryParse(serialized, now.AddMinutes(-1), out parsed),
            "future-issued activation was accepted");

        var directActivation = new VoidwrightModActivation
        {
            RunId = activation.RunId, FixtureId = activation.FixtureId, OperationId = activation.OperationId,
            ContextSha256 = activation.ContextSha256, Challenge = activation.Challenge,
            ControllerId = activation.ControllerId, CameraId = activation.CameraId, GridId = 456,
            AgentCoreId = TestAgentCoreId, DiscoveryRunId = new string('d', 32), DiscoveryTick = 900,
            DiscoveryFingerprint = new string('e', 64), Action = "direct-maneuver",
            DirectManeuverSegments = "F,0.25,0.1,60;W,0,0,60",
            TargetX = 0, TargetY = 0, TargetZ = 0, MaximumSpeed = 0.1,
            TimeoutTicks = 180, ArrivalRadius = 0.5, StartDelayTicks = 0, Reverse = false,
            SourceTreeSha256 = activation.SourceTreeSha256, IssuedUtc = now, ExpiresUtc = now.AddMinutes(2)
        };
        var directText = directActivation.Format();
        Check(directText.StartsWith("VWPA4\n", StringComparison.Ordinal) &&
              VoidwrightModActivation.TryParse(directText, now.AddSeconds(1), out parsed) &&
              parsed.AgentCoreId == TestAgentCoreId && parsed.GridId == 456 &&
              parsed.DiscoveryRunId == new string('d', 32) && parsed.DiscoveryTick == 900 &&
              parsed.DiscoveryFingerprint == new string('e', 64),
            "direct activation did not round-trip its exact discovery-bound Core and anchor grid");
        directActivation.AgentCoreId = 0;
        var missingCoreRejected = false;
        try { directActivation.Format(); }
        catch (ArgumentException) { missingCoreRejected = true; }
        Check(missingCoreRejected, "direct activation serialized without an Agent Core identity");
    }

    private static void PreflightOnlyActivationBindsExactGrid()
    {
        var now = DateTime.UtcNow;
        var activation = new VoidwrightModActivation
        {
            RunId = PreflightRunId, FixtureId = "11111111111111111111111111111111",
            OperationId = PreflightOperationId, ContextSha256 = new string('a', 64),
            Challenge = "33333333333333333333333333333333", ControllerId = 12345,
            CameraId = 67890, GridId = 456, Action = "preflight-only", DirectManeuverSegments = "",
            AgentCoreId = TestAgentCoreId, DiscoveryRunId = new string('d', 32), DiscoveryTick = 900,
            DiscoveryFingerprint = new string('e', 64),
            TargetX = 0, TargetY = 0, TargetZ = 0, MaximumSpeed = 0.8, TimeoutTicks = 300,
            ArrivalRadius = 0.5, StartDelayTicks = 0, Reverse = false,
            SourceTreeSha256 = new string('b', 64), IssuedUtc = now, ExpiresUtc = now.AddMinutes(2)
        };
        var serialized = activation.Format();
        Check(serialized.StartsWith("VWPA4\n", StringComparison.Ordinal),
            "preflight-only activation did not use the discovery-bound exact-grid binding");
        Check(VoidwrightModActivation.TryParse(serialized, now.AddSeconds(1), out var parsed) &&
              parsed.Action == "preflight-only" && parsed.GridId == 456 && parsed.ControllerId == 12345 &&
              parsed.CameraId == 67890 && parsed.DirectManeuverSegments == string.Empty,
            "preflight-only activation did not round-trip its exact identities");
        Check(!VoidwrightModActivation.TryParse(serialized.Replace("|preflight-only|456|", "|preflight-only|0|"), now, out _),
            "preflight-only activation accepted an unbound grid");

        activation.Action = "drive-to-coordinate-depth";
        activation.MaximumSpeed = 0.25;
        activation.TimeoutTicks = 900;
        activation.ArrivalRadius = 2;
        activation.TargetX = 7651.717;
        activation.TargetY = 8750.654;
        activation.TargetZ = -16172.964;
        var navigationText = activation.Format();
        Check(navigationText.StartsWith("VWPA4\n", StringComparison.Ordinal) &&
              VoidwrightModActivation.TryParse(navigationText, now.AddSeconds(1), out var parsedNavigation) &&
              parsedNavigation.Action == "drive-to-coordinate-depth" && parsedNavigation.GridId == 456 &&
              parsedNavigation.AgentCoreId == TestAgentCoreId && parsedNavigation.MaximumSpeed == 0.25 &&
              parsedNavigation.TargetX == 7651.717 && parsedNavigation.DirectManeuverSegments == string.Empty,
            "navigation activation did not retain its exact discovery, vehicle, and bounded command bindings");
        Check(!VoidwrightModActivation.TryParse(navigationText.Replace("|drive-to-coordinate-depth|456|", "|drive-to-coordinate-depth|0|"), now, out _),
            "navigation activation accepted an unbound grid");
    }

    private static void StageTwoDiscoveryJsonFieldsMatchSerializedJson()
    {
        const string sessionId = "6d122aa39e6c4922bfe6bb23a3451bd7";
        const string runId = "aa042d63c4c8401db19a4b1ed0df481d";
        const string fixtureId = "12cc7136a467f8291fa9b515cb57254d";
        const string nonce = "0acc8cfa7be24b098de12790f13ccb5d";
        const string discovery = "{\"sessionId\":\"6d122aa39e6c4922bfe6bb23a3451bd7\",\"labRunId\":\"aa042d63c4c8401db19a4b1ed0df481d\",\"fixtureId\":\"12cc7136a467f8291fa9b515cb57254d\",\"bootstrapNonce\":\"0acc8cfa7be24b098de12790f13ccb5d\",\"agents\":[{\"coreEntityId\":159134837473620100,\"anchorGridEntityId\":73396920176713659}]}";
        Check(DiscoveryJsonBindingPolicy.HasStringValue(discovery, "sessionId", sessionId),
            "valid emitted sessionId was rejected by the stage-two discovery check");
        Check(DiscoveryJsonBindingPolicy.HasStringValue(discovery, "labRunId", runId) &&
              DiscoveryJsonBindingPolicy.HasStringValue(discovery, "fixtureId", fixtureId) &&
              DiscoveryJsonBindingPolicy.HasStringValue(discovery, "bootstrapNonce", nonce),
            "valid emitted run, fixture, or nonce binding was rejected");
        Check(DiscoveryJsonBindingPolicy.HasInt64Value(discovery, "coreEntityId", 159134837473620100L) &&
              DiscoveryJsonBindingPolicy.HasInt64Value(discovery, "anchorGridEntityId", 73396920176713659L),
            "valid emitted core or grid identity was rejected");
        Check(!DiscoveryJsonBindingPolicy.HasStringValue(discovery, "sessionId", new string('9', 32)) &&
              !DiscoveryJsonBindingPolicy.HasInt64Value(discovery, "coreEntityId", 9),
            "stage-two discovery binding accepted a mismatched identity");
    }

    private static void DiscoveryHandshakeWireRejectsReplayAndSessionMismatch()
    {
        var now = DateTime.UtcNow;
        var activation = new VoidwrightStageTwoActivation { RunId = new string('a', 32), FixtureId = new string('b', 32),
            OperationId = new string('c', 32), BootstrapNonce = new string('d', 32),
            SessionId = new string('e', 32), ExporterRunId = new string('f', 32), Tick = 40,
            Fingerprint = new string('1', 64), CoreId = 1001, GridId = 2002, ControllerId = 3003,
            CameraId = 4004, SuspensionIds = "5005,6006", ContextPath = "/tmp/run/preflight-context-v1.txt",
            ContextSha256 = new string('2', 64), Challenge = new string('3', 32),
            IssuedUtc = now.AddSeconds(-1), ExpiresUtc = now.AddSeconds(30) };
        var wire = activation.Format();
        Check(VoidwrightStageTwoActivation.TryParse(wire, now, out var parsed, out var parseReason) &&
              string.IsNullOrEmpty(parseReason), "valid stage-two activation was rejected or reported a failure reason");
        Check(parsed.OperationId == activation.OperationId, "stage-two activation identity changed on parse");
        var loaded = new VoidwrightModActivation { RunId = parsed.RunId, FixtureId = parsed.FixtureId,
            OperationId = parsed.OperationId, ContextSha256 = parsed.ContextSha256,
            ControllerId = parsed.ControllerId, CameraId = parsed.CameraId,
            GridId = parsed.GridId, AgentCoreId = parsed.CoreId, DiscoveryTick = parsed.Tick,
            DiscoveryFingerprint = parsed.Fingerprint, Action = parsed.Action };
        Check(StageTwoActivationBindingPolicy.FirstMismatch(parsed, loaded, parsed.BootstrapNonce,
                  parsed.SessionId, parsed.ExporterRunId) == string.Empty,
            "matching stage-two activation bindings reported a mismatch");
        loaded.OperationId = new string('9', 32);
        Check(StageTwoActivationBindingPolicy.FirstMismatch(parsed, loaded, parsed.BootstrapNonce,
                  parsed.SessionId, parsed.ExporterRunId) == "activation.operationId_mismatch",
            "stage-two activation did not identify an operation mismatch");
        loaded.OperationId = parsed.OperationId;
        Check(StageTwoActivationBindingPolicy.FirstMismatch(parsed, loaded, parsed.BootstrapNonce,
                  new string('9', 32), parsed.ExporterRunId) == "activation.sessionId_mismatch",
            "stage-two activation did not identify a session mismatch");
        activation.Action = "direct-maneuver";
        var directWire = activation.Format();
        Check(VoidwrightStageTwoActivation.TryParse(directWire, now, out var directParsed) &&
              directParsed.Action == "direct-maneuver" && directParsed.SessionId == activation.SessionId,
            "same-session direct-maneuver activation did not round-trip");
        activation.Action = "drive-to-coordinate-depth";
        var navigationWire = activation.Format();
        Check(VoidwrightStageTwoActivation.TryParse(navigationWire, now, out var navigationParsed) &&
              navigationParsed.Action == "drive-to-coordinate-depth" &&
              navigationParsed.CoreId == activation.CoreId && navigationParsed.GridId == activation.GridId,
            "same-session navigation stage-two activation did not round-trip its exact identities");
        activation.Action = "preflight-only";
        Check(!VoidwrightStageTwoActivation.TryParse(navigationWire.Replace("|drive-to-coordinate-depth\n", "|arbitrary\n"), now, out _),
            "stage-two navigation accepted an unsupported action");
        activation.Action = "direct-maneuver";
        Check(!VoidwrightStageTwoActivation.TryParse(directWire.Replace("|direct-maneuver\n", "|arbitrary\n"), now, out _),
            "stage-two activation accepted an unsupported action");
        activation.Action = "preflight-only";
        wire = activation.Format();
        Check(!VoidwrightStageTwoActivation.ValidIds("5005,5005"), "duplicate wheel identities were accepted");
        var receipt = new VoidwrightDiscoveryReceipt { Status = "host-ready", RunId = activation.RunId,
            FixtureId = activation.FixtureId, BootstrapNonce = activation.BootstrapNonce, SessionId = activation.SessionId,
            ExporterRunId = activation.ExporterRunId, Tick = activation.Tick, CapturedUtc = now,
            Fingerprint = activation.Fingerprint, ObservedGridCount = 1 };
        Check(activation.Matches(receipt, now, "host-ready"), "matching host receipt was rejected");
        receipt.Tick = activation.Tick + 300;
        receipt.Fingerprint = new string('4', 64);
        Check(activation.MatchesCurrentDiscovery(receipt, now, "host-ready") &&
              !activation.Matches(receipt, now, "host-ready"),
            "fresh current receipt with an advanced tick and updated snapshot fingerprint was rejected or treated as the original snapshot");
        receipt.Tick = activation.Tick - 1;
        Check(!activation.MatchesCurrentDiscovery(receipt, now, "host-ready"),
            "a discovery receipt older than the activation snapshot was accepted");
        receipt.Tick = activation.Tick + 300;
        receipt.SessionId = new string('9', 32);
        Check(!activation.MatchesCurrentDiscovery(receipt, now, "host-ready"),
            "a tick-advanced receipt from another game session was accepted");
        receipt.SessionId = activation.SessionId;
        receipt.CapturedUtc = now.AddSeconds(-16);
        Check(!activation.MatchesCurrentDiscovery(receipt, now, "host-ready"),
            "a stale tick-advanced receipt was accepted");
        receipt.CapturedUtc = now;
        receipt.Tick = activation.Tick;
        receipt.Fingerprint = activation.Fingerprint;
        var replayWire = wire.Replace(activation.RunId, new string('9', 32));
        Check(VoidwrightStageTwoActivation.TryParse(replayWire, now, out var replay) &&
              !replay.Matches(receipt, now, "host-ready"), "activation replay under another run was accepted");
        receipt.SessionId = new string('9', 32);
        Check(!activation.Matches(receipt, now, "host-ready"), "cross-session host receipt was accepted");
        Check(!VoidwrightStageTwoActivation.TryParse(wire, now.AddMinutes(2), out _, out var expiryReason) &&
              expiryReason == "stage-two activation has expired",
            "expired activation was accepted or its expiry was not identified");
    }

    private static void HostApprovalBindsHeartbeat()
    {
        var now = DateTime.UtcNow;
        var heartbeat = new VoidwrightPreflightHeartbeat
        {
            RunId = "0123456789abcdef0123456789abcdef",
            FixtureId = "11111111111111111111111111111111",
            OperationId = "22222222222222222222222222222222",
            ContextSha256 = new string('a', 64), Challenge = "33333333333333333333333333333333",
            SessionId = "44444444444444444444444444444444", ControllerId = 12345, GridId = 456,
            AgentCoreId = TestAgentCoreId, CameraId = 67890, SimulationTick = 100, PublishedUtc = now,
            DiscoveryRunId = new string('d', 32), DiscoveryTick = 900,
            DiscoveryFingerprint = new string('e', 64),
            SensorValid = true, SensorScanTick = 99, SensorScanUtc = now, SensorGridId = 456,
            SensorCameraId = 67890, ValidRayCount = VoidwrightPreflightHeartbeat.RayCount,
            WheelCount = 6, SteeringWheelCount = 2, PropulsionWheelCount = 4, ActuatorReady = true,
            Clearances = Enumerable.Repeat(8.0, VoidwrightPreflightHeartbeat.RayCount).ToArray()
        };
        var approval = new VoidwrightPreflightApproval
        {
            RunId = heartbeat.RunId, FixtureId = heartbeat.FixtureId, OperationId = heartbeat.OperationId,
            ContextSha256 = heartbeat.ContextSha256, Challenge = heartbeat.Challenge,
            SessionId = heartbeat.SessionId, ControllerId = heartbeat.ControllerId, GridId = heartbeat.GridId,
            CameraId = heartbeat.CameraId, SimulationTick = heartbeat.SimulationTick,
            SensorScanTick = heartbeat.SensorScanTick, AgentCoreId = heartbeat.AgentCoreId,
            DiscoveryRunId = heartbeat.DiscoveryRunId, DiscoveryTick = heartbeat.DiscoveryTick,
            DiscoveryFingerprint = heartbeat.DiscoveryFingerprint,
            PublishedUtc = now.AddMilliseconds(100)
        };
        var heartbeatWire = heartbeat.Format();
        Check(heartbeatWire.StartsWith("VWPF4\n", StringComparison.Ordinal) &&
              VoidwrightPreflightHeartbeat.TryParse(heartbeatWire, out var parsedHeartbeat) &&
              parsedHeartbeat.DiscoveryRunId == heartbeat.DiscoveryRunId &&
              parsedHeartbeat.DiscoveryTick == heartbeat.DiscoveryTick &&
              parsedHeartbeat.DiscoveryFingerprint == heartbeat.DiscoveryFingerprint,
            "heartbeat did not round-trip the exact discovery run, tick, and fingerprint");
        Check(heartbeat.IsFreshAndBound(now.AddMilliseconds(10), TimeSpan.FromSeconds(1), heartbeat.RunId,
                heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge,
                heartbeat.SessionId, heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId,
                heartbeat.AgentCoreId, heartbeat.DiscoveryRunId, heartbeat.DiscoveryTick, heartbeat.DiscoveryFingerprint) &&
              !heartbeat.IsFreshAndBound(now.AddMilliseconds(10), TimeSpan.FromSeconds(1), heartbeat.RunId,
                heartbeat.FixtureId, heartbeat.OperationId, heartbeat.ContextSha256, heartbeat.Challenge,
                heartbeat.SessionId, heartbeat.ControllerId, heartbeat.GridId, heartbeat.CameraId,
                heartbeat.AgentCoreId, heartbeat.DiscoveryRunId, heartbeat.DiscoveryTick + 1, heartbeat.DiscoveryFingerprint),
            "heartbeat freshness accepted a different discovery tick");
        var calibrationHeartbeat = VoidwrightPreflightHeartbeat.TryParse(heartbeatWire, out var parsedCalibrationHeartbeat)
            ? parsedCalibrationHeartbeat : null;
        calibrationHeartbeat.SensorValid = false;
        calibrationHeartbeat.ValidRayCount = 0;
        Check(calibrationHeartbeat.IsFreshAndBoundForStationaryCalibration(now.AddMilliseconds(10),
                  TimeSpan.FromSeconds(1), calibrationHeartbeat.RunId, calibrationHeartbeat.FixtureId,
                  calibrationHeartbeat.OperationId, calibrationHeartbeat.ContextSha256,
                  calibrationHeartbeat.Challenge, calibrationHeartbeat.SessionId,
                  calibrationHeartbeat.ControllerId, calibrationHeartbeat.GridId,
                  calibrationHeartbeat.CameraId, calibrationHeartbeat.AgentCoreId,
                  calibrationHeartbeat.DiscoveryRunId, calibrationHeartbeat.DiscoveryTick,
                  calibrationHeartbeat.DiscoveryFingerprint) &&
              !calibrationHeartbeat.IsFreshAndBoundForStationaryCalibration(now.AddSeconds(2),
                  TimeSpan.FromSeconds(1), calibrationHeartbeat.RunId, calibrationHeartbeat.FixtureId,
                  calibrationHeartbeat.OperationId, calibrationHeartbeat.ContextSha256,
                  calibrationHeartbeat.Challenge, calibrationHeartbeat.SessionId,
                  calibrationHeartbeat.ControllerId, calibrationHeartbeat.GridId,
                  calibrationHeartbeat.CameraId, calibrationHeartbeat.AgentCoreId,
                  calibrationHeartbeat.DiscoveryRunId, calibrationHeartbeat.DiscoveryTick,
                  calibrationHeartbeat.DiscoveryFingerprint),
            "stationary calibration heartbeat should require fresh exact identity while not requiring sensor rays");
        var serialized = approval.Format();
        VoidwrightPreflightApproval parsed;
        Check(VoidwrightPreflightApproval.TryAccept(serialized, now.AddMilliseconds(200),
            TimeSpan.FromSeconds(1), heartbeat, out parsed), "fresh host acknowledgement rejected exact mod heartbeat");
        Check(!VoidwrightPreflightApproval.TryAccept(serialized, now.AddSeconds(2),
            TimeSpan.FromSeconds(1), heartbeat, out parsed), "stale host acknowledgement remained valid");
        Check(!VoidwrightPreflightApproval.TryAccept(serialized.Replace("|100|99|", "|101|99|"),
            now.AddMilliseconds(200), TimeSpan.FromSeconds(1), heartbeat, out parsed),
            "approval for a different mod heartbeat tick was accepted");
        approval.AgentCoreId++;
        Check(!VoidwrightPreflightApproval.TryAccept(approval.Format(),
            now.AddMilliseconds(200), TimeSpan.FromSeconds(1), heartbeat, out parsed),
            "approval for a different Agent Core was accepted");
        approval.AgentCoreId--;
        approval.DiscoveryFingerprint = new string('f', 64);
        Check(!VoidwrightPreflightApproval.TryAccept(approval.Format(), now.AddMilliseconds(200),
            TimeSpan.FromSeconds(1), heartbeat, out parsed),
            "approval for a different Agent Core discovery fingerprint was accepted");
        approval.DiscoveryFingerprint = heartbeat.DiscoveryFingerprint;
        var priorHeartbeatApproval = new VoidwrightPreflightApproval
        {
            RunId = heartbeat.RunId, FixtureId = heartbeat.FixtureId, OperationId = heartbeat.OperationId,
            ContextSha256 = heartbeat.ContextSha256, Challenge = heartbeat.Challenge,
            SessionId = heartbeat.SessionId, ControllerId = heartbeat.ControllerId, GridId = heartbeat.GridId,
            CameraId = heartbeat.CameraId, SimulationTick = 90, SensorScanTick = 89,
            AgentCoreId = heartbeat.AgentCoreId,
            DiscoveryRunId = heartbeat.DiscoveryRunId, DiscoveryTick = heartbeat.DiscoveryTick,
            DiscoveryFingerprint = heartbeat.DiscoveryFingerprint,
            PublishedUtc = now.AddMilliseconds(100)
        }.Format();
        heartbeat.SimulationTick = 100;
        heartbeat.SensorScanTick = 99;
        heartbeat.PublishedUtc = now.AddMilliseconds(200);
        Check(!VoidwrightPreflightApproval.TryAccept(priorHeartbeatApproval, now.AddMilliseconds(300),
            TimeSpan.FromSeconds(1), heartbeat, out parsed),
            "approval for a prior heartbeat authorized the current heartbeat");
        Check(VoidwrightPreflightApproval.IsPendingForNewerHeartbeat(priorHeartbeatApproval,
            now.AddMilliseconds(300), TimeSpan.FromSeconds(1), heartbeat, 10),
            "fresh same-run approval for the immediately prior heartbeat was not classified as pending");
        Check(!VoidwrightPreflightApproval.IsPendingForNewerHeartbeat(
            priorHeartbeatApproval.Replace(heartbeat.RunId, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"),
            now.AddMilliseconds(300), TimeSpan.FromSeconds(1), heartbeat, 10),
            "prior approval from another run was classified as pending");
        Check(!VoidwrightPreflightApproval.IsPendingForNewerHeartbeat(priorHeartbeatApproval,
            now.AddMilliseconds(300), TimeSpan.FromSeconds(1), heartbeat, 9),
            "approval older than the bounded heartbeat lag was classified as pending");
        heartbeat.ActuatorReady = false;
        Check(!VoidwrightPreflightApproval.TryAccept(serialized, now.AddMilliseconds(200),
            TimeSpan.FromSeconds(1), heartbeat, out parsed), "approval passed without actuator readiness");
    }

    private static void SensorPreflightBindsCurrentGridAndCamera()
    {
        var now = DateTime.UtcNow;
        bool Fresh(long tick = 100, long scanTick = 99, DateTime? scanUtc = null,
            int validRays = 19, long controllerGrid = 456, long cameraGrid = 456,
            long scanGrid = 456, long currentCamera = 67890, long pinnedCamera = 67890,
            long scanCamera = 67890, TimeSpan? maximumAge = null, long maximumTickAge = 20) =>
            SensorPreflightFreshness.IsFresh(now, tick, scanTick, scanUtc ?? now,
                validRays, 19, controllerGrid, cameraGrid, scanGrid,
                currentCamera, pinnedCamera, scanCamera,
                maximumAge ?? TimeSpan.FromSeconds(1), maximumTickAge);

        Check(Fresh(), "fresh scan from the current pinned same-grid camera was rejected");
        Check(!Fresh(controllerGrid: 456, cameraGrid: 456, scanGrid: 789),
            "scan from a previously attached grid authorized movement");
        Check(!Fresh(controllerGrid: 456, cameraGrid: 789, scanGrid: 456),
            "camera on another current grid authorized movement");
        Check(!Fresh(scanCamera: 67891), "scan from a different camera authorized movement");
        Check(!Fresh(currentCamera: 67891), "replacement camera bypassed the run-pinned camera identity");
        Check(!Fresh(validRays: 18), "partial scan authorized movement");
        Check(!Fresh(scanTick: 79), "scan older than the configured simulation-tick window authorized movement");
        Check(!Fresh(scanTick: 101), "future scan tick authorized movement");
        Check(!Fresh(scanUtc: now.AddMilliseconds(-1001)), "wall-clock stale scan authorized movement");
        Check(!Fresh(scanUtc: now.AddMilliseconds(1)), "future-dated sensor evidence authorized movement");
        Check(!Fresh(controllerGrid: 0), "unknown controller grid authorized movement");
    }

    private static void ActuatorFailureDoesNotDispatch()
    {
        var now = DateTime.UtcNow;
        foreach (var failedName in new[] { "actuator_availability", "movement_interface_readiness" })
        {
            var checks = new List<PreflightCheck>();
            foreach (var name in new[] { "fixture_source_integrity", "runtime_connectivity", "vehicle_identity",
                         "voidwright_module_and_session_marker", "controller_readiness", "actuator_availability",
                         "sensor_validity_freshness", "position_validity_freshness", "safety_configuration",
                         "movement_interface_readiness" })
                checks.Add(new PreflightCheck(name, name == failedName ? PreflightStatus.Fail : PreflightStatus.Pass,
                    "fixture", "fixture", "test", now));
            var preflight = new MovementPreflight(PreflightRunId, PreflightOperationId, PreflightFixture,
                PreflightState, now, checks);
            var calls = 0;
            Check(!CanDispatch(preflight, now, movement: () => calls++), failedName + " failure authorized dispatch");
            Check(calls == 0, failedName + " failure invoked the actuator callback");
        }
    }

    private static string FileSha(string path)
    {
        using (var sha = SHA256.Create())
            return BitConverter.ToString(sha.ComputeHash(File.ReadAllBytes(path))).Replace("-", string.Empty).ToLowerInvariant();
    }

    private static string TreeSha(string root)
    {
        var fullRoot = Path.GetFullPath(root).TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar) + Path.DirectorySeparatorChar;
        using (var sha = SHA256.Create())
        {
            var separator = new byte[] { 0 };
            var buffer = new byte[65536];
            foreach (var file in Directory.GetFiles(root, "*", SearchOption.AllDirectories).OrderBy(path => path, StringComparer.Ordinal))
            {
                var relative = file.Substring(fullRoot.Length).Replace(Path.DirectorySeparatorChar, '/').Replace(Path.AltDirectorySeparatorChar, '/');
                var name = Encoding.UTF8.GetBytes(relative);
                sha.TransformBlock(name, 0, name.Length, name, 0);
                sha.TransformBlock(separator, 0, 1, separator, 0);
                using (var stream = File.OpenRead(file))
                {
                    int count;
                    while ((count = stream.Read(buffer, 0, buffer.Length)) > 0)
                        sha.TransformBlock(buffer, 0, count, buffer, 0);
                }
                sha.TransformBlock(separator, 0, 1, separator, 0);
            }
            sha.TransformFinalBlock(new byte[0], 0, 0);
            return BitConverter.ToString(sha.Hash).Replace("-", string.Empty).ToLowerInvariant();
        }
    }

    private static void DepthStartupSettlingUsesFreshPositionTelemetry()
    {
        Check(DepthStartupSettlePolicy.IsStable(0.053, true, 0.002),
            "fresh near-stationary displacement was rejected due to small reported-speed disagreement");
        Check(!DepthStartupSettlePolicy.IsStable(0.081, true, 0.002),
            "fresh displacement accepted reported speed above its safety bound");
        Check(!DepthStartupSettlePolicy.IsStable(0.053, true, 0.051),
            "fresh displacement accepted motion above the settlement threshold");
        Check(!DepthStartupSettlePolicy.IsStable(0.053, false, 0.002),
            "stale position telemetry was used instead of reported speed");
        Check(DepthStartupSettlePolicy.IsStable(0.049, false, double.NaN),
            "reported-speed fallback rejected a safe stationary reading");
    }

    private static void LandStartupSettlingIsBoundedAndConservative()
    {
        Check(NavigationStartupSettlePolicy.StableSamplesRequired == 12 &&
              NavigationStartupSettlePolicy.MaximumWaitTicks == 300,
            "LAND startup settling must retain twelve samples and a bounded live-evidence window");
        Check(NavigationStartupSettlePolicy.SampleIntervalTicks == 10 &&
              NavigationStartupSettlePolicy.MinimumWaitTicks == 180 &&
              NavigationStartupSettlePolicy.WaitLimitTicks(300) == 180 &&
              NavigationStartupSettlePolicy.WaitLimitTicks(600) == 200 &&
              NavigationStartupSettlePolicy.WaitLimitTicks(1200) == 300 &&
              NavigationStartupSettlePolicy.WaitLimitTicks(0) == 0,
            "short movement deadlines must allow enough actuator-free startup samples within the existing hard cap");
        Check(NavigationStartupSettlePolicy.IsStable(0.05, false, double.NaN) &&
              !NavigationStartupSettlePolicy.IsStable(0.0501, false, 0) &&
              !NavigationStartupSettlePolicy.IsStable(0.351, false, double.NaN) &&
              NavigationStartupSettlePolicy.IsStable(0.054, true, 0.004) &&
              !NavigationStartupSettlePolicy.IsStable(0.054, true, 0.051) &&
              !NavigationStartupSettlePolicy.IsStable(0.081, true, 0.001) &&
              !NavigationStartupSettlePolicy.IsStable(double.NaN, false, 0),
            "startup settling must prefer fresh displacement while bounding reported and measured speed");
        Check(NavigationStartupSettlePolicy.HasTimedOut(300, 0, 300) &&
              !NavigationStartupSettlePolicy.HasTimedOut(299, 0, 300) &&
              !NavigationStartupSettlePolicy.HasTimedOut(301, 302, 300),
            "startup settling must time out only at the exact bounded tick deadline");
        var gate = new NavigationStartupSettleGate();
        Check(gate.Observe(0, 0.351, false, double.NaN, 120) == NavigationStartupSettleDecision.Waiting &&
              gate.StableSamples == 0,
            "the observed 0.351 m/s startup sample must wait without counting as settled");
        Check(gate.Observe(10, 0.054, true, 0.004, 120) == NavigationStartupSettleDecision.Waiting &&
              gate.Observe(10, 0.054, true, 0.004, 120) == NavigationStartupSettleDecision.Waiting &&
              gate.StableSamples == 1,
            "fresh near-zero displacement may settle a small velocity discrepancy but duplicate ticks do not count");
        for (var tick = 20; tick < 120; tick += 10)
            gate.Observe(tick, 0.054, true, 0.004, 120);
        Check(gate.Observe(120, 0.054, true, 0.004, 120) == NavigationStartupSettleDecision.Settled &&
              gate.StableSamples == NavigationStartupSettlePolicy.StableSamplesRequired,
            "twelve fresh low-displacement samples must settle within the bounded startup deadline");
        var timeout = new NavigationStartupSettleGate();
        Check(timeout.Observe(0, 0.351, false, double.NaN, 30) == NavigationStartupSettleDecision.Waiting &&
              timeout.Observe(30, 0.351, true, 0.2, 30) == NavigationStartupSettleDecision.TimedOut,
            "persistent startup motion must fail closed at the bounded deadline");

        var recovering = new NavigationStartupSettleGate();
        Check(recovering.Observe(0, 0.093, true, 0.004, 300) == NavigationStartupSettleDecision.Waiting &&
              recovering.StableSamples == 0,
            "a reported startup spike above the unchanged ceiling must reset, not pass, the evidence streak");
        for (var tick = 10; tick < 120; tick += 10)
            Check(recovering.Observe(tick, 0.054, true, 0.004, 300) == NavigationStartupSettleDecision.Waiting,
                "startup recovery must remain pending until twelve distinct stable samples exist");
        Check(recovering.Observe(120, 0.054, true, 0.004, 300) == NavigationStartupSettleDecision.Settled &&
              recovering.StableSamples == NavigationStartupSettlePolicy.StableSamplesRequired,
            "bounded actuator-free wait must allow fresh low-motion samples to recover after a transient spike");
    }

    private static void LandRoutesAroundObstacle()
    {
        var heights = new int[9, 7];
        var blocked = new bool[9, 7];
        for (var z = 1; z < 6; z++) blocked[4, z] = true;
        var vehicle = new VehicleProfile(MobilityClass.Land, 0, 0, 0, 1, 1, 0.25);
        var route = new RoutePlanner().FindRoute(
            new LandTraversalModel(heights, blocked, vehicle),
            new GridPoint(1, 0, 3), new GridPoint(7, 0, 3), 500);
        Check(route.Status == RouteStatus.Found, "route was not found");
        Check(route.Points.All(point => !blocked[point.X, point.Z]), "route crosses obstruction");
    }

    private static void LandRejectsStep()
    {
        var heights = new int[3, 1];
        heights[1, 0] = 2;
        var vehicle = new VehicleProfile(MobilityClass.Land, 0, 0, 0, 1, 1, 0);
        var route = new RoutePlanner().FindRoute(
            new LandTraversalModel(heights, new bool[3, 1], vehicle),
            new GridPoint(0, 0, 0), new GridPoint(2, 0, 0), 20);
        Check(route.Status == RouteStatus.NoPath, "vehicle climbed an excessive step");
    }

    private static void AirRoutesOverWall()
    {
        var blocked = new bool[7, 5, 3];
        for (var y = 0; y < 3; y++) for (var z = 0; z < 3; z++) blocked[3, y, z] = true;
        var vehicle = new VehicleProfile(MobilityClass.Air, 0, 0, 0, 0, 0, 0.1);
        var route = new RoutePlanner().FindRoute(
            new AirTraversalModel(blocked, vehicle),
            new GridPoint(1, 1, 1), new GridPoint(5, 1, 1), 1000);
        Check(route.Status == RouteStatus.Found, "3D route was not found");
        Check(route.Points.Any(point => point.Y >= 3), "route did not use vertical clearance");
    }

    private static void AirRespectsClearance()
    {
        var blocked = new bool[7, 5, 5];
        for (var y = 0; y < 5; y++)
        {
            blocked[3, y, 0] = true;
            blocked[3, y, 2] = true;
            blocked[3, y, 3] = true;
            blocked[3, y, 4] = true;
        }
        var vehicle = new VehicleProfile(MobilityClass.Air, 0, 0, 1, 0, 0, 0);
        var route = new RoutePlanner().FindRoute(
            new AirTraversalModel(blocked, vehicle),
            new GridPoint(1, 2, 2), new GridPoint(5, 2, 2), 1000);
        Check(route.Status == RouteStatus.NoPath, "oversized vehicle used a one-cell gap");
    }

    private static void BudgetIsBounded()
    {
        var model = new AirTraversalModel(new bool[20, 20, 20],
            new VehicleProfile(MobilityClass.Air, 0, 0, 0, 0, 0, 0));
        var route = new RoutePlanner().FindRoute(model,
            new GridPoint(0, 0, 0), new GridPoint(19, 19, 19), 1);
        Check(route.Status == RouteStatus.SearchBudgetExceeded, "budget was not enforced");
        Check(route.ExpandedNodes == 1, "expanded node count is inaccurate");
    }

    private static void PlannerPreservesApproachHeading()
    {
        var route = new RoutePlanner().FindRoute(
            new HeadingTrapModel(),
            new GridPoint(0, 0, 0), new GridPoint(2, 0, 0), 20);
        Check(route.Status == RouteStatus.Found, "heading-aware route was not found");
        Check(Math.Abs(route.Cost - 3) < 0.000001, "planner discarded the better arrival heading");
        Check(route.Points.Count == 4 && route.Points[1] == new GridPoint(0, 0, 1),
            "planner selected the cheap arrival with the expensive exit");
    }

    private static void InvalidInputFailsClosed()
    {
        var planner = new RoutePlanner();
        var point = new GridPoint(0, 0, 0);
        Check(planner.FindRoute(null!, point, point, 10).Status == RouteStatus.InvalidEndpoint,
            "null model did not fail closed");
        var model = new AirTraversalModel(new bool[1, 1, 1],
            new VehicleProfile(MobilityClass.Air, -1, -1, -1, -1, -1, -1));
        Check(planner.FindRoute(model, point, point, 0).Status == RouteStatus.SearchBudgetExceeded,
            "invalid budget did not fail closed");
    }

    private static void MobilityClassificationIsConservative()
    {
        Check(MobilityClassifier.Classify(0, 0) == MobilityClassification.Unknown, "empty grid was classified");
        Check(MobilityClassifier.Classify(1, 0) == MobilityClassification.Unknown, "single wheel was called LAND");
        Check(MobilityClassifier.Classify(4, 0) == MobilityClassification.Land, "rover was not LAND");
        Check(MobilityClassifier.Classify(0, 6) == MobilityClassification.Air, "thruster craft was not AIR");
        Check(MobilityClassifier.Classify(4, 6) == MobilityClassification.Hybrid, "hybrid evidence was flattened");
    }

    private static void LandGuidancePointsTowardTarget()
    {
        var command = new RouteFollower().FollowLocalTarget(
            MobilityClass.Land, 2, 0, 10, 0, 20, 1);
        Check(command.Status == GuidanceStatus.Tracking, "land target was not tracked");
        Check(command.Forward > 0, "land guidance did not request forward motion");
        Check(command.Yaw > 0, "right-hand target did not request a right turn");
        Check(command.Right == 0 && command.Up == 0, "land guidance leaked lateral thrust");
    }

    private static void LandGuidanceTurnsBeforeAccelerating()
    {
        var command = new RouteFollower().FollowLocalTarget(
            MobilityClass.Land, 10, 0, 0, 0, 20, 1);
        Check(command.Yaw == 1, "side target did not request maximum bounded steering");
        Check(command.Forward == 0, "land guidance accelerated while perpendicular to target");
    }

    private static void AirGuidanceIsThreeDimensional()
    {
        var command = new RouteFollower().FollowLocalTarget(
            MobilityClass.Air, 4, 3, 12, 0, 20, 1);
        Check(command.Status == GuidanceStatus.Tracking, "air target was not tracked");
        Check(command.Forward > 0 && command.Right > 0 && command.Up > 0,
            "air guidance lost an axis");
        Check(Math.Abs(command.Forward) <= 1 && Math.Abs(command.Right) <= 1 &&
              Math.Abs(command.Up) <= 1 && Math.Abs(command.Yaw) <= 1,
            "air guidance escaped normalized bounds");
    }

    private static void LandArrivalIgnoresVerticalOffset()
    {
        var command = new RouteFollower().FollowLocalTarget(
            MobilityClass.Land, 0.2, 8, 0.2, 3, 20, 1);
        Check(command.Status == GuidanceStatus.Arrived, "arrival was not recognized");
        Check(command.Forward == 0 && command.Yaw == 0, "arrival command was not neutral");
    }

    private static void LandApproachIgnoresVerticalOffset()
    {
        var follower = new RouteFollower();
        var elevated = follower.FollowLocalTarget(
            MobilityClass.Land, 3, 8, 7, 0, 20, 1);
        var level = follower.FollowLocalTarget(
            MobilityClass.Land, 3, 0, 7, 0, 20, 1);
        Check(elevated.Status == GuidanceStatus.Tracking && level.Status == GuidanceStatus.Tracking,
            "ground target was not tracked");
        Check(Math.Abs(elevated.Forward - level.Forward) < 0.000001 &&
              Math.Abs(elevated.Yaw - level.Yaw) < 0.000001,
            "unreachable vertical offset changed land guidance");
    }

    private static void AirArrivalRemainsThreeDimensional()
    {
        var command = new RouteFollower().FollowLocalTarget(
            MobilityClass.Air, 0.2, 8, 0.2, 3, 20, 1);
        Check(command.Status == GuidanceStatus.Tracking,
            "aircraft incorrectly ignored vertical distance at arrival");
        Check(command.Up > 0, "aircraft lost vertical guidance");
    }

    private static void GuidanceRejectsNonFiniteInput()
    {
        var command = new RouteFollower().FollowLocalTarget(
            MobilityClass.Air, double.NaN, 0, 10, 0, 20, 1);
        Check(command.Status == GuidanceStatus.Invalid, "non-finite target was accepted");
        Check(command.Forward == 0 && command.Right == 0 && command.Up == 0 && command.Yaw == 0,
            "invalid guidance was not neutral");
    }

    private static void GuidanceFuzzIsBoundedAndDeterministic()
    {
        var random = new Random(8826);
        var follower = new RouteFollower();
        for (var index = 0; index < 10000; index++)
        {
            var mobility = index % 2 == 0 ? MobilityClass.Land : MobilityClass.Air;
            var right = (random.NextDouble() * 2000) - 1000;
            var up = (random.NextDouble() * 2000) - 1000;
            var forward = (random.NextDouble() * 2000) - 1000;
            var speed = (random.NextDouble() * 200) - 50;
            var first = follower.FollowLocalTarget(mobility, right, up, forward, speed, 100, 0.5);
            var second = follower.FollowLocalTarget(mobility, right, up, forward, speed, 100, 0.5);
            Check(first.Status == second.Status && first.Forward == second.Forward &&
                  first.Right == second.Right && first.Up == second.Up && first.Yaw == second.Yaw,
                "guidance changed for identical input");
            Check(Math.Abs(first.Forward) <= 1 && Math.Abs(first.Right) <= 1 &&
                  Math.Abs(first.Up) <= 1 && Math.Abs(first.Yaw) <= 1,
                "fuzz guidance escaped normalized bounds");
        }
    }

    private static void DepthSteeringPreservesClearTarget()
    {
        var angles = DepthFanAngles();
        var distances = new double[angles.Length];
        for (var index = 0; index < distances.Length; index++) distances[index] = 8;
        var targetHeading = 0.13;
        var decision = DepthAvoidancePolicy.SelectHeading(targetHeading, angles, distances,
            8, 3.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.Clear, "open corridor was not classified clear");
        Check(Math.Abs(decision.HeadingRadians - targetHeading) < 0.000001,
            "clear corridor changed target heading");
    }

    private static void DepthRayFilteringUsesExactMechanicalAssembly()
    {
        var assemblyGridIds = new HashSet<long>
        {
            73396920176713659L,
            86279095475440907L,
            120341680601426260L,
            87749304427643886L,
            99652660869926896L
        };
        foreach (var gridId in assemblyGridIds)
            Check(VehicleAssemblyIdentityPolicy.IsVehicleAssemblyGrid(gridId, assemblyGridIds),
                "ray hit on a registered root or suspension subgrid was not recognized as self");
        Check(!VehicleAssemblyIdentityPolicy.IsVehicleAssemblyGrid(99675655745061276L, assemblyGridIds),
            "unrelated platform grid was incorrectly filtered from obstacle sensing");
        Check(!VehicleAssemblyIdentityPolicy.IsVehicleAssemblyGrid(0, assemblyGridIds) &&
              !VehicleAssemblyIdentityPolicy.IsVehicleAssemblyGrid(73396920176713659L, null),
            "invalid or unavailable assembly identity was accepted as a self hit");
    }

    private static void BrakePreparationRequiresSafeExactState()
    {
        double poseSpeed;
        double poseDrift;
        Check(ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0, 0, 0, 0.0015, 0, 0, 0, 0, 0, 100, 130, 0.064, 0.005,
                out poseSpeed, out poseDrift) && Math.Abs(poseSpeed - 0.003) < 1e-9,
            "bounded raw physics jitter should pass only when fresh center-of-mass pose remains stationary");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0, 0, 0, 0.02, 0, 0, 0, 0, 0, 100, 130, 0.04, 0,
                out poseSpeed, out poseDrift),
            "position-derived translation beyond the stationary limit must fail");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0, 0, 0, 0.001, 0, 0, 0, 0, 0, 100, 130, 0.081, 0,
                out poseSpeed, out poseDrift),
            "raw velocity above the observed-noise ceiling must fail despite a stable pose");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0, 0, 0, 0.001, 0, 0, 0, 0, 0, 100, 221, 0.04, 0,
                out poseSpeed, out poseDrift),
            "a stale or skipped pose interval must reset stationary evidence");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0, 0, 0, 0, 0, 0, 0, 0, 0, 100, 130, double.NaN, 0,
                out poseSpeed, out poseDrift),
            "missing velocity evidence must remain unknown and fail closed");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0, 0, 0, 0.001, 0, 0, 0, 0, 0, 100, 130, 0.04, 0.021,
                out poseSpeed, out poseDrift),
            "angular motion above the existing stationary bound must fail");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryPoseSample(
                0.020, 0, 0, 0.021, 0, 0, 0, 0, 0, 100, 130, 0.04, 0,
                out poseSpeed, out poseDrift) && poseDrift > ModOwnedBrakePreparationPolicy.MaximumPositionDriftMeters,
            "position drift beyond the cumulative bound must fail");
        double poseAngularSpeed, orientationDrift;
        var origin = new[] { 0.0, 0.0, 0.0 };
        var slightlyMoved = new[] { 0.001, 0.0, 0.0 };
        var right = new[] { 1.0, 0.0, 0.0 };
        var up = new[] { 0.0, 1.0, 0.0 };
        var forward = new[] { 0.0, 0.0, 1.0 };
        Check(ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, slightlyMoved, origin, right, up, forward, right, up, forward,
                right, up, forward, 100, 130, 0.134,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0.04,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "stationary wheel subgrid transforms may qualify bounded raw physics jitter");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, new[] { 0.02, 0.0, 0.0 }, origin, right, up, forward, right, up, forward,
                right, up, forward, 100, 130, 0.04,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "wheel subgrid translation beyond the pose speed bound must fail");
        var rotatedRight = new[] { Math.Cos(0.03), Math.Sin(0.03), 0.0 };
        var rotatedUp = new[] { -Math.Sin(0.03), Math.Cos(0.03), 0.0 };
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, origin, origin, right, up, forward, rotatedRight, rotatedUp, forward,
                right, up, forward, 100, 130, 0.04,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0.01,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "wheel subgrid angular movement must fail even when translation is stationary");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, slightlyMoved, origin, right, up, forward, right, up, forward,
                right, up, forward, 100, 130, 0.04,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0.081,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "wheel subgrid raw angular speed beyond its jitter ceiling must fail");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, slightlyMoved, origin, right, up, forward, right, up, forward,
                right, up, forward, 100, 221, 0.04,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "stale wheel subgrid transform samples must fail closed");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, slightlyMoved, origin, right, up, forward, null, up, forward,
                right, up, forward, 100, 130, 0.04,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "missing wheel subgrid transform axes must remain unknown");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                new[] { 0.020, 0.0, 0.0 }, new[] { 0.021, 0.0, 0.0 }, origin,
                right, up, forward, right, up, forward,
                right, up, forward, 100, 130, 0.04,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift) &&
              poseDrift > ModOwnedBrakePreparationPolicy.MaximumPositionDriftMeters,
            "wheel grid pose drift is measured against a persistent stationary baseline");
        Check(!ModOwnedBrakePreparationPolicy.IsStationaryTransformSample(
                origin, slightlyMoved, origin, right, up, forward, right, up, forward,
                right, up, forward, 100, 130, 0.151,
                ModOwnedBrakePreparationPolicy.MaximumWheelGridReportedSpeedWithPoseMetersPerSecond, 0,
                out poseSpeed, out poseDrift, out poseAngularSpeed, out orientationDrift),
            "wheel subgrid raw speed beyond the measured-noise ceiling must fail");
        Check(LocalVehicleTestBrakePreparationPolicy.RequiresBrakeReapplication(true, true, 0.03, 0),
            "brake-only preparation should reassert brakes when the vehicle is still translating");
        Check(LocalVehicleTestBrakePreparationPolicy.RequiresBrakeReapplication(true, true, 0, 0.03),
            "brake-only preparation should reassert brakes when the vehicle is still rotating");
        Check(LocalVehicleTestBrakePreparationPolicy.RequiresBrakeReapplication(true, false, 0, 0),
            "brake-only preparation should apply missing brakes even while stationary");
        Check(!LocalVehicleTestBrakePreparationPolicy.RequiresBrakeReapplication(true, true, 0.02, 0.02),
            "brake-only preparation should not repeatedly write after a verified stationary brake state");
        Check(!LocalVehicleTestBrakePreparationPolicy.RequiresBrakeReapplication(false, false, 1, 1),
            "non-brake-only runs must not gain brake preparation authority");
        Check(LocalVehicleTestBrakePreparationPolicy.RequiresBrakeReapplication(true, true, double.NaN, 0),
            "unknown speed must not be accepted as settled in brake-only preparation");
        Check(LocalVehicleTestBindingPolicy.ShouldUpdateDiscoveryBootstrap(true, "discovery-only"),
            "read-only discovery runs process the host-ready bootstrap");
        Check(!LocalVehicleTestBindingPolicy.ShouldUpdateDiscoveryBootstrap(true, "preflight-only"),
            "read-only baseline does not rerun discovery after operation activation");
        Check(!LocalVehicleTestBindingPolicy.ShouldUpdateDiscoveryBootstrap(false, "discovery-only"),
            "discovery bootstrap routing requires the read-only baseline");
        Check(LocalVehicleTestBrakePreparationPolicy.CanApply(true, true, true, true, true, true, true, true, true),
            "exact W brake-only preparation should pass with all required evidence");
        for (var missing = 0; missing < 9; missing++)
        {
            var evidence = new[] { true, true, true, true, true, true, true, true, true };
            evidence[missing] = false;
            Check(!LocalVehicleTestBrakePreparationPolicy.CanApply(evidence[0], evidence[1], evidence[2],
                    evidence[3], evidence[4], evidence[5], evidence[6], evidence[7], evidence[8]),
                "brake preparation accepted missing predicate index " + missing);
        }
        Check(ModOwnedBrakePreparationPolicy.CanRelease("land-nav-smooth-20261024-w",
                "land-nav-smooth-20261024-w", "drive-to-coordinate-depth", true, true, true, true,
                true, 0.064, 0.01, ModOwnedBrakePreparationPolicy.RequiredConcurrentStationarySamples,
                true, true, true, true, true, true, true),
            "exact W brake release may tolerate observed raw velocity jitter only with separately verified stationary pose");
        Check(ModOwnedBrakePreparationPolicy.RequiredStationarySamples == 12 &&
              ModOwnedBrakePreparationPolicy.RequiredConcurrentStationarySamples == 6,
            "wheel-grid pose proof or final full-assembly dwell changed unexpectedly");
        Check(ModOwnedBrakePreparationPolicy.CanRelease("land-nav-smooth-20261024-w",
                "land-nav-smooth-20261024-w", "drive-to-coordinate-depth", true, true, true, true,
                true, 0.064, 0.05, ModOwnedBrakePreparationPolicy.RequiredConcurrentStationarySamples,
                true, true, true, true, true, true, true),
            "bounded raw chassis angular jitter may pass only behind the independent transform-derived angular gate");
        for (var missing = 0; missing < 18; missing++)
        {
            var gates = new object[] { "land-nav-smooth-20261024-w", "land-nav-smooth-20261024-w",
                "drive-to-coordinate-depth", true, true, true, true, true, 0.064, 0.01,
                ModOwnedBrakePreparationPolicy.RequiredConcurrentStationarySamples, true, true, true, true, true, true, true };
            if (missing == 0 || missing == 1 || missing == 2) gates[missing] = "wrong";
            else if (missing == 8 || missing == 9) gates[missing] = 1.0;
            else if (missing == 10) gates[missing] = ModOwnedBrakePreparationPolicy.RequiredConcurrentStationarySamples - 1;
            else gates[missing] = false;
            Check(!ModOwnedBrakePreparationPolicy.CanRelease((string)gates[0], (string)gates[1],
                    (string)gates[2], (bool)gates[3], (bool)gates[4], (bool)gates[5], (bool)gates[6],
                    (bool)gates[7], (double)gates[8], (double)gates[9], (int)gates[10],
                    (bool)gates[11], (bool)gates[12], (bool)gates[13], (bool)gates[14],
                    (bool)gates[15], (bool)gates[16], (bool)gates[17]),
                "W brake release accepted missing predicate index " + missing);
        }
        Check(ModOwnedBrakePreparationPolicy.MustReapply(true, true, true, true, true, true,
                0.081, 0, true, true, true, true, true, false),
            "released W brakes must be reapplied when raw linear velocity exceeds the pose-qualified ceiling");
        Check(!ModOwnedBrakePreparationPolicy.MustReapply(true, true, true, true, true, true,
                0.03, 0.05, true, true, true, true, true, false),
            "pose-qualified stationary transforms may tolerate the measured bounded chassis angular jitter");
        Check(ModOwnedBrakePreparationPolicy.MustReapply(true, true, true, true, true, true,
                0, 0.081, true, true, true, true, true, false),
            "released W brakes must be reapplied when raw angular velocity exceeds the pose-qualified ceiling");
        Check(!ModOwnedBrakePreparationPolicy.MustReapply(false, false, false, false, false, false,
                double.NaN, double.NaN, false, false, false, false, false, true),
            "inactive brake-release preparation must not grant brake writes");
    }

    private static void LocalVehicleTestWBindingIsExact()
    {
        Check(LocalVehicleTestBindingPolicy.HasExactModAllowlistForInstance(
                LocalVehicleTestBindingPolicy.SmoothWInstance,
                LocalVehicleTestBindingPolicy.FixtureModIds),
            "W must accept only its exact host-pinned fixture mod allowlist");
        Check(!LocalVehicleTestBindingPolicy.HasExactModAllowlistForInstance(
                "land-nav-v4r1-blue-20261023-p", LocalVehicleTestBindingPolicy.FixtureModIds),
            "unsupported or protected instances must not inherit W's pinned mod allowlist");
        var extraMod = LocalVehicleTestBindingPolicy.FixtureModIds.Concat(new ulong[] { 90033955458326686UL }).ToArray();
        Check(!LocalVehicleTestBindingPolicy.HasExactModAllowlistForInstance(
                LocalVehicleTestBindingPolicy.SmoothWInstance, extraMod),
            "W's mod audit must reject an extra world mod");
        var run = "0123456789abcdef0123456789abcdef";
        Check(LocalVehicleTestBindingPolicy.IsExactRun(LocalVehicleTestBindingPolicy.SmoothWInstance,
                run, run, LocalVehicleTestBindingPolicy.SmoothWGridId,
                LocalVehicleTestBindingPolicy.SmoothWControllerId, LocalVehicleTestBindingPolicy.SmoothWCameraId),
            "the reviewed W run and exact controller/camera identity should be accepted");
        Check(LocalVehicleTestBindingPolicy.HasExactWheelMap(LocalVehicleTestBindingPolicy.SmoothWInstance,
                LocalVehicleTestBindingPolicy.SmoothWSuspensionIds,
                LocalVehicleTestBindingPolicy.SmoothWWheelGridIds),
            "the reviewed W suspension to mechanical-wheel-grid map should be accepted");
        Check(!LocalVehicleTestBindingPolicy.IsExactRun(LocalVehicleTestBindingPolicy.SmoothWInstance,
                run, run, LocalVehicleTestBindingPolicy.GridId,
                LocalVehicleTestBindingPolicy.ControllerId, LocalVehicleTestBindingPolicy.CameraId),
            "the unrelated Blue fixture identity must not be accepted for W");
        var wrongWheelGrid = (long[])LocalVehicleTestBindingPolicy.SmoothWWheelGridIds.Clone();
        wrongWheelGrid[0]++;
        Check(!LocalVehicleTestBindingPolicy.HasExactWheelMap(LocalVehicleTestBindingPolicy.SmoothWInstance,
                LocalVehicleTestBindingPolicy.SmoothWSuspensionIds, wrongWheelGrid),
            "W wheel subgrid drift must be rejected");
    }

    private static void SmoothWStageTwoNavigationEntersHostReview()
    {
        Check(LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                LocalVehicleTestBindingPolicy.SmoothWInstance, true,
                "drive-to-coordinate-depth", "voidwright-mod"),
            "exact W activation with mod motion ownership must reach the host preflight and brake-preparation path");
        Check(!LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                LocalVehicleTestBindingPolicy.SmoothWInstance, false,
                "drive-to-coordinate-depth", "voidwright-mod"),
            "missing host activation must remain in read-only discovery/baseline mode");
        Check(!LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                "land-nav-v4r1-blue-20261023-p", true,
                "drive-to-coordinate-depth", "voidwright-mod"),
            "the W stage-two route must not apply to the protected older instance");
        Check(!LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                LocalVehicleTestBindingPolicy.SmoothWInstance, true,
                "drive-to-coordinate-depth", "voidwright-plugin"),
            "a different actuator owner must not enter the mod-owned navigation review path");
        Check(LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                LocalVehicleTestBindingPolicy.SmoothWInstance, true,
                "preflight-only", "voidwright-mod"),
            "exact W stage-two read-only preflight must enter host review to obtain a run-bound approval");
        Check(!LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                LocalVehicleTestBindingPolicy.SmoothWInstance, true,
                "preflight-only", "voidwright-plugin"),
            "read-only preflight must not route under an unexpected motion owner");
        Check(!LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(true,
                LocalVehicleTestBindingPolicy.SmoothWInstance, false,
                "preflight-only", "voidwright-mod"),
            "read-only preflight must not enter host review before exact stage-two activation");
        Check(!LocalVehicleTestBindingPolicy.ShouldRouteSmoothWNavigationToHostReview(false,
                LocalVehicleTestBindingPolicy.SmoothWInstance, true,
                "drive-to-coordinate-depth", "voidwright-mod"),
            "the route must require the registered local vehicle test lane");
    }

    private static void LocalVehicleTestObstacleStopIsFailClosed()
    {
        var clear = Enumerable.Repeat(4.0, 9).ToArray();
        var decision = LocalVehicleTestObstacleStopPolicy.Evaluate(clear, 4.0, 4.0, true);
        Check(decision.Status == LocalVehicleTestObstacleStatus.Clear &&
              LocalVehicleTestObstacleStopPolicy.MayContinue(decision),
            "complete clear fan did not permit the bounded test to continue");

        var wall = (double[])clear.Clone();
        wall[4] = 1.75;
        decision = LocalVehicleTestObstacleStopPolicy.Evaluate(wall, 4.0, 4.0, true);
        Check(decision.Status == LocalVehicleTestObstacleStatus.Obstacle &&
              !LocalVehicleTestObstacleStopPolicy.MayContinue(decision) &&
              Math.Abs(decision.NearestClearanceMeters - 1.75) < 0.000001,
            "near wall in the center fan did not require an automatic stop");

        var sideWall = (double[])clear.Clone();
        sideWall[0] = 0.8;
        decision = LocalVehicleTestObstacleStopPolicy.Evaluate(sideWall, 4.0, 4.0, true);
        Check(decision.Status == LocalVehicleTestObstacleStatus.Obstacle,
            "obstacle in the swept side lane did not require a stop");

        decision = LocalVehicleTestObstacleStopPolicy.Evaluate(clear, 4.0, 4.0, false);
        Check(decision.Status == LocalVehicleTestObstacleStatus.Unknown &&
              !LocalVehicleTestObstacleStopPolicy.MayContinue(decision),
            "incomplete ray fan was treated as clear");
        decision = LocalVehicleTestObstacleStopPolicy.Evaluate(new[] { 4.0, double.NaN, 4.0 }, 4.0, 4.0, true);
        Check(decision.Status == LocalVehicleTestObstacleStatus.InvalidScan &&
              !LocalVehicleTestObstacleStopPolicy.MayContinue(decision),
            "invalid ray result was treated as clear");
    }

    private static void DepthSteeringRetainsDetourThroughIntermittentClearScans()
    {
        var angles = DepthFanAngles();
        var blocked = Enumerable.Repeat(8.0, angles.Length).ToArray();
        blocked[8] = blocked[9] = blocked[10] = 1.5;
        var decision = DepthAvoidancePolicy.SelectHeading(0, angles, blocked, 8, 3.4, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid && Math.Abs(decision.HeadingRadians) > 0.08,
            "initial blocked scan did not start a side detour");

        var intermittentOpening = Enumerable.Repeat(8.0, angles.Length).ToArray();
        intermittentOpening[9] = intermittentOpening[10] = intermittentOpening[11] = 4.765;
        var retainedHeading = decision.HeadingRadians;
        decision = DepthAvoidancePolicy.SelectHeading(10 * Math.PI / 180.0, angles,
            intermittentOpening, 8, 3.4, retainedHeading, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid &&
              Math.Abs(decision.HeadingRadians - retainedHeading) < 0.000001 &&
              decision.ConsecutiveClearFrames == 1,
            "one marginal clear scan released the detour");

        decision = DepthAvoidancePolicy.SelectHeading(10 * Math.PI / 180.0, angles,
            blocked, 8, 3.4, decision.HeadingRadians, decision.ConsecutiveClearFrames);
        Check(decision.Status == DepthAvoidanceStatus.Avoid && decision.ConsecutiveClearFrames == 0,
            "a reblocked direct corridor did not reset clear-frame hysteresis");
        retainedHeading = decision.HeadingRadians;

        for (var frame = 1; frame < 3; frame++)
        {
            decision = DepthAvoidancePolicy.SelectHeading(10 * Math.PI / 180.0, angles,
                intermittentOpening, 8, 3.4, retainedHeading, decision.ConsecutiveClearFrames);
            Check(decision.Status == DepthAvoidanceStatus.Avoid,
                "detour was released before three consecutive clear scans");
            Check(Math.Abs(decision.HeadingRadians - retainedHeading) < 0.000001,
                "detour heading changed while its corridor remained safe");
        }

        decision = DepthAvoidancePolicy.SelectHeading(10 * Math.PI / 180.0, angles,
            intermittentOpening, 8, 3.4, retainedHeading, decision.ConsecutiveClearFrames);
        Check(decision.Status == DepthAvoidanceStatus.Clear &&
              Math.Abs(decision.HeadingRadians - 10 * Math.PI / 180.0) < 0.000001,
            "three consecutive clear scans did not release the detour");
    }

    private static void DepthSteeringAvoidsBlockedCenter()
    {
        var angles = DepthFanAngles();
        var distances = new double[angles.Length];
        for (var index = 0; index < distances.Length; index++) distances[index] = 8;
        distances[8] = distances[9] = distances[10] = 1.5;
        var decision = DepthAvoidancePolicy.SelectHeading(0, angles, distances, 8, 3.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid, "blocked center did not select a detour");
        Check(Math.Abs(decision.HeadingRadians) >= Math.PI / 180 * 10,
            "detour still points into the blocked center");
        var corridorIndex = Array.IndexOf(angles, decision.HeadingRadians);
        Check(corridorIndex > 0 && corridorIndex < angles.Length - 1 &&
              distances[corridorIndex - 1] >= 3.5 && distances[corridorIndex] >= 3.5 &&
              distances[corridorIndex + 1] >= 3.5,
            "selected detour lacked three-beam clearance");
    }

    private static void DepthGridBindingPinsExactGrid()
    {
        Check(DepthGridBindingPolicy.PinExpectedGrid(0, true, true, 73396920176713659, true) == 73396920176713659,
            "depth mode did not pin the resolved controller grid after confirming its camera is on that grid");
        Check(DepthGridBindingPolicy.PinExpectedGrid(73396920176713659, true, true, 999, true) == 73396920176713659,
            "depth mode rebound an already pinned operation to a different grid");
        Check(DepthGridBindingPolicy.PinExpectedGrid(0, true, true, 73396920176713659, false) == 0,
            "depth mode pinned a grid before confirming the camera shares it");
        Check(DepthGridBindingPolicy.PinExpectedGrid(0, true, false, 0, false) == 0,
            "depth mode pinned an unresolved controller");
        Check(DepthGridBindingPolicy.PinExpectedGrid(0, false, true, 73396920176713659, true) == 0,
            "ordinary navigation changed its existing grid binding semantics");
    }

    private static void CockpitControllerBindingIsExact()
    {
        const long grid = 105034224363529183;
        const long controller = 83468039688685570;
        const long camera = 73900203231573625;
        Check(VehicleControllerBindingPolicy.IsExact(true, controller, controller,
                grid, grid, true, camera, camera, grid),
            "the common ship-controller binding rejected the exact discovered cockpit, grid, or camera");
        Check(!VehicleControllerBindingPolicy.IsExact(false, controller, controller,
                grid, grid, true, camera, camera, grid),
            "an entity that did not resolve as a ship controller was accepted");
        Check(!VehicleControllerBindingPolicy.IsExact(true, controller, controller,
                grid, grid + 1, true, camera, camera, grid + 1),
            "a controller and camera on another grid were accepted");
        Check(!VehicleControllerBindingPolicy.IsExact(true, controller, controller + 1,
                grid, grid, true, camera, camera, grid),
            "a different controller ID was accepted");
    }

    private static void PreflightOnlyRoutingDoesNotDependOnOwnerEnvironment()
    {
        Check(ModOwnedCommandRoutingPolicy.ShouldHostReview("preflight-only", null),
            "preflight-only was not routed to the host review loop when owner metadata was absent");
        Check(ModOwnedCommandRoutingPolicy.ShouldHostReview("preflight-only", "voidwright-plugin"),
            "preflight-only was incorrectly rejected because of an unrelated motion-owner value");
        Check(ModOwnedCommandRoutingPolicy.ShouldHostReview("drive-to-coordinate-depth", "voidwright-mod"),
            "mod-owned depth movement was not routed to the host review loop");
        Check(!ModOwnedCommandRoutingPolicy.ShouldHostReview("drive-to-coordinate-depth", "voidwright-plugin"),
            "depth movement bypassed its explicit mod-owner requirement");
        Check(!ModOwnedCommandRoutingPolicy.ShouldHostReview("unknown-command", "voidwright-mod"),
            "unknown movement command was accepted by the host review route");
    }

    private static void StageTwoNavigationRestoresModMotionOwnership()
    {
        Check(ModOwnedCommandRoutingPolicy.StageTwoMotionOwner("drive-to-coordinate-depth") == "voidwright-mod" &&
              ModOwnedCommandRoutingPolicy.ShouldHostReview("drive-to-coordinate-depth", "voidwright-mod") &&
              ModOwnedCommandRoutingPolicy.StageTwoMotionOwner("direct-maneuver") == "voidwright-plugin" &&
              ModOwnedCommandRoutingPolicy.StageTwoMotionOwner("preflight-only") == "voidwright-mod" &&
              ModOwnedCommandRoutingPolicy.StageTwoMotionOwner("unknown") == null,
            "stage-two must restore the exact owner for recognized actions and leave unknown actions without an owner");
    }

    private static void LabActivationWaitCoversDiscoveryStage()
    {
        Check(LabActivationWaitPolicy.WaitLimitTicks(true) == 18000 &&
              LabActivationWaitPolicy.WaitLimitTicks(false) == 300,
            "the bootstrapped host activation wait must exceed the W-observed 12000-tick activation race while the ordinary unbootstrapped wait remains short");
        Check(LabActivationWaitPolicy.BootstrappedWaitLimitTicks < 30000,
            "the activation wait must remain bounded below the five-minute activation lifetime");
    }

    private static void StageTwoAcknowledgmentPrecedesTerminalSuccess()
    {
        Check(StageTwoAcknowledgementPolicy.IsRequired(true, false) &&
              !StageTwoAcknowledgementPolicy.IsRequired(true, true) &&
              !StageTwoAcknowledgementPolicy.IsRequired(false, false),
            "same-session discovery activation must be acknowledged once before progressing");
        Check(!StageTwoAcknowledgementPolicy.MayCompletePreflight(true, false) &&
              StageTwoAcknowledgementPolicy.MayCompletePreflight(true, true) &&
              StageTwoAcknowledgementPolicy.MayCompletePreflight(false, false),
            "preflight terminal success must not race ahead of a required mod acceptance receipt");
        Check(!StageTwoAcknowledgementPolicy.MayPersistRejectionSnapshot(0) &&
              StageTwoAcknowledgementPolicy.MayPersistRejectionSnapshot(1) &&
              StageTwoAcknowledgementPolicy.MayPersistRejectionSnapshot(262144) &&
              !StageTwoAcknowledgementPolicy.MayPersistRejectionSnapshot(262145),
            "stage-two rejection snapshots must be positive-size and capped at 256 KiB");
    }

    private static void MissingHostApprovalRemainsBoundedHandshakeWait()
    {
        Check(HostApprovalWaitPolicy.MaximumWaitTicks("drive-to-coordinate-depth") == 6000 &&
              HostApprovalWaitPolicy.MaximumWaitTicks("preflight-only") == 120 &&
              HostApprovalWaitPolicy.MaximumPreflightTicks("drive-to-coordinate-depth", 1800) == 6000 &&
              HostApprovalWaitPolicy.MaximumPreflightTicks("preflight-only", 3000) == 3000 &&
              HostApprovalWaitPolicy.MaximumPreflightTicks("drive-to-coordinate-depth", 0) == 0 &&
              !HostApprovalWaitPolicy.HasOperationTimedOut("drive-to-coordinate-depth", 1800, 0, -1, 1800) &&
              !HostApprovalWaitPolicy.HasOperationTimedOut("drive-to-coordinate-depth", 5999, 0, -1, 1800) &&
              HostApprovalWaitPolicy.HasOperationTimedOut("drive-to-coordinate-depth", 6000, 0, -1, 1800) &&
              !HostApprovalWaitPolicy.HasOperationTimedOut("drive-to-coordinate-depth", 5499, 0, 3700, 1800) &&
              HostApprovalWaitPolicy.HasOperationTimedOut("drive-to-coordinate-depth", 5500, 0, 3700, 1800) &&
              !HostApprovalWaitPolicy.HasExceededWait("drive-to-coordinate-depth", 6000) &&
              HostApprovalWaitPolicy.HasExceededWait("drive-to-coordinate-depth", 6001),
            "navigation brake preflight gets a separate bounded 6000-tick wait while the command timeout still bounds motion");
        Check(HostApprovalWaitPolicy.IsTransientAbsence(true, "FileNotFoundException") &&
              !HostApprovalWaitPolicy.IsTransientAbsence(false, "FileNotFoundException") &&
              HostApprovalWaitPolicy.IsPending(true, null, 0) &&
              !HostApprovalWaitPolicy.IsPending(false, null, 0) &&
              !HostApprovalWaitPolicy.IsPending(true, null, 12) &&
              !HostApprovalWaitPolicy.IsTransientAbsence(true, "UnauthorizedAccessException"),
            "a missing or zero-byte revoked approval is pending only after a valid heartbeat; malformed content, invalid heartbeat, and other I/O failures remain rejected");
        var writeAttempt = DateTime.UtcNow;
        Check(HostApprovalWritePolicy.IsRateLimited(writeAttempt.AddMilliseconds(19), writeAttempt) &&
              !HostApprovalWritePolicy.IsRateLimited(writeAttempt.AddMilliseconds(20), writeAttempt) &&
              !HostApprovalWritePolicy.IsRateLimited(writeAttempt.AddMilliseconds(98), writeAttempt),
            "host approval throttle must permit the observed 98 ms exact-heartbeat handoff");
    }

    private static void DepthSteeringStopsWhenBlocked()
    {
        var angles = DepthFanAngles();
        var distances = new double[angles.Length];
        for (var index = 0; index < distances.Length; index++) distances[index] = 1;
        var decision = DepthAvoidancePolicy.SelectHeading(0, angles, distances, 8, 3.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.NoClearCorridor,
            "fully blocked fan did not request a safe stop");
    }

    private static void WRun0738ObstacleGeometryFailsClosed()
    {
        var angles = DepthFanAngles();
        var distances = new[] { 8.0, 8.0, 8.0, 8.0, 2.524, 1.121, 1.170, 0.854, 0.689,
            0.592, 0.534, 0.499, 0.483, 0.482, 0.496, 0.528, 0.582, 0.672, 8.0 };
        var forward = DepthAvoidancePolicy.SelectHeading(0, angles, distances, 8, 3.4, 0);
        Check(forward.Status == DepthAvoidanceStatus.Avoid &&
              Math.Abs(forward.HeadingRadians - (-70 * Math.PI / 180.0)) < 0.000001 &&
              Math.Abs(forward.DirectClearanceMeters - 0.534) < 0.000001,
            "the exact W forward scan must select the observed extreme-left 3-ray corridor and retain the blocked direct clearance");
        var rearwardGps = DepthAvoidancePolicy.SelectHeading(165.38 * Math.PI / 180.0,
            angles, distances, 8, 3.4, 0);
        Check(rearwardGps.Status == DepthAvoidanceStatus.TargetOutOfView,
            "the Safe Parking Area GPS bearing behind the camera must not be treated as observed");
    }

    private static void DepthSteeringPrefersClearerDetour()
    {
        var angles = DepthFanAngles();
        var distances = new double[angles.Length];
        for (var index = 0; index < distances.Length; index++) distances[index] = 8;
        for (var index = 4; index <= 10; index++) distances[index] = 1.5;
        distances[11] = 3.8;
        distances[12] = 3.8;
        var decision = DepthAvoidancePolicy.SelectHeading(0, angles, distances, 8, 3.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid,
            "the one-sided opening was not selected");
        Check(Math.Abs(decision.HeadingRadians - angles[14]) < 0.000001,
            "the controller did not commit toward the corridor with more clearance");
    }

    private static void DepthSteeringPicksOpenOppositeSide()
    {
        var angles = DepthFanAngles();
        var distances = new[]
        {
            8.0, 8.0, 8.0, 2.046, 2.106, 2.239, 2.471, 2.853, 3.501, 3.732,
            3.494, 3.381, 3.374, 3.473, 3.693, 4.076, 8.0, 8.0, 8.0
        };
        var targetBearing = -37 * Math.PI / 180.0;
        var decision = DepthAvoidancePolicy.SelectHeading(
            targetBearing, angles, distances, 8, 3.40, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid,
            "the measured right-side corridor was rejected");
        Check(Math.Abs(decision.HeadingRadians - 80 * Math.PI / 180.0) < 0.000001,
            "the selected heading did not turn away from the blocked target sector");

        var wallApproachFan = new[]
        {
            8.0, 8.0, 8.0, 4.211, 3.695, 3.384, 3.211, 3.146, 3.178, 3.312,
            3.572, 4.007, 4.728, 5.986, 8.0, 8.0, 8.0, 8.0, 8.0
        };
        decision = DepthAvoidancePolicy.SelectHeading(-0.174, angles, wallApproachFan,
            8, 3.40, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid &&
              Math.Abs(decision.HeadingRadians - 60 * Math.PI / 180.0) < 0.000001,
            "wider fan did not choose the expected open corridor: " + decision.Status +
            " heading=" + decision.HeadingRadians.ToString("F3"));

        for (var index = 0; index < distances.Length; index++) distances[index] = 3.39;
        decision = DepthAvoidancePolicy.SelectHeading(
            targetBearing, angles, distances, 8, 3.40, 0);
        Check(decision.Status == DepthAvoidanceStatus.NoClearCorridor,
            "a corridor below the measured clearance threshold was accepted");
    }

    private static void DepthSteeringFallsBackToOnlyClearSide()
    {
        var angles = DepthFanAngles();
        var distances = Enumerable.Repeat(1.0, angles.Length).ToArray();
        // Target is left of the vehicle. Its adjacent direct ray is blocked,
        // but the -70/-60/-50 degree corridor remains clear. The normal
        // opposite-side preference has no safe corridor in this scan.
        for (var index = 0; index <= 4; index++) distances[index] = 8.0;
        distances[5] = 1.302;
        var decision = DepthAvoidancePolicy.SelectHeading(
            -50 * Math.PI / 180.0, angles, distances, 8, 3.4, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid,
            "the only three-ray clear corridor was rejected");
        Check(Math.Abs(decision.HeadingRadians - -60 * Math.PI / 180.0) < 0.000001,
            "the fallback did not choose the nearest verified corridor on the opposite side");
        Check(Math.Abs(decision.MinimumClearanceMeters - 8.0) < 0.000001 &&
              decision.DirectClearanceMeters < 3.4,
            "the fallback weakened the clearance requirement or misreported direct clearance");
    }

    private static void DepthSteeringStopsOutOfView()
    {
        var angles = DepthFanAngles();
        var distances = new double[angles.Length];
        for (var index = 0; index < distances.Length; index++) distances[index] = 8;
        var decision = DepthAvoidancePolicy.SelectHeading(1.7, angles, distances, 8, 3.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.TargetOutOfView,
            "target outside the front-camera fan was not rejected");
    }

    private static void DepthSteeringRejectsInvalidScan()
    {
        var angles = DepthFanAngles();
        var distances = new double[angles.Length];
        for (var index = 0; index < distances.Length; index++) distances[index] = 8;
        distances[3] = double.NaN;
        var decision = DepthAvoidancePolicy.SelectHeading(0, angles, distances, 8, 3.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.InvalidScan,
            "non-finite depth reading was accepted");
    }

    private static void DepthPowerIsBounded()
    {
        Check(Math.Abs(DepthAvoidancePolicy.LimitWheelPower(0.1f) - 0.1f) < 0.000001f,
            "depth mode raised an already-conservative saved wheel power");
        Check(Math.Abs(DepthAvoidancePolicy.LimitWheelPower(1.0f) - 0.15f) < 0.000001f,
            "depth mode did not cap high saved wheel power");
        Check(DepthAvoidancePolicy.LimitWheelPower(float.NaN) == 0 &&
              DepthAvoidancePolicy.LimitWheelPower(-0.1f) == 0,
            "invalid saved wheel power did not fail closed");
    }

    private static void DepthDriveDutyIsBounded()
    {
        Check(Math.Abs(DepthAvoidancePolicy.LimitDriveDuty(0.1) - 0.1) < 0.000001,
            "depth mode did not preserve a lower requested pulse duty");
        Check(Math.Abs(DepthAvoidancePolicy.LimitDriveDuty(1.0) - 0.4) < 0.000001,
            "depth mode exceeded or missed its 40% pulse-duty cap");
        Check(DepthAvoidancePolicy.LimitDriveDuty(double.NaN) == 0 &&
              DepthAvoidancePolicy.LimitDriveDuty(double.PositiveInfinity) == 0 &&
              Math.Abs(DepthAvoidancePolicy.LimitDriveDuty(-0.1) + 0.1) < 0.000001 &&
              Math.Abs(DepthAvoidancePolicy.LimitDriveDuty(-1.0) + 0.4) < 0.000001,
            "signed reverse torque must remain bounded and invalid pulse duty must fail closed");
        Check(Math.Abs(DepthAvoidancePolicy.SignedDriveDuty(0.2, false) - 0.2) < 0.000001 &&
              Math.Abs(DepthAvoidancePolicy.SignedDriveDuty(0.2, true) + 0.2) < 0.000001 &&
              Math.Abs(DepthAvoidancePolicy.SignedDriveDuty(-0.2, false) + 0.2) < 0.000001 &&
              Math.Abs(DepthAvoidancePolicy.SignedDriveDuty(-0.2, true) - 0.2) < 0.000001,
            "forward and reverse must write opposite propulsion signs at the same capped duty");
        Check(Math.Abs(DepthAvoidancePolicy.SignedDriveDuty(1.0, true) + 0.4) < 0.000001 &&
              DepthAvoidancePolicy.SignedDriveDuty(double.NaN, true) == 0,
            "reverse sign must preserve the duty cap and fail closed for invalid input");
    }

    private static void DepthNavigationUsesSpeedControlHeadroom()
    {
        var controlTarget = DepthAvoidancePolicy.ControlSpeedTarget(0.25);
        Check(Math.Abs(controlTarget - 0.125) < 0.000001 && controlTarget < 0.25,
            "depth navigation must leave measured headroom below the configured speed cap");
        Check(Math.Abs(DepthAvoidancePolicy.ControlSpeedTarget(0.8) - 0.4) < 0.000001 &&
              DepthAvoidancePolicy.ControlSpeedTarget(double.NaN) == 0 &&
              DepthAvoidancePolicy.ControlSpeedTarget(double.PositiveInfinity) == 0 &&
              DepthAvoidancePolicy.ControlSpeedTarget(-0.1) == 0,
            "depth speed target must scale conservatively and fail closed for invalid limits");
        var follower = new RouteFollower();
        var atTarget = follower.FollowLocalTarget(MobilityClass.Land, 0, 0, 10, controlTarget,
            controlTarget, 1);
        var belowTarget = follower.FollowLocalTarget(MobilityClass.Land, 0, 0, 10, controlTarget - 0.02,
            controlTarget, 1);
        var aboveTarget = follower.FollowLocalTarget(MobilityClass.Land, 0, 0, 10, controlTarget + 0.02,
            controlTarget, 1);
        var nearArrivalAboveTarget = follower.FollowLocalTarget(MobilityClass.Land, 0, 0, 3.2,
            controlTarget + 0.02, controlTarget, 3.1);
        var movingAway = follower.FollowLocalTarget(MobilityClass.Land, 0, 0, 10, -0.2,
            controlTarget, 1);
        Check(atTarget.Forward == 0 && belowTarget.Forward > 0 && aboveTarget.Forward < 0 &&
              movingAway.Forward > 0,
            "the depth follower must brake above target and accelerate toward it when signed speed shows motion away");
        Check(Math.Abs(nearArrivalAboveTarget.Forward - aboveTarget.Forward) < 0.000001,
            "LAND approach taper reduced braking near the arrival radius instead of limiting acceleration only");
    }

    private static void DepthSteeringUsesAvailableWheelAngle()
    {
        Check(DepthAvoidancePolicy.SteeringCommand(Math.PI / 12, false) == -1,
            "W's measured positive right heading should request the corrected negative steering command");
        Check(DepthAvoidancePolicy.SteeringCommand(50 * Math.PI / 180.0, false) == -1,
            "large forward depth heading should request the configured maximum steering angle");
        Check(Math.Abs(DepthAvoidancePolicy.SteeringCommand(0.2, true) +
                       DepthAvoidancePolicy.SteeringCommand(0.2, false)) < 0.000001,
            "reverse travel should invert the forward wheel-steering mapping");
        Check(DepthAvoidancePolicy.SteeringCommand(double.NaN, false) == 0,
            "non-finite depth heading should not actuate steering");
    }

    private static void WSteeringSaturationAndBearingProgressAreMeasured()
    {
        var maximumWheelAngle = Math.PI / 12.0;
        var largeLeftError = DepthAvoidancePolicy.SteeringCommand(-1.0140849194646895, false);
        var largeRightError = DepthAvoidancePolicy.SteeringCommand(1.0140849194646895, false);
        Check(largeLeftError == 1.0 && largeRightError == -1.0,
            "a heading error far beyond the measured 15-degree wheel limit did not clamp at full lock");

        var smallLeftError = DepthAvoidancePolicy.SteeringCommand(-maximumWheelAngle / 2.0, false);
        var smallRightError = DepthAvoidancePolicy.SteeringCommand(maximumWheelAngle / 2.0, false);
        Check(Math.Abs(smallLeftError - 0.5) < 0.000001 &&
              Math.Abs(smallRightError + 0.5) < 0.000001 &&
              DepthAvoidancePolicy.SteeringCommand(0, false) == 0,
            "small and neutral heading errors did not retain proportional steering within the physical limit");
        Check(Math.Abs(DepthAvoidancePolicy.SteeringCommand(-1.0140849194646895, true) +
                       largeLeftError) < 0.000001 &&
              Math.Abs(DepthAvoidancePolicy.SteeringCommand(1.0140849194646895, true) +
                       largeRightError) < 0.000001,
            "reverse travel did not swap the bounded forward steering command");

        var initialBearing = -1.0140849194646895;
        var finalBearing = -0.907281650;
        var bearingErrorReduction = Math.Abs(initialBearing) - Math.Abs(finalBearing);
        var controllerPathMeters = 1.5191236638;
        Check(bearingErrorReduction > 0 &&
              Math.Abs(bearingErrorReduction - 0.1068032694646895) < 0.000001 &&
              controllerPathMeters > 0 &&
              bearingErrorReduction / controllerPathMeters > 0,
            "target-bearing convergence metric did not report positive error reduction per path meter");
    }

    private static void DepthArrivalShrinksPlanarRadius()
    {
        Check(DepthArrivalPolicy.TryGetPlanarRadius(0.5, 0.15, out var planarRadius),
            "valid world-space radius was rejected");
        Check(Math.Abs(planarRadius - Math.Sqrt(0.2275)) < 0.000001,
            "planar arrival radius did not account for vertical error");
    }

    private static void LandArrivalUsesWorldSphere()
    {
        Check(LandArrivalPolicy.TryGetPlanarRadius(3.1, 0.153, out var planarRadius),
            "reachable gravity-relative offset was rejected");
        Check(Math.Abs(planarRadius - Math.Sqrt(3.1 * 3.1 - 0.153 * 0.153)) < 0.000001,
            "LAND planar radius does not match the 3D arrival sphere");
        Check(!LandArrivalPolicy.TryGetPlanarRadius(3.1, 3.101, out _),
            "unreachable vertical offset was accepted as a world-space arrival");
        Check(!LandArrivalPolicy.TryGetPlanarRadius(3.1, double.NaN, out _),
            "unknown vertical offset was accepted for LAND arrival");
    }

    private static void LandArrivalBoundsControllerPlaneAndTapersSpeed()
    {
        Check(LandArrivalPolicy.TryGetConservativePlanarRadius(3.1, 0.153, 0.45,
                  out var conservativeRadius),
            "reachable gravity and controller-plane offsets were rejected");
        Check(Math.Abs(conservativeRadius - Math.Sqrt(3.1 * 3.1 - 0.45 * 0.45)) < 0.000001,
            "controller tilt allowed a local-plane arrival outside the world-space sphere");
        Check(!LandArrivalPolicy.TryGetConservativePlanarRadius(3.1, 0.153, 3.101, out _),
            "controller-plane vertical offset outside the world sphere was accepted");

        var baseTarget = 0.05;
        var atOneMeter = LandArrivalPolicy.ApproachSpeedTarget(baseTarget, 4.1, 3.1);
        var midway = LandArrivalPolicy.ApproachSpeedTarget(baseTarget, 3.3, 3.1);
        var atRadius = LandArrivalPolicy.ApproachSpeedTarget(baseTarget, 3.1, 3.1);
        Check(Math.Abs(atOneMeter - baseTarget) < 0.000001 &&
              Math.Abs(midway - 0.035) < 0.000001 &&
              Math.Abs(atRadius - 0.02) < 0.000001,
            "LAND approach speed did not taper smoothly to a positive crawl target");
        Check(LandArrivalPolicy.ApproachSpeedTarget(double.NaN, 3.2, 3.1) == 0 &&
              LandArrivalPolicy.ApproachSpeedTarget(baseTarget, double.NaN, 3.1) == 0,
            "invalid LAND approach speed evidence did not fail closed");
    }

    private static void LandObservationMotionIsFailClosedAndNonAuthoritative()
    {
        LandObservationMotionSample Sample(long tick, double x, double speed, bool complete = true)
        {
            var sample = new LandObservationMotionSample
            {
                RunId = "red-read-only-run", AgentCoreId = 991, Tick = tick,
                GridCoverageComplete = complete
            };
            sample.Grids.Add(new LandObservationGridSample
            {
                GridId = 992,
                Position = new[] { x, 0.0, 0.0 },
                Right = new[] { 1.0, 0.0, 0.0 },
                Up = new[] { 0.0, 1.0, 0.0 },
                Forward = new[] { 0.0, 0.0, -1.0 },
                LinearVelocity = new[] { speed, 0.0, 0.0 }
            });
            return sample;
        }

        var redDrift = LandObservationMotionPolicy.Compare(
            Sample(4900, 7693.0, 0.0495624330), Sample(9400, 7693.0461, 0.0456592822));
        Check(redDrift.Status == LandObservationMotionStatus.Drifting &&
              Math.Abs(redDrift.MaximumReportedSpeedMetersPerSecond - 0.0456592822) < 1e-8 &&
              redDrift.Reason == "motion_exceeds_read_only_sample_threshold",
            "measured Red clone drift was not classified from the exported grid velocities");

        var stableSamples = LandObservationMotionPolicy.Compare(
            Sample(100, 1, 0.001), Sample(130, 1.001, 0.002));
        Check(stableSamples.Status == LandObservationMotionStatus.StableAtSamples &&
              stableSamples.Reason == "within_threshold_at_two_samples_only",
            "low-motion observations were mislabeled as continuous stationary proof");

        var incomplete = LandObservationMotionPolicy.Compare(
            Sample(100, 1, 0, false), Sample(130, 1, 0));
        var stale = LandObservationMotionPolicy.Compare(
            Sample(100, 1, 0), Sample(221, 1, 0));
        Check(incomplete.Status == LandObservationMotionStatus.Unknown &&
              stale.Status == LandObservationMotionStatus.Unknown,
            "incomplete or stale observation evidence did not remain UNKNOWN");
    }

    private static void LandArrivalRequiresStationaryDwell()
    {
        Check(LandArrivalSettlePolicy.IsSampleDue(10, -1) &&
              !LandArrivalSettlePolicy.IsSampleDue(29, 10) &&
              LandArrivalSettlePolicy.IsSampleDue(30, 10),
            "arrival settling did not enforce its bounded distinct-sample cadence");
        Check(LandArrivalSettlePolicy.IsStableSample(3.0, 3.1, 0.07, 0.01,
                  0.01, 0.005, true, true),
            "stationary arrival evidence inside the exact radius was rejected");
        Check(!LandArrivalSettlePolicy.IsStableSample(3.11, 3.1, 0, 0,
                  0, 0, true, true) &&
              !LandArrivalSettlePolicy.IsStableSample(3.0, 3.1, 0.09, 0.01,
                  0.01, 0.005, true, true) &&
              !LandArrivalSettlePolicy.IsStableSample(3.0, 3.1, 0.01, 0.03,
                  0.01, 0.005, true, true) &&
              !LandArrivalSettlePolicy.IsStableSample(3.0, 3.1, 0.01, 0.01,
                  0.01, 0.005, false, true) &&
              !LandArrivalSettlePolicy.IsStableSample(3.0, 3.1, 0.01, 0.01,
                  0.01, 0.005, true, false),
            "arrival settling accepted an unsafe speed, position, or brake state");
        Check(!LandArrivalSettlePolicy.IsConfirmed(3, 60) &&
              !LandArrivalSettlePolicy.IsConfirmed(4, 59) &&
              LandArrivalSettlePolicy.IsConfirmed(4, 60),
            "arrival completed before the full stable sample count and dwell window");
        Check(!LandArrivalSettlePolicy.HasTimedOut(339, 100) &&
              LandArrivalSettlePolicy.HasTimedOut(340, 100) &&
              LandArrivalSettlePolicy.HasTimedOut(100, -1),
            "brake-only arrival settle did not enforce its bounded timeout or reject an unknown start");
    }

    private static void ArrivalVerificationGraceIsBounded()
    {
        Check(!DepthArrivalPolicy.HasArrivalVerificationTimedOut(
                  DepthArrivalPolicy.ArrivalVerificationGraceTicks - 1) &&
              DepthArrivalPolicy.HasArrivalVerificationTimedOut(
                  DepthArrivalPolicy.ArrivalVerificationGraceTicks),
            "brake-only arrival verification grace is not bounded at its configured deadline");
    }

    private static void DepthArrivalRequiresStableNeutralEvidence()
    {
        Check(DepthArrivalPolicy.IsStableArrival(0.49, 0.02, 0.5, 0.1, true, true),
            "a neutral, fresh vehicle inside the world-space radius should qualify as stably arrived");
        Check(!DepthArrivalPolicy.IsStableArrival(0.49, 0.0201, 0.5, 0.1, true, true),
            "a vehicle still moving above the stationary speed threshold was accepted as stopped");
        Check(!DepthArrivalPolicy.IsStableArrival(0.51, 0.05, 0.5, 0.1, true, true),
            "arrival outside the world-space radius was accepted");
        Check(!DepthArrivalPolicy.IsStableArrival(0.1, 0.11, 0.5, 0.1, true, true),
            "moving too quickly through the radius was accepted as stable arrival");
        Check(!DepthArrivalPolicy.IsStableArrival(0.1, 0.05, 0.5, 0.1, false, true),
            "non-neutral wheel overrides were accepted as stable arrival");
        Check(!DepthArrivalPolicy.IsStableArrival(0.1, 0.05, 0.5, 0.1, true, false),
            "stale or unbound heartbeat was accepted as stable arrival");
        Check(!DepthArrivalPolicy.HasCurrentArrivalEvidence(true, false) &&
              DepthArrivalPolicy.HasCurrentArrivalEvidence(false, true) &&
              !DepthArrivalPolicy.HasCurrentArrivalEvidence(false, false),
            "host arrival verification must wait for exact fresh terminal liveness");
        Check(!DepthArrivalPolicy.IsStableArrival(double.NaN, 0, 0.5, 0.1, true, true),
            "non-finite position distance was accepted as stable arrival");
    }

    private static void DepthArrivalRequiresStationaryPoseWindow()
    {
        Check(DepthArrivalPolicy.IsStationaryPosePathWithinBounds(10, 0.002, 0.001),
            "an in-bounds pose path was rejected before the full stationary window elapsed");
        Check(!DepthArrivalPolicy.HasStationaryPoseWindow(10, 0.002, 0.001),
            "an incomplete stationary window was accepted as arrival");
        Check(!DepthArrivalPolicy.IsStationaryPosePathWithinBounds(10, 0.004, 0.001),
            "an excessive intermediate pose path was accepted");
        Check(!DepthArrivalPolicy.IsStationaryPosePathWithinBounds(10, double.NaN, 0),
            "a non-finite intermediate pose path was accepted");
        Check(DepthArrivalPolicy.HasStationaryPoseWindow(30, 0.01, 0.005),
            "a half-second stationary window at the configured path-speed bound was rejected");
        Check(!DepthArrivalPolicy.HasStationaryPoseWindow(29, 0.01, 0.005),
            "a too-short pose window was accepted");
        Check(!DepthArrivalPolicy.HasStationaryPoseWindow(30, 0.0101, 0.005),
            "position path above the stationary speed limit was accepted");
        Check(DepthArrivalPolicy.HasStationaryPoseWindow(60, 0.02, 0.005),
            "one second at the maximum stationary path speed was rejected");
        Check(!DepthArrivalPolicy.HasStationaryPoseWindow(60, 0.0201, 0.005),
            "excessive position drift was accepted as a physical stop");
        Check(!DepthArrivalPolicy.HasStationaryPoseWindow(30, 0.01, 0.0101),
            "excessive orientation drift was accepted as a physical stop");
        Check(!DepthArrivalPolicy.HasStationaryPoseWindow(30, double.NaN, 0),
            "unknown pose drift was accepted as a physical stop");
    }

    private static void DepthArrivalCrossChecksPositionMotion()
    {
        Check(DepthArrivalPolicy.IsStableArrival(0.49, 0.07, true, 0.01,
                0.5, 0.1, true, true),
            "bounded physics readback jitter with fresh stationary position evidence was rejected");
        Check(!DepthArrivalPolicy.IsStableArrival(0.49, 0.0801, true, 0.01,
                0.5, 0.1, true, true),
            "reported speed above the established position-qualified ceiling was accepted");
        Check(!DepthArrivalPolicy.IsStableArrival(0.49, 0.07, true, 0.0201,
                0.5, 0.1, true, true),
            "fresh position-derived speed above the stationary limit was accepted");
        Check(DepthArrivalPolicy.IsStableArrival(0.49, 0.02, false, double.NaN,
                0.5, 0.1, true, true),
            "strict reported-speed fallback was rejected when position motion is not yet available");
        Check(!DepthArrivalPolicy.IsStableArrival(0.49, 0.0201, false, double.NaN,
                0.5, 0.1, true, true),
            "missing position motion evidence weakened the strict reported-speed fallback");
        Check(!DepthArrivalPolicy.IsStableArrival(0.49, 0.07, true, 0.01,
                0.5, 0.1, false, true) &&
              !DepthArrivalPolicy.IsStableArrival(0.49, 0.07, true, 0.01,
                0.5, 0.1, true, false),
            "fresh position motion bypassed actuator or exact-arrival evidence");
    }

    private static void DepthArrivalBrakesUntilStationary()
    {
        Check(DepthArrivalPolicy.ShouldContinueBrakingForArrival(true, 0.01, 0.057,
                true, 0.045),
            "depth arrival stopped braking while fresh three-dimensional motion remained above the stationary limit");
        Check(!DepthArrivalPolicy.ShouldContinueBrakingForArrival(true, 0.01, 0.07,
                true, 0.01),
            "bounded physics readback jitter prevented braking from ending after fresh position motion settled");
        Check(DepthArrivalPolicy.ShouldContinueBrakingForArrival(true, 0.01, 0.0201,
                false, double.NaN) &&
              !DepthArrivalPolicy.ShouldContinueBrakingForArrival(true, 0.01, 0.02,
                false, double.NaN),
            "missing position evidence did not retain the strict reported-speed fallback");
        Check(DepthArrivalPolicy.ShouldContinueBrakingForArrival(true, 0.01, 0.0801,
                true, 0.01),
            "reported physics speed above the established pose-qualified ceiling was ignored");
        Check(!DepthArrivalPolicy.ShouldContinueBrakingForArrival(false, 0.05, 0.08,
                false, double.NaN) &&
              DepthArrivalPolicy.ShouldContinueBrakingForArrival(false, 0.0501, 0.01,
                false, double.NaN),
            "legacy non-depth arrival settling threshold changed");
        Check(DepthArrivalPolicy.ShouldContinueBrakingForArrival(true, double.NaN, 0,
                false, 0),
            "invalid depth arrival motion data did not fail closed");
    }

    private static void DepthNavigationPathBudgetIsBounded()
    {
        var stopAt = NavigationPathBudgetPolicy.MaximumPathMeters -
            NavigationPathBudgetPolicy.StoppingReserveMeters;
        Check(!NavigationPathBudgetPolicy.ShouldBeginStopping(stopAt - 0.01,
                  NavigationPathBudgetPolicy.MaximumPathMeters,
                  NavigationPathBudgetPolicy.StoppingReserveMeters),
            "navigation stopped before the reserved stopping margin");
        Check(NavigationPathBudgetPolicy.ShouldBeginStopping(stopAt,
                  NavigationPathBudgetPolicy.MaximumPathMeters,
                  NavigationPathBudgetPolicy.StoppingReserveMeters),
            "navigation continued into its reserved braking distance");
        Check(NavigationPathBudgetPolicy.ShouldBeginStopping(3.0,
                  NavigationPathBudgetPolicy.MaximumPathMeters,
                  NavigationPathBudgetPolicy.StoppingReserveMeters),
            "navigation continued at the hard cumulative path limit");
        Check(NavigationPathBudgetPolicy.ShouldBeginStopping(double.NaN,
                  NavigationPathBudgetPolicy.MaximumPathMeters,
                  NavigationPathBudgetPolicy.StoppingReserveMeters) &&
              NavigationPathBudgetPolicy.ShouldBeginStopping(double.PositiveInfinity,
                  NavigationPathBudgetPolicy.MaximumPathMeters,
                  NavigationPathBudgetPolicy.StoppingReserveMeters),
            "invalid cumulative path evidence did not fail closed");
    }

    private static void LandMissionLifecycleIsFailClosed()
    {
        var mission = new LandMissionStateMachine();
        Check(mission.State == LandMissionState.Idle && !mission.CanDispatchActuators && mission.Start(100) &&
              mission.PoseAcquired(100, true) && mission.SenseCompleted(100, true) &&
              mission.PlanCompleted(100, true) && !mission.CanDispatchActuators &&
              mission.ValidationCompleted(100, true) && mission.State == LandMissionState.Drive &&
              mission.CanDispatchActuators,
            "mission did not enter drive only after exact pose, fresh sensing, plan, and clearance validation");
        Check(mission.BeginAssessment(110) && mission.RequestReplan(110, true) &&
              mission.BeginNextCycle(111) && mission.SenseCompleted(111, true) &&
              mission.PlanCompleted(111, true) && mission.ValidationCompleted(111, true) &&
              mission.State == LandMissionState.Drive && mission.ReplanCount == 1,
            "fresh progress assessment did not cause an autonomous next local trajectory");
        Check(mission.BeginAssessment(120) && mission.BeginArrivalCandidate(120) &&
              mission.State == LandMissionState.ArrivalCandidate &&
              mission.ConfirmArrival(121, false) && mission.State == LandMissionState.Blocked &&
              !mission.ConfirmArrival(122, true),
            "arrival candidate was reported as complete without stable host confirmation or terminal state was resumable");

        var stale = new LandMissionStateMachine();
        Check(stale.Start(1) && stale.PoseAcquired(2, false) &&
              stale.State == LandMissionState.Blocked && !stale.SenseCompleted(3, true),
            "stale exact pose did not fail closed or the blocked mission resumed");

        var recovery = new LandMissionStateMachine();
        Check(recovery.Start(1) && recovery.PoseAcquired(1, true) &&
              recovery.SenseCompleted(1, true) && recovery.PlanCompleted(1, true) &&
              recovery.BeginRecovery(2, 3, true) &&
              recovery.State == LandMissionState.Recover && !recovery.CanDispatchActuators &&
              recovery.RecoveryAttempts == 1 &&
              recovery.ResumeAfterRecovery(3, false) && recovery.State == LandMissionState.SafeStop,
            "bounded recovery resumed without a fresh exact pose");

        var recovered = new LandMissionStateMachine();
        Check(recovered.Start(10) && recovered.PoseAcquired(10, true) &&
              recovered.SenseCompleted(10, true) && recovered.PlanCompleted(10, true) &&
              recovered.BeginRecovery(11, LandTerrainVerificationPolicy.MaximumRescanAttempts, true) &&
              recovered.ResumeAfterRecovery(31, true) && recovered.PoseAcquired(32, true) &&
              recovered.SenseCompleted(32, true) && recovered.PlanCompleted(32, true) &&
              recovered.ValidationCompleted(32, true) && recovered.CanDispatchActuators,
            "a fresh supported rescan could not recover autonomously back into validated DRIVE");

        var timedOut = new LandMissionStateMachine();
        Check(timedOut.Start(1) && timedOut.PoseAcquired(1, true) &&
              timedOut.SenseCompleted(1, true) && timedOut.PlanCompleted(1, true) &&
              timedOut.ValidationCompleted(1, true) && timedOut.CanDispatchActuators &&
              timedOut.Stop(2, true, "run_tick_limit_reached") &&
              timedOut.State == LandMissionState.SafeStop && !timedOut.CanDispatchActuators,
            "terminal tick-limit stop remained in DRIVE or retained actuator eligibility");
    }

    private static void LandTerrainVerificationIsBoundedAndFailClosed()
    {
        var boundedTerrainDetail = LandTerrainVerificationPolicy.BoundDiagnosticSummary(
            "first ray\r\nsecond\u0001sample", 64);
        var truncatedTerrainDetail = LandTerrainVerificationPolicy.BoundDiagnosticSummary(
            new string('x', LandTerrainVerificationPolicy.MaximumDiagnosticSummaryCharacters + 32),
            LandTerrainVerificationPolicy.MaximumDiagnosticSummaryCharacters);
        Check(boundedTerrainDetail == "first ray  second sample" &&
              LandTerrainVerificationPolicy.BoundDiagnosticSummary(null, 20) == "unavailable" &&
              truncatedTerrainDetail.Length == LandTerrainVerificationPolicy.MaximumDiagnosticSummaryCharacters &&
              truncatedTerrainDetail.EndsWith("...", StringComparison.Ordinal),
            "terrain anomaly diagnostics were not bounded and sanitized for liveness receipts");

        Check(LandTerrainVerificationPolicy.ClassifyCurrentObservation(false, true, true, true,
                  true, true, false) == LandTerrainEvidenceStatus.Supported,
            "fresh exact-bound complete support was not classified as supported");
        Check(LandTerrainVerificationPolicy.ClassifyCurrentObservation(true, false, false, false,
                  false, false, true) == LandTerrainEvidenceStatus.Unsupported,
            "a confirmed current physical hazard was diluted by missing corroborating data");
        Check(LandTerrainVerificationPolicy.ClassifyCurrentObservation(false, true, false, true,
                  true, true, false) == LandTerrainEvidenceStatus.Unknown &&
              LandTerrainVerificationPolicy.ClassifyCurrentObservation(false, true, true, false,
                  true, true, false) == LandTerrainEvidenceStatus.Unknown &&
              LandTerrainVerificationPolicy.ClassifyCurrentObservation(false, true, true, true,
                  false, true, false) == LandTerrainEvidenceStatus.Unknown &&
              LandTerrainVerificationPolicy.ClassifyCurrentObservation(false, true, true, true,
                  true, false, false) == LandTerrainEvidenceStatus.Unknown &&
              LandTerrainVerificationPolicy.ClassifyCurrentObservation(false, true, true, true,
                  true, true, true) == LandTerrainEvidenceStatus.Unknown,
            "stale, incomplete, missing, or contradictory terrain evidence was not kept UNKNOWN");

        Check(LandTerrainVerificationPolicy.IsRecoverableClearanceUncertainty(
                  VehicleClearanceStatus.Unknown, "wheel_support_unverified",
                  VehicleClearanceStatus.Traversable, VehicleClearanceStatus.Unknown) &&
              LandTerrainVerificationPolicy.IsRecoverableClearanceUncertainty(
                  VehicleClearanceStatus.Unknown, "swept_volume_not_fully_observed",
                  VehicleClearanceStatus.Traversable, VehicleClearanceStatus.Unknown) &&
              !LandTerrainVerificationPolicy.IsRecoverableClearanceUncertainty(
                  VehicleClearanceStatus.Blocked, "wheel_support_unverified",
                  VehicleClearanceStatus.Traversable, VehicleClearanceStatus.Unknown) &&
              !LandTerrainVerificationPolicy.IsRecoverableClearanceUncertainty(
                  VehicleClearanceStatus.Unknown, "wheel_support_unverified",
                  VehicleClearanceStatus.Blocked, VehicleClearanceStatus.Unknown),
            "confirmed obstacle or chassis collision was treated as recoverable sensor uncertainty");

        Check(LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  0, 10, true, true, true, false) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unsupported,
                  0, 10, true, true, true, false) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  LandTerrainVerificationPolicy.MaximumRescanAttempts, 10, true, true, true, false) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  0, 10, false, true, true, false) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  0, 10, true, false, true, false) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  0, 10, true, true, false, false) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  0, 10, true, true, true, true) &&
              !LandTerrainVerificationPolicy.ShouldRescan(LandTerrainEvidenceStatus.Unknown,
                  0, LandTerrainVerificationPolicy.MaximumHoldTicks + 1, true, true, true, false),
            "unknown terrain was retried beyond its bounds or without exact pose, authority, and safe hold");

        Check(LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Supported,
                  10, 11, true, true, true) &&
              !LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Unknown,
                  10, 11, true, true, true) &&
              !LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Supported,
                  10, 10, true, true, true) &&
              !LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Supported,
                  10, 11, false, true, true) &&
              !LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Supported,
                  10, 11, true, false, true) &&
              !LandTerrainVerificationPolicy.CanResume(LandTerrainEvidenceStatus.Supported,
                  10, 11, true, true, false),
            "recovery resumed without a newer fresh exact-bound observation and validated swept path");
        Check(LandTerrainVerificationPolicy.IsStationarySample(0.005, 0.01) &&
              !LandTerrainVerificationPolicy.IsStationarySample(0.02, 0.01) &&
              !LandTerrainVerificationPolicy.IsStationarySample(0.005, 0.03) &&
              !LandTerrainVerificationPolicy.IsStationarySample(double.NaN, 0),
            "safe-hold stationarity accepted excessive motion or invalid telemetry");
        var ownedHoldReason = "terrain observation UNKNOWN; wheels neutralized and exact-controller handbrake latched; waiting for bounded stationary samples";
        Check(LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, true, true, false, ownedHoldReason) &&
              LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, true, true, false,
                  "terrain verification SAFE_HOLD stationary samples=1/3;speedMps=0.005") &&
              LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, true, true, false,
                  "terrain SAFE_HOLD verified stationary; acquiring new pose, sensing, and complete swept-path evidence") &&
              !LandTerrainVerificationPolicy.IsOwnedHoldProgress(false, true, true, false, ownedHoldReason) &&
              !LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, false, true, false, ownedHoldReason) &&
              !LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, true, false, false, ownedHoldReason) &&
              !LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, true, true, true, ownedHoldReason) &&
              !LandTerrainVerificationPolicy.IsOwnedHoldProgress(true, true, true, false,
                  "terrain verification SAFE_HOLD readback changed; ownership was not overridden"),
            "terrain hold progress reason bypassed exact owned brake and recovery conditions");
        var history = new LandTerrainObservationHistory();
        var historyBounded = true;
        for (var tick = 0; tick < LandTerrainObservationHistory.Capacity + 2; tick++)
            historyBounded &= history.Add(tick, tick == 0 ? LandTerrainEvidenceStatus.Unknown :
                LandTerrainEvidenceStatus.Supported, tick == 0 ? "wheel_support_unverified" : "clear");
        Check(historyBounded && history.Count == LandTerrainObservationHistory.Capacity &&
              history.Latest.Tick == LandTerrainObservationHistory.Capacity + 1 &&
              history.Latest.Status == LandTerrainEvidenceStatus.Supported &&
              !history.Add(0, LandTerrainEvidenceStatus.Supported, "stale") &&
              !history.Add(10, LandTerrainEvidenceStatus.Unknown, "bad\nreason"),
            "terrain history was unbounded or accepted stale/multiline observations");
        Check(LandTerrainVerificationPolicy.MaximumRescanAttempts == 3 &&
              LandTerrainVerificationPolicy.MaximumHoldTicks == 120 &&
              LandTerrainVerificationPolicy.RequiredStationarySamples == 3 &&
              LandTerrainVerificationPolicy.StationarySampleIntervalTicks == 10,
            "terrain verification retry and observation-history bounds changed unexpectedly");
    }

    private static void LandMissionProgressIsBounded()
    {
        Check(LandMissionProgressPolicy.Evaluate(600, 0.6, 0.08,
                  75.0, 75.2, 0.40, 0.37) == LandMissionProgressStatus.Productive,
            "a legitimate turn that improved target bearing while temporarily increasing distance was treated as divergence");
        Check(LandMissionProgressPolicy.Evaluate(180, 0.01, 0.01,
                  75.0, 75.0, 0.4, 0.4) == LandMissionProgressStatus.Stalled,
            "a vehicle with no measured path or speed progress was not classified as stalled");
        Check(LandMissionProgressPolicy.Evaluate(600, 0.6, 0.08,
                  75.0, 75.0, 0.4, 0.4) == LandMissionProgressStatus.NoGoalProgress,
            "continued movement without distance or heading progress was not bounded");
        Check(LandMissionProgressPolicy.Evaluate(600, 0.6, 0.08,
                  75.0, 75.0, 0.4, double.NaN) == LandMissionProgressStatus.Invalid,
            "invalid progress telemetry was treated as safe to continue");
    }

    private static void DepthArrivalCountsDistinctHostSamples()
    {
        Check(DepthArrivalPolicy.IsNewHostSample(11, 10),
            "a later host update was not accepted as a distinct arrival sample");
        Check(!DepthArrivalPolicy.IsNewHostSample(10, 10),
            "a repeated host update was counted twice for stable arrival");
        Check(!DepthArrivalPolicy.IsNewHostSample(9, 10),
            "an older host update was accepted as a stable arrival sample");
        Check(!DepthArrivalPolicy.IsNewHostSample(-1, -2),
            "an invalid host update tick was accepted");
    }

    private static void NavigationTerminalEvidenceIsBounded()
    {
        Check(NavigationTerminalEvidencePolicy.ShouldRefresh(true, true, 100, 100) &&
              NavigationTerminalEvidencePolicy.ShouldRefresh(true, true, 100,
                  100 + NavigationTerminalEvidencePolicy.MaximumRefreshTicks) &&
              NavigationTerminalEvidencePolicy.MaximumRefreshTicks >= 300,
            "exact completed navigation should refresh final read-only evidence for its bounded window");
        Check(!NavigationTerminalEvidencePolicy.ShouldRefresh(false, true, 100, 101) &&
              !NavigationTerminalEvidencePolicy.ShouldRefresh(true, false, 100, 101) &&
              !NavigationTerminalEvidencePolicy.ShouldRefresh(true, true, 100, 99) &&
              !NavigationTerminalEvidencePolicy.ShouldRefresh(true, true, 100,
                  101 + NavigationTerminalEvidencePolicy.MaximumRefreshTicks),
            "non-navigation, non-complete, reversed, or expired state must not refresh final evidence");
        Check(LandArrivalSettlePolicy.ShouldLatchParkingBrake(true, false) &&
              !LandArrivalSettlePolicy.ShouldLatchParkingBrake(false, false) &&
              !LandArrivalSettlePolicy.ShouldLatchParkingBrake(true, true),
            "only a failed depth-navigation terminal state should latch the exact vehicle parking brake");
    }

    private static void DepthArrivalRequiresWorldRadius()
    {
        Check(!DepthArrivalPolicy.IsWithinWorldRadius(0.499, 0.153, 0.5),
            "planar arrival was mistaken for world-space arrival");
        Check(DepthArrivalPolicy.IsWithinWorldRadius(0.47, 0.153, 0.5),
            "point inside the world-space sphere was rejected");
    }

    private static void DepthArrivalFailsClosed()
    {
        Check(!DepthArrivalPolicy.TryGetPlanarRadius(0.5, 0.6, out _),
            "unreachable vertical offset was treated as a valid ground-plane radius");
        Check(!DepthArrivalPolicy.TryGetPlanarRadius(0.5, double.NaN, out _),
            "non-finite vertical offset was accepted");
        Check(!DepthArrivalPolicy.IsWithinWorldRadius(0, 0, double.NaN),
            "non-finite arrival radius was accepted");
    }

    private static void WireframeProvidesThreeProfilesAndColors()
    {
        var model = new AgentWireframeModel { AgentId = "voidwright-core:42", CapturedSimulationTick = 1234 };
        model.Blocks.Add(WireframeBox(1, 10, "Armor", -1, 0, -1));
        model.Blocks.Add(WireframeBox(2, 20, "Camera", 1, 2, 3, 0.5, 1.0, 1.5));
        var wheelVisual = WireframeBox(3, 30, "WheelGridNominalCell", 0, -1, 2);
        wheelVisual.IsWheelVisualProxy = true;
        model.WheelBlocks.Add(wheelVisual);
        var selection = new AgentWireframeSelection
        {
            GridEntityId = 2,
            SubtypeId = "Camera",
            Color = "#ff33aa"
        };

        var result = AgentWireframeRenderer.Render(model, new[] { selection });
        XDocument.Parse(result.Svg);
        Check(result.RenderedBlocks == 3 && result.SelectedBlocks == 1 && !result.Truncated &&
              result.Svg.Contains("nominal wheel-grid blocks"),
            "wireframe result counts or coverage were wrong");
        foreach (var view in new[] { "front", "rear", "left", "right", "top", "bottom", "isometric" })
            Check(result.Svg.Contains("data-view=\"" + view + "\""), "required enrollment view is missing: " + view);
        Check(result.Svg.Split(new[] { "fill=\"#FF33AA\"" }, StringSplitOptions.None).Length - 1 == 7,
            "selected block color was not applied once in each view");
        Check(result.Svg.Contains("stroke-width=\"1.8\""), "selected geometry was not visually emphasized");
        Check(model.Blocks.Count == 2 && model.WheelBlocks.Count == 1 &&
              model.WheelBlocks[0].IsWheelVisualProxy,
            "wheel portrait geometry was merged into the body block collection");
        var top = SelectedPath(result.Svg, "top", "#FF33AA");
        var side = SelectedPath(result.Svg, "left", "#FF33AA");
        var front = SelectedPath(result.Svg, "front", "#FF33AA");
        Check(top != side && side != front && top != front,
            "the three panels did not project the asymmetric block along distinct axis pairs");
        Check(result.Svg == AgentWireframeRenderer.Render(model, new[] { selection }).Svg,
            "identical snapshot query was not deterministic");

        model.SourceSnapshotComplete = false;
        var incomplete = AgentWireframeRenderer.Render(model, new[] { selection });
        Check(incomplete.Truncated && incomplete.Svg.Contains("TRUNCATED"),
            "an incomplete source snapshot was presented as a complete wireframe");
    }

    private static void VehicleClearanceActionBinding()
    {
        Check(VehicleClearanceActionPolicy.IsSupportedWAction("preflight-only"),
            "exact read-only W preflight could not request a vehicle-clearance observation");
        Check(VehicleClearanceActionPolicy.IsSupportedWAction("drive-to-coordinate-depth"),
            "bounded W navigation lost its vehicle-clearance gate");
        Check(!VehicleClearanceActionPolicy.IsSupportedWAction("direct-maneuver") &&
              !VehicleClearanceActionPolicy.IsSupportedWAction("sensor-frame") &&
              !VehicleClearanceActionPolicy.IsSupportedWAction(""),
            "unsupported operation gained access to the W world-data clearance producer");
    }

    private static void SuspensionCalibrationIsBoundedAndReversible()
    {
        var ids = new long[] { 102601932682680356, 137181966790677954,
            141177257262231226, 104326076815143335 };
        Check(SuspensionCalibrationPolicy.HasExactBindings(73396920176713659,
                73396920176713659, 109757373872418233, 109757373872418233, ids,
                new long[] { 104326076815143335, 141177257262231226,
                    137181966790677954, 102601932682680356 }),
            "exact W binding failed when the same four suspensions were enumerated in a different order");
        Check(!SuspensionCalibrationPolicy.HasExactBindings(73396920176713659,
                777, 109757373872418233, 109757373872418233, ids, ids) &&
              !SuspensionCalibrationPolicy.HasExactBindings(73396920176713659,
                73396920176713659, 109757373872418233, 109757373872418233,
                ids, new long[] { ids[0], ids[1], ids[2], 42 }),
            "calibration accepted a mismatched grid or suspension");
        var baseline = new List<SuspensionCalibrationPolicy.SuspensionSetting>();
        for (var i = 0; i < ids.Length; i++)
            baseline.Add(new SuspensionCalibrationPolicy.SuspensionSetting(ids[i], 20 + i, -0.1, false));
        Check(SuspensionCalibrationPolicy.CanBegin(true, true, true, baseline) &&
              !SuspensionCalibrationPolicy.CanBegin(true, false, true, baseline) &&
              !SuspensionCalibrationPolicy.CanBegin(true, true, false, baseline),
            "calibration did not require exact stationary, braked readiness");
        Check(!SuspensionCalibrationPolicy.RequiresReversiblePrecondition(baseline) &&
              SuspensionCalibrationPolicy.RequiresReversiblePrecondition(
                  ids.Select(id => new SuspensionCalibrationPolicy.SuspensionSetting(id, 100, -0.32, true)).ToList()) &&
              !SuspensionCalibrationPolicy.RequiresReversiblePrecondition(
                  ids.Take(3).Select(id => new SuspensionCalibrationPolicy.SuspensionSetting(id, 100, -0.32, true)).ToList()),
            "the bounded calibration precondition must apply only when all four exact settings start at maximum strength");
        Check(SuspensionCalibrationPolicy.CanHostApprove(true, true, true, true, true, true,
                  true, true, 0.02, 0.01) &&
              !SuspensionCalibrationPolicy.CanHostApprove(false, true, true, true, true, true,
                  true, true, 0, 0) &&
              !SuspensionCalibrationPolicy.CanHostApprove(true, false, true, true, true, true,
                  true, true, 0, 0) &&
              !SuspensionCalibrationPolicy.CanHostApprove(true, true, true, true, true, true,
                  false, true, 0, 0) &&
              !SuspensionCalibrationPolicy.CanHostApprove(true, true, true, true, true, true,
                  true, true, 0.031, 0) &&
              !SuspensionCalibrationPolicy.CanHostApprove(true, true, true, true, false, true,
                  true, true, 0, 0),
            "host calibration approval was not exact-bound, braked, neutral, operator-free, and stationary");
        Check(SuspensionCalibrationPolicy.TryNextStrength(20, 0, out var next) && next == 45 &&
              SuspensionCalibrationPolicy.TryNextStrength(90, 0, out next) && next == 100 &&
              !SuspensionCalibrationPolicy.TryNextStrength(100, 0, out next) &&
              !SuspensionCalibrationPolicy.TryNextStrength(double.NaN, 0, out next),
            "incremental strength step exceeded its bound or treated maximum strength as extension");
        Check(SuspensionCalibrationPolicy.IsStableSample(0.02, 0.01, 0.05) &&
              !SuspensionCalibrationPolicy.IsStableSample(0.04, 0, 0) &&
              !SuspensionCalibrationPolicy.IsStableSample(0.01, 0.02, 0),
            "settling accepted excessive speed or drift");
        Check(SuspensionCalibrationPolicy.IsHostStationaryPoseSample(0.01, 0.005, 0.5) &&
              !SuspensionCalibrationPolicy.IsHostStationaryPoseSample(0.016, 0, 0.5) &&
              !SuspensionCalibrationPolicy.IsHostStationaryPoseSample(0.01, 0, 0.25) &&
              !SuspensionCalibrationPolicy.IsHostStationaryPoseSample(0.01, 0.13, 0.5) &&
              !SuspensionCalibrationPolicy.IsHostStationaryPoseSample(0.01, 0, 1.6),
            "host stationary pose sampling did not preserve drift, speed, orientation, and window bounds");
        Check(SuspensionCalibrationPolicy.IsStablePoseSample(0.0015, 0.001, 0.167) &&
              !SuspensionCalibrationPolicy.IsStablePoseSample(0.006, 0, 0.167) &&
              !SuspensionCalibrationPolicy.IsStablePoseSample(0.016, 0, 1.0) &&
              !SuspensionCalibrationPolicy.IsStablePoseSample(0.001, 0.13, 0.167) &&
              !SuspensionCalibrationPolicy.IsStablePoseSample(0.001, 0, 1.6),
            "calibration settling did not derive the same speed bound from measured pose intervals");
        Check(!SuspensionCalibrationPolicy.HasStationaryStart(2) &&
              SuspensionCalibrationPolicy.HasStationaryStart(3) &&
              SuspensionCalibrationPolicy.MaximumStartupSettleTicks == 600,
            "calibration began before three stationary samples or waited without a bound");
        Check(SuspensionCalibrationPolicy.IsSafeStep(0, 0.2, 0.1, 0) &&
              !SuspensionCalibrationPolicy.IsSafeStep(0, 0.26, 0, 0) &&
              !SuspensionCalibrationPolicy.IsSafeStep(0, 0, 0.13, 0),
            "step stability guard accepted an excessive chassis displacement or tilt");
        Check(SuspensionCalibrationPolicy.SettingsMatch(baseline, baseline, 0) &&
              !SuspensionCalibrationPolicy.SettingsMatch(baseline,
                  new List<SuspensionCalibrationPolicy.SuspensionSetting> {
                      baseline[0], baseline[1], baseline[2],
                      new SuspensionCalibrationPolicy.SuspensionSetting(ids[3], 99, -0.1, false) }, 0.01),
            "settings restoration readback did not detect a changed wheel setting");
    }

    private static void VehicleGeometryEvidenceCombinesAllChannels()
    {
        var evidence = new VehicleGeometryEvidence
        {
            BodyStatus = VehicleClearanceStatus.Traversable,
            WheelStatus = VehicleClearanceStatus.Traversable,
            GroundStatus = VehicleClearanceStatus.Unknown,
            StoppingDistanceMeters = 0.5
        };
        Check(VehicleGeometryEvidencePolicy.Combine(evidence) == VehicleClearanceStatus.Unknown,
            "clear body and wheels hid unknown ground support");
        evidence.GroundStatus = VehicleClearanceStatus.Traversable;
        Check(VehicleGeometryEvidencePolicy.Combine(evidence) == VehicleClearanceStatus.Traversable,
            "complete body, wheel, support, and stop evidence did not combine");
        evidence.WheelStatus = VehicleClearanceStatus.Blocked;
        Check(VehicleGeometryEvidencePolicy.Combine(evidence) == VehicleClearanceStatus.Blocked,
            "wheel obstruction was overridden by successful body and ground channels");
        evidence.WheelStatus = VehicleClearanceStatus.Traversable;
        evidence.StoppingDistanceMeters = double.NaN;
        Check(VehicleGeometryEvidencePolicy.Combine(evidence) == VehicleClearanceStatus.Unknown,
            "missing stopping-distance bound was accepted");
    }

    private static void WheelFootprintRequiresVerifiedBounds()
    {
        var wheel = new WheelFootprintEvidence
        {
            SuspensionBlockId = 301, WheelGridId = 302,
            CenterInReferenceFrame = new TripwireVector3(0, -0.5, 1),
            WheelAxisInReferenceFrame = new TripwireVector3(1, 0, 0),
            CenterVerified = true, AxisVerified = true, TireDimensionsVerified = true,
            TireWidthMeters = 0.4, TireRadiusMeters = 0.6,
            SteeringBoundsVerified = true, MaximumSteeringRadians = 0.5,
            SuspensionBoundsVerified = true, SuspensionTravelMeters = 0.2,
            DimensionSource = "synthetic verified dimension record"
        };
        Check(wheel.IsCollisionBounded && wheel.SteeringSweepLateralHalfSpanMeters > wheel.TireWidthMeters / 2,
            "steered tire envelope did not grow beyond its unsteered half-width");
        Check(wheel.ConservativeCollisionRadiusMeters > wheel.TireRadiusMeters,
            "suspension travel and tire width were omitted from the conservative wheel radius");
        wheel.TireDimensionsVerified = false;
        Check(!wheel.IsCollisionBounded && double.IsNaN(wheel.SteeringSweepLateralHalfSpanMeters),
            "unverified tire dimensions were treated as a bounded collision footprint");
        wheel.TireDimensionsVerified = true;
        wheel.SuspensionBoundsVerified = false;
        Check(!wheel.IsCollisionBounded, "unverified suspension travel was accepted");
    }

    private static void TripwireIncludesSeparateWheelFootprints()
    {
        var body = new AgentWireframeModel
        {
            AgentId = "body-wheel-passage", ReferenceEntityId = 1003,
            SourceSnapshotComplete = true, AssemblyInventoryComplete = true
        };
        body.Blocks.Add(WireframeBox(1, 1, "chassis", 0, 0, 0, 0.2, 0.2, 0.2));
        var bodyOnly = TripwireVehicleEnvelope.FromWireframe(body, true, true, 0,
            true, 0, 0, "body-only-v1");
        var wheels = new List<WheelFootprintEvidence>
        {
            new WheelFootprintEvidence
            {
                SuspensionBlockId = 10, WheelGridId = 20,
                CenterInReferenceFrame = new TripwireVector3(0, -0.4, 0),
                WheelAxisInReferenceFrame = new TripwireVector3(1, 0, 0),
                CenterVerified = true, AxisVerified = true, TireDimensionsVerified = true,
                TireWidthMeters = 0.2, TireRadiusMeters = 0.35,
                SteeringBoundsVerified = true, MaximumSteeringRadians = 0,
                SuspensionBoundsVerified = true, SuspensionTravelMeters = 0,
                DimensionSource = "synthetic verified test geometry"
            }
        };
        wheels.Add(new WheelFootprintEvidence
        {
            SuspensionBlockId = 11, WheelGridId = 21,
            CenterInReferenceFrame = new TripwireVector3(0, 0.4, 0),
            WheelAxisInReferenceFrame = new TripwireVector3(1, 0, 0),
            CenterVerified = true, AxisVerified = true, TireDimensionsVerified = true,
            TireWidthMeters = 0.2, TireRadiusMeters = 0.35,
            SteeringBoundsVerified = true, MaximumSteeringRadians = 0,
            SuspensionBoundsVerified = true, SuspensionTravelMeters = 0,
            DimensionSource = "synthetic verified test geometry"
        });
        var combined = TripwireVehicleEnvelope.FromWireframeWithWheelFootprints(
            body, wheels, true, 0, 0, "body-and-wheels-v1");
        Check(bodyOnly != null && combined != null &&
              combined.BoundingRadiusMeters > bodyOnly.BoundingRadiusMeters,
            "verified tire width/protrusion did not extend the vehicle-wide tripwire envelope");
        var bodyInput = TripwireInput(TripwirePath((0, 0, 0), (1, 0, 0)), bodyOnly.BoundingRadiusMeters);
        bodyInput.Observation.Obstacles.Add(TripwireObstacleBox("passage-wall", 0.5, 0.7, -2, 0.8, 1.0, 2));
        Check(VehicleAwareClearancePolicy.Evaluate(bodyInput).Status == VehicleClearanceStatus.Traversable,
            "chassis-only body did not fit the synthetic passage");
        bodyInput.Envelope = combined;
        Check(VehicleAwareClearancePolicy.Evaluate(bodyInput).Status == VehicleClearanceStatus.Blocked,
            "the same passage failed to account for tire width and lateral protrusion");
    }

    private static void ScanDownEvidenceRequiresCandidateCoverage()
    {
        var binding = new TripwireBinding
        {
            RunId = "scan-run", SessionId = "scan-session", FixtureId = "scan-fixture",
            Instance = "scan-instance", GridId = 1001, ControllerId = 1002
        };
        var scan = new ScanDownEvidence
        {
            Source = "synthetic-only", Binding = binding, CapturedTick = 10,
            ReferenceEntityId = 1003, ReferencePosition = new TripwireVector3(0, 0, 0),
            DownwardRayCount = 4, OriginsAndDirectionsVerified = true,
            TerrainHitsClassified = true, WheelPatchesCovered = true,
            CandidatePathCovered = false, SupportContinuous = true, SlopeAndDropoffBounded = true
        };
        Check(VehicleGeometryEvidencePolicy.ValidateScanDown(scan, binding, 1003,
                new TripwireVector3(0, 0, 0), 10, 5) == VehicleClearanceStatus.Unknown,
            "current-pose downward samples established future-path support");
        scan.CandidatePathCovered = true;
        scan.CapturedTick = 1;
        Check(VehicleGeometryEvidencePolicy.ValidateScanDown(scan, binding, 1003,
                new TripwireVector3(0, 0, 0), 10, 5) == VehicleClearanceStatus.Unknown,
            "stale scan-down evidence was accepted");
        scan.CapturedTick = 10;
        scan.Binding = new TripwireBinding
        {
            RunId = "other-run", SessionId = "scan-session", FixtureId = "scan-fixture",
            Instance = "scan-instance", GridId = 1001, ControllerId = 1002
        };
        Check(VehicleGeometryEvidencePolicy.ValidateScanDown(scan, binding, 1003,
                new TripwireVector3(0, 0, 0), 10, 5) == VehicleClearanceStatus.Unknown,
            "cross-run scan-down evidence was accepted");
    }

    private static void GroundClearanceKeepsSampleGapsUnknown()
    {
        var observation = GroundObservation();
        var result = GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 7, 1003,
            new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1),
            new TripwireVector3(0, 1, 0), 10, 5);
        Check(result.EvidenceClass == GroundClearanceEvidenceClass.MeasuredLocalSeparation &&
              Math.Abs(result.MinimumMeasuredSeparationMeters - 1.0) < 0.001 &&
              result.Status == VehicleClearanceStatus.Unknown,
            "finite point rays were promoted to continuous ground clearance: " + result.EvidenceClass + ", " +
            result.Status + ", " + result.MinimumMeasuredSeparationMeters + ", " + result.Reason);
        Check(VehicleGeometryEvidencePolicy.Combine(GroundClearanceEvidencePolicy.ApplyToTripwire(
                  new VehicleGeometryEvidence
                  {
                      BodyStatus = VehicleClearanceStatus.Traversable,
                      WheelStatus = VehicleClearanceStatus.Traversable,
                      StoppingDistanceMeters = 1
                  }, result)) == VehicleClearanceStatus.Unknown,
            "unknown body ground evidence was not required by the existing tripwire combiner");
        observation.BodySamples[0].HitPointWorld = new TripwireVector3(0, 0.95, 0);
        result = GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 7, 1003,
            new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1),
            new TripwireVector3(0, 1, 0), 10, 5);
        Check(result.Status == VehicleClearanceStatus.Blocked,
            "measured clearance below the required margin did not block");
    }

    private static void LandGeometryTapeMeasureRefinesBoundary()
    {
        const double actualGap = 0.7292522856;
        const double radius = 0.025;
        var result = LandGeometryTapeMeasurePolicy.Measure(actualGap, radius, 0.005, 16,
            delegate(double centerDistance, double probeRadius, out bool overlaps, out string reason)
            {
                overlaps = centerDistance + probeRadius >= actualGap;
                reason = "synthetic exact sphere overlap";
                return true;
            });
        Check(result.Status == LandGeometryMeasurementStatus.Measured &&
              result.ClearanceLowerBoundMeters <= actualGap && result.ClearanceUpperBoundMeters >= actualGap &&
              Math.Abs(result.ClearanceEstimateMeters - actualGap) <= 0.005 &&
              result.NumericalUncertaintyMeters <= 0.005 && result.QueryCount <= 18,
            "sphere radius was not added to the refined center boundary or the boundary bracket was not conservative");

        Check(LandGeometryTapeMeasurePolicy.TryGetProbeCenterWorld(
                  new TripwireVector3(10, -2, 4), new TripwireVector3(0, 0, 2), 3,
                  out var center) && center.DistanceTo(new TripwireVector3(10, -2, 7)) < 1e-9,
            "world-space probe center did not normalize and apply the requested direction and distance");

        var chassis = new HashSet<long> { 10, 11, 12 };
        var wheels = new HashSet<long> { 11 };
        Check(LandGeometryTapeMeasurePolicy.IsChassisCollisionEntity(10, chassis, wheels) &&
              !LandGeometryTapeMeasurePolicy.IsChassisCollisionEntity(11, chassis, wheels) &&
              !LandGeometryTapeMeasurePolicy.IsChassisCollisionEntity(99, chassis, wheels) &&
              !LandGeometryTapeMeasurePolicy.IsChassisCollisionEntity(0, chassis, wheels),
            "collision filtering admitted a wheel or unrelated entity into chassis clearance");

        var noHit = LandGeometryTapeMeasurePolicy.Measure(0.7, radius, 0.005, 16,
            delegate(double centerDistance, double probeRadius, out bool overlaps, out string reason)
            {
                overlaps = false;
                reason = "no chassis hit";
                return true;
            });
        Check(noHit.Status == LandGeometryMeasurementStatus.Unknown &&
              double.IsNaN(noHit.ClearanceEstimateMeters),
            "a no-hit sphere query was treated as a clearance measurement");

        var queryFailure = LandGeometryTapeMeasurePolicy.Measure(0.7, radius, 0.005, 16,
            delegate(double centerDistance, double probeRadius, out bool overlaps, out string reason)
            {
                overlaps = false;
                reason = "query unavailable";
                return centerDistance == 0;
            });
        Check(queryFailure.Status == LandGeometryMeasurementStatus.Unknown &&
              queryFailure.Reason.Contains("bracket query failed"),
            "a failed collision query was converted into a successful boundary result");

        var originOverlap = LandGeometryTapeMeasurePolicy.Measure(0.01, radius, 0.005, 16,
            delegate(double centerDistance, double probeRadius, out bool overlaps, out string reason)
            {
                overlaps = true;
                reason = "overlap";
                return true;
            });
        Check(originOverlap.Status == LandGeometryMeasurementStatus.ProbeOverlapsAtOrigin &&
              originOverlap.ClearanceUpperBoundMeters == radius,
            "origin overlap failed to preserve a conservative clearance upper bound");

        var mismatch = LandGeometryTapeMeasurePolicy.Measure(0.7, radius, 0.005, 16,
            delegate(double centerDistance, double probeRadius, out bool overlaps, out string reason)
            {
                overlaps = centerDistance + probeRadius >= 0.5;
                reason = "overlap differs from ray";
                return true;
            });
        Check(mismatch.Status == LandGeometryMeasurementStatus.Unknown &&
              mismatch.Reason.Contains("disagree"),
            "disagreement between point ray and physical sphere query was hidden");

        Check(Math.Abs(LandGeometryTapeMeasurePolicy.Median(new[] { 0.2, 0.7, 1.1, 2.0 }) - 0.9) < 1e-9,
            "sample distribution median is incorrect");
    }

    private static void GroundClearanceSelectsGravityFacingUnderside()
    {
        // Projections are measured along a vector pointing toward ground, so the
        // larger projection is the lower corner. This catches accidentally
        // sampling the vehicle's upper side as underbody clearance.
        Check(GroundClearanceEvidencePolicy.IsMoreDownwardProjection(1.25, 0.75),
            "gravity-facing lower corner was not selected");
        Check(GroundClearanceEvidencePolicy.IsMoreDownwardProjection(0.75, double.NegativeInfinity),
            "first finite corner did not initialize the underside projection");
        Check(!GroundClearanceEvidencePolicy.IsMoreDownwardProjection(0.75, 1.25),
            "upper corner replaced the known lower corner");
        Check(!GroundClearanceEvidencePolicy.IsMoreDownwardProjection(double.NaN, 0.75) &&
              !GroundClearanceEvidencePolicy.IsMoreDownwardProjection(1.25, double.PositiveInfinity),
            "non-finite projection was accepted as underside geometry");
    }

    private static void ClearanceDiagnosticsRemainIndependent()
    {
        Check(LandClearanceDiagnosticPolicy.ShouldCollectWheelSupport(
                  VehicleClearanceStatus.Blocked, 24, 1024) &&
              LandClearanceDiagnosticPolicy.ShouldCollectWheelSupport(
                  VehicleClearanceStatus.Unknown, 24, 1024),
            "a chassis failure suppressed independent stationary wheel-support queries");
        Check(!LandClearanceDiagnosticPolicy.ShouldCollectWheelSupport(
                  VehicleClearanceStatus.Blocked, 1024, 1024) &&
              !LandClearanceDiagnosticPolicy.ShouldCollectWheelSupport(
                  VehicleClearanceStatus.Blocked, -1, 1024),
            "wheel-support diagnostics exceeded or accepted an invalid query budget");
        Check(LandClearanceDiagnosticPolicy.MergeEvidenceStatus(
                  VehicleClearanceStatus.Blocked, VehicleClearanceStatus.Traversable) ==
                  VehicleClearanceStatus.Blocked &&
              LandClearanceDiagnosticPolicy.MergeEvidenceStatus(
                  VehicleClearanceStatus.Unknown, VehicleClearanceStatus.Traversable) ==
                  VehicleClearanceStatus.Unknown,
            "independent wheel diagnostics weakened the chassis safety result");
    }

    private static void ExactUnderbodyClearanceRequiresConservativeMargin()
    {
        double bound;
        double signedSeparation;
        Check(GroundClearanceEvidencePolicy.TryMeasureSignedSeparationAlongUp(
                  new TripwireVector3(7657.481530955532, 8746.414968777612, -16172.209604899916),
                  new TripwireVector3(7657.201641198721, 8746.412193886477, -16171.536807462438),
                  new TripwireVector3(0.3738040030002594, 0.0031281113624572754, -0.9275023341178894),
                  out signedSeparation) && signedSeparation > 0.5 && signedSeparation < 0.8,
            "body-above-surface W sample produced a negative or implausible signed clearance");
        Check(GroundClearanceEvidencePolicy.ClassifyExactUnderbodyClearance(
                  0.729, 0.25, 0.35, out bound) == VehicleClearanceStatus.Traversable &&
              Math.Abs(bound - 0.379) < 0.001,
            "exact surface gap did not retain its conservative sampled-coverage bound");
        Check(GroundClearanceEvidencePolicy.ClassifyExactUnderbodyClearance(
                  0.55, 0.25, 0.35, out bound) == VehicleClearanceStatus.Unknown,
            "a point measurement inside the uncertainty band was treated as clear");
        Check(GroundClearanceEvidencePolicy.ClassifyExactUnderbodyClearance(
                  0.20, 0.25, 0.35, out bound) == VehicleClearanceStatus.Blocked,
            "measured insufficient body clearance did not block");
        Check(GroundClearanceEvidencePolicy.ClassifyExactUnderbodyClearance(
                  double.NaN, 0.25, 0.35, out bound) == VehicleClearanceStatus.Unknown,
            "invalid exact body clearance was accepted");
        Check(GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                  0.223218, 0.15, true, out bound) == VehicleClearanceStatus.Traversable &&
              Math.Abs(bound - 0.073218) < 0.000001,
            "a measured 0.223 m gap was incorrectly treated as a collision by the retired global 0.25 m gate");
        Check(GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                  0.10, 0.15, true, out bound) == VehicleClearanceStatus.Unknown,
            "positive but insufficient local clearance was mislabeled as a known collision");
        Check(GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                  0, 0.15, true, out bound) == VehicleClearanceStatus.Blocked &&
              GroundClearanceEvidencePolicy.ClassifyLocalCollisionMargin(
                  0.223, 0.15, false, out bound) == VehicleClearanceStatus.Unknown,
            "known contact did not block or missing swept-probe coverage was accepted");
        Check(GroundClearanceEvidencePolicy.IsVerifiedStaticGridClearanceBracket(
                  99675655745061276L,
                  new[] { 99675655745061276L, 99675655745061276L, 99675655745061276L, 99675655745061276L },
                  new[] { true, true, true, true }, new[] { 0.223, 0.224, 0.222, 0.223 }, 0.03, out bound) &&
              Math.Abs(bound - 0.222) < 0.000001 &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticGridClearanceBracket(
                  99675655745061276L,
                  new[] { 99675655745061276L, 99675655745061276L, 99675655745061276L, 99675655745061277L },
                  new[] { true, true, true, true }, new[] { 0.223, 0.224, 0.222, 0.223 }, 0.03, out bound) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticGridClearanceBracket(
                  99675655745061276L,
                  new[] { 99675655745061276L, 99675655745061276L, 99675655745061276L, 99675655745061276L },
                  new[] { true, true, true, true }, new[] { 0.223, 0.224, 0.222, 0.31 }, 0.03, out bound),
            "static-grid seam clearance accepted a different grid, inconsistent plane, or incomplete exact binding");
        Check(GroundClearanceEvidencePolicy.IsVerifiedFlatStaticSupportGrid(
                  true, true, 8746.2, 8746.18, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedFlatStaticSupportGrid(
                  false, true, 8746.2, 8746.18, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedFlatStaticSupportGrid(
                  true, true, 8747.0, 8746.18, 0.05),
            "static-grid obstacle filtering ignored incomplete support lanes or elevated grid geometry");
        Check(GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCell(
                  true, true, true, 8746.2, 8746.18, 8746.2, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCell(
                  true, true, true, 8747.0, 8746.18, 8746.2, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCell(
                  false, true, true, 8746.2, 8746.18, 8746.2, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCell(
                  true, false, true, 8746.2, 8746.18, 8746.2, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCell(
                  true, true, true, 8746.2, 8746.0, 8746.2, 0.05),
            "static support filtering did not omit only cells matching the exact, flat, verified wheel support plane");
        Check(GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCellOnPlane(
                  true, true, true, 0.03, 0.04, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCellOnPlane(
                  true, true, true, 0.08, 0.01, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCellOnPlane(
                  true, true, true, 0.01, 0.08, 0.05) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticSupportCellOnPlane(
                  false, true, true, 0.01, 0.01, 0.05),
            "tilted support-plane filtering accepted raised cells, inconsistent samples, or mixed support");
        Check(GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                  true, true, true, -2.529, 0.01, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                  true, true, true, -0.49, 0.01, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                  false, true, true, -2.529, 0.01, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                  true, false, true, -2.529, 0.01, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                  true, true, false, -2.529, 0.01, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedStaticCellBelowSupportPlane(
                  true, true, true, -2.529, 0.06, 0.5),
            "below-plane obstacle filtering accepted mixed, dynamic, near-plane, or imprecise support evidence");
    }

    private static void ExactBodySurfaceProbeWaitsForUsableSample()
    {
        Check(!ExactBodySurfaceProbePolicy.ShouldAttempt(0, false),
            "missing root grid allowed an exact-body query");
        Check(ExactBodySurfaceProbePolicy.ShouldAttempt(0, true),
            "fresh observation did not begin exact-body sampling");
        Check(ExactBodySurfaceProbePolicy.ShouldAttempt(
                  ExactBodySurfaceProbePolicy.MaximumQueriesPerObservation - 1, true),
            "bounded exact-body batch stopped early");
        Check(!ExactBodySurfaceProbePolicy.ShouldAttempt(
                  ExactBodySurfaceProbePolicy.MaximumQueriesPerObservation, true),
            "exact-body query batch exceeded its per-observation bound");
    }

    private static void GroundClearanceRejectsMismatches()
    {
        var observation = GroundObservation();
        Check(GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 8, 1003,
                  new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1),
                  new TripwireVector3(0, 1, 0), 10, 5).Status == VehicleClearanceStatus.Unknown,
            "geometry revision mismatch was accepted");
        Check(GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 7, 1003,
                  new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1),
                  new TripwireVector3(0, -1, 0), 10, 5).Status == VehicleClearanceStatus.Unknown,
            "incorrect support direction was accepted");
        Check(GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 7, 1003,
                  new TripwireVector3(0.1, 0, 0), new TripwireVector3(0, 0, 1),
                  new TripwireVector3(0, 1, 0), 10, 5).Status == VehicleClearanceStatus.Unknown,
            "pose mismatch was accepted");
        Check(GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 7, 1003,
                  new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1),
                  new TripwireVector3(0, 1, 0), 20, 5).Status == VehicleClearanceStatus.Unknown,
            "stale observation was accepted");
    }

    private static void GroundClearanceClassifiesTerrainSeparately()
    {
        var observation = GroundObservation();
        observation.BodySamples[0].SurfaceKind = GroundSurfaceKind.StaticGrid;
        var result = GroundClearanceEvidencePolicy.Evaluate(observation, observation.Binding, 7, 1003,
            new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1),
            new TripwireVector3(0, 1, 0), 10, 5);
        Check(result.Status == VehicleClearanceStatus.Unknown && result.ValidTerrainSamples == 0,
            "a static grid obstacle was misclassified as terrain clearance");
    }

    private static void GroundClearanceTrajectoryIsBounded()
    {
        var start = GroundObservation();
        var middle = GroundObservation();
        var end = GroundObservation();
        foreach (var observation in new[] { start, middle, end })
        {
            observation.UndersideSampleSetComplete = true;
            observation.PhysicalCollisionEnvelopeVerified = true;
            observation.ContinuousBetweenSamplesBounded = true;
            observation.BetweenSampleUncertaintyMeters = 0.1;
            observation.ContinuousBoundSource = "verified-fixture-bound";
        }
        var input = new GroundClearanceTrajectoryInput
        {
            Binding = start.Binding, GeometryRevision = 7, ReferenceEntityId = 1003,
            CurrentTick = 10, MaximumAgeTicks = 5, RequiredClearanceMeters = 0.2,
            IntermediateConfigurationsIncluded = true, StoppingExtensionIncluded = true,
            BetweenPoseClearanceLossBounded = true, MaximumBetweenPoseClearanceLossMeters = 0.1,
            BetweenPoseBoundSource = "verified-trajectory-bound",
            Poses = new List<GroundClearanceTrajectoryPose>
            {
                GroundTrajectoryPose(start, new TripwireVector3(0, 0, 0), new TripwireVector3(0, 0, 1)),
                GroundTrajectoryPose(middle, new TripwireVector3(1, 0, 0), new TripwireVector3(1, 0, 0)),
                GroundTrajectoryPose(end, new TripwireVector3(1, 0, 1), new TripwireVector3(0, 0, 1))
            }
        };
        var result = GroundClearanceEvidencePolicy.EvaluateTrajectory(input);
        Check(result.Status == VehicleClearanceStatus.Traversable &&
              result.EvidenceClass == GroundClearanceEvidenceClass.ConservativeBound &&
              result.EvaluatedPoseCount == 3 && result.MinimumClearanceBoundMeters > 0.2,
            "complete synthetic candidate/stop envelope did not preserve its explicit conservative bounds");
        input.IntermediateConfigurationsIncluded = false;
        result = GroundClearanceEvidencePolicy.EvaluateTrajectory(input);
        Check(result.Status == VehicleClearanceStatus.Unknown,
            "candidate path was accepted without intermediate configurations");
        input.IntermediateConfigurationsIncluded = true;
        input.StoppingExtensionIncluded = false;
        Check(GroundClearanceEvidencePolicy.EvaluateTrajectory(input).Status == VehicleClearanceStatus.Unknown,
            "candidate path was accepted without stopping-distance extension");
        input.StoppingExtensionIncluded = true;
        input.BetweenPoseClearanceLossBounded = false;
        Check(GroundClearanceEvidencePolicy.EvaluateTrajectory(input).Status == VehicleClearanceStatus.Unknown,
            "discrete trajectory samples were promoted to continuous clearance");
    }

    private static GroundClearanceTrajectoryPose GroundTrajectoryPose(
        GroundClearanceObservation observation, TripwireVector3 position, TripwireVector3 forward)
    {
        observation.ReferencePosition = position;
        observation.ReferenceForward = forward;
        var sample = observation.BodySamples[0];
        sample.BodyPointWorld = position + new TripwireVector3(0, 1, 0);
        sample.HitPointWorld = position;
        return new GroundClearanceTrajectoryPose
        {
            Observation = observation, ReferencePosition = position,
            ReferenceForward = forward, ReferenceUp = new TripwireVector3(0, 1, 0)
        };
    }

    private static GroundClearanceObservation GroundObservation()
    {
        var binding = new TripwireBinding
        {
            RunId = "ground-run", SessionId = "ground-session", FixtureId = "ground-fixture",
            Instance = "ground-instance", GridId = 1001, ControllerId = 1002
        };
        var sample = new GroundClearanceSample
        {
            SampleId = "underside-center", BodyPointWorld = new TripwireVector3(0, 1, 0),
            SupportDirectionTowardGround = new TripwireVector3(0, -1, 0),
            HitPointWorld = new TripwireVector3(0, 0, 0),
            SurfaceNormal = new TripwireVector3(0, 1, 0), SurfaceKind = GroundSurfaceKind.VoxelTerrain,
            HitEntityId = 2001, RayRangeMeters = 2, MaximumAcceptedSeparationMeters = 2,
            Hit = true, NormalVerified = true
        };
        return new GroundClearanceObservation
        {
            Source = "offline-fixture", Binding = binding, GeometryRevision = 7,
            ReferenceEntityId = 1003, ReferencePosition = new TripwireVector3(0, 0, 0),
            ReferenceForward = new TripwireVector3(0, 0, 1), ReferenceUp = new TripwireVector3(0, 1, 0),
            SupportDirectionTowardGround = new TripwireVector3(0, -1, 0), CapturedTick = 10,
            RequiredClearanceMeters = 0.2, BodySamples = new List<GroundClearanceSample> { sample }
        };
    }

    private static void VehicleAssemblyClassificationIsTyped()
    {
        var docked = new VehicleAssemblyMember
        {
            GridEntityId = 401, Role = VehicleAssemblyRole.ConnectorDockedExternal,
            RelationshipVerified = true, MotionParticipationVerified = false, GeometryComplete = true
        };
        Check(VehicleGeometryEvidencePolicy.Classify(docked) == VehicleMembershipStatus.Unknown,
            "connector-docked external grid was silently ignored as a movement constraint");
        docked.MotionParticipationVerified = true;
        Check(VehicleGeometryEvidencePolicy.Classify(docked) == VehicleMembershipStatus.Constrained,
            "verified connector constraint was merged into the body membership");
        var trailer = new VehicleAssemblyMember
        {
            GridEntityId = 402, Role = VehicleAssemblyRole.Trailer,
            RelationshipVerified = true, MotionParticipationVerified = true, GeometryComplete = true
        };
        Check(VehicleGeometryEvidencePolicy.Classify(trailer) == VehicleMembershipStatus.Included,
            "verified motion-participating trailer was omitted");
        trailer.GeometryComplete = false;
        Check(VehicleGeometryEvidencePolicy.Classify(trailer) == VehicleMembershipStatus.Unknown,
            "incomplete trailer geometry was omitted");
    }

    private static void WireframeValidatesAndEscapesInput()
    {
        var model = new AgentWireframeModel { AgentId = "<agent & body>" };
        model.Blocks.Add(WireframeBox(1, 10, "Wheel", 0, 0, 0));
        var result = AgentWireframeRenderer.Render(model, new AgentWireframeSelection[0]);
        Check(result.Svg.Contains("&lt;agent &amp; body&gt;") && !result.Svg.Contains("<agent & body>"),
            "agent metadata was not XML escaped");

        var rejectedColor = false;
        try
        {
            AgentWireframeRenderer.Render(model, new[]
            {
                new AgentWireframeSelection { SubtypeId = "Wheel", Color = "red\" onload=\"bad" }
            });
        }
        catch (ArgumentException) { rejectedColor = true; }
        Check(rejectedColor, "unsafe color value was accepted");

        var rejectedWildcard = false;
        try
        {
            AgentWireframeRenderer.Render(model, new[]
            {
                new AgentWireframeSelection { Color = "#00FF00" }
            });
        }
        catch (ArgumentException) { rejectedWildcard = true; }
        Check(rejectedWildcard, "selector without a block identity was accepted");

        var rejectedMode = false;
        try
        {
            AgentWireframeRenderer.Render(model, new AgentWireframeSelection[0],
                (AgentWireframeVisualizationMode)99);
        }
        catch (ArgumentException exception)
        {
            rejectedMode = exception.GetType() == typeof(ArgumentException);
        }
        Check(rejectedMode, "unsupported visualization mode did not use the game-compatible argument error");
    }

    private static void WireframeCapsGeometry()
    {
        var model = new AgentWireframeModel { AgentId = "cap-test" };
        for (var index = 0; index <= AgentWireframeRenderer.MaximumBlocks; index++)
            model.Blocks.Add(WireframeBox(1, index + 1, "Armor", index, 0, 0));
        var result = AgentWireframeRenderer.Render(model, new AgentWireframeSelection[0]);
        Check(result.Truncated, "over-limit geometry was not marked truncated");
        Check(result.RenderedBlocks > 0 && result.RenderedBlocks <= AgentWireframeRenderer.MaximumBlocks,
            "wireframe renderer exceeded its block cap or rendered no bounded geometry");
        Check(result.Svg.Length <= AgentWireframeRenderer.MaximumSvgCharacters,
            "wireframe exceeded its hard output character bound");
    }

    private static void TripwireBlocksNarrowPassage()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (10, 0, 0)), 1.0);
        input.Observation.Obstacles.Add(TripwireObstacleBox("left-wall", 2, -3, -1.25, 8, 3, -0.75));
        input.Observation.Obstacles.Add(TripwireObstacleBox("right-wall", 2, 0.75, -1.25, 8, 3, -0.75));
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.DecisionTrace != null &&
              result.DecisionTrace.SchemaVersion == VehicleClearanceDecisionTrace.Schema &&
              result.DecisionTrace.Status == "BLOCKED" &&
              result.DecisionTrace.ConflictSegment == result.ConflictSegment &&
              result.DecisionTrace.ObstacleIdentity == result.ObstacleIdentity &&
              result.DecisionTrace.CandidatePath.Count == input.Trajectory.ReferencePath.Count &&
              result.DecisionTrace.ObservedObstacles.Count == input.Observation.Obstacles.Count &&
              result.DecisionTrace.LateralWidthProfileMeasuredSegments > 0 &&
              result.ConflictSegment >= 0 && result.ConflictSegment < result.DecisionTrace.Segments.Count &&
              double.IsNaN(result.DecisionTrace.Segments[result.ConflictSegment].AvailableWidthLowerBoundMeters) == false,
            "clearance trace did not preserve the authoritative blocked decision and its measured station width");
        var jsonTrace = result.DecisionTrace.ToJson();
        var traceFixturePath = Environment.GetEnvironmentVariable("VOIDWRIGHT_TRACE_FIXTURE_PATH");
        if (!string.IsNullOrWhiteSpace(traceFixturePath))
            File.WriteAllText(traceFixturePath, jsonTrace);
        Check(jsonTrace.Contains("\"status\":\"BLOCKED\"") &&
              jsonTrace.Contains("\"obstacleIdentity\":\"left-wall\"") &&
              jsonTrace.Contains("\"globalPlannerPlanId\":\"UNKNOWN: no same-run global plan context was attached\"") &&
              result.DecisionTrace.LateralWidthProfileStatus != "UNKNOWN" &&
              jsonTrace.Contains("\"lateralWidthProfile\":{\"status\":\"" +
                  result.DecisionTrace.LateralWidthProfileStatus + "\"") &&
              jsonTrace.Contains("\"envelopeKnown\":true") &&
              jsonTrace.Contains("\"maximumUpProjectionMeters\":null") &&
              jsonTrace.Contains("\"candidatePath\":["),
            "JSON trace export omitted evaluator classification, envelope, obstacle, path, or measured width profile");
        result.DecisionTrace.GlobalPlannerPlanId = "run:plan:7";
        result.DecisionTrace.GlobalPlannerInputId = "run:input:3";
        result.DecisionTrace.GlobalPlannerMapSnapshotId = "run:map:99:tick:20";
        result.DecisionTrace.GlobalPlannerStatus = "FOUND";
        result.DecisionTrace.GlobalPlannerRelation = "same-run cached global-plan context only";
        result.DecisionTrace.GlobalPlannerTargetKnown = true;
        result.DecisionTrace.GlobalPlannerTargetWorld = new TripwireVector3(8, 0, 9);
        var linkedJson = result.DecisionTrace.ToJson();
        using (var document = JsonDocument.Parse(linkedJson))
        {
            var linked = document.RootElement;
            Check(linked.GetProperty("globalPlannerPlanId").GetString() == "run:plan:7" &&
                  linked.GetProperty("globalPlannerInputId").GetString() == "run:input:3" &&
                  linked.GetProperty("globalPlannerMapSnapshotId").GetString() == "run:map:99:tick:20" &&
                  linked.GetProperty("globalPlannerTargetWorld").GetProperty("x").GetDouble() == 8,
                "global planner context linkage was not preserved in the evaluator trace");
        }
        using (var document = JsonDocument.Parse(jsonTrace))
            Check(document.RootElement.GetProperty("observedObstacles")[0]
                    .GetProperty("bounds").GetProperty("min").GetProperty("x").GetDouble() == 2,
                "JSON trace obstacle bounds did not preserve the evaluator input coordinate");
        Check(result.Status == VehicleClearanceStatus.Blocked &&
              result.ReasonCode == "swept_envelope_intersects_obstacle",
            "centerline-clear narrow passage was treated as traversable for the full vehicle envelope");
    }

    private static void TripwireBlocksBetweenRays()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (10, 0, 0)), 0.5);
        input.Observation.Source = "synthetic obstacle surface between neighboring sensor rays";
        var betweenRays = TripwireObstacleBox("between-rays", 4.8, -0.2, -0.2, 5.2, 0.2, 0.2);
        betweenRays.MaximumUpProjectionMeters = 2.25;
        input.Observation.Obstacles.Add(betweenRays);
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Blocked && result.ObstacleIdentity == "between-rays" &&
              result.Summary.Contains("obstacle=between-rays") && result.Summary.Contains("bounds=[") &&
              result.Summary.Contains("maximumUpProjectionM=2.25"),
            "known obstacle volume between the sensor rays was missed or its bounds and gravity-relative height were omitted");

        var raysOnly = TripwireInput(TripwirePath((0, 0, 0), (10, 0, 0)), 0.5);
        raysOnly.Observation.ObservedFreeVolumes.Clear();
        result = VehicleAwareClearancePolicy.Evaluate(raysOnly);
        Check(result.Status == VehicleClearanceStatus.Unknown,
            "absence of hits between finite rays was incorrectly converted into observed free volume");
    }

    private static void TripwireUsesRotatedCollisionCellBounds()
    {
        const double half = 0.5;
        var cosine = Math.Sqrt(0.5);
        var sine = cosine;
        var obstacle = new TripwireObstacle
        {
            Identity = "rotated-static-cell",
            Bounds = TripwireBoundsBox("rotated-static-cell",
                -Math.Sqrt(0.5), -Math.Sqrt(0.5), -half,
                Math.Sqrt(0.5), Math.Sqrt(0.5), half)
        };
        foreach (var x in new[] { -half, half })
        foreach (var y in new[] { -half, half })
        foreach (var z in new[] { -half, half })
            obstacle.WorldCorners.Add(new TripwireVector3(
                cosine * x - sine * y, sine * x + cosine * y, z));

        var outsideActualCell = TripwireInput(
            TripwirePath((0.75, 0.75, -0.2), (0.75, 0.75, 0.2)), 0.1);
        outsideActualCell.Observation.Obstacles.Add(obstacle);
        var result = VehicleAwareClearancePolicy.Evaluate(outsideActualCell);
        var orientedEvidence = result.DecisionTrace.Segments[0];
        var expectedOrientedDistance = 0.75 * Math.Sqrt(2.0) - half;
        Check(result.Status == VehicleClearanceStatus.Traversable &&
              Math.Abs(orientedEvidence.CenterlineToObstacleDistanceMeters - expectedOrientedDistance) < 1e-9 &&
              Math.Abs(orientedEvidence.CenterlineToEnvelopeClearanceMeters -
                  (expectedOrientedDistance - orientedEvidence.RequiredHalfWidthMeters)) < 1e-9,
            "the rotated cell's exact centerline distance or residual envelope margin was incorrect");

        var touchingActualCell = TripwireInput(
            TripwirePath((0.3, 0.3, -0.2), (0.3, 0.3, 0.2)), 0.1);
        touchingActualCell.Observation.Obstacles.Add(obstacle);
        result = VehicleAwareClearancePolicy.Evaluate(touchingActualCell);
        Check(result.Status == VehicleClearanceStatus.Blocked &&
              result.ReasonCode == "swept_envelope_intersects_obstacle",
            "the oriented collision cell or its conservative vehicle margin was missed");
    }

    private static void TripwireSegmentBoxDistanceMatchesDenseReference()
    {
        var random = new Random(0x5A17);
        const int geometryCases = 24;
        const int subdivisions = 8192;
        for (var caseIndex = 0; caseIndex < geometryCases; caseIndex++)
        {
            Func<double, double, double> sampleCoordinate = (minimum, maximum) =>
                minimum + random.NextDouble() * (maximum - minimum);
            var start = new TripwireVector3(sampleCoordinate(-5, 5), sampleCoordinate(-5, 5), sampleCoordinate(-5, 5));
            var end = new TripwireVector3(sampleCoordinate(-5, 5), sampleCoordinate(-5, 5), sampleCoordinate(-5, 5));
            if (start.DistanceTo(end) < 0.5) end = end + new TripwireVector3(1, 0, 0);
            var center = new TripwireVector3(sampleCoordinate(-4, 4), sampleCoordinate(-4, 4), sampleCoordinate(-4, 4));
            var halfX = sampleCoordinate(0.05, 1.5);
            var halfY = sampleCoordinate(0.05, 1.5);
            var halfZ = sampleCoordinate(0.05, 1.5);
            var bounds = TripwireBoundsBox("distance-reference-" + caseIndex,
                center.X - halfX, center.Y - halfY, center.Z - halfZ,
                center.X + halfX, center.Y + halfY, center.Z + halfZ);
            var input = TripwireInput(TripwirePath(
                (start.X, start.Y, start.Z), (end.X, end.Y, end.Z)), 0.05);
            input.Observation.Obstacles.Add(new TripwireObstacle
            {
                Identity = bounds.Identity,
                Bounds = bounds
            });
            var decision = VehicleAwareClearancePolicy.Evaluate(input);
            var reported = decision.DecisionTrace.Segments[0].CenterlineToObstacleDistanceMeters;
            var denseMinimum = double.PositiveInfinity;
            for (var sample = 0; sample <= subdivisions; sample++)
            {
                var t = sample / (double)subdivisions;
                var point = start + (end - start) * t;
                var dx = Math.Max(0, Math.Max(bounds.Minimum.X - point.X, point.X - bounds.Maximum.X));
                var dy = Math.Max(0, Math.Max(bounds.Minimum.Y - point.Y, point.Y - bounds.Maximum.Y));
                var dz = Math.Max(0, Math.Max(bounds.Minimum.Z - point.Z, point.Z - bounds.Maximum.Z));
                denseMinimum = Math.Min(denseMinimum, Math.Sqrt(dx * dx + dy * dy + dz * dz));
            }
            var samplingBound = start.DistanceTo(end) / (2.0 * subdivisions) + 1e-9;
            Check(!double.IsNaN(reported) && !double.IsInfinity(reported) &&
                  Math.Abs(reported - denseMinimum) <= samplingBound,
                "exact segment-to-box distance diverged from the bounded dense reference on case " + caseIndex);
        }
    }

    private static void TripwireCoversTurningOverhang()
    {
        var path = TripwirePath((0, 0, 0), (0, 0, 4), (4, 0, 4));
        var input = TripwireInput(path, 2.0);
        input.Observation.Obstacles.Add(TripwireObstacleBox("outside-chassis-centerline", 1.7, -0.2, 1.8, 2.1, 0.2, 2.2));
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Blocked && result.ConflictSegment >= 0,
            "turning envelope failed to include an overhanging body corner");
    }

    private static void TripwireReverseNeedsObservedSpace()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (-5, 0, 0)), 0.5);
        input.Observation.ObservedFreeVolumes.Clear();
        input.Observation.ObservedFreeVolumes.Add(TripwireBoundsBox("forward-only-observation", -1, -1, -1, 8, 1, 1));
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.UnknownRegions.Exists(region => region.Contains("outside observed-clear space")),
            "unobserved reverse space was treated as clear");
    }

    private static void TripwireRequiresWheelSupport()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5);
        input.Observation.ContinuousWheelSupportVerified = false;
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.ReasonCode == "wheel_support_unverified" &&
              !VehicleAwareClearancePolicy.IsMotionPermitted(result),
            "obstacle-free volume was accepted without wheel contact support evidence");
    }

    private static void CorridorProfilerDecisionFixtures()
    {
        var output = Environment.GetEnvironmentVariable("VOIDWRIGHT_TRACE_FIXTURE_DIR");
        Action<string, VehicleClearanceInput, VehicleClearanceStatus> check = (name, input, expected) =>
        {
            var decision = VehicleAwareClearancePolicy.Evaluate(input);
            Check(decision.Status == expected, name + " fixture classification drifted: " + decision.Status);
            if (!string.IsNullOrWhiteSpace(output))
            {
                Directory.CreateDirectory(output);
                File.WriteAllText(Path.Combine(output, name + ".json"), decision.DecisionTrace.ToJson());
            }
        };
        check("traversable", TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5), VehicleClearanceStatus.Traversable);

        var narrow = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        narrow.Observation.ObservedFreeVolumes.Clear();
        narrow.Observation.ObservedFreeVolumes.Add(TripwireBoundsBox("narrow-observed-free", -0.62,-0.62,-0.62, 2.62,0.62,0.62));
        check("narrow-valid", narrow, VehicleClearanceStatus.Traversable);
        var narrowTrace = VehicleAwareClearancePolicy.Evaluate(narrow).DecisionTrace;
        Check(narrowTrace.LateralWidthProfileStatus == "LOWER_BOUND" &&
              narrowTrace.LateralWidthProfileMeasuredSegments == narrowTrace.Segments.Count &&
              narrowTrace.Segments[0].AvailableLeftMeters == 0.62 &&
              narrowTrace.Segments[0].AvailableRightMeters == 0.62 &&
              narrowTrace.Segments[0].AvailableWidthLowerBoundMeters == 1.24 &&
              narrowTrace.LateralWidthProfile.Contains("not physical corridor-wall locations"),
            "measured observed-free bounds were not represented as an explicitly qualified width lower bound");

        var nearSide = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        nearSide.Observation.Obstacles.Add(TripwireObstacleBox("near-side-wall", 0.4,-1,-0.8,1.6,1,-0.65));
        check("near-side-wall", nearSide, VehicleClearanceStatus.Traversable);
        var sideDecision = VehicleAwareClearancePolicy.Evaluate(nearSide);
        var sideSegment = sideDecision.DecisionTrace.Segments[0];
        Check(sideDecision.Status == VehicleClearanceStatus.Traversable &&
              sideSegment.ProfileClass == "NARROW" &&
              Math.Abs(Math.Min(sideSegment.AvailableLeftMeters, sideSegment.AvailableRightMeters) - 0.65) < 1e-9 &&
              sideSegment.ClearanceBasis.Contains("projected obstacle bounds"),
            "profile lower bound ignored a known obstacle beside the swept path");

        var incompleteObstacle = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        incompleteObstacle.Observation.Obstacles.Add(new TripwireObstacle
        {
            Identity = "invalid-obstacle-bounds",
            Bounds = new TripwireBounds
            {
                Identity = "invalid-obstacle-bounds",
                Minimum = new TripwireVector3(1, 1, 1),
                Maximum = new TripwireVector3(-1, -1, -1)
            }
        });
        var incompleteDecision = VehicleAwareClearancePolicy.Evaluate(incompleteObstacle);
        Check(incompleteDecision.Status == VehicleClearanceStatus.Unknown &&
              incompleteDecision.DecisionTrace.LateralWidthProfileStatus == "UNKNOWN" &&
              double.IsNaN(incompleteDecision.DecisionTrace.Segments[0].AvailableWidthLowerBoundMeters) &&
              double.IsNaN(incompleteDecision.DecisionTrace.Segments[0].CenterlineToObstacleDistanceMeters) &&
              double.IsNaN(incompleteDecision.DecisionTrace.Segments[0].CenterlineToEnvelopeClearanceMeters),
            "invalid obstacle geometry was skipped while reporting a complete width lower bound");

        var blocked = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        blocked.Observation.Obstacles.Add(TripwireObstacleBox("fixture-wall", 0.8,-0.2,-0.2,1.2,0.2,0.2));
        check("blocked", blocked, VehicleClearanceStatus.Blocked);

        var insufficientWidth = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        insufficientWidth.Observation.ObservedFreeVolumes.Clear();
        insufficientWidth.Observation.ObservedFreeVolumes.Add(
            TripwireBoundsBox("bounded-narrow-passage", -0.62,-0.62,-0.62, 2.62,0.62,0.62));
        insufficientWidth.Observation.Obstacles.Add(
            TripwireObstacleBox("intruding-side-wall", 0.4,-1,-0.55,1.6,1,-0.4));
        check("insufficient-width", insufficientWidth, VehicleClearanceStatus.Blocked);
        var insufficientWidthTrace = VehicleAwareClearancePolicy.Evaluate(insufficientWidth).DecisionTrace;
        Check(insufficientWidthTrace.ConflictSegment == 0 &&
              insufficientWidthTrace.Segments[0].ObstacleIdentity == "intruding-side-wall" &&
              insufficientWidthTrace.Segments[0].AvailableWidthLowerBoundMeters <
                  insufficientWidthTrace.Segments[0].RequiredHalfWidthMeters * 2 &&
              Math.Min(insufficientWidthTrace.Segments[0].LeftMarginMeters,
                  insufficientWidthTrace.Segments[0].RightMarginMeters) < 0,
            "insufficient-width fixture did not retain the exact blocked station and negative evaluator margin");

        var stale = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        stale.CurrentTick = 100; stale.MaximumObservationAgeTicks = 2;
        check("stale-geometry", stale, VehicleClearanceStatus.Unknown);

        var unsupported = TripwireInput(TripwirePath((0,0,0),(2,0,0)), 0.5);
        unsupported.Observation.ContinuousWheelSupportVerified = false;
        check("unknown-support", unsupported, VehicleClearanceStatus.Unknown);
    }

    private static void ClearanceTraceRecorderIsBounded()
    {
        var recorder = new VehicleClearanceDecisionTraceRecorder(
            maximumPayloadBytes: 4096, maximumRecordsPerRun: 3,
            refreshIntervalTicks: 60, minimumPoseShiftMeters: 1.0);
        var trace = new VehicleClearanceDecisionTrace
        {
            RunId = "run", RouteId = "W forward candidate", DecisionId = "decision:1",
            DecisionTick = 10, Status = "TRAVERSABLE", ReasonCode = "swept_volume_and_support_verified",
            LateralWidthProfileStatus = "LOWER_BOUND",
            GlobalPlannerCandidateAlignmentStatus = "ALIGNED",
            GlobalPlannerCandidateAlignmentReason = "synthetic directional comparison",
            GlobalPlannerCandidateHeadingDeltaRadians = 0,
            GlobalPlannerNextWaypointIndex = 1,
            GlobalPlannerNextWaypointKnown = true,
            GlobalPlannerNextWaypointWorld = new TripwireVector3(2, 0, 0)
        };
        trace.CandidatePath.Add(new TripwireVector3(0, 0, 0));
        var first = recorder.TryRecord("run", trace);
        Check(first != null && first.Included && first.Json.Contains("\"schema\":\"" + VehicleClearanceDecisionTrace.Schema + "\""),
            "first evaluator trace was not emitted with its source schema");
        Check(first.Json.Contains("\"globalPlannerCandidateAlignmentStatus\":\"ALIGNED\"") &&
              first.Json.Contains("\"globalPlannerNextWaypointIndex\":1") &&
              first.Json.Contains("\"globalPlannerNextWaypointWorld\":{\"x\":2"),
            "evaluator trace omitted the bounded planner-to-candidate diagnostic fields");
        Check(recorder.TryRecord("run", trace) == null,
            "unchanged trace at a stationary pose was emitted repeatedly");

        trace.DecisionId = "decision:2";
        trace.DecisionTick = 11;
        trace.CandidatePath[0] = new TripwireVector3(0.99, 0, 0);
        Check(recorder.TryRecord("run", trace) == null,
            "trace sampler emitted before reaching its bounded station interval");
        trace.DecisionId = "decision:3";
        trace.CandidatePath[0] = new TripwireVector3(1.0, 0, 0);
        var moved = recorder.TryRecord("run", trace);
        Check(moved != null && moved.Included,
            "trace sampler missed a new route station after the configured pose shift");

        trace.DecisionId = "decision:4";
        trace.Status = "BLOCKED";
        var changed = recorder.TryRecord("run", trace);
        Check(changed != null && changed.Included,
            "trace sampler missed an evaluator decision change at the same station");

        var sizeLimited = new VehicleClearanceDecisionTraceRecorder(maximumPayloadBytes: 1,
            maximumRecordsPerRun: 2);
        trace.RunId = "oversize-run";
        var omitted = sizeLimited.TryRecord("oversize-run", trace);
        Check(omitted != null && !omitted.Included &&
              omitted.OmissionReason == "payload_size_limit" && omitted.PayloadBytes > 1,
            "oversized evaluator trace was emitted or omitted without an explicit size receipt");

        var capped = new VehicleClearanceDecisionTraceRecorder(maximumPayloadBytes: 4096,
            maximumRecordsPerRun: 1);
        trace.RunId = "capped-run";
        trace.Status = "TRAVERSABLE";
        var firstCapped = capped.TryRecord("capped-run", trace);
        trace.CandidatePath[0] = new TripwireVector3(2, 0, 0);
        var budget = capped.TryRecord("capped-run", trace);
        Check(firstCapped != null && firstCapped.Included && budget != null &&
              budget.OmissionReason == "run_record_budget_exhausted" &&
              capped.TryRecord("capped-run", trace) == null,
            "per-run trace budget was not bounded with one omission receipt");
    }

    private static void ClearanceTraceCaptureBoundsEvidence()
    {
        var input = TripwireInput(TripwirePath((0,0,0),(1,0,0)), 0.5);
        for (var i = 0; i < 100; i++)
        {
            input.Trajectory.ReferencePath.Add(new TripwireVector3(i + 2, 0, 0));
            input.Observation.ObservedFreeVolumes.Add(
                TripwireBoundsBox("free-" + i, -100, -100, -100, 100, 100, 100));
            input.Observation.Obstacles.Add(TripwireObstacleBox("obstacle-" + i,
                i + 100, -1, -1, i + 101, 1, 1));
        }
        var decision = new VehicleClearanceResult
        {
            Status = VehicleClearanceStatus.Traversable,
            Candidate = "bounded-trace-fixture",
            WheelSupportStatus = VehicleClearanceStatus.Traversable
        };
        for (var i = 0; i < 100; i++)
        {
            decision.UnknownRegions.Add("unknown-region-" + i);
            decision.SegmentEvidence.Add(new VehicleClearanceSegmentEvidence
            {
                Index = i, Start = new TripwireVector3(i, 0, 0), End = new TripwireVector3(i + 1, 0, 0),
                StationStartMeters = i, StationEndMeters = i + 1,
                Status = "TRAVERSABLE", ProfileClass = "TRAVERSABLE",
                RequiredHalfWidthMeters = 0.5, AvailableWidthLowerBoundMeters = 2,
                AvailableLeftMeters = 1, AvailableRightMeters = 1,
                LeftMarginMeters = 0.5, RightMarginMeters = 0.5
            });
        }
        var trace = VehicleClearanceDecisionTrace.Capture(input, decision);
        Check(trace.CandidatePath.Count == VehicleClearanceDecisionTrace.MaximumCandidatePathPoints &&
              trace.CandidatePathPointsOmitted > 0 &&
              trace.ObservedObstacles.Count == VehicleClearanceDecisionTrace.MaximumObservedObstacleRecords &&
              trace.ObservedObstacleRecordsOmitted > 0 &&
              trace.ObservedFreeVolumes.Count == VehicleClearanceDecisionTrace.MaximumFreeVolumeRecords &&
              trace.FreeVolumeRecordsOmitted > 0 &&
              trace.Segments.Count == VehicleClearanceDecisionTrace.MaximumSegmentRecords &&
              trace.SegmentRecordsOmitted > 0 && trace.LateralWidthProfileStatus == "PARTIAL" &&
              trace.UnknownRegions.Count == VehicleClearanceDecisionTrace.MaximumUnknownRegionRecords &&
              trace.UnknownRegionRecordsOmitted > 0,
            "captured geometry was not bounded or omitted records did not remain explicit");
        Check(Encoding.UTF8.GetByteCount(trace.ToJson()) <= VehicleClearanceDecisionTraceRecorder.DefaultMaximumPayloadBytes,
            "bounded evaluator trace exceeded the recorder's default payload cap on the stress fixture");
    }

    private static void ClearanceTraceCarriesBuildProvenance()
    {
        var input = TripwireInput(TripwirePath((0,0,0),(1,0,0)), 0.5);
        var packaged = VehicleAwareClearancePolicy.Evaluate(input).DecisionTrace;
        Check(packaged.SourceBuildHash == VehicleClearanceBuildInfo.SourceBuildHash &&
              packaged.SourceArtifactHash == VehicleClearanceBuildInfo.SourceArtifactHash,
            "trace did not use the package's generated provenance or explicit UNKNOWN source defaults");

        input.SourceBuildHash = "git:fixture-1234567";
        input.SourceArtifactHash = "sha256:fixture-artifact";
        var overridden = VehicleAwareClearancePolicy.Evaluate(input).DecisionTrace;
        Check(overridden.SourceBuildHash == input.SourceBuildHash &&
              overridden.SourceArtifactHash == input.SourceArtifactHash &&
              overridden.ToJson().Contains("\"sourceArtifactHash\":\"sha256:fixture-artifact\""),
            "explicit caller provenance was not retained in the serialized evaluator trace");
    }

    private static void ClearanceTraceRetainsGateInputs()
    {
        var input = TripwireInput(TripwirePath((0,0,0),(1,0,0)), 0.5);
        input.CurrentTick = 15;
        input.MaximumStartPoseErrorMeters = 0.2;
        input.Trajectory.MaximumDeviationMeters = 0.3;
        input.Trajectory.StoppingDistanceMeters = 1.4;
        var trace = VehicleAwareClearancePolicy.Evaluate(input).DecisionTrace;
        var json = trace.ToJson();
        Check(trace.ObservationAgeTicks == 5 && trace.MaximumObservationAgeTicks == 20 &&
              trace.MaximumStartPoseErrorMeters == 0.2 &&
              trace.TrajectoryReferenceEntityId == input.Trajectory.ReferenceEntityId &&
              trace.TrajectoryDeviationBoundKnown && trace.TrajectoryMaximumDeviationMeters == 0.3 &&
              trace.StoppingDistanceBoundKnown && trace.TrajectoryStoppingDistanceMeters == 1.4 &&
              trace.ObservationVehicleReferenceEntityId == input.Observation.VehicleReferenceEntityId &&
              trace.ObservationVehicleReferencePositionKnown &&
              json.Contains("\"observationAgeTicks\":5") &&
              json.Contains("\"maximumObservationAgeTicks\":20") &&
              json.Contains("\"trajectoryMaximumDeviationMeters\":0.3"),
            "trace omitted freshness, trajectory, or pose-binding gate inputs used by the evaluator");
    }

    private static void WheelSupportCoverageIsConservative()
    {
        int confirmed;
        int required;
        var measuredFraction = WheelSupportCoveragePolicy.AccumulateMinimumConfirmedFraction(
            double.NaN, double.NaN);
        Check(double.IsNaN(measuredFraction),
            "wheel support initialized as fully measured before any contact samples were observed");
        measuredFraction = WheelSupportCoveragePolicy.AccumulateMinimumConfirmedFraction(measuredFraction, 1.0);
        measuredFraction = WheelSupportCoveragePolicy.AccumulateMinimumConfirmedFraction(measuredFraction, 0.8);
        Check(Math.Abs(measuredFraction - 0.8) < 0.000001 &&
              WheelSupportCoveragePolicy.AccumulateMinimumConfirmedFraction(measuredFraction, double.NaN) == measuredFraction,
            "wheel support fraction accumulation fabricated or lost measured coverage");
        Check(WheelSupportCoveragePolicy.IsSupported(
                  new[] { false, true, true, true, true, true, true }, out confirmed, out required) &&
              confirmed == 6 && required == 6,
            "one unsupported extreme tread-edge sample incorrectly rejected an otherwise supported tire");
        Check(!WheelSupportCoveragePolicy.IsSupported(
                  new[] { true, true, true, false, true, true, true }, out confirmed, out required),
            "an unsupported central tread lane was accepted");
        Check(!WheelSupportCoveragePolicy.IsSupported(
                  new[] { false, true, true, true, true, false, false }, out confirmed, out required),
            "insufficient tread support coverage was accepted");
        Check(!WheelSupportCoveragePolicy.IsSupported(new[] { true }, out confirmed, out required) &&
              !WheelSupportCoveragePolicy.IsSupported(null, out confirmed, out required),
            "missing or unbounded wheel support lanes were accepted");
    }

    private static void WheelSupportCenterSeamRequiresBracketedEvidence()
    {
        Check(WheelSupportCoveragePolicy.IsCenterLaneSupported(false, true, true, true, 0.02),
            "two direct same-surface probes bracketing a narrow center seam were rejected");
        Check(WheelSupportCoveragePolicy.ShouldAttemptCenterSeamProbe(2, 5, false) &&
              !WheelSupportCoveragePolicy.ShouldAttemptCenterSeamProbe(1, 5, false) &&
              !WheelSupportCoveragePolicy.ShouldAttemptCenterSeamProbe(2, 5, true) &&
              !WheelSupportCoveragePolicy.ShouldAttemptCenterSeamProbe(1, 4, false),
            "center seam recovery was not limited to an unusable direct hit at one odd-count center lane");
        Check(WheelSupportCoveragePolicy.IsCenterLaneSupported(true, false, false, false, double.NaN),
            "an independently verified exact center hit was not accepted");
        Check(!WheelSupportCoveragePolicy.IsCenterLaneSupported(false, true, false, true, 0.01) &&
              !WheelSupportCoveragePolicy.IsCenterLaneSupported(false, true, true, false, 0.01) &&
              !WheelSupportCoveragePolicy.IsCenterLaneSupported(false, true, true, true,
                  WheelSupportCoveragePolicy.CenterSeamHeightToleranceMeters + 0.001) &&
              !WheelSupportCoveragePolicy.IsCenterLaneSupported(false, true, true, true, double.NaN),
            "an unbracketed, mismatched, separated, or unknown center surface was accepted");
        Check(WheelSupportCoveragePolicy.CenterSeamProbeOffsetMeters <= 0.025 &&
              WheelSupportCoveragePolicy.IsSupported(new[] { true, true, true, true, true },
                  out var confirmed, out var required) && confirmed == 5 && required == 4,
            "the bounded center seam probe exceeded its local tolerance or failed to restore center coverage");
    }

    private static void WheelSupportLanesIncludeExactCenter()
    {
        Check(WheelSupportLaneSamplingPolicy.TryGetLaneCount(0.313, 0.30, 16, out var laneCount) &&
              laneCount == 5,
            "the observed W tread width did not select an odd, bounded lane count");
        var offsets = new List<double>();
        for (var lane = 0; lane < laneCount; lane++)
        {
            Check(WheelSupportLaneSamplingPolicy.TryGetOffset(0.313, lane, laneCount, out var offset),
                "a valid wheel support lane offset was rejected");
            offsets.Add(offset);
        }
        var maximumSpacing = 0.0;
        for (var lane = 1; lane < offsets.Count; lane++)
            maximumSpacing = Math.Max(maximumSpacing, offsets[lane] - offsets[lane - 1]);
        Check(offsets[0] == -0.313 && offsets[offsets.Count - 1] == 0.313 &&
              offsets[2] == 0 && maximumSpacing <= 0.30,
            "wheel lanes did not cover both tread edges and the exact center within spacing");
        Check(!WheelSupportLaneSamplingPolicy.TryGetLaneCount(10, 0.01, 16, out _) &&
              !WheelSupportLaneSamplingPolicy.TryGetOffset(0.313, 1, 4, out _),
            "the lane sampler accepted an unbounded footprint or even lanes without a center sample");
    }

    private static void TripwireRejectsUnboundedArticulation()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5);
        input.Envelope.ArticulationAndSuspensionBounded = false;
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.UnknownRegions.Exists(region => region.Contains("articulation")),
            "unknown suspension and steering articulation was omitted from the vehicle envelope");
    }

    private static void TripwireRejectsStaleAndMismatchedEvidence()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5);
        input.ExpectedBinding.GridId++;
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.UnknownRegions.Exists(region => region.Contains("exact run/session")),
            "mismatched grid identity was accepted");

        input = TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5);
        input.CurrentTick = 40;
        result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.UnknownRegions.Exists(region => region.Contains("fresh observation tick")),
            "stale observation was accepted");

        input = TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5);
        input.Trajectory.ReferencePath[0] = new TripwireVector3(1, 0, 0);
        result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.UnknownRegions.Exists(region => region.Contains("pose does not match")),
            "observation pose from a different start state was accepted");

        input = TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5);
        input.Trajectory.ReferenceEntityId++;
        result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.UnknownRegions.Exists(region => region.Contains("reference entity mismatch")),
            "envelope and trajectory using different reference entities were accepted");
    }

    private static void TripwireAllowsVerifiedPath()
    {
        var result = VehicleAwareClearancePolicy.Evaluate(
            TripwireInput(TripwirePath((0, 0, 0), (2, 0, 0)), 0.5));
        Check(result.Status == VehicleClearanceStatus.Traversable &&
              VehicleAwareClearancePolicy.IsMotionPermitted(result) &&
              DepthAvoidancePolicy.IsNavigationPermitted(DepthAvoidanceStatus.Clear, result) &&
              result.EvaluatedSegments == 1 && result.EnvelopeVersion == "test-envelope-v1" &&
              !double.IsNaN(result.MinimumClearanceLowerBoundMeters) &&
              result.MinimumClearanceLowerBoundMeters > 0,
            "fully observed, bound, supported path was not classified traversable");
        var unknown = VehicleAwareClearancePolicy.RayOnlyEvidenceIsUnknown("candidate", "front-camera", 10, null);
        Check(!DepthAvoidancePolicy.IsNavigationPermitted(DepthAvoidanceStatus.Clear, unknown),
            "legacy clear ray status bypassed the vehicle-aware UNKNOWN gate");
    }

    private static void TripwireChecksIntermediatePath()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (10, 0, 0)), 0.5);
        input.Observation.Obstacles.Add(TripwireObstacleBox("middle-obstacle", 4.8, -0.2, -0.2, 5.2, 0.2, 0.2));
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Blocked && result.ConflictSegment == 0,
            "clear endpoints hid an obstacle along the intermediate path");
    }

    private static void TripwireChecksStoppingDistance()
    {
        var path = TripwirePath((0, 0, 0), (2, 0, 0));
        path.StoppingDistanceMeters = 2;
        var input = TripwireInput(path, 0.5);
        input.Observation.Obstacles.Add(TripwireObstacleBox("stop-runout-obstacle", 3.1, -0.2, -0.2, 3.3, 0.2, 0.2));
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Blocked && result.ConflictSegment == 1,
            "obstacle in the bounded stopping trajectory was not checked");
    }

    private static void UnderbodyFootprintProjectionUsesExactCorners()
    {
        const double yaw = Math.PI / 4;
        var cosine = Math.Cos(yaw);
        var sine = Math.Sin(yaw);
        var right = new TripwireVector3(cosine, 0, -sine);
        var forward = new TripwireVector3(sine, 0, cosine);
        var corners = new List<TripwireVector3>();
        foreach (var x in new[] { -1.0, 1.0 })
        foreach (var y in new[] { -0.5, 0.5 })
        foreach (var z in new[] { -3.0, 3.0 })
        {
            var localRight = 7 + x;
            var localForward = 4 + z;
            corners.Add(new TripwireVector3(cosine * localRight + sine * localForward,
                y, -sine * localRight + cosine * localForward));
        }

        VehicleFootprintProjectionBounds bounds;
        Check(VehicleFootprintProjectionPolicy.TryProject(corners, right, forward, out bounds) &&
              Math.Abs(bounds.RightExtent - 1.0) < 0.000001 &&
              Math.Abs(bounds.ForwardExtent - 3.0) < 0.000001 &&
              Math.Abs(bounds.RightCenter - 7.0) < 0.000001 &&
              Math.Abs(bounds.ForwardCenter - 4.0) < 0.000001,
            "rotated wireframe corners were inflated by a world-axis-aligned bounding box");
        var worldAabbHalfWidth = (Math.Abs(cosine) * 3.0 + Math.Abs(sine) * 1.0);
        Check(worldAabbHalfWidth > bounds.RightExtent * 2,
            "regression input did not represent the old double-projection inflation");
        Check(!VehicleFootprintProjectionPolicy.TryProject(corners,
                new TripwireVector3(2, 0, 0), forward, out bounds),
            "non-unit candidate body axis was accepted");
    }

    private static void UnderbodyFootprintSamplingPreservesBlockUnion()
    {
        IList<TripwireVector3> Box(double minX, double maxX, double minY, double maxY,
            double minZ, double maxZ)
        {
            var corners = new List<TripwireVector3>();
            foreach (var x in new[] { minX, maxX })
            foreach (var y in new[] { minY, maxY })
            foreach (var z in new[] { minZ, maxZ })
                corners.Add(new TripwireVector3(x, y, z));
            return corners;
        }

        var blocks = new List<IList<TripwireVector3>>
        {
            Box(-0.25, 0.25, -0.25, 0.25, -0.25, 0.25),
            Box(0.25, 0.75, -1.25, -0.75, -2.25, -1.75),
            Box(0.75, 2.75, -1.25, -0.75, -1.75, 2.75)
        };
        Check(UnderbodyFootprintSamplingPolicy.TryBuildSamples(blocks,
                new TripwireVector3(1, 0, 0), new TripwireVector3(0, 0, 1),
                new TripwireVector3(0, -1, 0), 0.45, out var samples),
            "per-block underbody sampling rejected a finite chassis footprint");

        var phantomCornerExists = false;
        var rearSampleFound = false;
        var localBottomPreserved = false;
        foreach (var sample in samples)
        {
            if (Math.Abs(sample.Right + 0.238) < 0.01 &&
                Math.Abs(sample.Forward + 2.261) < 0.01)
                phantomCornerExists = true;
            if (Math.Abs(sample.Right - 0.5) < 0.001 &&
                Math.Abs(sample.Forward + 2.0) < 0.001)
            {
                rearSampleFound = true;
                localBottomPreserved = Math.Abs(sample.Down - 1.25) < 0.001;
            }
        }
        Check(!phantomCornerExists,
            "global chassis extents invented a probe point in an empty underbody corner");
        Check(rearSampleFound && localBottomPreserved,
            "a real rear body block did not retain its own underside height");
    }

    private static void UnderbodyExactSurfaceOffsetIsValidated()
    {
        var column = new TripwireVector3(10, 20, 30);
        var down = new TripwireVector3(0, -1, 0);
        double offset;
        Check(UnderbodyFootprintSamplingPolicy.TryResolveExactSurfaceDownOffset(true,
            column, new TripwireVector3(10, 19.75, 30), down, 3.0, out offset),
            "exact intersection on gravity column should resolve");
        Check(Math.Abs(offset - 0.25) < 1e-9,
            "exact lower surface gravity offset was not preserved");
        Check(!UnderbodyFootprintSamplingPolicy.TryResolveExactSurfaceDownOffset(false,
            column, new TripwireVector3(10, 19.75, 30), down, 3.0, out offset),
            "grid-cell sample without exact collision must not produce a surface");
        Check(!UnderbodyFootprintSamplingPolicy.TryResolveExactSurfaceDownOffset(true,
            column, new TripwireVector3(10.1, 19.75, 30), down, 3.0, out offset),
            "off-column intersection must not be treated as exact surface");
        Check(!UnderbodyFootprintSamplingPolicy.TryResolveExactSurfaceDownOffset(true,
            column, new TripwireVector3(10, 15, 30), down, 3.0, out offset),
            "intersection outside the bounded exact query must fail closed");
    }

    private static void GravityPlaneBasisHandlesVehicleTilt()
    {
        var vehicleRight = new TripwireVector3(0.98, 0.20, 0);
        var vehicleForward = new TripwireVector3(0, 0.30, -0.954);
        var gravityUp = new TripwireVector3(0, 1, 0);
        Check(GravityPlaneBasisPolicy.TryCreate(vehicleRight, vehicleForward, gravityUp,
                out var groundRight, out var groundForward),
            "a valid pitched vehicle frame could not be projected onto the gravity plane");

        var rightUp = groundRight.Y;
        var forwardUp = groundForward.Y;
        var orthogonal = groundRight.X * groundForward.X +
                         groundRight.Y * groundForward.Y +
                         groundRight.Z * groundForward.Z;
        var rightLength = Math.Sqrt(groundRight.X * groundRight.X +
                                    groundRight.Y * groundRight.Y +
                                    groundRight.Z * groundRight.Z);
        var forwardLength = Math.Sqrt(groundForward.X * groundForward.X +
                                      groundForward.Y * groundForward.Y +
                                      groundForward.Z * groundForward.Z);
        Check(Math.Abs(rightUp) < 1e-9 && Math.Abs(forwardUp) < 1e-9 &&
              Math.Abs(orthogonal) < 1e-9 && Math.Abs(rightLength - 1) < 1e-9 &&
              Math.Abs(forwardLength - 1) < 1e-9 && groundRight.X > 0 && groundForward.Z < 0,
            "the projected frame was not unit length, gravity-orthogonal, or forward preserving");

        var underside = new UnderbodyFootprintSample { Right = 2, Forward = 3, Down = 1 };
        var origin = new TripwireVector3(10, 20, 30);
        Check(UnderbodyFootprintSamplingPolicy.TryMapSampleToWorld(underside, origin,
                groundRight, groundForward, new TripwireVector3(0, -1, 0), out var mapped),
            "a valid gravity-plane underside sample could not be mapped to world space");
        var expected = origin + groundRight * underside.Right +
                       groundForward * underside.Forward + new TripwireVector3(0, -1, 0);
        var oldMixedFrame = origin + vehicleRight * underside.Right +
                            vehicleForward * underside.Forward + new TripwireVector3(0, -1, 0);
        Check(mapped.DistanceTo(expected) < 1e-9 && mapped.DistanceTo(oldMixedFrame) > 0.5,
            "sample placement did not preserve the same gravity-plane basis used by footprint projection");

        Check(!GravityPlaneBasisPolicy.TryCreate(new TripwireVector3(1, 0, 0),
                  new TripwireVector3(0, 1, 0), gravityUp, out _, out _),
            "a vehicle forward axis parallel to gravity was accepted");
    }

    private static void WheelSupportRequiresVerifiedStableSurface()
    {
        Check(GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.StaticGrid, true, false, 0.8, 0.10, 0.5) &&
              GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.VoxelTerrain, true, false, 0.8, 0.10, 0.5),
            "an exact stable collider surface was rejected inside the suspension bound");
        Check(!GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.DynamicGrid, true, false, 0.8, 0.10, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.StaticGrid, true, true, 0.8, 0.10, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.StaticGrid, false, false, 0.8, 0.10, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.StaticGrid, true, false, 0.009, -0.143, 0.58) &&
              !GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.StaticGrid, true, false, 0.49, 0.10, 0.5) &&
              !GroundClearanceEvidencePolicy.IsVerifiedWheelSupportSurface(
                  GroundSurfaceKind.StaticGrid, true, false, 0.8, 0.86, 0.5),
            "dynamic, self, unbound, side-facing, or out-of-travel support was accepted");
    }

    private static void WheelSupportVoxelRayDoesNotRequireEntitySphere()
    {
        Check(GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                  GroundSurfaceKind.VoxelTerrain, true, false),
            "an exact stable terrain physics ray was rejected because the entity sphere query omitted its proxy");
        Check(GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                  GroundSurfaceKind.StaticGrid, true, true) &&
              !GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                  GroundSurfaceKind.StaticGrid, true, false),
            "static-grid support lost its exact entity confirmation requirement");
        Check(!GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                  GroundSurfaceKind.VoxelTerrain, false, true) &&
              !GroundClearanceEvidencePolicy.IsWheelSupportColliderConfirmed(
                  GroundSurfaceKind.DynamicGrid, true, true),
            "unobserved or unstable support was accepted");
    }

    private static void WheelSupportRaySkipsExactAssemblyHits()
    {
        var assembly = new HashSet<long> { 73396920176713659, 86279095475440907,
            120341680601426260, 87749304427643886, 99652660869926896 };
        var ids = new List<long> { 86279095475440907, 613037997782129497, 7001 };
        var fractions = new List<double> { 0.15, 0.42, 0.30 };
        Check(WheelSupportRaySelectionPolicy.SelectNearestExternalHitIndex(ids, fractions, assembly) == 2,
            "the wheel ray did not choose the nearest non-assembly collision hit");
        fractions[2] = double.NaN;
        Check(WheelSupportRaySelectionPolicy.SelectNearestExternalHitIndex(ids, fractions, assembly) == 1,
            "an invalid ray hit displaced the valid terrain hit");
        Check(WheelSupportRaySelectionPolicy.SelectNearestExternalHitIndex(
                  new List<long> { 86279095475440907 }, new List<double> { 0.15 }, assembly) == -1,
            "a self-only physics ray was treated as ground support");
    }

    private static void WheelSupportRayRetryIsBounded()
    {
        Check(WheelSupportRaySelectionPolicy.MaximumAttemptsPerSupportRay == 2 &&
              WheelSupportRaySelectionPolicy.ShouldRetryMissingExternalHit(1, false),
            "a missing first external support hit did not permit one bounded exact-ray retry");
        Check(!WheelSupportRaySelectionPolicy.ShouldRetryMissingExternalHit(1, true) &&
              !WheelSupportRaySelectionPolicy.ShouldRetryMissingExternalHit(2, false) &&
              !WheelSupportRaySelectionPolicy.ShouldRetryMissingExternalHit(0, false),
            "support retry continued after a verified hit or exceeded its bounded count");
        Check(WheelSupportRaySelectionPolicy.SelectNearestExternalHitIndex(
                  new List<long>(), new List<double>(), new HashSet<long>()) == -1,
            "a repeated no-hit query was fabricated into support evidence");
    }

    private static void WheelPlacementColliderMatchesEngineGeometry()
    {
        WheelPlacementColliderProfile profile;
        Check(WheelPlacementColliderPolicy.TryBuildKnownSmallOffroadWheel(
                "OffroadSmallRealWheel2x2Mirrored", 0.5,
                out profile) &&
              Math.Abs(profile.RadiusMeters - 0.45) < 1e-9 &&
              Math.Abs(profile.HalfWidthMeters - 0.2125) < 1e-9 &&
              Math.Abs(profile.CenterOffsetAlongWheelUpMeters - 0.156) < 1e-9,
            "Mirrored Small Offroad 2x2 wheel must use its installed wheel cylinder, not its grid AABB.");
        Check(WheelPlacementColliderPolicy.TryBuildKnownSmallOffroadWheel(
                "OffroadSmallRealWheel2x2", 0.5, out profile) &&
              Math.Abs(profile.CenterOffsetAlongWheelUpMeters - 0.0975) < 1e-9,
            "Unmirrored Small Offroad 2x2 wheel must retain its distinct installed collider offset.");
        Check(WheelPlacementColliderPolicy.TryBuildKnownSmallOffroadWheel(
                "OffroadSmallRealWheel", 0.5, out profile) &&
              Math.Abs(profile.RadiusMeters - 0.675) < 1e-9 &&
              Math.Abs(profile.HalfWidthMeters - 0.3125) < 1e-9 &&
              Math.Abs(profile.CenterOffsetAlongWheelUpMeters - 0.1725) < 1e-9,
            "Installed Small Offroad 3x3 wheel must use its 1.25-height collision cylinder.");
        Check(WheelPlacementColliderPolicy.TryBuildKnownSmallOffroadWheel(
                "OffroadSmallRealWheelmirrored", 0.5, out profile) &&
              Math.Abs(profile.CenterOffsetAlongWheelUpMeters - 0.1725) < 1e-9,
            "Mirrored Small Offroad 3x3 wheel must retain its installed collider offset.");
        WheelPlacementColliderPolicy.CenterPoint center;
        Check(WheelPlacementColliderPolicy.TryBuildCenter(10, 20, 30, 0, 0, -1,
                profile.CenterOffsetAlongWheelUpMeters, out center) &&
              Math.Abs(center.X - 10) < 1e-9 && Math.Abs(center.Y - 20) < 1e-9 &&
              Math.Abs(center.Z - 29.8275) < 1e-9,
            "Wheel collider offset must be applied from the wheel block world center along its world Up axis.");
        Check(!WheelPlacementColliderPolicy.TryBuildKnownSmallOffroadWheel(
                "unreviewed-wheel-subtype", 0.5, out profile) && profile == null,
            "Unknown wheel subtypes must remain unavailable rather than borrowing a nearby profile.");
        Check(!WheelPlacementColliderPolicy.TryBuild(0.5, 2, 1, 2, 0, 0.85, 0.387, out profile) &&
              profile == null,
            "Missing collider dimensions must remain unavailable rather than fabricating a tire.");
        Check(!WheelPlacementColliderPolicy.TryBuild(0.5, 3, 1, 3, 0.9, 1.26, 0.22, out profile) &&
              profile == null,
            "Wheel collider heights outside the installed definition envelope must remain UNKNOWN.");
    }

    private static void LandVehicleGeometryMeasuresWheelLayout()
    {
        WheelFootprintEvidence Wheel(long id, double x, double z, bool steering) => new WheelFootprintEvidence
        {
            SuspensionBlockId = id,
            WheelGridId = id + 100,
            CenterInReferenceFrame = new TripwireVector3(x, 0, z),
            WheelAxisInReferenceFrame = new TripwireVector3(1, 0, 0),
            CenterVerified = true,
            AxisVerified = true,
            SteeringEnabledObserved = true,
            SteeringEnabled = steering,
            TireDimensionsVerified = true,
            TireWidthMeters = 0.4,
            TireRadiusMeters = 0.45,
            SteeringBoundsVerified = true,
            MaximumSteeringRadians = 0.5,
            SuspensionBoundsVerified = true,
            SuspensionTravelMeters = 0.2,
            DimensionSource = "fixture: authoritative wheel collider and top-block transform"
        };
        var result = LandVehicleGeometryMeasurementPolicy.MeasureWheelLayout(new[]
        {
            Wheel(1, -1.0, 2.0, true), Wheel(2, 1.0, 2.0, true),
            Wheel(3, -1.1, -2.0, false), Wheel(4, 1.1, -2.0, false)
        }, true);
        Check(result.WheelLayoutComplete && Math.Abs(result.WheelbaseMeters - 4.0) < 1e-9 &&
              Math.Abs(result.FrontTrackWidthMeters - 2.0) < 1e-9 &&
              Math.Abs(result.RearTrackWidthMeters - 2.2) < 1e-9 &&
              Math.Abs(result.FrontAxleCenterInReferenceFrame.Z - 2.0) < 1e-9 &&
              Math.Abs(result.RearAxleCenterInReferenceFrame.Z + 2.0) < 1e-9 &&
              result.SteeringWheelCount == 2 && result.SteeringSuspensionIds.Count == 2 &&
              Math.Abs(result.BicycleModelTurningRadiusAtMaxSteerMeters - 4.0 / Math.Tan(0.5)) < 1e-9 &&
              result.TurningGeometryReason.Contains("not_Ackermann"),
            "wheelbase, different tracks, configured steering axle, and explicitly approximate turn radius must be measured.");
        var incomplete = LandVehicleGeometryMeasurementPolicy.MeasureWheelLayout(new[]
        {
            Wheel(1, -1.0, 2.0, true), Wheel(2, 1.0, 2.0, true),
            Wheel(3, -1.1, -2.0, false), Wheel(4, 1.1, -2.0, false)
        }, false);
        Check(!incomplete.WheelLayoutComplete && double.IsNaN(incomplete.WheelbaseMeters),
            "a partial assembly inventory must not publish dimensions as complete.");
    }

    private static void LandDetourPreviewScreensObservedSide()
    {
        var headings = LandDetourPreviewPolicy.CandidateHeadings(0);
        Check(headings.Length == 5 && headings[0] == 0 &&
              LandDetourPreviewPolicy.CandidateHeadings(double.NaN).Length == 0,
            "detour preview did not bound its generic candidate fan");
        var angles = new double[19];
        var clearances = new double[19];
        for (var index = 0; index < angles.Length; index++)
        {
            angles[index] = (index - 9) * Math.PI / 18.0;
            clearances[index] = index <= 9 ? 5.0 : 8.0;
        }
        Check(!LandDetourPreviewPolicy.IsRayCorridorObserved(0, angles, clearances, 6.5) &&
              !LandDetourPreviewPolicy.IsRayCorridorObserved(-Math.PI / 6.0,
                  angles, clearances, 6.5) &&
              LandDetourPreviewPolicy.IsRayCorridorObserved(Math.PI / 6.0,
                  angles, clearances, 6.5),
            "raised obstacle side was promoted to an observed detour corridor");
        var routeFirst = LandDetourPreviewPolicy.RouteFirstHeadings(-Math.PI / 3.0,
            Math.PI / 6.0);
        Check(routeFirst.Length >= 2 &&
              Math.Abs(routeFirst[0] + Math.PI / 3.0) < 1e-6 &&
              Array.Exists(routeFirst, value => Math.Abs(value - Math.PI / 6.0) < 1e-6) &&
              LandDetourPreviewPolicy.IsWithinObservedFan(routeFirst[0], angles) &&
              !LandDetourPreviewPolicy.IsRayCorridorObserved(routeFirst[0], angles,
                  clearances, 6.5) &&
              !LandDetourPreviewPolicy.IsWithinObservedFan(Math.PI, angles),
            "route preview did not try the in-fan destination arc before the sensor detour");
        var right = LandCurvaturePlanner.PlanFromHeading(Math.PI / 6.0,
            4.0, 0.3, 0.86, 4.0, LandDetourPreviewPolicy.PreviewPathMeters);
        Check(right.Status == LandCurvaturePlanStatus.Tracking &&
              right.Path.Count > 2 && right.Path[right.Path.Count - 1].RightMeters > 0.5 &&
              right.Path[right.Path.Count - 1].ForwardMeters > 3.5,
            "preview treated a finite-radius steering arc as a point ray or pivot");
        var longBlocked = new VehicleClearanceResult {
            Status = VehicleClearanceStatus.Blocked,
            ReasonCode = "swept_envelope_intersects_obstacle" };
        var shortClear = new VehicleClearanceResult {
            Status = VehicleClearanceStatus.Traversable };
        Check(LandDetourPreviewPolicy.ShouldRequestBoundedBacking(false, false,
                  100, 100, longBlocked, shortClear) &&
              !LandDetourPreviewPolicy.ShouldRequestBoundedBacking(false, false,
                  101, 100, longBlocked, shortClear) &&
              !LandDetourPreviewPolicy.ShouldRequestBoundedBacking(false, true,
                  100, 100, longBlocked, shortClear) &&
              !LandDetourPreviewPolicy.ShouldRequestBoundedBacking(true, false,
                  100, 100, longBlocked, shortClear),
            "a stale preview, safe detour, or active reverse requested another backing hold");
        Check(LandDetourPreviewPolicy.ShouldPreferBackingToOppositeDetour(-0.5, 0.524,
                  100, 100, longBlocked, shortClear) &&
              !LandDetourPreviewPolicy.ShouldPreferBackingToOppositeDetour(-0.5, -0.524,
                  100, 100, longBlocked, shortClear) &&
              !LandDetourPreviewPolicy.ShouldPreferBackingToOppositeDetour(-0.5, 0.524,
                  101, 100, longBlocked, shortClear) &&
              !LandDetourPreviewPolicy.ShouldPreferBackingToOppositeDetour(-0.5, 0.524,
                  100, 100, shortClear, shortClear) &&
              !LandDetourPreviewPolicy.ShouldPreferBackingToOppositeDetour(double.NaN, 0.524,
                  100, 100, longBlocked, shortClear),
            "route-facing recovery ignored obstacle, heading sign, or fresh sweep evidence");
    }

    private static void DirectionalAwarenessFollowsRoute()
    {
        var forward = new List<LandRoutePose> {
            new LandRoutePose(0, 0, 0, 1), new LandRoutePose(0, 2, 0, 1),
            new LandRoutePose(2, 4, 0, 1), new LandRoutePose(4, 4, 0, 1) };
        var regions = LandDirectionalAwareness.Plan(0, 0, forward, 0, 3);
        if (regions.Count != 3 || regions[0].RangeMeters != 10 ||
            regions[1].RangeMeters != 25 || regions[2].RangeMeters != 50 ||
            regions[1].DirectionX <= 0 || regions[1].DirectionZ <= 0 ||
            regions.Any(r => r.GeometryState != "unknown" || r.ClearanceState != "unknown" ||
                             r.SupportState != "unknown"))
            throw new Exception("forward attention must follow the route and remain unverified");
        var reverse = new List<LandRoutePose> {
            new LandRoutePose(0, 0, 0, 1), new LandRoutePose(0, -2, 0, -1),
            new LandRoutePose(0, -4, 0, -1), new LandRoutePose(3, -4, 0, 1) };
        regions = LandDirectionalAwareness.Plan(0, 0, reverse, 0, 27);
        if (regions.Count != 3 || regions[1].Gear != -1 ||
            regions[1].DirectionZ >= 0 || regions[2].DirectionZ >= 0 ||
            regions[1].RangeMeters != 27 || regions[2].RangeMeters != 50)
            throw new Exception("reverse attention must face the reverse path and stopping bound");
        if (LandDirectionalAwareness.Plan(0, 0, null, 0, 1).Count != 0)
            throw new Exception("unknown path must yield no asserted sensing region");
    }

    private static void LandRouteMotionContractIsEnforced()
    {
        var cells = new HashSet<LandRouteCell>();
        var baseline = LandHybridRoutePlanner.Plan(cells, 0, 0, 0,
            0, -8, -20, 20, -20, 20, 1, 0.5, 0.8, 3, 0.7, 50000);
        Check(baseline.Found && baseline.ReverseMeters > 2 && baseline.ForwardMeters < 1,
            "unconstrained baseline did not preserve genuine reverse gear semantics");
        var bounded = new LandRouteMotionContract { BoundedRecoverySupported = true,
            MaximumRecoveryMeters = 2, MaximumRouteMeters = 30 };
        var result = LandHybridRoutePlanner.Plan(cells, 0, 0, 0,
            0, -8, -20, 20, -20, 20, 1, 0.5, 0.8, 3, 0.7, 50000, 0, bounded);
        Check(!result.Found || result.ReverseMeters <= 2.000001,
            "bounded recovery allowed an ordinary long reverse route");
        var noReverse = new LandRouteMotionContract { MaximumRouteMeters = 3 };
        result = LandHybridRoutePlanner.Plan(cells, 0, 0, 0,
            0, -8, -20, 20, -20, 20, 1, 0.5, 0.8, 3, 0.7, 50000, 0, noReverse);
        Check(!result.Found && result.Reason == "no_route_within_motion_contract_or_observed_map",
            "path budget or unsupported reverse primitive was bypassed");
        var ordinary = new LandRouteMotionContract { OrdinaryReverseSupported = true };
        result = LandHybridRoutePlanner.Plan(cells, 0, 0, 0,
            0, -8, -20, 20, -20, 20, 1, 0.5, 0.8, 3, 0.7, 50000, 0, ordinary);
        Check(result.Found && result.ReverseMeters > 2,
            "ordinary reverse capability was silently replaced by recovery limit");

        var tightBounds = LandHybridRoutePlanner.Plan(cells, 0, 0, 0,
            0, 4, -0.75, 0.75, -10, 10, 1, 0.5, 0.5, 3, 0.7, 50000);
        Check(tightBounds.Found,
            "baseline route should fit a two-cell-wide observed corridor");
        var marginAware = new LandRouteMotionContract { ClearanceMarginMeters = 0.3 };
        result = LandHybridRoutePlanner.Plan(cells, 0, 0, 0,
            0, 4, -0.75, 0.75, -10, 10, 1, 0.5, 0.5, 3, 0.7, 50000, 0, marginAware);
        Check(!result.Found && result.Reason == "start_pose_intersects_observed_obstacle_or_map_edge",
            "margin-aware route search accepted a footprint with insufficient lateral margin");

        var narrowGate = new HashSet<LandRouteCell>();
        for (var z = -8; z <= 8; z++)
            if (z != 0) narrowGate.Add(new LandRouteCell(0, z));
        var unpaddedGate = LandHybridRoutePlanner.Plan(narrowGate,
            -5, 0, Math.PI / 2, 5, 0, -12, 12, -12, 12, 1,
            0.3, 0.6, 3, 1, 100000);
        var paddedGate = LandHybridRoutePlanner.Plan(narrowGate,
            -5, 0, Math.PI / 2, 5, 0, -12, 12, -12, 12, 1,
            0.3, 0.6, 3, 1, 100000, 0,
            new LandRouteMotionContract { ClearanceMarginMeters = 0.35 });
        Check(unpaddedGate.Found && paddedGate.Found &&
              paddedGate.PathMeters > unpaddedGate.PathMeters + 3,
            "margin-aware route search did not avoid the narrow gate for a wider detour: base=" +
            unpaddedGate.Found + "/" + unpaddedGate.PathMeters + " padded=" +
            paddedGate.Found + "/" + paddedGate.PathMeters + "/" + paddedGate.Reason);
    }

    private static void ForwardOpportunityRecoveryFailsClosed()
    {
        var input = new LandForwardOpportunityInput {
            CurrentState = LandRecoveryState.NormalNavigation,
            ForwardBlockReason = LandForwardBlockReason.SearchExhausted,
            RecoveryGranted = true, ReverseControllerCompatible = true,
            RearSweepTraversable = true, RearSupportVerified = true,
            CandidateReverseMeters = 0.5, SimulationTick = 30,
            LastEvaluationTick = -1
        };
        var decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.Blocked && !decision.MayEvaluateReverse,
            "planner exhaustion was misclassified as a physical dead end");
        foreach (var reason in new[] { LandForwardBlockReason.UnknownTerrain,
            LandForwardBlockReason.StaleObservation, LandForwardBlockReason.PlannerFailure,
            LandForwardBlockReason.Budget, LandForwardBlockReason.ControllerIncompatible,
            LandForwardBlockReason.Unverified })
        {
            input.ForwardBlockReason = reason;
            decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
            Check(decision.State == LandRecoveryState.Blocked && !decision.MayEvaluateReverse,
                "nonphysical forward failure authorized reverse: " + reason);
        }
        input.ForwardBlockReason = LandForwardBlockReason.PhysicalObstruction;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.RecoveryEvaluation &&
            decision.MayEvaluateReverse && decision.RemainingRecoveryMeters == 2,
            "verified obstruction did not permit bounded evaluation");
        input.RearSupportVerified = false;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(!decision.MayEvaluateReverse, "unknown ground support authorized reverse");
        input.RearSupportVerified = true;
        input.CumulativeRecoveryMeters = 1.8;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.ForwardBlocked &&
            decision.Reason == "aggregate_recovery_limit_reached",
            "recovery state reset the aggregate reverse budget");
        input.CandidateReverseMeters = 0.1;
        input.CurrentState = LandRecoveryState.Reversing;
        input.LastEvaluationTick = 30;
        input.SimulationTick = 31;
        input.ForwardSweepTraversable = true;
        input.ForwardSupportVerified = true;
        input.ForwardControllerCompatible = true;
        input.ForwardWithinBudget = true;
        input.UsefulForwardManeuver = true;
        input.ForwardObservationFresh = true;
        input.SteeringFeasible = true;
        input.TurningClearanceVerified = true;
        input.CandidateStableObservations = 2;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.Reversing && !decision.ShouldPauseReverse,
            "forward reevaluation ignored bounded interval");
        input.CheckpointReached = true;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.Reversing && !decision.ShouldPauseReverse,
            "a tiny backing motion was mistaken for a new forward opening");
        input.MeaningfulNewPose = true;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.ForwardCandidateFound &&
            decision.ShouldPauseReverse && decision.ForwardEscapeValidated,
            "verified forward opportunity failed to pause reverse");
        input.CurrentState = LandRecoveryState.ForwardCandidateFound;
        input.SafelyPaused = true;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.ForwardCandidateFound,
            "local opening completed recovery without whole-route 3D proof");
        input.ForwardRoute3DValidated = true;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State == LandRecoveryState.RecoveryComplete,
            "recovery completed without safe pause");
        input.CandidatePreviouslyRejected = true;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State != LandRecoveryState.RecoveryComplete,
            "failed forward candidate reentered recovery completion");
        input.CandidatePreviouslyRejected = false;
        input.ForwardObservationFresh = false;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State != LandRecoveryState.RecoveryComplete,
            "stale candidate completed recovery");
        input.ForwardObservationFresh = true;
        input.CandidateStableObservations = 1;
        decision = LandForwardOpportunityRecoveryPolicy.Evaluate(input);
        Check(decision.State != LandRecoveryState.RecoveryComplete,
            "one forward observation completed recovery");
    }

    private static void LandRoute3DValidationRejectsGaps()
    {
        var missing = LandRoute3DValidationPolicy.Evaluate(3, null);
        Check(missing.Status == VehicleClearanceStatus.Unknown &&
              missing.Reason == "full_route_segment_evidence_missing" &&
              missing.VerifiedSegments == 0,
            "sparse route evidence was treated as complete");
        var oneMissing = LandRoute3DValidationPolicy.Evaluate(2,
            new VehicleClearanceInput[] { null, null });
        Check(oneMissing.Status == VehicleClearanceStatus.Unknown &&
              oneMissing.FirstUnverifiedSegment == 0 &&
              oneMissing.Reason == "segment_evidence_missing",
            "first missing 3D segment was not identified");
        var malformed = LandRoute3DValidationPolicy.Evaluate(513, null);
        Check(malformed.Status == VehicleClearanceStatus.Unknown &&
              malformed.Reason == "segment_count_invalid",
            "unbounded route validation was accepted");
    }

    private static void LandRoute3DValidationRejectsMixedSegments()
    {
        Func<double, VehicleClearanceInput> segment = startX =>
        {
            var input = TripwireInput(TripwirePath((startX, 0, 0), (startX + 1, 0, 0)), 1.0);
            input.RouteId = "route-bound-001";
            input.CoordinateFrame = "synthetic world meters";
            return input;
        };

        var first = segment(0);
        var second = segment(1);
        second.Observation.CapturedTick = 11;
        second.Observation.SupportCapturedTick = 11;
        second.CurrentTick = 11;
        var contiguous = LandRoute3DValidationPolicy.Evaluate(2,
            new[] { first, second });
        Check(contiguous.Status == VehicleClearanceStatus.Traversable &&
              contiguous.VerifiedSegments == 2,
            "same-route contiguous exact sweeps did not validate as one full route");

        second = segment(1);
        second.ExpectedBinding.RunId = "different-run";
        second.Observation.Binding.RunId = "different-run";
        var mixedRun = LandRoute3DValidationPolicy.Evaluate(2,
            new[] { first, second });
        Check(mixedRun.Status == VehicleClearanceStatus.Unknown &&
              mixedRun.FirstUnverifiedSegment == 1 &&
              mixedRun.Reason == "segment_binding_route_observation_or_envelope_mismatch",
            "per-segment valid sweeps from different runs were merged");

        second = segment(1);
        second.RouteId = "different-route";
        var mixedRoute = LandRoute3DValidationPolicy.Evaluate(2,
            new[] { first, second });
        Check(mixedRoute.Status == VehicleClearanceStatus.Unknown &&
              mixedRoute.FirstUnverifiedSegment == 1 &&
              mixedRoute.Reason == "segment_binding_route_observation_or_envelope_mismatch",
            "segments from different planned routes were merged");

        second = segment(1.02);
        var gap = LandRoute3DValidationPolicy.Evaluate(2,
            new[] { first, second });
        Check(gap.Status == VehicleClearanceStatus.Unknown &&
              gap.FirstUnverifiedSegment == 1 && gap.Reason == "segment_path_discontinuous",
            "a spatial gap between exact segment sweeps was treated as covered");

        second = TripwireInput(TripwirePath((1, 0, 0), (2, 0, 0)), 1.01);
        second.RouteId = "route-bound-001";
        second.CoordinateFrame = "synthetic world meters";
        second.Observation.VehicleReferencePosition = first.Observation.VehicleReferencePosition;
        var mixedEnvelope = LandRoute3DValidationPolicy.Evaluate(2,
            new[] { first, second });
        Check(mixedEnvelope.Status == VehicleClearanceStatus.Unknown &&
              mixedEnvelope.FirstUnverifiedSegment == 1 &&
              mixedEnvelope.Reason == "segment_binding_route_observation_or_envelope_mismatch",
            "segments evaluated with different vehicle envelopes were merged");

        second = segment(1);
        second.Observation.CapturedTick = 9;
        second.CurrentTick = 10;
        second.Observation.SupportCapturedTick = 9;
        var regressedObservation = LandRoute3DValidationPolicy.Evaluate(2,
            new[] { first, second });
        Check(regressedObservation.Status == VehicleClearanceStatus.Unknown &&
              regressedObservation.FirstUnverifiedSegment == 1 &&
              regressedObservation.Reason == "segment_observation_order_regressed",
            "out-of-order segment evidence was merged into one route");
    }

    private static void LandPlannerTrajectoryAdapterBindsWorldPath()
    {
        var plan = LandHybridRoutePlanner.Plan(new HashSet<LandRouteCell>(),
            0, 0, 0, 0, 5, -10, 10, -10, 10, 1,
            0.55, 0.95, 3, 0.5, 10000);
        var origin = new TripwireVector3(100, 20, -50);
        var axisX = new TripwireVector3(1, 0, 0);
        var axisZ = new TripwireVector3(0, 0, 1);
        var up = new TripwireVector3(0, 1, 0);
        var built = LandPlannerTrajectoryAdapter.Build(plan, origin, axisX, axisZ, up,
            9001, 0.1, 0.5);
        Check(built.Available && built.Trajectory != null &&
              built.Trajectory.ReferenceEntityId == 9001 &&
              built.Trajectory.ReferencePath.Count == plan.Poses.Count &&
              built.Trajectory.GravityUpKnown && built.Trajectory.StoppingDistanceBoundKnown,
            "valid planner route did not produce a bound evaluator trajectory");
        var firstPose = plan.Poses[0];
        var expectedFirst = origin + axisX * firstPose.X + axisZ * firstPose.Z;
        Check(built.Trajectory.ReferencePath[0].DistanceTo(expectedFirst) < 1e-9,
            "planner-local first pose was transformed into the wrong world coordinate");

        var badBasis = LandPlannerTrajectoryAdapter.Build(plan, origin, axisX,
            new TripwireVector3(0, 1, 0), up, 9001, 0.1, 0.5);
        Check(!badBasis.Available && badBasis.Reason == "planner_map_basis_invalid",
            "invalid map axes were accepted for evaluator coordinates");

        var badLength = new LandHybridRouteResult { Found = true, PathMeters = plan.PathMeters + 1 };
        badLength.Poses.AddRange(plan.Poses);
        var mismatch = LandPlannerTrajectoryAdapter.Build(badLength, origin, axisX, axisZ,
            up, 9001, 0.1, 0.5);
        Check(!mismatch.Available && mismatch.Reason == "planner_pose_length_mismatch",
            "route telemetry with a mismatched world path length was accepted");

        var incomplete = new LandHybridRouteResult { Found = true, PathMeters = 1 };
        incomplete.Poses.Add(new LandRoutePose(0, 0, 0, 1));
        var missing = LandPlannerTrajectoryAdapter.Build(incomplete, origin, axisX, axisZ,
            up, 9001, 0.1, 0.5);
        Check(!missing.Available && missing.Reason == "planner_route_missing_or_incomplete",
            "incomplete planner waypoint sequence produced an evaluator trajectory");
    }

    private static void LandPlannerEvaluatorLoopDetectsOccupancyDisagreement()
    {
        var barrier = new HashSet<LandRouteCell>();
        for (var z = -3; z <= 3; z++) barrier.Add(new LandRouteCell(0, z));
        var mapMargin = new LandRouteMotionContract { ClearanceMarginMeters = 0.15 };
        var detour = LandHybridRoutePlanner.Plan(barrier,
            -5, 0, Math.PI / 2, 5, 0, -12, 12, -12, 12, 1,
            1.1, 1.1, 3, 1, 100000, 0, mapMargin);
        Check(detour.Found && detour.Poses.Count > 2,
            "synthetic planner did not find the expected barrier detour");

        var origin = new TripwireVector3(0, 0, 0);
        var axisX = new TripwireVector3(1, 0, 0);
        var axisZ = new TripwireVector3(0, 0, 1);
        var up = new TripwireVector3(0, 1, 0);
        var detourTrajectory = LandPlannerTrajectoryAdapter.Build(detour, origin,
            axisX, axisZ, up, 1003, 0, 0.25);
        Check(detourTrajectory.Available,
            "synthetic detour could not be bound to the evaluator's world trajectory");
        var detourInput = TripwireInput(detourTrajectory.Trajectory, 1.1);
        detourInput.Envelope.CollisionMarginMeters = 0;
        detourInput.RouteId = "synthetic-red-route-001";
        detourInput.CoordinateFrame = "synthetic red ground plane meters";
        detourInput.Observation.Obstacles.Add(TripwireObstacleBox("synthetic-barrier",
            -0.5, -2, -3.5, 0.5, 2, 3.5));
        var detourDecision = VehicleAwareClearancePolicy.Evaluate(detourInput);
        var minimumDetourEnvelopeClearance = double.PositiveInfinity;
        var allDetourMarginsMeasured = detourDecision.DecisionTrace.Segments.Count > 0;
        foreach (var segment in detourDecision.DecisionTrace.Segments)
        {
            if (double.IsNaN(segment.CenterlineToEnvelopeClearanceMeters) ||
                double.IsInfinity(segment.CenterlineToEnvelopeClearanceMeters))
            { allDetourMarginsMeasured = false; break; }
            minimumDetourEnvelopeClearance = Math.Min(minimumDetourEnvelopeClearance,
                segment.CenterlineToEnvelopeClearanceMeters);
        }
        Check(detourDecision.DecisionTrace.Segments.Count > 6,
            "synthetic detour changed before reaching the formerly rejected segment");
        var formerlyRejectedSegment = detourDecision.DecisionTrace.Segments[6];
        Check(detourDecision.Status == VehicleClearanceStatus.Traversable &&
              detourDecision.ReasonCode == "swept_volume_and_support_verified" &&
              allDetourMarginsMeasured &&
              Math.Abs(formerlyRejectedSegment.CenterlineToEnvelopeClearanceMeters -
                  0.23591248630981876) < 1e-9 &&
              Math.Abs(minimumDetourEnvelopeClearance - 0.15567684638664425) < 1e-9 &&
              detourDecision.DecisionTrace.ToJson().Contains("\"centerlineToEnvelopeClearanceMeters\":"),
            "exact bounding-sphere evaluation did not accept the synthetic detour with measured positive margins");

        var missingPlannerObstacle = LandHybridRoutePlanner.Plan(new HashSet<LandRouteCell>(),
            -5, 0, Math.PI / 2, 5, 0, -12, 12, -12, 12, 1,
            0.55, 0.95, 3, 1, 100000);
        Check(missingPlannerObstacle.Found && missingPlannerObstacle.Poses.Count >= 2,
            "empty-map control did not produce a route across the omitted obstacle");
        var straightTrajectory = LandPlannerTrajectoryAdapter.Build(missingPlannerObstacle,
            origin, axisX, axisZ, up, 1003, 0, 0.25);
        Check(straightTrajectory.Available,
            "empty-map control route could not be bound to world space");
        var straightInput = TripwireInput(straightTrajectory.Trajectory, 1.1);
        straightInput.Envelope.CollisionMarginMeters = 0;
        straightInput.RouteId = "synthetic-red-route-002";
        straightInput.CoordinateFrame = "synthetic red ground plane meters";
        straightInput.Observation.Obstacles.Add(TripwireObstacleBox("synthetic-barrier",
            -0.5, -2, -3.5, 0.5, 2, 3.5));
        var disagreement = VehicleAwareClearancePolicy.Evaluate(straightInput);
        Check(disagreement.Status == VehicleClearanceStatus.Blocked &&
              disagreement.ReasonCode == "swept_envelope_intersects_obstacle" &&
              disagreement.ObstacleIdentity == "synthetic-barrier",
            "authoritative evaluator failed to catch the obstacle omitted from planner occupancy");
    }

    private static void LandEvaluatorGuidedPlannerReroutesKnownObstacle()
    {
        var initialMap = new HashSet<LandRouteCell>();
        var input = new LandEvaluatorGuidedRouteSearchInput
        {
            ObservedObstacleCells = initialMap,
            MapOrigin = new TripwireVector3(0, 0, 0),
            MapAxisX = new TripwireVector3(1, 0, 0),
            MapAxisZ = new TripwireVector3(0, 0, 1),
            GravityUp = new TripwireVector3(0, 1, 0),
            ReferenceEntityId = 1003,
            StartX = -5, StartZ = 0, StartHeadingRadians = Math.PI / 2,
            GoalX = 5, GoalZ = 0,
            MinimumX = -12, MaximumX = 12, MinimumZ = -12, MaximumZ = 12,
            CellSizeMeters = 1, HalfWidthMeters = 1.1, HalfLengthMeters = 1.1,
            MinimumTurningRadiusMeters = 3, ArrivalRadiusMeters = 1,
            PrimitiveLengthMeters = 1, MaximumExpandedStates = 100000,
            MaximumReplanAttempts = 3, MaximumDeviationMeters = 0,
            StoppingDistanceMeters = 0,
            MotionContract = new LandRouteMotionContract
            {
                ForwardSupported = true,
                OrdinaryReverseSupported = false,
                BoundedRecoverySupported = false,
                ClearanceMarginMeters = 0.15,
                MaximumRouteMeters = 100
            },
            BuildClearanceInput = plan =>
            {
                var template = TripwireInput(TripwirePath((-5, 0, 0), (5, 0, 0)), 1.1);
                template.RouteId = "synthetic-evaluator-guided-route";
                template.DecisionId = "synthetic-evaluator-guided-decision";
                template.CoordinateFrame = "synthetic world meters";
                template.Envelope.CollisionMarginMeters = 0;
                template.Observation.Obstacles.Add(TripwireObstacleBox(
                    "synthetic-barrier", -0.5, -2, -3.5, 0.5, 2, 3.5));
                return template;
            }
        };

        var result = LandEvaluatorGuidedRouteSearch.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Traversable &&
              result.Attempts.Count == 2 && result.Attempts[0].Clearance != null &&
              result.Attempts[0].Clearance.Status == VehicleClearanceStatus.Blocked &&
              result.Attempts[0].AddedObstacleCells > 0 &&
              result.Attempts[1].Clearance != null &&
              result.Attempts[1].Clearance.Status == VehicleClearanceStatus.Traversable &&
              result.Attempts[1].Plan.PathMeters > result.Attempts[0].Plan.PathMeters &&
              Math.Abs(result.Attempts[0].Plan.PathMeters - 9.0) < 1e-9 &&
              Math.Abs(result.Plan.PathMeters - 17.942294938223572) < 1e-9 &&
              result.AddedObstacleCells > 0 && initialMap.Count == 0,
            "planner did not add only the observed obstacle and find an evaluator-approved detour");
        var minimumMargin = double.PositiveInfinity;
        foreach (var segment in result.Clearance.DecisionTrace.Segments)
            minimumMargin = Math.Min(minimumMargin, segment.CenterlineToEnvelopeClearanceMeters);
        Check(Math.Abs(minimumMargin - 0.15567684638664425) < 1e-9,
            "the accepted evaluator-guided detour lost its measured positive envelope margin");
    }

    private static void LandEvaluatorGuidedPlannerStopsOnUnknownSupport()
    {
        var input = new LandEvaluatorGuidedRouteSearchInput
        {
            ObservedObstacleCells = new HashSet<LandRouteCell>(),
            MapOrigin = new TripwireVector3(0, 0, 0),
            MapAxisX = new TripwireVector3(1, 0, 0),
            MapAxisZ = new TripwireVector3(0, 0, 1),
            GravityUp = new TripwireVector3(0, 1, 0),
            ReferenceEntityId = 1003,
            StartX = -3, StartZ = 0, StartHeadingRadians = Math.PI / 2,
            GoalX = 3, GoalZ = 0,
            MinimumX = -10, MaximumX = 10, MinimumZ = -10, MaximumZ = 10,
            CellSizeMeters = 1, HalfWidthMeters = 0.55, HalfLengthMeters = 0.95,
            MinimumTurningRadiusMeters = 3, ArrivalRadiusMeters = 1,
            PrimitiveLengthMeters = 1, MaximumExpandedStates = 10000,
            MaximumReplanAttempts = 3, MaximumDeviationMeters = 0,
            StoppingDistanceMeters = 0,
            MotionContract = new LandRouteMotionContract
            {
                ForwardSupported = true,
                OrdinaryReverseSupported = false,
                BoundedRecoverySupported = false,
                ClearanceMarginMeters = 0,
                MaximumRouteMeters = 50
            },
            BuildClearanceInput = plan =>
            {
                var template = TripwireInput(TripwirePath((-3, 0, 0), (3, 0, 0)), 0.8);
                template.RouteId = "synthetic-unknown-support-route";
                template.DecisionId = "synthetic-unknown-support-decision";
                template.CoordinateFrame = "synthetic world meters";
                template.Observation.ContinuousWheelSupportVerified = false;
                template.Observation.SupportCoversCandidatePath = false;
                return template;
            }
        };

        var result = LandEvaluatorGuidedRouteSearch.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.Attempts.Count == 1 && result.Clearance != null &&
              result.Clearance.Status == VehicleClearanceStatus.Unknown &&
              result.Reason == "clearance_unknown_fail_closed:wheel_support_unverified" &&
              result.AddedObstacleCells == 0,
            "unknown wheel support was converted into a retry or traversable route");
    }

    private static void LandEvaluatorGuidedPlannerRejectsUnidentifiedObstacle()
    {
        var input = new LandEvaluatorGuidedRouteSearchInput
        {
            ObservedObstacleCells = new HashSet<LandRouteCell>(),
            MapOrigin = new TripwireVector3(0, 0, 0),
            MapAxisX = new TripwireVector3(1, 0, 0),
            MapAxisZ = new TripwireVector3(0, 0, 1),
            GravityUp = new TripwireVector3(0, 1, 0),
            ReferenceEntityId = 1003,
            StartX = -3, StartZ = 0, StartHeadingRadians = Math.PI / 2,
            GoalX = 3, GoalZ = 0,
            MinimumX = -10, MaximumX = 10, MinimumZ = -10, MaximumZ = 10,
            CellSizeMeters = 1, HalfWidthMeters = 0.8, HalfLengthMeters = 0.8,
            MinimumTurningRadiusMeters = 3, ArrivalRadiusMeters = 1,
            PrimitiveLengthMeters = 0, MaximumExpandedStates = 10000,
            MaximumReplanAttempts = 3, MaximumDeviationMeters = 0,
            StoppingDistanceMeters = 0,
            MotionContract = new LandRouteMotionContract
            {
                ForwardSupported = true,
                OrdinaryReverseSupported = false,
                BoundedRecoverySupported = false,
                ClearanceMarginMeters = 0
            },
            BuildClearanceInput = plan =>
            {
                var template = TripwireInput(TripwirePath((-3, 0, 0), (3, 0, 0)), 0.8);
                template.RouteId = "synthetic-unidentified-obstacle-route";
                template.DecisionId = "synthetic-unidentified-obstacle-decision";
                template.CoordinateFrame = "synthetic world meters";
                template.Observation.Obstacles.Add(new TripwireObstacle
                {
                    Bounds = TripwireBoundsBox(null, -0.2, -1, -0.2, 0.2, 1, 0.2)
                });
                return template;
            }
        };

        var result = LandEvaluatorGuidedRouteSearch.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.Attempts.Count == 1 && result.Attempts[0].Clearance != null &&
              result.Attempts[0].Clearance.Status == VehicleClearanceStatus.Blocked &&
              result.AddedObstacleCells == 0 &&
              result.Reason == "blocked_candidate_lacks_reroutable_obstacle_geometry",
            "unidentified evaluator obstacle was converted into inferred planner geometry");
    }

    private static void LandHybridRoutePlannerRoutesAroundBarrier()
    {
        var obstacles = new HashSet<LandRouteCell>();
        for (var z = -3; z <= 3; z++) obstacles.Add(new LandRouteCell(0, z));
        var result = LandHybridRoutePlanner.Plan(obstacles,
            -5.0, 0.0, Math.PI / 2.0, 5.0, 0.0,
            -12.0, 12.0, -12.0, 12.0, 1.0,
            0.55, 0.95, 3.0, 1.0, 100000);
        Check(result.Found && result.Poses.Count > 2 && result.PathMeters > 10 &&
              result.PathMeters < 45 && result.ExpandedStates > 0 &&
              result.Poses.Exists(pose => pose.Z > 4.0) &&
              result.FirstCollisionRecorded && result.FirstCollisionWasOccupiedCell &&
              result.RejectedOccupiedCellPrimitives > 0 &&
              result.RejectedCollisionPrimitives == result.RejectedOccupiedCellPrimitives +
                  result.RejectedMapBoundaryPrimitives &&
              obstacles.Contains(new LandRouteCell(result.FirstCollisionCellX, result.FirstCollisionCellZ)),
            "hybrid route search did not find a finite-radius path around the observed barrier opening");
        var incremental = LandHybridRoutePlanner.BeginSearch(obstacles,
            -5.0, 0.0, Math.PI / 2.0, 5.0, 0.0,
            -12.0, 12.0, -12.0, 12.0, 1.0,
            0.55, 0.95, 3.0, 1.0, 100000);
        while (!incremental.IsComplete)
        {
            var previousExpanded = incremental.Result.ExpandedStates;
            incremental.Advance(7);
            Check(incremental.Result.ExpandedStates - previousExpanded <= 7,
                "incremental hybrid route search exceeded its per-call expansion budget");
        }
        Check(incremental.Result.Found == result.Found &&
              incremental.Result.Reason == result.Reason &&
              incremental.Result.ExpandedStates == result.ExpandedStates &&
              Math.Abs(incremental.Result.PathMeters - result.PathMeters) < 1e-9 &&
              incremental.Result.Poses.Count == result.Poses.Count,
            "incremental route search diverged from the synchronous route result");
        var blocked = new HashSet<LandRouteCell>();
        for (var x = -12; x <= 12; x++)
        for (var z = -12; z <= 12; z++) blocked.Add(new LandRouteCell(x, z));
        var noRoute = LandHybridRoutePlanner.Plan(blocked,
            -5.0, 0.0, 0.0, 5.0, 0.0,
            -12.0, 12.0, -12.0, 12.0, 1.0,
            0.55, 0.95, 3.0, 1.0, 1000);
        Check(!noRoute.Found && noRoute.Reason == "start_pose_intersects_observed_obstacle_or_map_edge" &&
              noRoute.FirstCollisionRecorded && noRoute.FirstCollisionWasOccupiedCell &&
              blocked.Contains(new LandRouteCell(noRoute.FirstCollisionCellX, noRoute.FirstCollisionCellZ)),
            "hybrid route search accepted an occupied starting footprint");

        var edgeLimited = LandHybridRoutePlanner.Plan(new HashSet<LandRouteCell>(),
            0.0, 0.0, 0.0, 0.0, 4.0,
            -5.0, 5.0, -2.0, 2.0, 1.0,
            0.5, 0.5, 3.0, 0.5, 1000);
        Check(!edgeLimited.Found && edgeLimited.RejectedMapBoundaryPrimitives > 0 &&
              edgeLimited.RejectedOccupiedCellPrimitives == 0 &&
              edgeLimited.RejectedCollisionPrimitives == edgeLimited.RejectedMapBoundaryPrimitives,
            "map-boundary route rejections were not separated from occupied-cell rejections");
    }

    private static void LandRouteSearchInputTraceIsBoundedAndDeterministic()
    {
        var cells = new HashSet<LandRouteCell>
        {
            new LandRouteCell(2, -1), new LandRouteCell(-3, 4)
        };
        var motion = new LandRouteMotionContract
        {
            BoundedRecoverySupported = true, RecoveryAtStartOnly = true,
            MaximumRecoveryMeters = 4, MaximumRouteMeters = 30,
            ClearanceMarginMeters = 0.15
        };
        var trace = LandRouteSearchInputTrace.Capture("run:input:1", "run",
            "offline-fixture", 998877665544332211L, 42,
            new TripwireVector3(10, 20, 30), new TripwireVector3(1, 0, 0),
            new TripwireVector3(0, 0, 1), new TripwireVector3(10, 20, 30),
            new TripwireVector3(0, 1, 0), 0.02, 1, -10, 10, -12, 12,
            0.7, 1.2, 3.5, -2, 1, 0.25, 8, 9, 3.1, 50000, 1.8,
            motion, cells, 20, 8, 12);
        var records = trace.ToJsonRecords(1);
        Check(records.Count == 3 && trace.CellSnapshotComplete && trace.ObstacleCells.Count == 2,
            "complete small planner occupancy snapshot was not split into bounded records");
        using (var header = JsonDocument.Parse(records[0]))
        {
            var root = header.RootElement;
            Check(root.GetProperty("schema").GetString() == LandRouteSearchInputTrace.Schema &&
                  root.GetProperty("recordType").GetString() == "header" &&
                  root.GetProperty("gridId").GetString() == "998877665544332211" &&
                  root.GetProperty("obstacleCellCount").GetInt32() == 2 &&
                  root.GetProperty("clearanceMarginMeters").GetDouble() == 0.15 &&
                  root.GetProperty("routeTerrainEvidenceStatus").GetString() == "UNKNOWN" &&
                  root.GetProperty("routeTerrainEvidenceReason").GetString().Contains("route-bound terrain height") &&
                  root.GetProperty("cellSnapshotComplete").GetBoolean(),
                "planner input header omitted exact map, motion, terrain-evidence boundary, or 64-bit identity data");
        }
        using (var firstChunk = JsonDocument.Parse(records[1]))
        using (var secondChunk = JsonDocument.Parse(records[2]))
        {
            Check(firstChunk.RootElement.GetProperty("cells")[0][0].GetInt32() == -3 &&
                  secondChunk.RootElement.GetProperty("cells")[0][0].GetInt32() == 2 &&
                  firstChunk.RootElement.GetProperty("inputId").GetString() == "run:input:1",
                "planner occupancy cells were not sorted and bound to the same input id");
        }
        Check(records[0] == trace.ToJsonRecords(1)[0] && !trace.ObstacleSemantics.Contains("clearance evidence"),
            "planner input export was nondeterministic or confused occupancy with clearance proof");
        var subsequent = LandRouteSearchInputTrace.Capture("run:input:2", "run",
            "same-map-second-goal", 998877665544332211L, 43,
            new TripwireVector3(10, 20, 30), new TripwireVector3(1, 0, 0),
            new TripwireVector3(0, 0, 1), new TripwireVector3(10, 20, 30),
            new TripwireVector3(0, 1, 0), 0.02, 1, -10, 10, -12, 12,
            0.7, 1.2, 3.5, -1, 1, 0.25, 9, 9, 3.1, 50000, 1.8,
            motion, cells, 20, 8, 12, "run:map:998877665544332211:tick:42", false);
        using (var secondHeader = JsonDocument.Parse(subsequent.ToJsonRecords()[0]))
        {
            var root = secondHeader.RootElement;
            Check(subsequent.ToJsonRecords().Count == 1 && subsequent.CapturedObstacleCellCount == 0 &&
                  !root.GetProperty("obstacleCellsIncluded").GetBoolean() &&
                  root.GetProperty("mapSnapshotId").GetString() == "run:map:998877665544332211:tick:42",
                "repeated route input duplicated the obstacle snapshot or lost its map reference");
        }

        var tooMany = new HashSet<LandRouteCell>();
        for (var index = 0; index <= LandRouteSearchInputTrace.MaximumCapturedObstacleCells; index++)
            tooMany.Add(new LandRouteCell(index, -index));
        trace = LandRouteSearchInputTrace.Capture("run:input:2", "run", "cap-test",
            1, 1, new TripwireVector3(0,0,0), new TripwireVector3(1,0,0),
            new TripwireVector3(0,0,1), new TripwireVector3(0,0,0),
            new TripwireVector3(0,1,0), 0, 1, -5000, 5000, -5000, 5000,
            1, 1, 2, 0, 0, 0, 1, 1, 1, 10000, 1,
            null, tooMany, 5000, 5000, 0);
        Check(!trace.CellSnapshotComplete &&
              trace.ObstacleCells.Count == LandRouteSearchInputTrace.MaximumCapturedObstacleCells &&
              trace.ObstacleCellCount == tooMany.Count && trace.ToJsonRecords().Count <= 66,
            "oversized planner occupancy trace did not preserve total count and explicit truncation");
    }

    private static void LandPlannerCandidateAlignmentIsBounded()
    {
        var current = new TripwireVector3(0, 0, 0);
        var up = new TripwireVector3(0, 1, 0);
        var alignedPath = new List<TripwireVector3>
        {
            current, new TripwireVector3(1, 0, 0), new TripwireVector3(2, 0, 0)
        };
        var result = LandPlannerCandidateAlignmentPolicy.Compare(true, true, true, true,
            current, new TripwireVector3(3, 0, 0), alignedPath, up);
        Check(result.Status == LandPlannerCandidateAlignmentStatus.Aligned &&
              result.HeadingDeltaRadians < 1e-9,
            "aligned local evaluator candidate was not linked to the next planner waypoint");

        var divergentPath = new List<TripwireVector3>
        {
            current, new TripwireVector3(0, 0, 1)
        };
        result = LandPlannerCandidateAlignmentPolicy.Compare(true, true, true, true,
            current, new TripwireVector3(3, 0, 0), divergentPath, up);
        Check(result.Status == LandPlannerCandidateAlignmentStatus.Divergent &&
              Math.Abs(result.HeadingDeltaRadians - Math.PI / 2.0) < 1e-9,
            "divergent planner and evaluator directions were not measured");

        result = LandPlannerCandidateAlignmentPolicy.Compare(false, true, true, true,
            current, new TripwireVector3(3, 0, 0), alignedPath, up);
        Check(result.Status == LandPlannerCandidateAlignmentStatus.Unknown &&
              result.Reason.Contains("binding"),
            "cross-run or cross-grid planner evidence was used for alignment");

        result = LandPlannerCandidateAlignmentPolicy.Compare(true, true, true, false,
            current, new TripwireVector3(3, 0, 0), alignedPath, up);
        Check(result.Status == LandPlannerCandidateAlignmentStatus.Unknown &&
              double.IsNaN(result.HeadingDeltaRadians),
            "incomplete candidate path produced a directional alignment claim");

        result = LandPlannerCandidateAlignmentPolicy.Compare(true, true, true, true,
            current, new TripwireVector3(3, 0, 0), alignedPath,
            new TripwireVector3(0, 0, 0));
        Check(result.Status == LandPlannerCandidateAlignmentStatus.Unknown,
            "invalid gravity basis produced a directional alignment claim");
    }

    private static void LandCurvaturePlannerRespectsTurningGeometry()
    {
        const double wheelbase = 4.0;
        const double maximumSteering = 0.2617993877991494;
        const double steeringResponse = 0.86;
        var right = LandCurvaturePlanner.PlanFromHeading(0.7, wheelbase, maximumSteering, steeringResponse, 4.0, 1.1);
        var left = LandCurvaturePlanner.PlanFromHeading(-0.7, wheelbase, maximumSteering, steeringResponse, 4.0, 1.1);
        Check(right.Status == LandCurvaturePlanStatus.Tracking && left.Status == LandCurvaturePlanStatus.Tracking,
            "valid left/right targets were not planned");
        var maximumCurvature = steeringResponse * Math.Tan(maximumSteering) / wheelbase;
        Check(Math.Abs(right.CurvaturePerMeter) <= maximumCurvature + 1e-9 &&
              Math.Abs(left.CurvaturePerMeter) <= maximumCurvature + 1e-9,
            "planner exceeded steering-limited curvature");
        Check(Math.Abs(right.TurningRadiusMeters - (wheelbase / (steeringResponse * Math.Tan(maximumSteering)))) < 1e-8 &&
              Math.Abs(left.TurningRadiusMeters - right.TurningRadiusMeters) < 1e-8,
            "full-lock path did not preserve the non-zero minimum turning radius");
        Check(right.NormalizedSteeringCommand < 0 && left.NormalizedSteeringCommand > 0 &&
              Math.Abs(right.NormalizedSteeringCommand) <= 1 && Math.Abs(left.NormalizedSteeringCommand) <= 1,
            "steering polarity or command bounds are incorrect");
        Check(Math.Abs((steeringResponse * -Math.Tan(right.NormalizedSteeringCommand * maximumSteering) / wheelbase) -
                       right.CurvaturePerMeter) < 1e-9,
            "follower command and checked curvature do not describe the same arc");
        Check(right.Path.Count > 2 && right.Path[0].RightMeters == 0 && right.Path[0].ForwardMeters == 0,
            "planner did not emit a sampled path from the current pose");
        for (var i = 1; i < right.Path.Count; i++)
        {
            var previous = right.Path[i - 1];
            var current = right.Path[i];
            var distance = Math.Sqrt(Math.Pow(current.RightMeters - previous.RightMeters, 2) +
                                     Math.Pow(current.ForwardMeters - previous.ForwardMeters, 2));
            Check(distance > 0 && distance <= 0.101 &&
                  Math.Abs(current.HeadingRadians - previous.HeadingRadians) <= maximumCurvature * distance + 0.0001,
                "path has a discontinuity or an instantaneous turn");
        }
        var straight = LandCurvaturePlanner.PlanFromHeading(0, wheelbase, maximumSteering, steeringResponse, 4.0, 1.1);
        Check(straight.Status == LandCurvaturePlanStatus.Tracking &&
              Math.Abs(straight.CurvaturePerMeter) < 1e-12 && straight.NormalizedSteeringCommand == 0 &&
              double.IsPositiveInfinity(straight.TurningRadiusMeters),
            "straight-ahead path should have zero curvature and infinite radius");
        var wrapped = LandCurvaturePlanner.PlanFromHeading(2 * Math.PI + 0.1,
            wheelbase, maximumSteering, steeringResponse, 4.0, 1.1);
        Check(wrapped.Status == LandCurvaturePlanStatus.Tracking && wrapped.CurvaturePerMeter > 0,
            "heading wraparound changed the reachable path direction");
    }

    private static void LandDepartureSelectsForwardArc()
    {
        var halfFan = Math.PI / 2;
        var first = LandDeparturePolicy.Resolve(2.9, 0, halfFan);
        Check(first.Valid && first.Turning && first.TurnSign == 1 &&
              first.RequestedHeadingRadians > 0 && first.RequestedHeadingRadians < halfFan,
            "a rear zone did not produce an observable forward turning arc");
        var wrapped = LandDeparturePolicy.Resolve(-3.0, first.TurnSign, halfFan);
        Check(wrapped.Valid && wrapped.Turning && wrapped.TurnSign == 1,
            "departure changed turn side when rear bearing crossed the angle wrap");
        var visible = LandDeparturePolicy.Resolve(0.5, first.TurnSign, halfFan);
        Check(visible.Valid && !visible.Turning && visible.TurnSign == 0 &&
              Math.Abs(visible.RequestedHeadingRadians - 0.5) < 1e-9,
            "departure did not return to direct tracking when target entered the fan");
        Check(!LandDeparturePolicy.Resolve(double.NaN, 0, halfFan).Valid,
            "a non-finite departure bearing was accepted");
    }

    private static void LandCurvaturePlannerRejectsBehindTarget()
    {
        var plan = LandCurvaturePlanner.PlanFromHeading(Math.PI, 4.0, 0.2617993877991494, 0.86, 4.0, 1.1);
        Check(plan.Status == LandCurvaturePlanStatus.NeedsReposition && plan.Path.Count == 0,
            "behind target was treated as an immediate turn or implicit reverse");
    }

    private static void LandCurvaturePlannerRejectsUnknownGeometry()
    {
        var zeroWheelbase = LandCurvaturePlanner.PlanFromHeading(0.3, 0, 0.2617993877991494, 0.86, 4.0, 1.1);
        var zeroSteer = LandCurvaturePlanner.PlanFromHeading(0.3, 4.0, 0, 0.86, 4.0, 1.1);
        var unknownResponse = LandCurvaturePlanner.PlanFromHeading(0.3, 4.0, 0.2617993877991494, 0, 4.0, 1.1);
        Check(zeroWheelbase.Status == LandCurvaturePlanStatus.InvalidGeometry &&
              zeroSteer.Status == LandCurvaturePlanStatus.InvalidGeometry &&
              unknownResponse.Status == LandCurvaturePlanStatus.InvalidGeometry,
            "unknown turning geometry did not fail closed");
    }

    private static void TripwireW0738RayEvidenceRemainsUnknown()
    {
        var input = TripwireInput(TripwirePath((0, 0, 0), (1, 0, 0)), 0.5);
        input.Observation.Source = "W run 073835147db3d21e9dcc1d8cb6ada8a8; 19-ray nearest hit 0.482 m; grid 99675655745061276";
        input.Observation.ObservedFreeVolumes.Clear();
        var result = VehicleAwareClearancePolicy.Evaluate(input);
        Check(result.Status == VehicleClearanceStatus.Unknown &&
              result.ReasonCode == "swept_volume_not_fully_observed" &&
              !VehicleAwareClearancePolicy.IsMotionPermitted(result),
            "W point-ray obstacle receipt was promoted to a vehicle-sized free-space map");
    }

    private static void TripwireEnvelopeBuildRequiresDeclaredBounds()
    {
        var model = new AgentWireframeModel
        {
            AgentId = "tripwire-test", ReferenceEntityId = 1003, SourceSnapshotComplete = true
        };
        model.Blocks.Add(WireframeBox(1, 1, "Armor", 0, 0, 0));
        var envelope = TripwireVehicleEnvelope.FromWireframe(model, true, true, 0.4,
            true, 0.2, 0.1, "test-envelope-v1");
        var expected = Math.Sqrt(0.75) + 0.4 + 0.2;
        Check(envelope != null && envelope.IsConservative &&
              Math.Abs(envelope.BoundingRadiusMeters - expected) < 0.000001 &&
              Math.Abs(envelope.CollisionMarginMeters - 0.1) < 0.000001,
            "block-corner envelope did not include declared wheel, articulation, and collision bounds");
        model.WheelBlocks.Add(WireframeBox(2, 2, "nominal-wheel-cell", 100, 0, 0));
        var bodyOnlyEnvelope = TripwireVehicleEnvelope.FromWireframe(model, true, true, 0.4,
            true, 0.2, 0.1, "test-envelope-v1");
        Check(bodyOnlyEnvelope != null &&
              Math.Abs(bodyOnlyEnvelope.BoundingRadiusMeters - envelope.BoundingRadiusMeters) < 0.000001,
            "nominal wheel portrait cells were treated as verified body collision geometry");
        Check(TripwireVehicleEnvelope.FromWireframe(model, true, true, 0.4,
                  false, 0, 0.1, "test-envelope-v1") == null,
            "envelope builder accepted unbounded articulation");
        model.SourceSnapshotComplete = false;
        Check(TripwireVehicleEnvelope.FromWireframe(model, true, true, 0.4,
                  true, 0.2, 0.1, "test-envelope-v1") == null,
            "envelope builder accepted incomplete block inventory");
    }

    private static VehicleClearanceInput TripwireInput(TripwireTrajectory trajectory, double radius)
    {
        var binding = new TripwireBinding
        {
            RunId = "run-tripwire-001", SessionId = "session-tripwire-001",
            FixtureId = "fixture-tripwire-001", Instance = "tripwire-offline",
            GridId = 1001, ControllerId = 1002
        };
        var observation = new TripwireObservation
        {
            Source = "synthetic-bounded-observation",
            Binding = new TripwireBinding
            {
                RunId = binding.RunId, SessionId = binding.SessionId, FixtureId = binding.FixtureId,
                Instance = binding.Instance, GridId = binding.GridId, ControllerId = binding.ControllerId
            },
            CapturedTick = 10,
            VehicleReferenceEntityId = 1003,
            VehicleReferencePosition = trajectory.ReferencePath[0],
            ContinuousWheelSupportVerified = true,
            SupportCoversCandidatePath = true,
            SupportCapturedTick = 10,
            SupportConfidence = 1,
            SupportSource = "synthetic-per-wheel-support"
        };
        observation.ObservedFreeVolumes.Add(TripwireBoundsBox("observed-free", -100, -100, -100, 100, 100, 100));
        return new VehicleClearanceInput
        {
            Envelope = new TripwireVehicleEnvelope
            {
                Version = "test-envelope-v1", ReferenceEntityId = 1003, BoundingRadiusMeters = radius,
                AssemblyInventoryComplete = true, WheelCollisionExtentBounded = true,
                ArticulationAndSuspensionBounded = true, CollisionMarginMeters = 0.1
            },
            Trajectory = trajectory,
            Observation = observation,
            ExpectedBinding = binding,
            CurrentTick = 10,
            MaximumObservationAgeTicks = 20,
            MaximumStartPoseErrorMeters = 0.15
        };
    }

    private static TripwireTrajectory TripwirePath(params (double x, double y, double z)[] points)
    {
        var path = new TripwireTrajectory
        {
            Candidate = "offline-candidate",
            ReferenceEntityId = 1003,
            GravityUp = new TripwireVector3(0,1,0),
            GravityUpKnown = true,
            DeviationBoundKnown = true,
            MaximumDeviationMeters = 0,
            StoppingDistanceBoundKnown = true,
            StoppingDistanceMeters = 0
        };
        foreach (var point in points)
            path.ReferencePath.Add(new TripwireVector3(point.x, point.y, point.z));
        return path;
    }

    private static TripwireObstacle TripwireObstacleBox(string identity,
        double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        => new TripwireObstacle
        {
            Identity = identity,
            Bounds = TripwireBoundsBox(identity, minX, minY, minZ, maxX, maxY, maxZ)
        };

    private static TripwireBounds TripwireBoundsBox(string identity,
        double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        => new TripwireBounds
        {
            Identity = identity,
            Minimum = new TripwireVector3(minX, minY, minZ),
            Maximum = new TripwireVector3(maxX, maxY, maxZ),
            UncertaintyMeters = 0
        };

    private static AgentWireframeBlock WireframeBox(long gridId, long blockId, string subtype, double x, double y, double z)
        => WireframeBox(gridId, blockId, subtype, x, y, z, 0.5, 0.5, 0.5);

    private static AgentWireframeBlock WireframeBox(
        long gridId, long blockId, string subtype, double x, double y, double z,
        double halfX, double halfY, double halfZ)
    {
        var block = new AgentWireframeBlock
        {
            GridEntityId = gridId,
            BlockEntityId = blockId,
            DefinitionType = "CubeBlock",
            SubtypeId = subtype
        };
        for (var xSign = -1; xSign <= 1; xSign += 2)
        for (var ySign = -1; ySign <= 1; ySign += 2)
        for (var zSign = -1; zSign <= 1; zSign += 2)
            block.Corners.Add(new AgentWireframePoint(x + xSign * halfX, y + ySign * halfY, z + zSign * halfZ));
        return block;
    }

    private static string SelectedPath(string svg, string view, string color)
    {
        var viewStart = svg.IndexOf("data-view=\"" + view + "\"", StringComparison.Ordinal);
        var viewEnd = svg.IndexOf("</g>", viewStart, StringComparison.Ordinal);
        var colorIndex = svg.IndexOf("fill=\"" + color + "\"", viewStart, StringComparison.Ordinal);
        if (viewStart < 0 || viewEnd < viewStart || colorIndex < viewStart || colorIndex > viewEnd) return "";
        var dataStart = svg.LastIndexOf("d=\"", colorIndex, StringComparison.Ordinal) + 3;
        var dataEnd = svg.IndexOf('"', dataStart);
        return dataStart < 3 || dataEnd <= dataStart ? "" : svg.Substring(dataStart, dataEnd - dataStart);
    }

    private static double[] DepthFanAngles()
    {
        var angles = new double[19];
        for (var index = 0; index < angles.Length; index++)
            angles[index] = (-90 + index * 10) * Math.PI / 180.0;
        return angles;
    }

    private static void Run(string name, Action test)
    {
        total++;
        test();
        passed++;
        Console.WriteLine("PASS " + name);
    }

    private static void LocalVehicleTestControlIsFailClosed()
    {
        var now = new DateTime(2026, 10, 21, 20, 0, 0, DateTimeKind.Utc);
        const string instance = "test-suite-world-v2-r3-voidwright-unified-20261013-c";
        const string run = "11111111111111111111111111111111";
        const string fixture = "22222222222222222222222222222222";
        const long grid = 106313676705820376;
        const long controller = 113605230354192484;
        const long camera = 505;
        var authorization = new LocalVehicleTestAuthorization(instance, run, fixture,
            "explicit-local-test-run:20261021", grid, controller, camera, now.AddMinutes(5));
        var wheelIds = new List<long> { 101, 102, 103, 104 };
        var wheelGridIds = new List<long> { grid, grid, grid, grid };
        var readiness = new LocalVehicleTestReadiness(instance, run, fixture, grid, controller,
            wheelIds, wheelGridIds, now, true, true, true, true, true, true,
            groundContactVerified: true, gravityVerified: true,
            fullAssemblyClearanceVerified: true);
        var brakeOnlyReadiness = new LocalVehicleTestReadiness(instance, run, fixture, grid, controller,
            wheelIds, wheelGridIds, now, true, false, true, true, true, true,
            linearSpeedMetersPerSecond: 0, angularSpeedRadiansPerSecond: 0,
            stationarySteeringOnly: true, groundContactVerified: true, gravityVerified: true,
            brakeOnly: true);
        LocalVehicleTestCommand Command(LocalVehicleTestCommandKind kind, double value, double speed,
            int expiry = 2, double steering = 0)
            => new LocalVehicleTestCommand("cmd-" + kind, instance, run, fixture, grid, controller,
                kind, value, speed, now, now.AddSeconds(expiry), steering);
        string reason;
        foreach (var command in new[]
                 {
                     Command(LocalVehicleTestCommandKind.Steering, 0.15, 0),
                     Command(LocalVehicleTestCommandKind.Propulsion, 0.02, 0.15),
                     Command(LocalVehicleTestCommandKind.Drive, 0.02, 0.15, 2, -0.12),
                     Command(LocalVehicleTestCommandKind.Brake, 1, 0),
                     Command(LocalVehicleTestCommandKind.Neutral, 0, 0)
                 })
            Check(LocalVehicleTestControlPolicy.CanDispatch(authorization, readiness, command,
                    instance, run, fixture, grid, controller, camera, now.AddMilliseconds(100), out reason),
                "valid local command was rejected: " + reason);

        Check(LocalVehicleTestControlPolicy.CanDispatch(authorization, brakeOnlyReadiness,
                  Command(LocalVehicleTestCommandKind.Brake, 1, 0), instance, run, fixture,
                  grid, controller, camera, now.AddMilliseconds(100), out reason),
            "stationary brake-only mode rejected the explicit active-brake command: " + reason);
        foreach (var command in new[]
                 {
                     Command(LocalVehicleTestCommandKind.Steering, 0.01, 0),
                     Command(LocalVehicleTestCommandKind.Propulsion, 0.02, 0.15),
                     Command(LocalVehicleTestCommandKind.Drive, 0.02, 0.15, 2, 0),
                     Command(LocalVehicleTestCommandKind.Neutral, 0, 0)
                 })
            Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization, brakeOnlyReadiness, command,
                    instance, run, fixture, grid, controller, camera, now.AddMilliseconds(100), out reason),
                "stationary brake-only mode admitted a non-brake command: " + command.Kind);

        Check(!LocalVehicleTestControlPolicy.RequiresSteeringDirectionConfirmation(
                  Command(LocalVehicleTestCommandKind.Propulsion, 0.02, 0.15)) &&
              !LocalVehicleTestControlPolicy.RequiresSteeringDirectionConfirmation(
                  Command(LocalVehicleTestCommandKind.Drive, 0.02, 0.15, 2, 0)) &&
              LocalVehicleTestControlPolicy.RequiresSteeringDirectionConfirmation(
                  Command(LocalVehicleTestCommandKind.Drive, 0.02, 0.15, 2, 0.01)) &&
              !LocalVehicleTestControlPolicy.RequiresSteeringDirectionConfirmation(
                  Command(LocalVehicleTestCommandKind.Steering, 0.1, 0)),
            "steering direction confirmation was not limited to combined movement that requests a turn");

        var wrongGrid = Command(LocalVehicleTestCommandKind.Steering, 0.1, 0);
        var wrongGridAuthorization = new LocalVehicleTestAuthorization(instance, run, fixture,
            "explicit-local-test-run:20261021", grid + 1, controller, camera, now.AddMinutes(5));
        Check(!LocalVehicleTestControlPolicy.CanDispatch(wrongGridAuthorization, readiness, wrongGrid,
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test grant accepted a different grid");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization, readiness,
                Command(LocalVehicleTestCommandKind.Steering, 0.1, 0),
                instance, "33333333333333333333333333333333", fixture, grid, controller, camera, now, out reason),
            "local test policy accepted a different run");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization, readiness,
                Command(LocalVehicleTestCommandKind.Steering, 0.1, 0),
                instance, run, "44444444444444444444444444444444", grid, controller, camera, now, out reason),
            "local test policy accepted a different fixture");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization, readiness,
                Command(LocalVehicleTestCommandKind.Steering, 0.1, 0),
                instance, run, fixture, grid, controller + 1, camera, now, out reason),
            "local test policy accepted a different controller");
        var wrongCameraAuthorization = new LocalVehicleTestAuthorization(instance, run, fixture,
            "explicit-local-test-run:20261021", grid, controller, camera + 1, now.AddMinutes(5));
        Check(!LocalVehicleTestControlPolicy.CanDispatch(wrongCameraAuthorization, readiness, wrongGrid,
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted an authorization for a different camera");
        var expiredAuthorization = new LocalVehicleTestAuthorization(instance, run, fixture,
            "explicit-local-test-run:20261021", grid, controller, camera, now);
        Check(!LocalVehicleTestControlPolicy.CanDispatch(expiredAuthorization, readiness,
                Command(LocalVehicleTestCommandKind.Brake, 1, 0),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted an expired run grant");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization, readiness,
                Command(LocalVehicleTestCommandKind.Neutral, 0, 0, 0),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted a command whose timeout had already elapsed");
        Check(reason == "local test command expired before dispatch or during execution",
            "expired local test command did not report its distinct terminal reason");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization, readiness,
                Command(LocalVehicleTestCommandKind.Propulsion, 0.04, 0.5, 20),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted an excessive propulsion value, speed, or expiry");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization,
                new LocalVehicleTestReadiness(instance, run, fixture, grid, controller, wheelIds,
                    new List<long> { grid, grid, grid, grid + 1 }, now, true, true, true, true, true, true),
                Command(LocalVehicleTestCommandKind.Steering, 0.1, 0),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted a wheel outside the exact enrolled grid");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization,
                new LocalVehicleTestReadiness(instance, run, fixture, grid, controller, wheelIds,
                    wheelGridIds, now.AddSeconds(-2), true, true, true, true, true, true),
                Command(LocalVehicleTestCommandKind.Steering, 0.1, 0),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted stale motion telemetry");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization,
                new LocalVehicleTestReadiness(instance, run, fixture, grid, controller, wheelIds,
                    wheelGridIds, now, true, true, false, true, true, true),
                Command(LocalVehicleTestCommandKind.Propulsion, 0.02, 0.15),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "local test policy accepted propulsion without the independent stop path");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization,
                new LocalVehicleTestReadiness(instance, run, fixture, grid, controller, wheelIds,
                    wheelGridIds, now, true, true, true, true, true, true, 0, 0, true, true, true),
                Command(LocalVehicleTestCommandKind.Drive, 0.02, 0.15, 2, 0.1),
                instance, run, fixture, grid, controller, camera, now, out reason),
            "combined local drive was allowed in stationary-steering-only mode");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization,
                new LocalVehicleTestReadiness(instance, run, fixture, grid, controller, wheelIds,
                    wheelGridIds, now, true, true, true, true, true, true,
                    groundContactVerified: true, gravityVerified: true),
                Command(LocalVehicleTestCommandKind.Propulsion, 0.02, 0.15),
                instance, run, fixture, grid, controller, camera, now, out reason) &&
              reason.Contains("clearance", StringComparison.Ordinal),
            "propulsion was allowed based only on a center-camera ray without full-assembly clearance");
        Check(!LocalVehicleTestControlPolicy.CanDispatch(authorization,
                new LocalVehicleTestReadiness(instance, run, fixture, grid, controller, wheelIds,
                    wheelGridIds, now, true, true, true, true, true, true),
                Command(LocalVehicleTestCommandKind.Propulsion, 0.01, 0.1),
                instance, run, fixture, grid, controller, camera, now, out reason) &&
              reason.Contains("ground", StringComparison.Ordinal),
            "local test dispatched without fresh ground-contact and gravity evidence");

        LocalVehicleTestAuthorization decodedAuthorization;
        Check(LocalVehicleTestWire.TryParseAuthorization(LocalVehicleTestWire.FormatAuthorization(authorization),
                out decodedAuthorization) && decodedAuthorization.GridId == grid &&
              decodedAuthorization.CameraId == camera &&
              decodedAuthorization.AuthorizationId == authorization.AuthorizationId,
            "local test authorization mailbox did not preserve exact identity");
        Check(LocalVehicleTestWire.FormatAuthorization(authorization).StartsWith("VWLA2|", StringComparison.Ordinal) &&
              !LocalVehicleTestWire.TryParseAuthorization("VWLA1|" + instance + "|" + run + "|" + fixture +
                  "|old-grant|" + grid + "|" + controller + "|" + now.AddMinutes(5).Ticks + "\n", out decodedAuthorization),
            "camera-unbound legacy authorizations were not rejected");
        LocalVehicleTestCommand decodedCommand;
        var propulsion = Command(LocalVehicleTestCommandKind.Propulsion, 0.02, 0.15);
        Check(LocalVehicleTestWire.TryParseCommand(LocalVehicleTestWire.FormatCommand(propulsion), out decodedCommand) &&
              decodedCommand.GridId == grid && decodedCommand.Value == propulsion.Value &&
              decodedCommand.Kind == LocalVehicleTestCommandKind.Propulsion,
            "local test command mailbox did not preserve exact command values");
        var drive = Command(LocalVehicleTestCommandKind.Drive, 0.02, 0.15, 2, -0.12);
        Check(LocalVehicleTestWire.FormatCommand(drive).StartsWith("VWLC2|", StringComparison.Ordinal) &&
              LocalVehicleTestWire.TryParseCommand(LocalVehicleTestWire.FormatCommand(drive), out decodedCommand) &&
              decodedCommand.Kind == LocalVehicleTestCommandKind.Drive && decodedCommand.Value == 0.02 &&
              decodedCommand.SteeringValue == -0.12 && decodedCommand.MaximumSpeedMetersPerSecond == 0.15,
            "combined local steering/propulsion values did not round-trip through the v2 mailbox");
        Check(!LocalVehicleTestWire.TryParseCommand("VWLC1|bad|" + instance + "|" + run + "|" + fixture +
                "|" + grid + "|" + controller + "|propulsion|NaN|0.1|1|2\n", out decodedCommand),
            "local test command mailbox accepted non-finite actuator values");
        var expectedStop = new LocalVehicleTestReceipt("stop-request", "stopped", "readback_verified",
            now, 0, 0, 3, true, true, true);
        Check(LocalVehicleTestWire.TryParseReceipt(LocalVehicleTestWire.FormatReceipt(expectedStop), out var decodedReceipt) &&
              decodedReceipt.CommandId == expectedStop.CommandId && decodedReceipt.ActuatorsNeutralized &&
              decodedReceipt.BrakesRequested && decodedReceipt.PhysicalStopObserved &&
              decodedReceipt.ConsecutiveStationarySamples == 3,
            "local test stop receipt did not preserve acknowledged neutralization and stationary samples");
        Check(!LocalVehicleTestWire.TryParseReceipt("VWLR1|stop-request|stopped|reason|0|NaN|0|3|1|1|1\n", out decodedReceipt),
            "local test receipt accepted non-finite motion telemetry");
    }

    private static void LocalVehicleTestBaselineIsFailClosed()
    {
        var wheels = new List<long>(LocalVehicleTestBindingPolicy.WheelIds);
        var grids = new List<long>(LocalVehicleTestBindingPolicy.WheelGridIds);
        var exact = LocalVehicleTestBindingPolicy.IsExactRun(LocalVehicleTestBindingPolicy.FreshInstance,
            "0123456789abcdef0123456789abcdef", "0123456789abcdef0123456789abcdef",
            LocalVehicleTestBindingPolicy.GridId, LocalVehicleTestBindingPolicy.ControllerId,
            LocalVehicleTestBindingPolicy.FreshInstanceCameraId);
        Check(exact && LocalVehicleTestBindingPolicy.HasExactWheelMap(wheels, grids),
            "fresh candidate baseline rejected exact pinned run and suspension-to-subgrid pairs");
        Check(LocalVehicleTestBindingPolicy.HasExactModAllowlist(
                  new List<ulong>(LocalVehicleTestBindingPolicy.FixtureModIds)) &&
              !LocalVehicleTestBindingPolicy.HasExactModAllowlist(new List<ulong> { 999999999UL }),
            "fixture writer audit accepted an unexpected world mod");
        Check(!LocalVehicleTestBindingPolicy.IsExactRun("land-local-test-codex-truck-20261022-e",
                "0123456789abcdef0123456789abcdef", "0123456789abcdef0123456789abcdef",
                LocalVehicleTestBindingPolicy.GridId, LocalVehicleTestBindingPolicy.ControllerId,
                LocalVehicleTestBindingPolicy.FreshInstanceCameraId),
            "baseline accepted superseded E");
        Check(!LocalVehicleTestBindingPolicy.IsExactRun(LocalVehicleTestBindingPolicy.FreshInstance,
                "0123456789abcdef0123456789abcdef", "0123456789abcdef0123456789abcdef",
                LocalVehicleTestBindingPolicy.GridId, LocalVehicleTestBindingPolicy.ControllerId,
                LocalVehicleTestBindingPolicy.FreshInstanceCameraId + 1),
            "baseline accepted a camera that was not bound to the fresh exact fixture");
        Check(LocalVehicleTestBindingPolicy.CameraIdFor("some-other-instance") == 0L &&
              !LocalVehicleTestBindingPolicy.IsExactRun("some-other-instance",
                  "0123456789abcdef0123456789abcdef", "0123456789abcdef0123456789abcdef",
                  LocalVehicleTestBindingPolicy.GridId, LocalVehicleTestBindingPolicy.ControllerId,
                  LocalVehicleTestBindingPolicy.FreshInstanceCameraId),
            "another instance inherited the Hydro Scout camera binding");
        var wrongGrids = new List<long>(grids);
        wrongGrids[0]++;
        Check(!LocalVehicleTestBindingPolicy.HasExactWheelMap(wheels, wrongGrids),
            "baseline accepted a wrong suspension top-grid pair");
        Check(LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, true, true,
                true, true, true, true, 20, 2.0),
            "baseline rejected its complete minimum live evidence");
        Check(!LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, false, false,
                true, true, true, true, 20, 2.0),
            "baseline accepted a missing camera");
        Check(!LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, true, true,
                false, true, true, true, 20, 2.0),
            "baseline accepted a blocked camera path");
        Check(!LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, true, true,
                true, true, true, true, 19, 2.0) &&
              !LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, true, true,
                true, true, true, true, 20, 1.99),
            "baseline accepted too few samples or too little stable time");
        Check(!LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, false, true, true,
                true, true, true, true, 20, 2.0) &&
              !LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, false, true, true, true,
                true, true, true, true, 20, 2.0),
            "baseline accepted missing chassis or wheel-grid physics");
        Check(!LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, true, true,
                true, true, false, true, 20, 2.0) &&
              !LocalVehicleTestBindingPolicy.CanAcceptBaseline(true, true, true, true, true,
                true, true, true, false, 20, 2.0),
            "baseline accepted missing ground support or measurable gravity");
        Check(LocalVehicleTestBindingPolicy.ShouldSample(6) &&
              !LocalVehicleTestBindingPolicy.ShouldSample(7) &&
              !LocalVehicleTestBindingPolicy.ShouldSample(1806),
            "baseline sampling cadence or bounded duration changed");
        Check(LocalVehicleTestBindingPolicy.IsForwardOnly(LocalVehicleTestCommandKind.Drive, 0.03) &&
              !LocalVehicleTestBindingPolicy.IsForwardOnly(LocalVehicleTestCommandKind.Drive, -0.01) &&
              LocalVehicleTestBindingPolicy.IsForwardOnly(LocalVehicleTestCommandKind.Steering, 0),
            "front-camera clearance authorized reverse propulsion or rejected steering calibration");
        Check(LocalVehicleTestBindingPolicy.AreSubgridsStationary(new[] { 0.01, 0.02 },
                  new[] { 0.01, 0.02 }, new[] { 0.01, 0.05 }) &&
              !LocalVehicleTestBindingPolicy.AreSubgridsStationary(new[] { 0.01, 0.021 },
                  new[] { 0.01, 0.01 }, new[] { 0.01, 0.01 }),
            "mechanical subgrid speed or drift thresholds were not enforced fail-closed");
        Check(!LocalVehicleTestBindingPolicy.AreSubgridsStationary(new[] { 0.01 },
                  new[] { 0.01, 0.01 }, new[] { 0.01 }) &&
              !LocalVehicleTestBindingPolicy.AreSubgridsStationary(new[] { 0.01, 0.01 },
                  new[] { 0.01, 0.01 }, new[] { 0.01, 0.051 }),
            "subgrid evidence accepted incomplete rotor coverage or excessive drift");
        Check(LocalVehicleTestBindingPolicy.IsDistinctStopSample(100, 101) &&
              !LocalVehicleTestBindingPolicy.IsDistinctStopSample(101, 101) &&
              LocalVehicleTestBindingPolicy.CanConfirmStop(true, true, true, true, 3) &&
              !LocalVehicleTestBindingPolicy.CanConfirmStop(true, true, true, false, 3) &&
              !LocalVehicleTestBindingPolicy.CanConfirmStop(true, false, true, true, 3),
            "stop confirmation accepted duplicate samples, moving subgrids, or missing readbacks");
        var rotorWindow = new Dictionary<long, double[]>();
        Check(LocalVehicleTestBindingPolicy.ObserveRotorPosition(rotorWindow, 99,
                  new[] { 0.0, 0.0, 0.0 }, 0.05, true, out var rotorDrift) && rotorDrift == 0 &&
              !LocalVehicleTestBindingPolicy.ObserveRotorPosition(rotorWindow, 99,
                  new[] { 0.06, 0.0, 0.0 }, 0.05, true, out rotorDrift) &&
              rotorWindow.Count == 0 &&
              LocalVehicleTestBindingPolicy.ObserveRotorPosition(rotorWindow, 99,
                  new[] { 0.06, 0.0, 0.0 }, 0.05, true, out rotorDrift) && rotorDrift == 0 &&
              LocalVehicleTestBindingPolicy.ObserveRotorPosition(rotorWindow, 99,
                  new[] { 0.08, 0.0, 0.0 }, 0.05, true, out rotorDrift) &&
              Math.Abs(rotorDrift - 0.02) < 1e-9,
            "baseline rotor-position window did not re-anchor after early settling drift");
    }

    private static void LocalVehicleTestWireUsesCSharp6Syntax()
    {
        var source = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory,
            "../../../../../Data/Scripts/Voidwright/Core/LocalVehicleTestControl.cs"));
        var text = File.ReadAllText(source);
        Check(!text.Contains("out var ", StringComparison.Ordinal) &&
              !text.Contains(" is LocalVehicleTest", StringComparison.Ordinal),
            "the game mod script contains syntax newer than the C# 6 compiler supports");
    }

    private static void PlayerSessionJoinGateIsFailClosed()
    {
        Check(!PlayerSessionJoinAdmissionPolicy.ShouldReject(true, true),
            "open PlayerSession gate rejected a server-approved join");
        Check(PlayerSessionJoinAdmissionPolicy.ShouldReject(false, true),
            "closed PlayerSession gate accepted a server-approved join");
        Check(!PlayerSessionJoinAdmissionPolicy.ShouldReject(true, false),
            "open PlayerSession gate overrode an existing rejection");
        Check(!PlayerSessionJoinAdmissionPolicy.ShouldReject(false, false),
            "closed PlayerSession gate changed an existing rejection");
    }

    private static void PlayerSessionAdmissionWireIsExact()
    {
        var commandText = "VWPS1\t" + new string('1', 32) + "\tfixture-w\t" + new string('2', 32) +
            "\t" + new string('3', 32) + "\topen\texplicit-session-admission\tleave-connected\tobserve-only\n";
        Check(PlayerSessionAdmissionWire.TryParseCommand(commandText, out var command),
            "valid PlayerSession command was rejected");
        Check(command.Instance == "fixture-w" && command.SessionId == new string('2', 32) && command.Accepting,
            "PlayerSession command fields were not preserved");
        Check(!PlayerSessionAdmissionWire.TryParseCommand(commandText.Replace("fixture-w", "../other"), out command),
            "path-traversing instance identity was accepted");
        Check(!PlayerSessionAdmissionWire.TryParseCommand(commandText + "extra", out command),
            "extra command fields were accepted");
        Check(!PlayerSessionAdmissionWire.TryParseCommand(commandText.Replace("leave-connected", "arbitrary"), out command),
            "unknown existing-player policy was accepted");
        Check(PlayerSessionAdmissionWire.FormatChallenge("fixture-w", new string('3', 32), false, true)
                  .StartsWith("VWPH1\tfixture-w\t" + new string('3', 32) + "\tclosed\ttrue", StringComparison.Ordinal),
            "challenge did not bind the current server epoch and closed gate");
        Check(PlayerSessionAdmissionWire.FormatReceipt(commandForWire(commandText), true, true)
                  .Contains("\tapplied\ttrue\t"),
            "receipt did not record the applied session transition");
    }

    private static PlayerSessionAdmissionWire.Command commandForWire(string text)
    {
        PlayerSessionAdmissionWire.Command command;
        if (!PlayerSessionAdmissionWire.TryParseCommand(text, out command))
            throw new InvalidOperationException("wire test command unexpectedly failed to parse");
        return command;
    }

    private static void LocalVehicleTestDirectionProofCarryIsFailClosed()
    {
        Check(LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, true, true, true, 0.02, 0.02),
            "exact prior proof and safe live state did not carry forward");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(false, true, true, true, true, true, 0, 0),
            "missing prior receipt was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, false, true, true, true, true, 0, 0),
            "changed live wheel map was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, false, true, true, true, 0, 0),
            "unknown steering orientation was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, false, true, true, 0, 0),
            "missing verified stop path was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, true, false, true, 0, 0),
            "another movement writer was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, true, true, false, 0, 0),
            "non-neutral actuators were accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, true, true, true, 0.020001, 0),
            "linear speed above the existing stationary bound was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, true, true, true, 0, 0.020001),
            "angular speed above the existing stationary bound was accepted");
        Check(!LocalVehicleTestDirectionProofPolicy.CanCarryForward(true, true, true, true, true, true, double.NaN, 0),
            "non-finite speed was accepted");
    }

    private static void LocalVehicleTestDisplacementIsFailClosed()
    {
        Check(LocalVehicleTestDisplacementPolicy.CanInitialize(false, true, true, true, 0, 0),
            "neutral stop-ready run did not initialize displacement baseline");
        Check(!LocalVehicleTestDisplacementPolicy.CanInitialize(true, true, true, true, 0, 0),
            "run displacement baseline was reinitialized after it was already set");
        Check(!LocalVehicleTestDisplacementPolicy.CanInitialize(false, false, true, true, 0, 0),
            "moving actuators initialized a displacement baseline");
        Check(!LocalVehicleTestDisplacementPolicy.CanInitialize(false, true, false, true, 0, 0),
            "missing stop path initialized a displacement baseline");
        Check(!LocalVehicleTestDisplacementPolicy.CanInitialize(false, true, true, false, 0, 0),
            "un-audited movement writer initialized a displacement baseline");
        Check(!LocalVehicleTestDisplacementPolicy.CanInitialize(false, true, true, true, double.NaN, 0),
            "non-finite speed initialized a displacement baseline");

        Check(LocalVehicleTestDisplacementPolicy.TryMeasure(1, 2, 3, 4, 6, 3, out var distance) &&
              Math.Abs(distance - 5) < 1e-12,
            "run displacement was not measured from the retained baseline");
        Check(!LocalVehicleTestDisplacementPolicy.TryMeasure(1, 2, 3, double.PositiveInfinity, 6, 3, out _),
            "non-finite position produced a valid displacement");
        Check(!LocalVehicleTestDisplacementPolicy.Exceeds(24.999, 25),
            "a displacement below its configured limit was rejected");
        Check(LocalVehicleTestDisplacementPolicy.Exceeds(25, 25),
            "a displacement exactly at its configured limit was accepted");
        Check(LocalVehicleTestDisplacementPolicy.Exceeds(25.001, 25),
            "a displacement above its configured limit was accepted");
        Check(LocalVehicleTestDisplacementPolicy.Exceeds(double.NaN, 25),
            "a non-finite displacement was accepted");
        Check(LocalVehicleTestDisplacementPolicy.Exceeds(0, double.NaN),
            "a non-finite displacement limit was accepted");
    }

    private static void BlockLifecycleDiagnosticBindingIsFailClosed()
    {
        const string run = "11111111111111111111111111111111";
        const string session = "22222222222222222222222222222222";
        const string labRun = "33333333333333333333333333333333";
        const string fixture = "44444444444444444444444444444444";
        const string nonce = "55555555555555555555555555555555";
        var target = new BlockLifecycleDiagnosticTarget
        {
            GridEntityId = 105034224363529183,
            GridName = "Blue Truck",
            ControllerEntityId = 83468039688685570,
            ControllerType = "MyObjectBuilder_Cockpit",
            ControllerSubtype = "SmallBlockCapCockpit",
            CoreEntityId = 138593789302115959,
            CoreSubtype = "VoidwrightNavigationControllerSmall",
            CameraEntityId = 81617799316996022,
            CameraSubtype = BlockLifecycleDiagnosticTarget.ExpectedFixtureCameraSubtype,
            SourceTreeSha256 = new string('a', 64),
            InstrumentationLedgerSha256 = new string('b', 64)
        };
        var snapshot = new BlockLifecycleDiagnosticSnapshot
        {
            Phase = "after-entity-initialization",
            RunId = run,
            SessionId = session,
            LabRunId = labRun,
            FixtureId = fixture,
            BootstrapNonce = nonce,
            SourceTreeSha256 = target.SourceTreeSha256,
            InstrumentationLedgerSha256 = target.InstrumentationLedgerSha256,
            CapturedUtc = DateTime.SpecifyKind(new DateTime(2026, 10, 20, 18, 0, 0), DateTimeKind.Utc),
            TargetGridEntityId = target.GridEntityId,
            TargetGridName = target.GridName,
            TargetGridFound = true,
            BlockCount = 4
        };
        snapshot.Blocks.Add(new BlockLifecycleObservedBlock
        {
            EntityId = target.ControllerEntityId,
            HasEntityId = true,
            DefinitionType = target.ControllerType,
            SubtypeId = target.ControllerSubtype
        });
        snapshot.Blocks.Add(new BlockLifecycleObservedBlock
        {
            EntityId = target.CoreEntityId,
            HasEntityId = true,
            DefinitionType = "MyObjectBuilder_UpgradeModule",
            SubtypeId = target.CoreSubtype
        });
        snapshot.Blocks.Add(new BlockLifecycleObservedBlock
        {
            EntityId = target.CameraEntityId,
            HasEntityId = true,
            DefinitionType = "MyObjectBuilder_CameraBlock",
            SubtypeId = target.CameraSubtype
        });
        snapshot.Blocks.Add(new BlockLifecycleObservedBlock
        {
            EntityId = 0,
            HasEntityId = false,
            DefinitionType = "MyObjectBuilder_CubeBlock",
            SubtypeId = "LargeBlockArmorBlock"
        });

        Check(BlockLifecycleDiagnosticBindingPolicy.IsBound(snapshot, target, run, session, labRun, fixture, nonce),
            "valid load snapshot failed schema and authority binding");
        Check(BlockLifecycleDiagnosticBindingPolicy.ContainsExpectedBlocks(snapshot, target),
            "valid snapshot did not contain the exact Core, controller, and camera identities");
        Check(target.CameraSubtype == "SmallCameraBlock",
            "lifecycle fixture camera binding is not pinned to the base-game camera subtype");
        snapshot.Blocks[2].SubtypeId = "SmallCameraTopMounted";
        Check(!BlockLifecycleDiagnosticBindingPolicy.ContainsExpectedBlocks(snapshot, target),
            "legacy DLC-tagged camera subtype was accepted for the lifecycle fixture");
        snapshot.Blocks[2].SubtypeId = target.CameraSubtype;
        using (var document = JsonDocument.Parse(snapshot.ToJson()))
        {
            var root = document.RootElement;
            Check(root.GetProperty("schema").GetString() == BlockLifecycleDiagnosticSnapshot.CurrentSchema &&
                  root.GetProperty("schemaVersion").GetInt32() == 1,
                "diagnostic JSON schema header was not serialized");
            Check(root.GetProperty("targetGridEntityId").GetInt64() == target.GridEntityId &&
                  root.GetProperty("fixtureId").GetString() == fixture &&
                  root.GetProperty("blocks").GetArrayLength() == snapshot.BlockCount,
                "diagnostic JSON lost target binding or the complete block list");
            Check(root.GetProperty("blocks")[3].GetProperty("entityId").ValueKind == JsonValueKind.Null,
                "blocks without a runtime entity id were not represented as null");
        }

        var presave = new BlockLifecycleDiagnosticSnapshot
        {
            Schema = snapshot.Schema,
            SchemaVersion = snapshot.SchemaVersion,
            Phase = "before-first-world-save",
            RunId = run,
            SessionId = session,
            LabRunId = labRun,
            FixtureId = fixture,
            BootstrapNonce = nonce,
            SourceTreeSha256 = target.SourceTreeSha256,
            InstrumentationLedgerSha256 = target.InstrumentationLedgerSha256,
            TargetGridEntityId = target.GridEntityId,
            TargetGridName = target.GridName,
            TargetGridFound = true,
            BlockCount = snapshot.BlockCount
        };
        presave.Blocks.AddRange(snapshot.Blocks);
        Check(BlockLifecycleDiagnosticBindingPolicy.IsBound(presave, target, run, session, labRun, fixture, nonce),
            "pre-save snapshot phase was rejected");

        var wrongFixture = new BlockLifecycleDiagnosticSnapshot
        {
            Schema = snapshot.Schema,
            SchemaVersion = snapshot.SchemaVersion,
            Phase = snapshot.Phase,
            RunId = run,
            SessionId = session,
            LabRunId = labRun,
            FixtureId = new string('6', 32),
            BootstrapNonce = nonce,
            SourceTreeSha256 = target.SourceTreeSha256,
            InstrumentationLedgerSha256 = target.InstrumentationLedgerSha256,
            TargetGridEntityId = target.GridEntityId,
            TargetGridName = target.GridName,
            TargetGridFound = true,
            BlockCount = snapshot.BlockCount
        };
        wrongFixture.Blocks.AddRange(snapshot.Blocks);
        Check(!BlockLifecycleDiagnosticBindingPolicy.IsBound(wrongFixture, target, run, session, labRun, fixture, nonce),
            "wrong fixture identity was accepted");

        var wrongSchema = new BlockLifecycleDiagnosticSnapshot
        {
            Schema = "unknown",
            Phase = snapshot.Phase,
            RunId = run,
            SessionId = session,
            LabRunId = labRun,
            FixtureId = fixture,
            BootstrapNonce = nonce,
            SourceTreeSha256 = target.SourceTreeSha256,
            InstrumentationLedgerSha256 = target.InstrumentationLedgerSha256,
            TargetGridEntityId = target.GridEntityId,
            TargetGridName = target.GridName,
            TargetGridFound = true,
            BlockCount = snapshot.BlockCount
        };
        wrongSchema.Blocks.AddRange(snapshot.Blocks);
        Check(!BlockLifecycleDiagnosticBindingPolicy.IsBound(wrongSchema, target, run, session, labRun, fixture, nonce),
            "unknown diagnostic schema was accepted");

        snapshot.Blocks.RemoveAt(2);
        snapshot.BlockCount--;
        Check(BlockLifecycleDiagnosticBindingPolicy.IsBound(snapshot, target, run, session, labRun, fixture, nonce),
            "load snapshot with missing instrumented block was discarded instead of reported");
        Check(!BlockLifecycleDiagnosticBindingPolicy.ContainsExpectedBlocks(snapshot, target),
            "missing camera was reported present");
        snapshot.Blocks.Add(snapshot.Blocks[0]);
        snapshot.BlockCount++;
        Check(!BlockLifecycleDiagnosticBindingPolicy.IsBound(snapshot, target, run, session, labRun, fixture, nonce),
            "duplicate runtime block entity id was accepted");
    }

    private static void WRaisedBlockFanDetoursEarly()
    {
        var clearances = new[]
        {
            8.0, 6.489, 5.696, 5.217, 4.95, 4.85, 4.9, 5.108, 5.508,
            6.181, 7.293, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0
        };
        var decision = DepthAvoidancePolicy.SelectHeading(-0.06, DepthFanAngles(), clearances,
            8.0, 6.5, 0);
        Check(decision.Status == DepthAvoidanceStatus.Avoid &&
            decision.HeadingRadians > 0.15 && decision.MinimumClearanceMeters >= 6.5,
            "W obstacle fan did not select a measured side corridor before contact");
    }

    private static void BoundedReverseRecoveryFailsClosed()
    {
        var history = new LandRecoveryAttemptHistory();
        var oldRun = "11111111111111111111111111111111";
        var newRun = "22222222222222222222222222222222";
        Check(history.TryAdd(oldRun, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "R",
                7574.0, 8753.0, -16206.0, Math.PI / 4.0),
            "W reverse attempt could not be recorded");
        Check(history.TryAdd(oldRun, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "O",
                7573.0, 8752.0, -16206.0, 0.2) &&
            history.HasReverseAttemptInEarlierRun(newRun) &&
            history.HasForwardOpportunityInEarlierRun(newRun,
                7573.1, 8752.1, -16206.0, 0.21) &&
            !history.HasForwardOpportunityInEarlierRun(newRun,
                7578.0, 8752.0, -16206.0, 0.2),
            "W forward opportunity checkpoint was not exact-pose bound");
        double savedHeading;
        Check(history.TryGetForwardOpportunityAtPose(newRun,
                7573.1, 8752.1, -16206.0, out savedHeading) &&
            Math.Abs(savedHeading - 0.2) < 1e-9 &&
            !history.TryGetForwardOpportunityAtPose(newRun,
                7578.0, 8752.0, -16206.0, out savedHeading),
            "W saved opportunity did not bind the fresh forward route to the stopped pose");
        Check(!history.HasForwardRightRepositionInEarlierRun(newRun) &&
            history.TryAdd(oldRun, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "Q",
                7573.0, 8752.0, -16206.0, Math.PI / 6.0) &&
            history.HasForwardRightRepositionInEarlierRun(newRun),
            "W forward-right reposition was not recorded as a one-time attempt");
        var premature = new LandRecoveryAttemptHistory();
        Check(premature.TryAdd(oldRun, "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", "R",
                7572.0, 8748.0, -16207.0, Math.PI / 4.0) &&
            premature.TryAdd(oldRun, "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", "O",
                7572.17, 8748.0, -16207.0, 0.2) &&
            !premature.HasForwardOpportunityInEarlierRun(newRun,
                7572.17, 8748.0, -16207.0, 0.2),
            "premature W opportunity marker survived the physical displacement gate");
        Check(premature.WasReverseAttemptAtUnchangedPose(newRun,
                7572.05, 8748.0, -16207.0, Math.PI / 4.0) &&
            !premature.WasReverseAttemptAtUnchangedPose(newRun,
                7572.17, 8748.0, -16207.0, Math.PI / 4.0),
            "W could not continue a full-left reverse arc after measurable progress");
        LandRecoveryAttemptHistory restored;
        Check(LandRecoveryAttemptHistory.TryParse(history.Serialize(), out restored) &&
            restored.Count == 3 &&
            restored.WasTriedInEarlierRun(newRun, "R", 7574.3, 8753.1,
                -16206.1, Math.PI / 4.0 + 0.03) &&
            !restored.WasTriedInEarlierRun(newRun, "R", 7578.0, 8753.0,
                -16206.0, Math.PI / 4.0) &&
            !restored.WasTriedInEarlierRun(oldRun, "R", 7574.0, 8753.0,
                -16206.0, Math.PI / 4.0) &&
            !LandRecoveryAttemptHistory.TryParse(history.Serialize().Replace("7574", "7575"),
                out restored),
            "W recovery history failed novelty or tamper detection");
        var corridor = new LandRecoveryAttemptHistory();
        Check(corridor.TryAdd(oldRun, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "P",
                1.0, 0, 0, 0) &&
            corridor.TryAdd(oldRun, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "P",
                2.0, 0, 0, 0) &&
            corridor.WasCorridorDrivenInEarlierRun(newRun,
                new[] { new TripwireVector3(0, 0, 0), new TripwireVector3(0.5, 0, 0),
                    new TripwireVector3(1, 0, 0), new TripwireVector3(1.5, 0, 0),
                    new TripwireVector3(2, 0, 0), new TripwireVector3(2.5, 0, 0) }, 0, 0, 0) &&
            !corridor.WasCorridorDrivenInEarlierRun(newRun,
                new[] { new TripwireVector3(0, 2, 0), new TripwireVector3(1, 2, 0),
                    new TripwireVector3(2, 2, 0) }, 0, 0, 0),
            "W route novelty did not distinguish an executed corridor from a new one");
        var rearHeadings = LandReverseRecoveryPolicy.CandidateHeadingsRadians(-0.9);
        var greenSideHeadings = LandReverseRecoveryPolicy.GreenSideEscapeHeadingsRadians();
        Check(greenSideHeadings.Length == 5 &&
            Math.Abs(greenSideHeadings[0] - Math.PI / 4.0) < 1e-9 &&
            Math.Abs(DepthAvoidancePolicy.SteeringCommand(greenSideHeadings[0], true) - 1.0) < 1e-9 &&
            Math.Abs(DepthAvoidancePolicy.SteeringCommand(greenSideHeadings[1], true) - 0.5) < 1e-9,
            "W Green-side reverse escape did not request full left steering first");
        Check(LandReverseRecoveryPolicy.MaximumStationaryHoldTicks == 600 &&
            LandReverseRecoveryPolicy.RequiredStationarySamples == 3 &&
            LandReverseRecoveryPolicy.StationarySampleIntervalTicks == 30,
            "bounded reverse hold lost its three-sample stationary requirement");
        Check(rearHeadings.Length == 5 &&
            Math.Abs(rearHeadings[0] + Math.PI / 4.0) < 1e-9 &&
            Math.Abs(rearHeadings[1] + Math.PI / 6.0) < 1e-9 &&
            rearHeadings[2] == 0 &&
            Math.Abs(rearHeadings[4] - Math.PI / 4.0) < 1e-9 &&
            Array.TrueForAll(rearHeadings, heading =>
                Math.Abs(heading) <= LandDetourPreviewPolicy.MaximumHeadingRadians),
            "rear escape did not prioritize a bounded route-facing turn");
        Check(LandReverseRecoveryPolicy.CandidateHeadingsRadians(double.NaN).Length == 0 &&
            LandReverseRecoveryPolicy.CandidateHeadingsRadians(0)[0] == 0,
            "invalid or straight route heading selected an unsafe turn");
        Check(LandReverseRecoveryPolicy.IsAuthorized("12cc7136a467f8291fa9b515cb57254d",
            7635.9, 8793.25, -16179.98, 0.1, 3.1, 3600),
            "exact Yellow recovery permission was rejected");
        Check(!LandReverseRecoveryPolicy.IsAuthorized("wrong", 7635.9, 8793.25,
            -16179.98, 0.1, 3.1, 3600) &&
            !LandReverseRecoveryPolicy.IsAuthorized("12cc7136a467f8291fa9b515cb57254d",
                7635.9, 8793.25, -16179.97, 0.1, 3.1, 3600),
            "wrong fixture or changed destination granted backing authority");
        var forward = new VehicleClearanceResult
        {
            Status = VehicleClearanceStatus.Blocked,
            ReasonCode = "swept_envelope_intersects_obstacle"
        };
        var rear = new VehicleClearanceResult
        {
            Status = VehicleClearanceStatus.Traversable,
            ReasonCode = "swept_volume_and_support_verified"
        };
        Check(LandReverseRecoveryPolicy.CanEnter(true, forward, rear, 0.1, 0.08, 0),
            "fresh verified rear sweep could not start one bounded recovery");
        Check(!LandReverseRecoveryPolicy.CanEnter(true, forward, rear, 0.35, 0.08, 0) &&
            LandReverseRecoveryPolicy.CanEnter(true, forward, rear, 0.35, 0.08, 0, true) &&
            !LandReverseRecoveryPolicy.CanEnter(true, forward, rear, 0.55, 0.08, 0, true),
            "stationary hold revalidation lost its separate bounded path allowance");
        var clearForward = new VehicleClearanceResult
        {
            Status = VehicleClearanceStatus.Traversable,
            ReasonCode = "swept_volume_and_support_verified"
        };
        Check(!LandReverseRecoveryPolicy.CanEnter(true, clearForward, rear, 0.1, 0.08, 0),
            "reverse-first route bypassed proven forward obstruction");
        Check(!LandReverseRecoveryPolicy.CanEnter(false, forward, rear, 0.1, 0.08, 0) &&
            !LandReverseRecoveryPolicy.CanEnter(true, forward,
                new VehicleClearanceResult { Status = VehicleClearanceStatus.Unknown }, 0.1, 0.08, 0) &&
            !LandReverseRecoveryPolicy.CanEnter(true, clearForward,
                new VehicleClearanceResult { Status = VehicleClearanceStatus.Unknown }, 0.1, 0.08, 0) &&
            !LandReverseRecoveryPolicy.CanEnter(true, forward, rear, 0.3, 0.08, 0) &&
            !LandReverseRecoveryPolicy.CanEnter(true, forward, rear, 0.1, 0.08, 1),
            "missing authority, unknown rear, late entry or repeated recovery was accepted");
        Check(LandReverseRecoveryPolicy.CanContinue(true, rear, 1.9, 2.0, 0.08) &&
            !LandReverseRecoveryPolicy.CanContinue(true, rear, 2.0, 2.0, 0.08) &&
            !LandReverseRecoveryPolicy.CanContinue(true, rear, 0.5, 2.0, 0.16) &&
            LandReverseRecoveryPolicy.IsStationaryHoldSample(0.03, 0.002) &&
            !LandReverseRecoveryPolicy.IsStationaryHoldSample(0.06, 0.002),
            "reverse path or measured speed cap did not stop recovery");
        var mission = new LandMissionStateMachine();
        Check(mission.Start(0) && mission.PoseAcquired(1, true) &&
            mission.SenseCompleted(2, true) && mission.PlanCompleted(3, true) &&
            mission.BeginRecovery(4, 3, true) && mission.RecoveryAttempts == 1 &&
            mission.ResumeAfterRecovery(94, true) && mission.State == LandMissionState.AcquirePose,
            "mission did not return to fresh pose after a bounded stationary hold");
    }

    private static void DetailedSweepRequiresCompleteSeparation()
    {
        var model = new AgentWireframeModel();
        var block = new AgentWireframeBlock();
        foreach (var x in new[] { -0.5, 0.5 })
        foreach (var y in new[] { -0.5, 0.5 })
        foreach (var z in new[] { -1.0, 1.0 })
            block.Corners.Add(new AgentWireframePoint(x, y, z));
        model.Blocks.Add(block);
        for (var index = 0; index < 4; index++)
            model.WheelFootprints.Add(new WheelFootprintEvidence
            {
                SuspensionBlockId = 10 + index, WheelGridId = 20 + index,
                CenterInReferenceFrame = new TripwireVector3(index % 2 == 0 ? -0.6 : 0.6,
                    -0.4, index < 2 ? -0.7 : 0.7),
                WheelAxisInReferenceFrame = new TripwireVector3(1, 0, 0),
                CenterVerified = true, AxisVerified = true, TireDimensionsVerified = true,
                TireWidthMeters = 0.2, TireRadiusMeters = 0.25,
                SteeringBoundsVerified = true, MaximumSteeringRadians = 0.2,
                SuspensionBoundsVerified = true, SuspensionTravelMeters = 0.1,
                DimensionSource = "synthetic test"
            });
        var path = new TripwireTrajectory { DeviationBoundKnown = true, MaximumDeviationMeters = 0.1 };
        path.ReferencePath.Add(new TripwireVector3(0, 0, 0));
        path.ReferencePath.Add(new TripwireVector3(0, 0, 1));
        var right = new TripwireVector3(1, 0, 0);
        var up = new TripwireVector3(0, 1, 0);
        var forward = new TripwireVector3(0, 0, 1);
        var origin = new TripwireVector3(0, 0, 0);
        var far = TripwireObstacleBox("far", 4, -0.5, 3, 5, 0.5, 4);
        var near = TripwireObstacleBox("near", -0.2, -0.2, 1, 0.2, 0.2, 2);
        foreach (var obstacle in new[] { far, near })
        foreach (var x in new[] { obstacle.Bounds.Minimum.X, obstacle.Bounds.Maximum.X })
        foreach (var y in new[] { obstacle.Bounds.Minimum.Y, obstacle.Bounds.Maximum.Y })
        foreach (var z in new[] { obstacle.Bounds.Minimum.Z, obstacle.Bounds.Maximum.Z })
            obstacle.WorldCorners.Add(new TripwireVector3(x, y, z));
        Check(DetailedVehicleSweepPolicy.CanRuleOutCollision(model, path, far,
            origin, right, up, forward, 0.2, false), "separated exact block was retained");
        Check(!DetailedVehicleSweepPolicy.CanRuleOutCollision(model, path, near,
            origin, right, up, forward, 0.2, false), "overlapping block was pruned");
        var reversePath = new TripwireTrajectory { DeviationBoundKnown = true,
            MaximumDeviationMeters = 0.1 };
        reversePath.ReferencePath.Add(origin);
        reversePath.ReferencePath.Add(new TripwireVector3(0, 0, -1));
        Check(DetailedVehicleSweepPolicy.CanRuleOutCollision(model, reversePath, far,
            origin, right, up, forward, 0.2, true) &&
            !DetailedVehicleSweepPolicy.CanRuleOutCollision(model, reversePath, near,
                origin, right, up, forward, 0.2, true),
            "straight reverse lost exact separated-cell proof or pruned an overlapping cell");
        model.WheelFootprints.RemoveAt(0);
        Check(!DetailedVehicleSweepPolicy.CanRuleOutCollision(model, path, far,
            origin, right, up, forward, 0.2, false), "incomplete wheels pruned obstacle");
    }

    private static void Check(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    private sealed class HeadingTrapModel : ITraversalModel
    {
        private static readonly GridPoint Start = new GridPoint(0, 0, 0);
        private static readonly GridPoint Junction = new GridPoint(1, 0, 0);
        private static readonly GridPoint Turn = new GridPoint(0, 0, 1);
        private static readonly GridPoint Goal = new GridPoint(2, 0, 0);

        public bool CanOccupy(GridPoint point)
            => point == Start || point == Junction || point == Turn || point == Goal;

        public System.Collections.Generic.IEnumerable<TraversalEdge> GetNeighbors(
            GridPoint point, GridPoint? previous)
        {
            if (point == Start)
            {
                yield return new TraversalEdge(Junction, 1);
                yield return new TraversalEdge(Turn, 1);
            }
            else if (point == Turn)
            {
                yield return new TraversalEdge(Junction, 1);
            }
            else if (point == Junction)
            {
                yield return new TraversalEdge(Goal, previous.HasValue && previous.Value == Turn ? 1 : 100);
            }
        }

        public double EstimateRemainingCost(GridPoint point, GridPoint goal) => 0;
    }
}
