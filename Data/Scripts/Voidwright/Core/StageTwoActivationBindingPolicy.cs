namespace Voidwright.Core
{
    /// <summary>Names the first exact stage-two activation binding that differs from mod state.</summary>
    public static class StageTwoActivationBindingPolicy
    {
        public static string FirstMismatch(VoidwrightStageTwoActivation activation,
            VoidwrightModActivation loaded, string bootstrapNonce, string sessionId,
            string discoveryExporterRunId)
        {
            if (activation == null) return "activation.missing";
            if (loaded == null) return "modActivation.missing";
            if (activation.RunId != loaded.RunId) return "activation.runId_mismatch";
            if (activation.FixtureId != loaded.FixtureId) return "activation.fixtureId_mismatch";
            if (activation.OperationId != loaded.OperationId) return "activation.operationId_mismatch";
            if (activation.BootstrapNonce != bootstrapNonce) return "activation.bootstrapNonce_mismatch";
            if (activation.SessionId != sessionId) return "activation.sessionId_mismatch";
            if (activation.ExporterRunId != discoveryExporterRunId) return "activation.exporterRunId_mismatch";
            if (activation.ContextSha256 != loaded.ContextSha256) return "activation.contextSha256_mismatch";
            if (activation.ControllerId != loaded.ControllerId) return "activation.controllerId_mismatch";
            if (activation.CameraId != loaded.CameraId) return "activation.cameraId_mismatch";
            if (activation.GridId != loaded.GridId) return "activation.gridId_mismatch";
            if (activation.CoreId != loaded.AgentCoreId) return "activation.agentCoreId_mismatch";
            if (activation.Tick != loaded.DiscoveryTick) return "activation.discoveryTick_mismatch";
            if (activation.Fingerprint != loaded.DiscoveryFingerprint) return "activation.discoveryFingerprint_mismatch";
            if (activation.Action != loaded.Action) return "activation.action_mismatch";
            return string.Empty;
        }
    }
}
