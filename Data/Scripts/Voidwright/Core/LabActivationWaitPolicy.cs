namespace Voidwright.Core
{
    /// <summary>Bounds how long the mod may wait for the host's same-session activation.</summary>
    public static class LabActivationWaitPolicy
    {
        // Discovery and operator-approved stage-two activation are separate
        // lifecycle steps. W's activation arrived just after the previous
        // 12000-tick deadline, so allow a bounded 100-second margin while
        // remaining within the host's five-minute activation lifetime.
        public const int BootstrappedWaitLimitTicks = 18000;
        public const int UnbootstrappedWaitLimitTicks = 300;

        public static int WaitLimitTicks(bool hasBootstrapNonce)
        {
            return hasBootstrapNonce ? BootstrappedWaitLimitTicks : UnbootstrappedWaitLimitTicks;
        }
    }
}
