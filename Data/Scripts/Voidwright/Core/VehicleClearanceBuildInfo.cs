namespace Voidwright.Core
{
    /// <summary>
    /// Replaced in the staged mod package by build-mod.sh. Source builds remain
    /// explicitly unidentified until the package step writes provenance.
    /// </summary>
    public static class VehicleClearanceBuildInfo
    {
        public const string SourceBuildHash = "UNKNOWN: package build provenance was not generated";
        public const string SourceArtifactHash = "UNKNOWN: package source hash was not generated";
    }
}
