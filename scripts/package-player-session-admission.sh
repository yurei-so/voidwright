#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
game_bin="${SPACE_ENGINEERS_BIN64:-}"
output_arg="${1:-}"

if [[ -z "$output_arg" ]]; then
  echo "usage: $0 OUTPUT_DIRECTORY" >&2
  exit 64
fi
if [[ -z "$game_bin" || ! -f "$game_bin/Sandbox.Game.dll" ]]; then
  echo "SPACE_ENGINEERS_BIN64 must point to the installed game SDK directory." >&2
  exit 64
fi
output_dir="$(realpath -m -- "$output_arg")"
if [[ -e "$output_dir" || -L "$output_dir" ]]; then
  echo "refusing to replace an existing package directory: $output_dir" >&2
  exit 73
fi

dotnet build "$repo_dir/tools/PlayerSessionAdmissionCompileCheck/PlayerSessionAdmissionCompileCheck.csproj" \
  --configuration Release \
  -p:SpaceEngineersBin64="$game_bin" \
  -p:LangVersion=7.3

parent_dir="$(dirname -- "$output_dir")"
mkdir -p -- "$parent_dir"
temporary_dir="$(mktemp -d -- "$parent_dir/.player-session-admission.XXXXXX")"
cleanup() {
  if [[ -n "${temporary_dir:-}" && -d "$temporary_dir" ]]; then
    rm -rf -- "$temporary_dir"
  fi
}
trap cleanup EXIT

cp "$repo_dir/PlayerSessionPlugin/PlayerSessionAdmissionPlugin.cs" "$temporary_dir/"
cp "$repo_dir/PlayerSessionPlugin/PlayerSessionAdmissionGate.cs" "$temporary_dir/"
cp "$repo_dir/PlayerSessionPlugin/PlayerSessionAdmissionWire.cs" "$temporary_dir/"
cp "$repo_dir/Data/Scripts/Voidwright/Core/PlayerSessionJoinAdmissionPolicy.cs" \
  "$temporary_dir/PlayerSessionJoinAdmissionPolicy.cs"
cp "$repo_dir/PlayerSessionPlugin/Voidwright.PlayerSessionAdmissionPlugin.xml" "$temporary_dir/"
cp "$repo_dir/PlayerSessionPlugin/vragecage.plugin.json" "$temporary_dir/"

python3 - "$temporary_dir" <<'PY'
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

package = Path(sys.argv[1])
manifests = list(package.glob("*.xml"))
if len(manifests) != 1:
    raise SystemExit("package must contain exactly one plugin manifest")
plugin_id = (ET.parse(manifests[0]).getroot().findtext("Id") or "").strip()
contract = json.loads((package / "vragecage.plugin.json").read_text(encoding="utf-8"))
if (plugin_id != "voidwright-player-session-admission"
        or contract.get("schema") != "vragecage.player-session-admission-plugin.v1"
        or contract.get("plugin_id") != plugin_id
        or contract.get("entry_type") != "Voidwright.PlayerSessionPlugin.PlayerSessionAdmissionPlugin"
        or contract.get("capabilities") != ["exact-session-join-admission"]
        or set(contract.get("denied_capabilities", [])) != {
            "disconnect-existing-players", "actuator-control", "movement", "world-entity-mutation"}):
    raise SystemExit("package manifest or capability contract is not the reviewed PlayerSession adapter")
expected = {
    "PlayerSessionAdmissionPlugin.cs", "PlayerSessionAdmissionGate.cs",
    "PlayerSessionAdmissionWire.cs", "PlayerSessionJoinAdmissionPolicy.cs",
    manifests[0].name, "vragecage.plugin.json"}
actual = {path.name for path in package.iterdir() if path.is_file()}
if actual != expected:
    raise SystemExit("package contents differ from the reviewed source inventory")
PY

mv -T -- "$temporary_dir" "$output_dir"
temporary_dir=""
echo "Unstaged PlayerSession admission plugin package created at $output_dir"
