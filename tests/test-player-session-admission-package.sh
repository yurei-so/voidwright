#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
temporary="$(mktemp -d)"
trap 'rm -rf -- "$temporary"' EXIT

mkdir -p "$temporary/sdk" "$temporary/bin"
: > "$temporary/sdk/Sandbox.Game.dll"
cat > "$temporary/bin/dotnet" <<'SH'
#!/usr/bin/env bash
exit 0
SH
chmod +x "$temporary/bin/dotnet"

package="$temporary/package"
PATH="$temporary/bin:$PATH" SPACE_ENGINEERS_BIN64="$temporary/sdk" \
  "$repo_dir/scripts/package-player-session-admission.sh" "$package"

cmp "$repo_dir/PlayerSessionPlugin/PlayerSessionAdmissionGate.cs" "$package/PlayerSessionAdmissionGate.cs"
cmp "$repo_dir/PlayerSessionPlugin/PlayerSessionAdmissionPlugin.cs" "$package/PlayerSessionAdmissionPlugin.cs"
cmp "$repo_dir/PlayerSessionPlugin/PlayerSessionAdmissionWire.cs" "$package/PlayerSessionAdmissionWire.cs"
cmp "$repo_dir/Data/Scripts/Voidwright/Core/PlayerSessionJoinAdmissionPolicy.cs" \
  "$package/PlayerSessionJoinAdmissionPolicy.cs"

python3 - "$package" <<'PY'
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

package = Path(sys.argv[1])
expected = {
    "PlayerSessionAdmissionGate.cs", "PlayerSessionAdmissionPlugin.cs",
    "PlayerSessionAdmissionWire.cs", "PlayerSessionJoinAdmissionPolicy.cs",
    "Voidwright.PlayerSessionAdmissionPlugin.xml", "vragecage.plugin.json",
}
assert {item.name for item in package.iterdir()} == expected
assert (ET.parse(package / "Voidwright.PlayerSessionAdmissionPlugin.xml")
        .getroot().findtext("Id")) == "voidwright-player-session-admission"
contract = json.loads((package / "vragecage.plugin.json").read_text(encoding="utf-8"))
assert contract["schema"] == "vragecage.player-session-admission-plugin.v1"
assert contract["capabilities"] == ["exact-session-join-admission"]
assert set(contract["denied_capabilities"]) == {
    "disconnect-existing-players", "actuator-control", "movement", "world-entity-mutation"}
PY

set +e
PATH="$temporary/bin:$PATH" SPACE_ENGINEERS_BIN64="$temporary/sdk" \
  "$repo_dir/scripts/package-player-session-admission.sh" "$package" >/dev/null 2>&1
status=$?
set -e
test "$status" -eq 73
echo "PlayerSession admission package tests passed"
