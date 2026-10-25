#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$repo_root"
scenario="${1:-scenarios/navigation-regression/v1/blue-height-sensitivity.json}"
output="${2:-artifacts/navigation-regression/latest}"
dotnet run --project tools/NavigationRegression/NavigationRegression.csproj -c Release -- "$scenario" "$output"
