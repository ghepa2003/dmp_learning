#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="${SCRIPT_DIR}/hw_cfg"
OUT_DIR="${SCRIPT_DIR}/hw_cfg_per_run"

mkdir -p "${OUT_DIR}"

gen_scenario() {
  local scen="$1"
  shift
  local thetas=("$@")
  for mode in mockup nomock; do
    local src="${SRC_DIR}/hw_config_${scen}_${mode}.yaml"
    if [[ ! -f "${src}" ]]; then
      echo "ERROR: missing base config ${src}" >&2
      exit 1
    fi
    for nn in "${thetas[@]}"; do
      local dst="${OUT_DIR}/hw_config_${scen}_${mode}_th0m${nn}.yaml"
      sed -E "s/^([[:space:]]*psi0_deg:[[:space:]]*)-10\.0/\1-${nn}.0/" "${src}" > "${dst}"
      if [[ "$(grep -cE "^[[:space:]]*psi0_deg:[[:space:]]*-${nn}\.0" "${dst}")" -ne 1 ]]; then
        echo "ERROR: failed to set psi0_deg=-${nn}.0 in ${dst}" >&2
        exit 1
      fi
    done
  done
}

# Ordine fissato dal runbook
gen_scenario snom   30 10 50 20 40
gen_scenario somega 20 10 30 15 25
gen_scenario sc     30 10 50 20 40

echo "Generated $(ls -1 "${OUT_DIR}"/hw_config_*.yaml | wc -l) configs in ${OUT_DIR}"
