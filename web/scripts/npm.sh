#!/usr/bin/env bash
set -euo pipefail

# Resolve both npm and subprocesses through the project-local Linux toolchain.
web_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -x "$web_dir/.tooling/node/bin/node" ]]; then
  echo 'Run bash scripts/setup-node.sh first, or use a system Node.js 24 installation.' >&2
  exit 1
fi
export PATH="$web_dir/.tooling/node/bin:$PATH"
export npm_config_cache="$web_dir/.cache/npm"
export PLAYWRIGHT_BROWSERS_PATH="$web_dir/.cache/ms-playwright"
if [[ -f /etc/os-release ]] && rg -q '^VERSION_ID="20.04"' /etc/os-release; then
  export PLAYWRIGHT_HOST_PLATFORM_OVERRIDE="${PLAYWRIGHT_HOST_PLATFORM_OVERRIDE:-ubuntu22.04-x64}"
fi
cd "$web_dir"
exec "$web_dir/.tooling/node/bin/node" "$web_dir/.tooling/node/lib/node_modules/npm/bin/npm-cli.js" "$@"
