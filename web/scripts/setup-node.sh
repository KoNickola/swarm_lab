#!/usr/bin/env bash
set -euo pipefail

# Install a verified Node.js archive inside the frontend directory.
web_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
node_version="24.22.0"
if [[ -x "$web_dir/.tooling/node/bin/node" ]]; then
  "$web_dir/.tooling/node/bin/node" --version
  exit 0
fi
if [[ "$(uname -s)" != Linux ]]; then
  echo 'This helper targets Linux/WSL. On other systems, install Node.js 24 and use npm directly.' >&2
  exit 1
fi
case "$(uname -m)" in
  x86_64) node_arch=x64 ;;
  aarch64) node_arch=arm64 ;;
  *) echo 'Unsupported Linux architecture.' >&2; exit 1 ;;
esac
download_dir="$(mktemp -d)"
trap 'rm -rf "$download_dir"' EXIT
node_archive="node-v${node_version}-linux-${node_arch}.tar.xz"
node_base="https://nodejs.org/dist/v${node_version}"
curl --fail --silent --show-error --location "$node_base/SHASUMS256.txt" -o "$download_dir/SHASUMS256.txt"
curl --fail --silent --show-error --location "$node_base/$node_archive" -o "$download_dir/$node_archive"
(
  cd "$download_dir"
  sha256sum --check --ignore-missing SHASUMS256.txt
)
mkdir -p "$web_dir/.tooling/node"
tar -xJf "$download_dir/$node_archive" --strip-components=1 -C "$web_dir/.tooling/node"
"$web_dir/.tooling/node/bin/node" --version
