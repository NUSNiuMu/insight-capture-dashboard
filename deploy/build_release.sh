#!/usr/bin/env bash
# Build one self-extracting offline Release for installation and upgrades.
# Usage: ./deploy/build_release.sh VERSION OFFLINE-DEBS DRIVERS

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
IMAGE_NAME="insight-dashboard"
SUPERGLUE_IMAGE="insight-superglue-validation:25.04"

if [[ $# != 3 ]]; then
    echo "Usage: $0 VERSION OFFLINE-DEBS DRIVERS" >&2
    exit 2
fi
version="$1"
[[ "$version" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "Invalid Jetson release version: $version" >&2; exit 2; }
offline_debs="$(realpath -e "$2")"
drivers="$(realpath -e "$3")"
[[ -f "$offline_debs/Packages" || -f "$offline_debs/Packages.gz" ]] ||
    { echo "Missing APT package index in $offline_debs" >&2; exit 1; }

cd "${ROOT_DIR}"
mkdir -p release
[[ -z "$(git status --porcelain --untracked-files=no)" ]] ||
    { echo 'Build the Jetson release from a committed source tree.' >&2; exit 1; }
revision="$(git rev-parse HEAD)"

log() { echo "[$(date '+%H:%M:%S')] $*"; }

# Use one clean seed configuration, independent of the build host's active profile.
staging="$(mktemp -d "${ROOT_DIR}/release/.release.XXXXXX")"
trap 'rm -rf "${staging}"' EXIT
source_tree="$staging/source"
mkdir -p "$source_tree/.native-build"
git archive HEAD | tar -xf - -C "$source_tree"
bash "$source_tree/scripts/select_device.sh" jetson-nx --no-start

log "Building ${IMAGE_NAME}:${version} ..."
./native_dashboard/build.sh
cp .native-build/{insight-native,qt-runtime.tar} "$source_tree/.native-build/"
docker build --network host --target runtime --label "org.opencontainers.image.revision=$revision" \
    -t "${IMAGE_NAME}:${version}" "$source_tree"

log "Building ${SUPERGLUE_IMAGE} (mapping/relocalization dependency) ..."
docker build --network host -f "$source_tree/Dockerfile.superglue-validation" -t "${SUPERGLUE_IMAGE}" "$source_tree"

log "Building insight-loopervio:${version} ..."
docker build --network host -f "$source_tree/native_mapping/Dockerfile.dependencies" \
    -t insight-loopervio-deps:2.2 "$source_tree/native_mapping"
docker build --network host -t "insight-loopervio:${version}" "$source_tree/native_mapping"

# One payload carries every image and the current installer. No separate dependencies.
log "Saving the three runtime images ..."
docker save "${IMAGE_NAME}:${version}" "insight-loopervio:${version}" "${SUPERGLUE_IMAGE}" \
    > "${staging}/images.tar"
bash deploy/offline/package.sh "$version" "$staging/images.tar" "$offline_debs" "$drivers"
