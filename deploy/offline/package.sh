#!/usr/bin/env bash
# Assemble the single Jetson release from its images and host inputs.
set -euo pipefail
[[ $# == 4 ]] || { echo "Usage: $0 VERSION IMAGES.tar OFFLINE-DEBS DRIVERS" >&2; exit 2; }
version=$1
[[ "$version" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo 'Use a Jetson release version such as v2.2.5.' >&2; exit 2; }
images=$(realpath -e "$2")
debs=$(realpath -e "$3")
drivers=$(realpath -e "$4")
root=$(cd -- "$(dirname -- "$0")/../.." && pwd)
deploy="$root/deploy"
release="$root/release"
filename="insight-jetson-$version.run"
[[ ! -e "$release/$filename" ]] || { echo "Release already exists: $release/$filename" >&2; exit 1; }
mkdir -p "$release"
work=$(mktemp -d "$release/.jetson-release.XXXXXX")
trap 'rm -rf -- "$work"' EXIT
payload="$work/payload"

source "$deploy/hotspot-init/stage.sh"
stage_hotspot_payload "$payload"
install -Dm644 "$deploy/hotspot-init/launcher.sh" "$payload/hotspot-init.sh"
cp "$deploy/offline/"{prepare_host.sh,HOST_PACKAGES} "$payload/"
cp "$deploy/"{update.sh,release_compose.py} "$payload/"
mkdir "$payload/offline-debs"
cp -- "$debs"/*.deb "$payload/offline-debs/"
if [[ -f "$debs/Packages" ]]; then
    cp -- "$debs/Packages" "$payload/offline-debs/"
else
    gzip -dc -- "$debs/Packages.gz" > "$payload/offline-debs/Packages"
fi
gzip -nc "$payload/offline-debs/Packages" > "$payload/offline-debs/Packages.gz"

shopt -s nullglob
driver_files=("$drivers"/*/rtl8822ce.ko)
(( ${#driver_files[@]} )) || { echo 'Supply the per-kernel RTL8822CE drivers.' >&2; exit 1; }
for driver in "${driver_files[@]}"; do
    kernel=$(basename "$(dirname "$driver")")
    [[ $(modinfo -F vermagic "$driver") == "$kernel "* ]] ||
        { echo "Driver ABI does not match its kernel directory: $driver" >&2; exit 1; }
    install -Dm644 "$driver" "$payload/drivers/$kernel/rtl8822ce.ko"
done
ln -- "$images" "$payload/images.tar" || cp --reflink=auto -- "$images" "$payload/images.tar"
printf '%s\n%s\n' "$version" "$(git -C "$root" rev-parse HEAD)" > "$payload/RELEASE"
(cd "$payload" && find . -type f ! -name SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS)

cat "$deploy/upgrade_launcher.sh" > "$work/$filename"
tar --owner=0 --group=0 -C "$payload" -cf - . | gzip -1 >> "$work/$filename"
chmod 0755 "$work/$filename"
(cd "$work" && sha256sum "$filename" > "SHA256SUMS-$version.txt")
mv -T "$work/$filename" "$release/$filename"
mv -T "$work/SHA256SUMS-$version.txt" "$release/SHA256SUMS-$version.txt"
printf 'Jetson release: %s/%s\n' "$release" "$filename"
