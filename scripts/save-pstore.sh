#!/system/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Usage: sh save-pstore.sh [pstore directory [output directory]]

set -eu
umask 077
src=${1:-/sys/fs/pstore}
dest=${2:-/sdcard/Download}

set -- "$src"/*-ramoops-*
if [ ! -f "$1" ] || [ ! -r "$1" ]; then
	echo "No readable ramoops records in $src" >&2
	exit 1
fi

# The running kernel may only be the one used to recover the logs.
release=
for log in "$src"/console-ramoops-* "$src"/dmesg-ramoops-*; do
	[ -f "$log" ] || continue
	release=$(sed -n 's/^.*Linux version \([0-9][A-Za-z0-9._+-]\{0,63\}\) .*/\1/p' \
		"$log" | head -n 1)
	[ -z "$release" ] || break
done
if [ -z "$release" ] && [ -r "$src/pmsg-ramoops-0" ]; then
	release=$(sed -n 's/^BOOT kernel=\([0-9][A-Za-z0-9._+-]\{0,63\}\)$/\1/p' \
		"$src/pmsg-ramoops-0" | head -n 1)
fi

mkdir -p "$dest"
dir=$(mktemp -d "$dest/pstore-${release:-unknown}-XXXXXX")
tag=${dir##*/}
for log do
	cp "$log" "$dir/$tag-${log##*/}"
done

# Reset notifications can follow binary Android events in pmsg.
log="$dir/$tag-pmsg-ramoops-0"
if [ -r "$log" ]; then
	file="$dir/$tag-reset"
	grep -aoE '^RESET (prepare|panic|restart)=[0-9]+ ns=[0-9]+ pid=[0-9]+ cpu=[0-9]+$' \
		"$log" > "$file" || rm -f "$file"
fi

# These reasons describe the boot that exposed the ramoops records.
for reason in /sys/pwr_on_off_reason/pwron_reason /sys/pwr_on_off_reason/pwroff_reason; do
	[ -r "$reason" ] || continue
	file="$dir/$tag-current-${reason##*/}"
	cat "$reason" > "$file" || rm -f "$file"
done
echo "$dir"
