# AnyKernel3 Ramdisk Mod Script
# osm0sis @ xda-developers

## AnyKernel setup
# begin properties
properties() { '
kernel.string=NeptuneKernel OOS12-7.3.8 for OnePlus 7 Pro by 0wnerDied
do.devicecheck=1
do.modules=0
do.systemless=1
do.cleanup=1
do.cleanuponabort=0
device.name1=OnePlus7Pro
device.name2=guacamole
device.name3=OnePlus7ProTMO
device.name4=guacamolet
supported.versions=12 - 17
'; } # end properties

# shell variables
block=boot;
is_slot_device=1;
ramdisk_compression=auto;
patch_vbmeta_flag=auto;

## AnyKernel methods (DO NOT CHANGE)
# import patching functions/variables - see for reference
. tools/ak3-core.sh;
. "$home/guacamole-abl-layout" || abort "Missing Guacamole ABL layout. Aborting..."

verify_device_project() {
  local project prop

  # ro.separate.soft identifies the regional ROM.
  for prop in ro.boot.prjname ro.boot.prj_version ro.boot.project_name; do
    project=$(getprop "$prop" 2>/dev/null)
    [ -n "$project" ] && break
  done
  if [ -z "$project" ]; then
    project=$(tr ' ' '\n' < /proc/cmdline |
      sed -nE 's/^(oplusboot|androidboot)\.(project_name|prjname|prj_version)=([0-9]+)$/\3/p' |
      head -n 1)
  fi
  if [ -z "$project" ]; then
    for prop in /proc/oplusVersion/prjName /proc/project_info/project_name; do
      if [ -r "$prop" ]; then
        read -r project < "$prop"
        [ -n "$project" ] && break
      fi
    done
  fi
  if ! grep -Fqx -- "$project" "$home/guacamole-projects"; then
    abort "Unsupported OnePlus board project ($project). Aborting..."
  fi
}

read_hex_bytes() {
  od -An -tx1 -j"$2" -N"$3" "$1" | tr 'A-F\n\t' 'a-f  ' | tr -s ' ' | sed 's/^ //; s/ $//'
}

read_le32() {
  local bytes

  bytes=$(read_hex_bytes "$1" "$2" 4)
  set -- $bytes
  [ "$#" -eq 4 ] || return 1
  printf '%u\n' "$((0x${4}${3}${2}${1}))"
}

read_be32() {
  local bytes

  bytes=$(read_hex_bytes "$1" "$2" 4 | tr -d ' ')
  [ "${#bytes}" -eq 8 ] || return 1
  printf '%u\n' "$((0x$bytes))"
}

read_boot_page_size() {
  local page_size

  page_size=$(read_le32 "$1" 36) || return 1
  [ "$page_size" -ge 2048 ] && [ "$page_size" -le 65536 ] &&
    [ $((page_size & (page_size - 1))) -eq 0 ] || return 1
  printf '%u\n' "$page_size"
}

verify_arm64_image_guard() {
  local hdr_tmp="$home/.arm64_image_hdr.bin"
  local magic bytes b0 b1 b2 b3 b4 b5 b6 b7 max_size

  max_size=$((MAX_ARM64_IMAGE_SIZE))
  rm -f "$hdr_tmp"

  if [ -f "$home/Image" ]; then
    dd if="$home/Image" of="$hdr_tmp" bs=1 count=64 2>/dev/null
  else
    gzip -dc "$home/Image.gz" 2>/dev/null | dd of="$hdr_tmp" bs=1 count=64 2>/dev/null
  fi

  if [ ! -f "$hdr_tmp" ] || [ "$(wc -c < "$hdr_tmp")" -ne 64 ]; then
    rm -f "$hdr_tmp"
    abort "Failed to read ARM64 kernel header from Image/Image.gz. Aborting..."
  fi

  magic=$(read_hex_bytes "$hdr_tmp" 56 4)
  if [ "$magic" != "41 52 4d 64" ]; then
    rm -f "$hdr_tmp"
    abort "Invalid ARM64 kernel magic ($magic). Aborting..."
  fi

  bytes=$(read_hex_bytes "$hdr_tmp" 16 8)
  rm -f "$hdr_tmp"

  set -- $bytes
  b0=$1; b1=$2; b2=$3; b3=$4; b4=$5; b5=$6; b6=$7; b7=$8
  if [ -z "$b7" ]; then
    abort "Short ARM64 hdr.image_size read. Aborting..."
  fi

  if [ "$b4" != "00" ] || [ "$b5" != "00" ] || [ "$b6" != "00" ] || [ "$b7" != "00" ] || [ $((0x$b3)) -ge 128 ]; then
    abort "Unsafe ARM64 hdr.image_size >= 0x80000000 (limit $MAX_ARM64_IMAGE_SIZE). Aborting..."
  fi

  arm64_image_size=$((0x${b3}${b2}${b1}${b0}))
  if [ "$arm64_image_size" -le 0 ] || [ "$arm64_image_size" -ge "$max_size" ]; then
    abort "Unsafe ARM64 hdr.image_size=0x${b3}${b2}${b1}${b0} (limit $MAX_ARM64_IMAGE_SIZE). Aborting..."
  fi

  ui_print " " "ARM64 hdr.image_size OK: 0x${b3}${b2}${b1}${b0} ($arm64_image_size bytes)"
}

verify_boot_header_v2() {
  local magic hdr_ver os_version

  magic=$(read_hex_bytes "$bootimg" 0 8)
  if [ "$magic" != "41 4e 44 52 4f 49 44 21" ]; then
    abort "Target boot partition is not an Android boot image. Aborting..."
  fi

  hdr_ver=$(read_le32 "$bootimg" 40) ||
    abort "Unable to read boot image header_version. Aborting..."
  os_version=$(read_le32 "$bootimg" 44) || abort "Cannot read target Android version."
  os_version=$((os_version >> 25))
  if [ "$os_version" -lt 12 ] || [ "$os_version" -gt 17 ]; then
    abort "Unsupported Android version in target boot image ($os_version). Aborting..."
  fi
  if [ "$hdr_ver" -ne 2 ]; then
    abort "Boot header_version is $hdr_ver (expected 2). Restore stock Boot Header v2 boot.img first."
  fi
}

verify_boot_device() {
  local props="$split_img/prop.default" device base

  "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" "extract prop.default $props" ||
    abort "Missing target ramdisk properties. Aborting..."
  device=$(sed -n 's/^ro\.product\.vendor\.device=//p' "$props" | head -n 1)
  if [ "$device" = msmnile ]; then
    base=$(sed -n 's/^ro\.oplus\.version\.base=\([0-9]*\)\..*/\1/p' "$props" | head -n 1)
    [ -s "$home/recovery_dtbo" ] && grep -Fqx -- "$base" "$home/oplus-base" ||
      abort "Mismatched OxygenOS recovery base ($base). Aborting..."
    return
  fi
  sed -n 's/^device\.name[0-9]*=//p' "$home/anykernel.sh" | grep -Fqx -- "$device" ||
    abort "Unsupported target boot device ($device). Aborting..."
}

verify_repacked_boot_memory() {
  local kernel_size ramdisk_size page_size required

  kernel_size=$(read_le32 "$1" 8) && ramdisk_size=$(read_le32 "$1" 16) &&
    page_size=$(read_boot_page_size "$1") ||
    abort "Unable to read repacked boot image sizes. Aborting..."
  if [ "$kernel_size" -le 0 ] || [ "$kernel_size" -ge "$((MAX_ARM64_IMAGE_SIZE))" ]; then
    abort "Unsafe repacked kernel size ($kernel_size bytes). Aborting..."
  fi
  if [ "$kernel_size" -lt "$arm64_image_size" ]; then
    kernel_size=$arm64_image_size
  fi
  if [ "$ramdisk_size" -gt "$((OOS11_EFI_RESERVATION_LIMIT))" ]; then
    abort "Unsafe repacked ramdisk size ($ramdisk_size bytes). Aborting..."
  fi

  ramdisk_size=$(((ramdisk_size + page_size - 1) & -page_size))
  required=$((OOS11_KERNEL_LOAD_OFFSET + kernel_size + ramdisk_size +
              2 * page_size + OOS11_DTB_MARGIN))
  if [ "$required" -gt "$((OOS11_EFI_RESERVATION_LIMIT))" ]; then
    abort "Repacked boot image needs $required bytes of ABL memory (limit $OOS11_EFI_RESERVATION_LIMIT). Aborting..."
  fi
}

write_guacamole_partition() (
  set -o pipefail
  [ -e "$2" ] || exit 1
  stream_partition_image "$1" "$3" |
    dd of="$2" bs=1048576 iflag=fullblock conv=notrunc,fsync status=none || exit 1
  stream_partition_image "$1" "$3" | cmp -s - "$2"
)

restore_guacamole_readonly() {
  if [ "$3" != 0 ]; then
    blockdev --setro "$1" 2>/dev/null ||
      ui_print " " "Could not restore the $2 partition's read-only flag."
  fi
}

write_guacamole_boot_pair() {
  local boot_capacity boot_ro boot_size dtbo_block dtbo_capacity dtbo_ro dtbo_size
  local dtbo_image="$home/dtbo.img" dtbo_backup="$home/dtbo-backup.img"
  local failed= rollback_failed=

  # Resolve both names before writing. Recovery can rebuild the by-name links.
  dtbo_block="${block%/*}/dtbo$slot"
  if [ ! -e "$dtbo_block" ]; then
    dtbo_block=$(find_generic_partition "dtbo$slot") ||
      abort "DTBO partition could not be found for slot $slot. Aborting..."
  fi
  block=$(readlink -f "$block") && dtbo_block=$(readlink -f "$dtbo_block") &&
    [ -e "$block" ] && [ -e "$dtbo_block" ] && [ ! "$block" -ef "$dtbo_block" ] ||
    abort "Could not resolve distinct boot and DTBO partitions. Aborting..."

  boot_capacity=$(partition_capacity "$block") &&
    boot_size=$(wc -c < "$home/boot-new.img") &&
    [ "$boot_size" -le "$boot_capacity" ] ||
    abort "Invalid boot image or partition size. Aborting..."
  [ "$(wc -c < "$bootimg")" -eq "$boot_capacity" ] && cmp -s "$bootimg" "$block" ||
    abort "Could not verify the boot partition backup. Aborting..."
  dtbo_capacity=$(partition_capacity "$dtbo_block") &&
    dtbo_size=$(wc -c < "$dtbo_image") &&
    [ "$dtbo_size" -le "$dtbo_capacity" ] ||
    abort "Invalid DTBO image or partition size. Aborting..."
  dd if="$dtbo_block" of="$dtbo_backup" bs=1048576 2>/dev/null &&
    [ "$(wc -c < "$dtbo_backup")" -eq "$dtbo_capacity" ] &&
    cmp -s "$dtbo_backup" "$dtbo_block" ||
    abort "Could not back up the full DTBO partition. Aborting..."

  boot_ro=$(blockdev --getro "$block" 2>/dev/null) &&
    dtbo_ro=$(blockdev --getro "$dtbo_block" 2>/dev/null) ||
    abort "Could not read the boot and DTBO read-only flags. Aborting..."
  if [ "$boot_ro" != 0 ]; then
    blockdev --setrw "$block" 2>/dev/null ||
      abort "Could not make the boot partition writable. Aborting..."
  fi
  if [ "$dtbo_ro" != 0 ] && ! blockdev --setrw "$dtbo_block" 2>/dev/null; then
    restore_guacamole_readonly "$block" boot "$boot_ro"
    abort "Could not make the DTBO partition writable. Aborting..."
  fi

  if ! write_guacamole_partition "$home/boot-new.img" "$block" "$((boot_capacity - boot_size))"; then
    failed=boot
  else
    [ "$no_block_display" ] || ui_print " " "$dtbo_block"
    write_guacamole_partition "$dtbo_image" "$dtbo_block" "$((dtbo_capacity - dtbo_size))" ||
      failed=DTBO
  fi

  if [ "$failed" ]; then
    if [ "$failed" = DTBO ] && ! write_guacamole_partition "$dtbo_backup" "$dtbo_block" 0; then
      rollback_failed=DTBO
    fi
    if ! write_guacamole_partition "$bootimg" "$block" 0; then
      rollback_failed="${rollback_failed:+$rollback_failed and }boot"
    fi
  fi
  restore_guacamole_readonly "$block" boot "$boot_ro"
  restore_guacamole_readonly "$dtbo_block" DTBO "$dtbo_ro"
  if [ "$rollback_failed" ]; then
    abort "Flashing $failed failed. Could not restore $rollback_failed on slot $slot. Aborting..."
  fi
  if [ "$failed" ]; then
    abort "Flashing $failed failed. Restored the original boot and DTBO on slot $slot. Aborting..."
  fi
}

## Pre-flash payload validation
verify_device_project
[ -f "$home/Image" ] || [ -f "$home/Image.gz" ] || abort "Missing Image or Image.gz in package. Aborting..."
[ ! -e "$home/Image-dtb" ] && [ ! -e "$home/Image.gz-dtb" ] || abort "Refusing concatenated Image-dtb/Image.gz-dtb. Aborting..."
[ -f "$home/dtb" ] || abort "Missing standalone dtb in package. Aborting..."
[ -f "$home/dtbo.img" ] || abort "Missing identity dtbo.img in package. Aborting..."

if [ "$(read_hex_bytes "$home/dtb" 0 4)" != "d0 0d fe ed" ]; then
  abort "Invalid standalone dtb FDT header. Aborting..."
fi
if [ "$(read_hex_bytes "$home/dtbo.img" 0 4)" != "d7 b7 ab 1e" ]; then
  abort "Invalid dtbo.img header magic. Aborting..."
fi

verify_arm64_image_guard

## AnyKernel install
split_boot
verify_boot_header_v2
[ -s "$split_img/ramdisk.cpio" ] || abort "Missing ramdisk in the target boot image. Aborting..."
verify_boot_device

# Enforce Boot Header v2 separate Image + standalone dtb
rm -f "$split_img/kernel_dtb"
[ -s "$split_img/dtb" ] || abort "Missing standalone DTB in the target boot image. Aborting..."
dtbo_count=$(read_be32 "$home/dtbo.img" 16) || abort "Missing DTBO entry count. Aborting..."
if [ -s "$home/recovery_dtbo" ]; then
  # H.30 and H.41 embed the unpadded table in boot for recovery.
  [ -s "$split_img/recovery_dtbo" ] &&
    [ "$(read_hex_bytes "$split_img/recovery_dtbo" 0 4)" = "d7 b7 ab 1e" ] &&
    [ "$(read_be32 "$split_img/recovery_dtbo" 16)" = "$dtbo_count" ] &&
    "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" "exists first_stage_ramdisk/fstab.qcom" ||
    abort "This package requires a matching OxygenOS recovery image. Aborting..."
  size=$(read_be32 "$home/dtbo.img" 4) &&
    [ "$size" -gt 32 ] && [ "$(wc -c < "$home/recovery_dtbo")" -eq "$size" ] &&
    head -c "$size" "$home/dtbo.img" | cmp -s - "$home/recovery_dtbo" ||
    abort "Recovery DTBO differs from the selected table. Aborting..."
elif [ -s "$split_img/recovery_dtbo" ]; then
  abort "OxygenOS recovery requires a system-as-root package. Aborting..."
elif [ "$dtbo_count" -ne 10 ] && [ "$dtbo_count" -ne 11 ] &&
     [ "$dtbo_count" -ne "$(wc -l < "$home/guacamole-projects")" ]; then
  abort "Unexpected OOS12 DTBO entry count. Aborting..."
elif [ -f "$home/vendor-fstab" ]; then
  if "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" \
      "exists first_stage_ramdisk/system/etc/fstab.qcom" ||
      "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" "exists first_stage_ramdisk/fstab.qcom"; then
    abort "This package requires a vendor DT mount. Aborting..."
  fi
  "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" \
    "extract system/etc/recovery.fstab $split_img/recovery.fstab" &&
    grep -q '^[^#].* /system .*first_stage_mount' "$split_img/recovery.fstab" ||
    abort "Missing system mount in recovery fstab. Aborting..."
else
  "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" \
    "exists first_stage_ramdisk/system/etc/fstab.qcom" ||
    "$bin/magiskboot" cpio "$split_img/ramdisk.cpio" "exists first_stage_ramdisk/fstab.qcom" ||
    abort "This package requires a two-stage init ramdisk. Aborting..."
fi

# Install Boot Header v2 boot.img and companion identity dtbo.img
# The ZIP supplies raw Image. Preserve the donor kernel compression.
repack_boot "$bootimg"
verify_repacked_boot_memory "$home/boot-new.img"
write_guacamole_boot_pair
## end install
