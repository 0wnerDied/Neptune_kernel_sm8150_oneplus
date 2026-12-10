# AnyKernel3 Ramdisk Mod Script
# osm0sis @ xda-developers

## AnyKernel setup
# begin properties
properties() { '
kernel.string=NeptuneKernel ICE-7.3.8 for OnePlus 7 Pro by 0wnerDied
do.devicecheck=1
do.modules=0
do.systemless=1
do.cleanup=1
do.cleanuponabort=0
device.name1=OnePlus7Pro
device.name2=guacamole
device.name3=OnePlus7ProTMO
device.name4=guacamolet
supported.versions=14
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
  local project

  project=$(getprop ro.boot.project_name 2>/dev/null)
  if [ -z "$project" ]; then
    project=$(sed -nE 's/(^|.* )androidboot\.project_name=([^ ]*).*/\2/p' /proc/cmdline)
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
  local magic hdr_ver

  magic=$(read_hex_bytes "$bootimg" 0 8)
  if [ "$magic" != "41 4e 44 52 4f 49 44 21" ]; then
    abort "Target boot partition is not an Android boot image. Aborting..."
  fi

  hdr_ver=$(read_le32 "$bootimg" 40) ||
    abort "Unable to read boot image header_version. Aborting..."
  if [ "$hdr_ver" -ne 2 ]; then
    abort "Boot header_version is $hdr_ver (expected 2). Restore stock Boot Header v2 boot.img first."
  fi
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

prepare_raw_boot_template() {
  local template="$1" page_size

  page_size=$(read_boot_page_size "$bootimg") ||
    abort "Invalid boot image page size. Aborting..."

  # MagiskBoot inherits the kernel compression detected in its template.
  cp -f "$bootimg" "$template" &&
    dd if=/dev/zero of="$template" bs=1 seek="$page_size" count=8 \
       conv=notrunc 2>/dev/null ||
    abort "Unable to prepare raw kernel repack template. Aborting..."
}

patch_userdebug_sepolicy_cil() {
  local cil="$1"
  local rule

  [ -f "$cil" ] && [ -s "$cil" ] || return 0

  if grep -Eq '^\(class[[:space:]]+system[[:space:]]+\(' "$cil" &&
     ! grep -Eq '^\(class[[:space:]]+system[[:space:]]+\([^)]*firmware_load' "$cil"; then
    sed -i -E 's/^(\(class[[:space:]]+system[[:space:]]+\([^)]*)(\)\))/\1 firmware_load \2/' "$cil"
  fi

  for rule in \
    "(allow kernel file_type (system (firmware_load)))" \
    "(allow kernel self (system (firmware_load)))" \
    "(allow ueventd file_type (system (firmware_load)))" \
    "(allow ueventd self (system (firmware_load)))"; do
    if ! grep -Fq "$rule" "$cil"; then
      printf '\n%s\n' "$rule" >> "$cil"
    fi
  done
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
dump_boot;
verify_boot_header_v2
boot_template="$bootimg"
if [ -f "$home/Image" ]; then
  boot_template="$split_img/boot-repack-template.img"
  prepare_raw_boot_template "$boot_template"
fi

# Enforce Boot Header v2 separate Image + standalone dtb
rm -f "$split_img/kernel_dtb"
cp -f "$home/dtb" "$split_img/dtb"

# Patch userdebug_plat_sepolicy.cil for firmware_load without touching adb_debug.prop or ro.debuggable
if [ ! -s "$ramdisk/userdebug_plat_sepolicy.cil" ] && [ ! -s "$ramdisk/debug_ramdisk/userdebug_plat_sepolicy.cil" ]; then
  for plat_cil in /system_root/system/etc/selinux/plat_sepolicy.cil /system/etc/selinux/plat_sepolicy.cil; do
    if [ -s "$plat_cil" ]; then
      ui_print " " "Seeding /userdebug_plat_sepolicy.cil from $plat_cil..."
      cp -f "$plat_cil" "$ramdisk/userdebug_plat_sepolicy.cil"
      chmod 0644 "$ramdisk/userdebug_plat_sepolicy.cil"
      if [ ! -e "$ramdisk/force_debuggable" ]; then
        : > "$ramdisk/force_debuggable"
        chmod 0644 "$ramdisk/force_debuggable"
      fi
      break
    fi
  done
fi
if [ -s "$ramdisk/userdebug_plat_sepolicy.cil" ]; then
  ui_print " " "Patching /userdebug_plat_sepolicy.cil for firmware_load..."
  patch_userdebug_sepolicy_cil "$ramdisk/userdebug_plat_sepolicy.cil"
fi
if [ -s "$ramdisk/debug_ramdisk/userdebug_plat_sepolicy.cil" ]; then
  ui_print " " "Patching /debug_ramdisk/userdebug_plat_sepolicy.cil for firmware_load..."
  patch_userdebug_sepolicy_cil "$ramdisk/debug_ramdisk/userdebug_plat_sepolicy.cil"
fi

# Install Boot Header v2 boot.img and companion 58-entry identity dtbo.img
repack_ramdisk
repack_boot "$boot_template"
verify_repacked_boot_memory "$home/boot-new.img"
write_boot

if [ ! -f "$home/dtbo_flashed" ]; then
  abort "Companion identity dtbo.img was not flashed. Aborting..."
fi
## end install
