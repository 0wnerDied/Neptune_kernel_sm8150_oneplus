// SPDX-License-Identifier: GPL-2.0-only
//! Kernel module exposing an IOCTL interface to userspace for loading and executing
//! BPF loader programs from an ELF file descriptor.

use core::{
    mem::MaybeUninit,
    ptr::NonNull, //
};
use kernel::{
    bindings,
    error::{
        from_err_ptr,
        to_result, //
    },
    fs::{
        File,
        LocalFile, //
    },
    ioctl::{
        _IOC_DIR,
        _IOC_NR,
        _IOC_SIZE,
        _IOC_TYPE,
        _IOWR, //
    },
    miscdevice::{
        MiscDevice,
        MiscDeviceOptions,
        MiscDeviceRegistration, //
    },
    page::PAGE_SIZE,
    prelude::*,
    sizes::SZ_8M,
    sync::{
        aref::ARef,
        atomic::{
            ordering::{
                Acquire,
                Relaxed, //
            },
            Atomic, //
        },
        barrier::{
            smp_mb,
            Full, //
        },
    },
    transmute::{
        AsBytes,
        FromBytes, //
    },
    types::ScopeGuard,
    uaccess::{
        UserSlice,
        UserSliceReader,
        UserSliceWriter, //
    }, //
};

const ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0: usize =
    bindings::ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 as usize;
const ANDROID_BPF_FD_LOADER_VALID_FLAGS: u32 = bindings::ANDROID_BPF_FD_LOADER_F_LOADER_CTX;

#[repr(transparent)]
struct BpfFdLoaderArg(bindings::android_bpf_fd_loader_arg);
static_assert!(size_of::<BpfFdLoaderArg>() == ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0);
static_assert!(size_of::<BpfFdLoaderArg>() == 24);
// SAFETY: All bit-patterns are valid for `android_bpf_fd_loader_arg`, it has no implicit padding
// (24 bytes = 4 + 4 + 4 + 4 + 8), contains no kernel pointers (`ctx` is a userspace address),
// and has no interior mutability.
unsafe impl FromBytes for BpfFdLoaderArg {}
// SAFETY: See above.
unsafe impl AsBytes for BpfFdLoaderArg {}

#[repr(transparent)]
struct BpfLoaderCtx(bindings::bpf_loader_ctx);
static_assert!(size_of::<BpfLoaderCtx>() == 24);
// SAFETY: All bit-patterns are valid for `bpf_loader_ctx`, it has no implicit padding
// (24 bytes = 4 * 4 + 8), contains no kernel pointers (`log_buf` is a userspace address),
// and has no interior mutability.
unsafe impl FromBytes for BpfLoaderCtx {}
// SAFETY: See above.
unsafe impl AsBytes for BpfLoaderCtx {}

const ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD: u32 =
    _IOWR::<bindings::android_bpf_fd_loader_arg>(bindings::ANDROID_BPF_FD_LOADER_MAGIC, 1);

const DEVICE_NAME: &CStr = c"android_bpf_loader";

const BPF_LOADER_PROG_SEC: &CStr = c"__loader.prog";
const BPF_LOADER_MAP_SEC: &CStr = c"__loader.map";
const BPF_LOADER_LICENSE_SEC: &CStr = c"license";
const BPF_LOADER_MAX_SIZE: usize = SZ_8M;
const SHA256_DIGEST_SIZE: usize = bindings::SHA256_DIGEST_SIZE as usize;

module! {
    type: BpfFdLoaderModule,
    name: "bpf_fd_loader",
    authors: [
        "Thiebaud Weksteen <tweek@google.com>",
        "Siddharth Nayyar <sidnayyar@google.com>",
    ],
    description: "Android BPF FD Loader Driver",
    license: "GPL",
    imports_ns: [
        "BPF_INTERNAL",
    ],
}

#[pin_data]
struct BpfFdLoaderModule {
    #[pin]
    _miscdev: MiscDeviceRegistration<BpfFdLoaderDevice>,
}

impl kernel::InPlaceModule for BpfFdLoaderModule {
    fn init(_module: &'static ThisModule) -> impl PinInit<Self, Error> {
        let options = MiscDeviceOptions { name: DEVICE_NAME };

        pr_debug!("module loaded, device node /dev/{DEVICE_NAME} created\n");

        try_pin_init!(Self {
            _miscdev <- MiscDeviceRegistration::register(options, Ok(BpfFdLoaderDevice)),
        })
    }
}

fn is_receive_fd_ioctl(cmd: u32) -> bool {
    _IOC_DIR(cmd) == _IOC_DIR(ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD)
        && _IOC_TYPE(cmd) == _IOC_TYPE(ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD)
        && _IOC_NR(cmd) == _IOC_NR(ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD)
}

/// Copies `struct android_bpf_fd_loader_arg` from userspace with `copy_struct_from_user()`
/// semantics: shorter user structs are zero-extended and longer user structs must have all
/// trailing bytes zeroed (returning `E2BIG` otherwise).
fn copy_arg_from_user(reader: &mut UserSliceReader) -> Result<BpfFdLoaderArg> {
    let mut arg = BpfFdLoaderArg(bindings::android_bpf_fd_loader_arg::default());
    let dst = arg.as_bytes_mut();
    let copy_len = reader.len().min(dst.len());

    reader.read_slice(&mut dst[..copy_len])?;

    let mut tail = [0u8; 64];
    while !reader.is_empty() {
        let chunk = reader.len().min(tail.len());
        reader.read_slice(&mut tail[..chunk])?;
        if tail[..chunk].iter().any(|&b| b != 0) {
            return Err(E2BIG);
        }
    }

    Ok(arg)
}

/// Copies `struct android_bpf_fd_loader_arg` back to userspace with `copy_struct_to_user()`
/// semantics: shorter user buffers receive the leading bytes only, and longer user buffers have
/// any unknown trailing bytes zero-filled.
fn copy_arg_to_user(writer: &mut UserSliceWriter, arg: &BpfFdLoaderArg) -> Result {
    const ZEROS: [u8; 64] = [0u8; 64];

    let src = arg.as_bytes();
    let copy_len = writer.len().min(src.len());
    writer.write_slice(&src[..copy_len])?;

    while !writer.is_empty() {
        let chunk = writer.len().min(ZEROS.len());
        writer.write_slice(&ZEROS[..chunk])?;
    }

    Ok(())
}

struct BpfFdLoaderDevice;

#[vtable]
impl MiscDevice for BpfFdLoaderDevice {
    type File = ();

    fn open(_file: &File, _misc: &MiscDeviceRegistration<Self>) -> Result<()> {
        pr_debug!("device opened\n");
        Ok(())
    }

    fn release(_device: (), _file: &File) {
        pr_debug!("device closed\n");
    }

    fn ioctl(_device: (), file: &File, cmd: u32, arg: usize) -> Result<isize> {
        if !is_receive_fd_ioctl(cmd) {
            pr_debug!("unknown IOCTL cmd 0x{:x}\n", cmd);
            return Err(ENOTTY);
        }

        let usize_len = _IOC_SIZE(cmd);
        if usize_len < ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 {
            return Err(EINVAL);
        }
        if usize_len > PAGE_SIZE {
            return Err(E2BIG);
        }

        let (mut reader, mut writer) =
            UserSlice::new(UserPtr::from_addr(arg), usize_len).reader_writer();
        let mut loader_arg = copy_arg_from_user(&mut reader)?;
        loader_arg.0.prog_retval = 0;

        pr_debug!(
            "received loader_fd = {}, flags = 0x{:x}, ctx_size = {}\n",
            loader_arg.0.loader_fd,
            loader_arg.0.flags,
            loader_arg.0.ctx_size
        );

        let res = loader_load_fd(file, &mut loader_arg.0);

        match res {
            Ok(()) => {
                copy_arg_to_user(&mut writer, &loader_arg)?;
                Ok(0)
            }
            Err(err) => {
                // Best-effort write-back so userspace can inspect `prog_retval` (0 if the
                // loader program did not run, or its return value if it ran and failed);
                // ignore `EFAULT` here so it does not mask the original `err` returned by
                // `loader_load_fd`.
                let _ = copy_arg_to_user(&mut writer, &loader_arg);
                Err(err)
            }
        }
    }
}

/// Reads the contents of a file descriptor up to `max_size` bytes into a `VBox<[u8]>`.
fn read_kernel_file(fd: u32, max_size: usize) -> Result<VBox<[u8]>> {
    let mut raw_buf = core::ptr::null_mut();
    // SAFETY: `kernel_read_file_from_fd` looks up `fd` in `current->files`, verifies
    // `FMODE_READ`, enforces `deny_write_access` and `security_kernel_read_file`,
    // allocates memory via vmalloc, and writes the pointer into `raw_buf`.
    let len = unsafe {
        bindings::kernel_read_file_from_fd(
            fd as c_int,
            0,
            &mut raw_buf,
            max_size,
            core::ptr::null_mut(),
            bindings::kernel_read_file_id_READING_MODULE,
        )
    };
    if len < 0 {
        return Err(Error::from_errno(len as c_int));
    }
    if len == 0 || raw_buf.is_null() {
        return Err(ENOEXEC);
    }
    let slice = core::ptr::slice_from_raw_parts_mut(raw_buf.cast::<u8>(), len as usize);
    // SAFETY: `raw_buf` points to memory allocated by `kernel_read_file` with `vmalloc`
    // (represented by `Vmalloc`), is properly aligned for `u8`, and is valid for `len`
    // elements. Ownership of the allocation is transferred to the `VBox`.
    Ok(unsafe { VBox::from_raw(slice) })
}

/// Parsed 64-bit ELF binary metadata used for section extraction.
struct ElfInfo<'a> {
    /// Raw bytes of the ELF binary buffer.
    buf: &'a [u8],
    /// Slice of section headers from the section header table.
    sechdrs: &'a [bindings::Elf64_Shdr],
    /// Byte slice of the section header string table (`.shstrtab`).
    secstrings: &'a [u8],
}

impl<'a> ElfInfo<'a> {
    fn parse(buf: &'a [u8]) -> Result<Self> {
        let hdr_ptr = buf.as_ptr().cast::<bindings::Elf64_Ehdr>();
        if buf.len() < size_of::<bindings::Elf64_Ehdr>() || !hdr_ptr.is_aligned() {
            pr_debug!("Invalid ELF header len or alignment {}\n", buf.len());
            return Err(ENOEXEC);
        }
        // SAFETY: `hdr_ptr` is aligned to `align_of::<bindings::Elf64_Ehdr>()`, `buf` has at least
        // `size_of::<bindings::Elf64_Ehdr>()` bytes, and `bindings::Elf64_Ehdr` consists
        // entirely of integer fields where all bit patterns are valid.
        let hdr = unsafe { &*hdr_ptr };

        if &hdr.e_ident[..bindings::SELFMAG as usize]
            != &bindings::ELFMAG[..bindings::SELFMAG as usize]
        {
            pr_debug!("Invalid ELF header magic: != \\177ELF\n");
            return Err(ENOEXEC);
        }
        if hdr.e_ident[bindings::EI_CLASS as usize] != bindings::ELFCLASS64 as u8 {
            pr_debug!("Only 64-bit ELF is supported\n");
            return Err(ENOEXEC);
        }
        let expected_data = if cfg!(target_endian = "little") {
            bindings::ELFDATA2LSB as u8
        } else {
            bindings::ELFDATA2MSB as u8
        };
        if hdr.e_ident[bindings::EI_DATA as usize] != expected_data {
            pr_debug!("ELF endianness does not match host\n");
            return Err(ENOEXEC);
        }
        if hdr.e_type != bindings::ET_REL as u16 {
            pr_debug!(
                "Invalid ELF header type: {} != {}\n",
                hdr.e_type,
                bindings::ET_REL
            );
            return Err(ENOEXEC);
        }
        if hdr.e_machine != bindings::EM_BPF as u16 {
            pr_debug!(
                "Invalid ELF machine type: {} != {}\n",
                hdr.e_machine,
                bindings::EM_BPF
            );
            return Err(ENOEXEC);
        }
        if hdr.e_shentsize as usize != size_of::<bindings::Elf64_Shdr>() {
            pr_debug!("Invalid ELF section header size\n");
            return Err(ENOEXEC);
        }

        let shoff = usize::try_from(hdr.e_shoff).map_err(|_| ENOEXEC)?;
        let shnum = hdr.e_shnum as usize;
        let sh_table_bytes = shnum
            .checked_mul(size_of::<bindings::Elf64_Shdr>())
            .ok_or(ENOEXEC)?;

        if shoff >= buf.len() || sh_table_bytes > buf.len() - shoff {
            pr_debug!("Invalid ELF section header overflow\n");
            return Err(ENOEXEC);
        }

        let sh_slice = &buf[shoff..shoff + sh_table_bytes];
        let sh_ptr = sh_slice.as_ptr().cast::<bindings::Elf64_Shdr>();
        if !sh_ptr.is_aligned() {
            pr_debug!("Invalid ELF section header alignment\n");
            return Err(ENOEXEC);
        }
        // SAFETY: `sh_ptr` points within `buf`, is aligned for `bindings::Elf64_Shdr`,
        // `sh_slice` contains `shnum * size_of::<bindings::Elf64_Shdr>()` bytes, and
        // `bindings::Elf64_Shdr` consists solely of integer fields (all bit patterns valid).
        let sechdrs = unsafe { core::slice::from_raw_parts(sh_ptr, shnum) };

        if sechdrs.is_empty()
            || sechdrs[0].sh_type != bindings::SHT_NULL
            || sechdrs[0].sh_size != 0
            || sechdrs[0].sh_addr != 0
        {
            pr_debug!(
                "ELF Spec violation: section 0 type({})!=SH_NULL or non-zero len or addr\n",
                sechdrs.first().map_or(0, |s| s.sh_type)
            );
            return Err(ENOEXEC);
        }

        for (i, shdr) in sechdrs.iter().enumerate().skip(1) {
            match shdr.sh_type {
                bindings::SHT_NULL | bindings::SHT_NOBITS => continue,
                _ => {
                    let secend = shdr.sh_offset.checked_add(shdr.sh_size).ok_or(ENOEXEC)?;
                    if secend > buf.len() as u64 {
                        pr_debug!(
                            "Invalid ELF section in BPF loader (section {} type {})\n",
                            i,
                            shdr.sh_type
                        );
                        return Err(ENOEXEC);
                    }
                }
            }
        }

        let shstrndx = hdr.e_shstrndx as usize;
        if shstrndx == bindings::SHN_UNDEF as usize || shstrndx >= shnum {
            pr_debug!(
                "Invalid ELF section name index: {} || e_shstrndx ({}) >= e_shnum ({})\n",
                shstrndx,
                shstrndx,
                shnum
            );
            return Err(ENOEXEC);
        }

        let strhdr = &sechdrs[shstrndx];
        if strhdr.sh_type != bindings::SHT_STRTAB {
            pr_debug!("Invalid ELF section name table type: {}\n", strhdr.sh_type);
            return Err(ENOEXEC);
        }
        if strhdr.sh_size == 0 {
            pr_debug!("empty section name table\n");
            return Err(ENOEXEC);
        }

        let str_off = strhdr.sh_offset as usize;
        let str_sz = strhdr.sh_size as usize;
        let str_end = str_off.checked_add(str_sz).ok_or(ENOEXEC)?;
        let secstrings = buf.get(str_off..str_end).ok_or(ENOEXEC)?;
        if secstrings[str_sz - 1] != 0 {
            pr_debug!("ELF Spec violation: section name table isn't null terminated\n");
            return Err(ENOEXEC);
        }

        for (i, shdr) in sechdrs.iter().enumerate() {
            if shdr.sh_type == bindings::SHT_NULL {
                continue;
            }
            if (shdr.sh_name as usize) >= str_sz {
                pr_debug!(
                    "Invalid ELF section name in BPF loader (section {} type {})\n",
                    i,
                    shdr.sh_type
                );
                return Err(ENOEXEC);
            }
        }

        Ok(Self {
            buf,
            sechdrs,
            secstrings,
        })
    }

    fn find_section(&self, sect_name: &CStr) -> Result<&'a [u8]> {
        let mut found = None;
        for shdr in self.sechdrs.iter().skip(1) {
            if shdr.sh_type == bindings::SHT_NULL || shdr.sh_type == bindings::SHT_NOBITS {
                continue;
            }
            let name_start = shdr.sh_name as usize;
            let name =
                CStr::from_bytes_until_nul(&self.secstrings[name_start..]).map_err(|_| ENOEXEC)?;
            if name == sect_name {
                if found.is_some() {
                    pr_debug!("ELF Spec violation: duplicate section {}\n", sect_name);
                    return Err(ENOEXEC);
                }
                let off = usize::try_from(shdr.sh_offset).map_err(|_| ENOEXEC)?;
                let sz = usize::try_from(shdr.sh_size).map_err(|_| ENOEXEC)?;
                let end = off.checked_add(sz).ok_or(ENOEXEC)?;
                let slice = self.buf.get(off..end).ok_or(ENOEXEC)?;
                found = Some(slice);
            }
        }
        found.ok_or(ENOEXEC)
    }
}

fn loader_capable() -> bool {
    // SAFETY: `capable` is safe to call from process context.
    unsafe {
        (bindings::capable(bindings::CAP_BPF as c_int)
            && bindings::capable(bindings::CAP_PERFMON as c_int))
            || bindings::capable(bindings::CAP_SYS_ADMIN as c_int)
    }
}

/// Returns `true` if `current->files` is not shared with any other thread/process
/// (`atomic_read(&current->files->count) == 1`).
///
/// Both the driver setup (`kern_sys_bpf`) and the executing loader program
/// (`bpf_sys_bpf` / `bpf_sys_close`) allocate and manipulate transient file descriptors in
/// `current->files`. Requiring `files->count == 1` guarantees that no sibling thread shares
/// the caller's file descriptor table and could race `dup2`/`close` on those transient FDs.
///
/// Once this check observes `count == 1`, no sibling thread can share `current->files` for
/// the rest of the IOCTL: only a task that already holds `current->files` can share it via
/// `clone(CLONE_FILES)`, which `current` cannot do while executing this syscall, and
/// external tasks that transiently inspect `current->files` via `get_files_struct()` (such
/// as `/proc/<pid>/fd` or `pidfd_getfd`) cannot mutate the FD table (`dup2`/`close` only
/// operate on a task's own `current->files`).
fn current_files_is_unshared() -> bool {
    // SAFETY: `get_current()` is always valid in process context, `current->files` cannot be
    // freed while `current` is executing, and `files->count` is a C `atomic_t` accessed
    // atomically by all concurrent readers and writers.
    unsafe {
        let files = (*bindings::get_current()).files;
        !files.is_null() && Atomic::from_ptr(&raw mut (*files).count.counter).load(Relaxed) == 1
    }
}

fn encode_obj_name(name: &CStr) -> [c_char; bindings::BPF_OBJ_NAME_LEN as usize] {
    let mut buf = [0; bindings::BPF_OBJ_NAME_LEN as usize];
    let bytes = name.to_bytes();
    let len = bytes.len().min(buf.len() - 1);
    buf[..len].copy_from_slice(&bytes[..len]);
    buf
}

fn sha256_digest(data: &[u8]) -> [u8; SHA256_DIGEST_SIZE] {
    let mut digest = [0u8; SHA256_DIGEST_SIZE];
    // SAFETY: `data.as_ptr()` is valid for `data.len()` bytes and `digest.as_mut_ptr()`
    // is valid for `SHA256_DIGEST_SIZE` (32) bytes.
    unsafe {
        bindings::sha256(data.as_ptr(), data.len(), digest.as_mut_ptr());
    }
    digest
}

/// An RAII guard for a plain `BPF_MAP_TYPE_ARRAY` `struct bpf_map` (with `record == NULL`)
/// reference acquired via `bpf_map_get`.
///
/// Automatically decrements the map reference count using `bpf_map_put` upon drop.
struct BpfArrayMap {
    ptr: NonNull<bindings::bpf_map>,
}

impl BpfArrayMap {
    fn from_fd(fd: u32) -> Result<Self> {
        // SAFETY: `bpf_map_get` safely looks up the file descriptor in `current->files`
        // and returns either a valid pointer with an incremented refcount or an ERR_PTR.
        let raw_ptr = from_err_ptr(unsafe { bindings::bpf_map_get(fd) })?;
        let ptr = NonNull::new(raw_ptr).ok_or(EINVAL)?;
        let map = Self { ptr };
        // SAFETY: `map.as_ptr()` points to a valid `struct bpf_map` for the lifetime of `map`.
        let (map_type, record) = unsafe { ((*map.as_ptr()).map_type, (*map.as_ptr()).record) };
        if map_type != bindings::bpf_map_type_BPF_MAP_TYPE_ARRAY || !record.is_null() {
            return Err(EINVAL);
        }
        Ok(map)
    }

    fn as_ptr(&self) -> *mut bindings::bpf_map {
        self.ptr.as_ptr()
    }

    fn free_id(&mut self) {
        // SAFETY: `self.ptr` points to a valid non-offloaded `struct bpf_map` for the lifetime
        // of `self`, `BpfArrayMap` is `!Sync` and `&mut self` prevents concurrent calls here,
        // `self` holds a live refcount (`map->refcnt >= 1`) preventing `bpf_map_put()` from
        // invoking `bpf_map_free_id()` concurrently, and no other subsystem calls
        // `bpf_map_free_id()` on a live non-offloaded map.
        unsafe { bindings::bpf_map_free_id(self.as_ptr()) };
    }

    fn refcnt(&self) -> i64 {
        // SAFETY: `self.ptr` points to a valid `struct bpf_map` for the lifetime of `self`, and
        // `map->refcnt` is an `atomic64_t` accessed atomically.
        unsafe { Atomic::from_ptr(&raw mut (*self.as_ptr()).refcnt.counter).load(Acquire) }
    }

    fn is_write_active(&self) -> bool {
        // SAFETY: `self.ptr` points to a valid `struct bpf_map` for the lifetime of `self`.
        unsafe { bindings::bpf_map_write_active(self.as_ptr()) }
    }

    fn update_elem(&self, mut key: u32, data: &[u8]) -> Result {
        let map = self.as_ptr();
        // SAFETY: `self.ptr` points to a valid `struct bpf_map` for the lifetime of `self`.
        let (key_size, value_size) = unsafe { ((*map).key_size, (*map).value_size) };
        if key_size != size_of::<u32>() as u32 || usize::try_from(value_size) != Ok(data.len()) {
            return Err(EINVAL);
        }

        // SAFETY: `self.ptr` points to a valid `struct bpf_map`, and `(*map).ops` is a valid,
        // immutable vtable pointer for the lifetime of the map.
        let update_fn = unsafe { (*(*map).ops).map_update_elem }.ok_or(EOPNOTSUPP)?;
        let key_ptr: *mut c_void = (&raw mut key).cast();
        let val_ptr: *mut c_void = data.as_ptr().cast_mut().cast();
        // SAFETY: By `BpfArrayMap`'s invariant, `map` is a plain `BPF_MAP_TYPE_ARRAY` with
        // `record == NULL`, so invoking `array_map_update_elem` directly does not require
        // `rcu_read_lock()`, `bpf_disable_instrumentation()`, or special BTF field handling.
        // `key_size` matches `key` (4 bytes) and `value_size` matches `data.len()`, verified
        // above; `key_ptr` points to a valid 4-byte `u32` key and `val_ptr` points to
        // `data.len()` readable bytes.
        let err = unsafe { update_fn(map, key_ptr, val_ptr, bindings::BPF_ANY as u64) };
        to_result(err as c_int)
    }
}

impl Drop for BpfArrayMap {
    fn drop(&mut self) {
        // SAFETY: `self.ptr` was acquired via `bpf_map_get` and holds a valid reference count.
        unsafe { bindings::bpf_map_put(self.ptr.as_ptr()) };
    }
}

/// An RAII guard for a `struct bpf_prog` reference acquired via `bpf_prog_get_type_dev`.
///
/// Automatically decrements the program reference count using `bpf_prog_put` upon drop.
struct BpfProg {
    ptr: NonNull<bindings::bpf_prog>,
}

impl BpfProg {
    fn from_fd(fd: u32) -> Result<Self> {
        // SAFETY: `bpf_prog_get_type_dev` safely looks up `fd` in `current->files`, verifies
        // that it refers to a `BPF_PROG_TYPE_SYSCALL` program, and returns either a valid pointer
        // with an incremented refcount or an ERR_PTR.
        let raw_ptr = from_err_ptr(unsafe {
            bindings::bpf_prog_get_type_dev(
                fd,
                bindings::bpf_prog_type_BPF_PROG_TYPE_SYSCALL,
                false,
            )
        })?;
        let ptr = NonNull::new(raw_ptr).ok_or(EINVAL)?;
        Ok(Self { ptr })
    }

    fn as_ptr(&self) -> *mut bindings::bpf_prog {
        self.ptr.as_ptr()
    }

    fn free_id(&mut self) {
        // SAFETY: `self.ptr` points to a valid non-offloaded `struct bpf_prog` for the lifetime
        // of `self`, `BpfProg` is `!Sync` and `&mut self` prevents concurrent calls here, `self`
        // holds a live refcount (`aux->refcnt >= 1`) preventing `bpf_prog_put_deferred()` from
        // invoking `bpf_prog_free_id()` concurrently, and no other subsystem calls
        // `bpf_prog_free_id()` on a live non-offloaded program.
        unsafe { bindings::bpf_prog_free_id(self.as_ptr()) };
    }

    fn refcnt(&self) -> i64 {
        // SAFETY: `self.ptr` points to a valid `struct bpf_prog` with a valid `aux` pointer for
        // the lifetime of `self`, and `aux->refcnt` is an `atomic64_t` accessed atomically.
        unsafe {
            let aux = (*self.as_ptr()).aux;
            Atomic::from_ptr(&raw mut (*aux).refcnt.counter).load(Acquire)
        }
    }
}

impl Drop for BpfProg {
    fn drop(&mut self) {
        // SAFETY: `self.ptr` was acquired via `bpf_prog_get_type_dev` and holds a valid reference.
        unsafe { bindings::bpf_prog_put(self.ptr.as_ptr()) };
    }
}

fn bpf_create_array_map(
    value_size: u32,
    map_name: &CStr,
    excl_prog_hash: &[u8; SHA256_DIGEST_SIZE],
) -> Result<u32> {
    let mut sattr = bindings::bpf_attr::default();
    sattr.__bindgen_anon_1.map_type = bindings::bpf_map_type_BPF_MAP_TYPE_ARRAY;
    sattr.__bindgen_anon_1.key_size = size_of::<u32>() as u32;
    sattr.__bindgen_anon_1.value_size = value_size;
    sattr.__bindgen_anon_1.max_entries = 1;
    sattr.__bindgen_anon_1.map_name = encode_obj_name(map_name);
    sattr.__bindgen_anon_1.excl_prog_hash = (excl_prog_hash.as_ptr() as usize) as u64;
    sattr.__bindgen_anon_1.excl_prog_hash_size = SHA256_DIGEST_SIZE as u32;

    // SAFETY: Calling `kern_sys_bpf` with `BPF_MAP_CREATE` and a valid `bpf_attr` pointer.
    let fd = unsafe {
        bindings::kern_sys_bpf(
            bindings::bpf_cmd_BPF_MAP_CREATE as c_int,
            &mut sattr,
            size_of::<bindings::bpf_attr>() as u32,
        )
    };
    if fd < 0 {
        return Err(Error::from_errno(fd));
    }
    Ok(fd as u32)
}

fn bpf_freeze_map(map_fd: u32) -> Result {
    let mut sattr = bindings::bpf_attr::default();
    sattr.__bindgen_anon_2.map_fd = map_fd;

    // SAFETY: Calling `kern_sys_bpf` with `BPF_MAP_FREEZE` and a valid `bpf_attr` pointer.
    let err = unsafe {
        bindings::kern_sys_bpf(
            bindings::bpf_cmd_BPF_MAP_FREEZE as c_int,
            &mut sattr,
            size_of::<bindings::bpf_attr>() as u32,
        )
    };
    to_result(err)
}

fn bpf_prog_load(
    license: &CStr,
    insns: &[u8],
    fd_array: &[c_int],
    prog_name: &CStr,
    loader_ctx: Option<&bindings::bpf_loader_ctx>,
) -> Result<u32> {
    let mut sattr = bindings::bpf_attr::default();
    sattr.__bindgen_anon_3.prog_type = bindings::bpf_prog_type_BPF_PROG_TYPE_SYSCALL;
    sattr.__bindgen_anon_3.license = (license.as_ptr() as usize) as u64;
    sattr.__bindgen_anon_3.insns = (insns.as_ptr() as usize) as u64;
    sattr.__bindgen_anon_3.insn_cnt = (insns.len() / size_of::<bindings::bpf_insn>()) as u32;
    sattr.__bindgen_anon_3.fd_array = (fd_array.as_ptr() as usize) as u64;
    sattr.__bindgen_anon_3.fd_array_cnt = fd_array.len() as u32;
    sattr.__bindgen_anon_3.prog_flags = bindings::BPF_F_SLEEPABLE;
    sattr.__bindgen_anon_3.prog_name = encode_obj_name(prog_name);
    if let Some(ctx) = loader_ctx {
        sattr.__bindgen_anon_3.log_level = ctx.log_level;
        sattr.__bindgen_anon_3.log_size = ctx.log_size;
        sattr.__bindgen_anon_3.log_buf = ctx.log_buf;
    }

    // SAFETY: Calling `kern_sys_bpf` with `BPF_PROG_LOAD` and a valid `bpf_attr` pointer.
    let fd = unsafe {
        bindings::kern_sys_bpf(
            bindings::bpf_cmd_BPF_PROG_LOAD as c_int,
            &mut sattr,
            size_of::<bindings::bpf_attr>() as u32,
        )
    };
    if fd < 0 {
        return Err(Error::from_errno(fd));
    }
    Ok(fd as u32)
}

/// Returns `true` if `file->f_ref` currently holds exactly one reference (`FILE_REF_ONEREF`),
/// with a full barrier before the load and acquire semantics on the load itself.
fn file_has_single_ref_acquire(file: &LocalFile) -> bool {
    // Ensure prior `close_fd()` fdtable removal is globally visible before reading `f_ref`, even
    // if `file_ref_put()` relaxes to release-only on non-last puts per its documented contract.
    smp_mb(Full);
    // SAFETY: `file` holds a valid `struct file` reference for the duration of the call, and
    // `f_ref.refcnt` is an atomic counter accessed atomically by all concurrent readers and
    // writers. Acquire ordering pairs with `file_ref_put()` so any reference transferred to
    // `map->refcnt` or `prog->aux->refcnt` before a concurrent holder closes its FD is visible to
    // subsequent loads (preventing Load-Load reordering on arm64/LKMM).
    let raw =
        unsafe { Atomic::from_ptr(&raw mut (*file.as_ptr()).f_ref.refcnt.counter).load(Acquire) };
    raw == bindings::FILE_REF_ONEREF as _
}

fn bpf_run_prog(prog: &BpfProg, kctx: &mut [u8], prog_retval: &mut i32) -> Result {
    let ctx_size = u32::try_from(kctx.len()).map_err(|_| EINVAL)?;
    let raw_prog = prog.as_ptr();

    // SAFETY: `raw_prog` points to a valid `struct bpf_prog` with a valid `aux` pointer for the
    // lifetime of `prog`.
    let (prog_type, jited, sleepable, max_ctx_offset, bpf_func) = unsafe {
        (
            (*raw_prog).type_,
            (*raw_prog).jited() != 0,
            (*raw_prog).sleepable() != 0,
            (*(*raw_prog).aux).max_ctx_offset,
            (*raw_prog).bpf_func,
        )
    };
    if prog_type != bindings::bpf_prog_type_BPF_PROG_TYPE_SYSCALL || !jited || !sleepable {
        return Err(EINVAL);
    }
    if ctx_size < max_ctx_offset || ctx_size > u16::MAX as u32 {
        return Err(EINVAL);
    }
    let bpf_func = bpf_func.ok_or(EINVAL)?;

    // SAFETY: Zero-initializing `struct bpf_tramp_run_ctx` is valid (all fields are integers or
    // pointers).
    let mut run_ctx: bindings::bpf_tramp_run_ctx = unsafe { MaybeUninit::zeroed().assume_init() };

    // SAFETY: `raw_prog` is a valid sleepable `BPF_PROG_TYPE_SYSCALL` program, and `run_ctx` is a
    // valid stack-allocated `bpf_tramp_run_ctx`. `__bpf_prog_enter_sleepable_recur` acquires
    // `rcu_read_lock_trace()`, disables migration, sets `run_ctx`, and checks recursion; it must
    // always be balanced by `__bpf_prog_exit_sleepable_recur` even on recursion failure.
    let start = unsafe { bindings::__bpf_prog_enter_sleepable_recur(raw_prog, &mut run_ctx) };
    if start == 0 {
        // SAFETY: Balances the failed `__bpf_prog_enter_sleepable_recur` above.
        unsafe { bindings::__bpf_prog_exit_sleepable_recur(raw_prog, 0, &mut run_ctx) };
        return Err(EBUSY);
    }

    // SAFETY: `__bpf_prog_enter_sleepable_recur` succeeded (RCU trace read lock held, migration
    // disabled, recursion slot acquired). `kctx` is a valid mutable kernel buffer of at least
    // `max_ctx_offset` bytes. Because `jited` is verified above (and `CONFIG_BPF_JIT_ALWAYS_ON` is
    // required), `bpf_func` is JIT-compiled and never reads the interpreter `insnsi` argument. On
    // 64-bit architectures with `CONFIG_CFI`, BPF JITs emit `cfi_bpf_hash` matching `bpf_func_t`.
    let retval = unsafe { bpf_func(kctx.as_mut_ptr().cast(), core::ptr::null()) };

    // SAFETY: Balances the successful `__bpf_prog_enter_sleepable_recur` above and updates
    // runtime stats when `bpf_stats_enabled_key` is active.
    unsafe { bindings::__bpf_prog_exit_sleepable_recur(raw_prog, start, &mut run_ctx) };

    // The loader program return value is a signed 32-bit integer (>= 0 on success, or negative
    // errno on failure).
    let retval = retval as i32;
    *prog_retval = retval;
    if retval < 0 {
        // Filter out kernel-internal errnos (`<= -ERESTARTSYS`, such as `-ERESTART*` and
        // `-ENOIOCTLCMD`) and out-of-range values so they are never returned from the IOCTL.
        if retval <= -(bindings::ERESTARTSYS as i32) {
            return Err(EINVAL);
        }
        return Err(Error::from_errno(retval));
    }
    Ok(())
}

fn prepare_loader_prog(
    insns: &[u8],
    data: &[u8],
    license: &CStr,
    loader_ctx: Option<&bindings::bpf_loader_ctx>,
) -> Result<BpfProg> {
    // Compute the SHA-256 digest of the loader instructions and create an exclusive array map
    // bound to that digest via `excl_prog_hash`. Because `__loader.map` must remain writable
    // from BPF space (`__loader.prog` writes runtime FDs and relocations into it),
    // `BPF_MAP_FREEZE` only blocks userspace writes; `excl_prog_hash` prevents an external
    // process that obtains an FD to `__loader.map` (via `BPF_MAP_GET_FD_BY_ID` or
    // `pidfd_getfd`) from loading another BPF program to mutate the map from BPF space.
    let prog_hash = sha256_digest(insns);
    let map_fd = bpf_create_array_map(data.len() as u32, BPF_LOADER_MAP_SEC, &prog_hash)?;
    // SAFETY: `map_fd` is a valid open file descriptor in `current->files`.
    let close_map = ScopeGuard::new(|| unsafe {
        bindings::close_fd(map_fd);
    });
    let map_file = LocalFile::fget(map_fd)?;
    let mut map = BpfArrayMap::from_fd(map_fd)?;

    // Freeze first so external processes cannot mutate map contents via `BPF_MAP_GET_FD_BY_ID`
    // or `pidfd_getfd`, and verify no concurrent writer is active. Leave the map zeroed until
    // both `__loader.map` and `__loader.prog` are unpublished and proven exclusively owned below.
    bpf_freeze_map(map_fd)?;
    if map.is_write_active() {
        return Err(EBUSY);
    }

    // Load the loader program bound to `map_fd` (with `fd_array_cnt == 1`, the verifier's
    // `process_fd_array_continuous()` -> `__add_used_map()` unconditionally takes exactly 1
    // deduplicated reference on `map->refcnt`), and immediately guard `prog_fd`.
    let fd_array = [map_fd as c_int];
    let prog_fd = bpf_prog_load(license, insns, &fd_array, BPF_LOADER_PROG_SEC, loader_ctx)?;
    // SAFETY: `prog_fd` is a valid open file descriptor in the unshared `current->files` table,
    // and the loader program has not executed yet.
    let close_prog = ScopeGuard::new(|| unsafe {
        bindings::close_fd(prog_fd);
    });

    // Unpublish `__loader.map` from `current->files` before clearing its IDR entry to avoid a
    // plain-access race with `/proc/<pid>/fdinfo` readers on `map->id`.
    drop(close_map);
    map.free_id();

    let prog_file = LocalFile::fget(prog_fd)?;
    let mut prog = BpfProg::from_fd(prog_fd)?;

    // Unpublish `__loader.prog` from `current->files` before clearing its IDR entry.
    drop(close_prog);
    prog.free_id();

    // Verify that no external process or sibling thread retains a reference to `__loader.map` or
    // `__loader.prog` from the narrow pre-unpublish window:
    // - `file_has_single_ref_acquire()` issues `smp_mb(Full)` before an `Acquire` atomic load of
    //   `file->f_ref.refcnt` (pairing with `__fget_files_rcu()`'s `file_ref_get()` full barrier
    //   before re-checking `*fdentry`, and pairing with `file_ref_put()` so any refcount
    //   transferred to `map->refcnt` or `prog->aux->refcnt` before a concurrent holder closes its
    //   FD is visible to the subsequent `refcnt()` acquire load on arm64/LKMM).
    // - `bpf_map_free_id()` and `bpf_prog_free_id()` serialize under `map_idr_lock` and
    //   `prog_idr_lock` with `BPF_*_GET_FD_BY_ID` / `BPF_*_GET_NEXT_ID` / iterators.
    // - Expected refcounts:
    //   * `map_file`: 1 (`FILE_REF_ONEREF`); `map`: 3 (`map_file` + `map` + `prog->used_maps[0]`).
    //   * `prog_file`: 1 (`FILE_REF_ONEREF`); `prog`: 2 (`prog_file` + `prog`).
    // - Proving map exclusivity also closes the `map_update_elem()` vs `map_freeze()`
    //   Store-Buffering race and prevents info leaks of populated `__loader.map` contents.
    //
    // If any check fails, abort before populating `__loader.map`. Under the trusted
    // `bpftool gen skeleton -L` (`gen_loader.c`) format, all `union bpf_attr` templates live in
    // `__loader.map`, so a stolen `prog_fd` bound to a frozen, `excl_prog_hash`-locked, all-zero
    // map fails immediately with `-EINVAL` on its first `bpf_sys_bpf()` call (and if a racer
    // ran `BPF_PROG_TEST_RUN` and closed its FD before this check, `map.update_elem(0, data)`
    // below overwrites element 0 in full).
    if !file_has_single_ref_acquire(&map_file) || map.refcnt() != 3 || map.is_write_active() {
        return Err(EBUSY);
    }

    if !file_has_single_ref_acquire(&prog_file) || prog.refcnt() != 2 {
        return Err(EBUSY);
    }

    // Populate `__loader.map` directly from kernel space only after exclusive ownership of both
    // `__loader.map` and `__loader.prog` is established.
    map.update_elem(0, data)?;

    Ok(prog)
}

/// Holds an owned reference to a [`File`] until the current task returns to userspace.
///
/// `SYSCALL_DEFINE3(ioctl)` looks up the device file via `fdget()`, which does not increment
/// `file->f_ref` when `current->files` is unshared. Because `BPF_PROG_TYPE_SYSCALL` programs can
/// call `bpf_sys_close()` on arbitrary file descriptors (including the device fd itself), closing
/// the device fd mid-IOCTL would violate `fdget()`'s contract and drop `file->f_ref` to zero while
/// `file: &File` and the syscall's `fdget()` are still active.
///
/// Acquiring an [`ARef<File>`] before executing the loader program and releasing it from a
/// `TWA_RESUME` task work guarantees the file stays alive until after `fdput()` completes on
/// syscall exit.
#[repr(C)]
struct DeferredFilePut {
    twork: MaybeUninit<bindings::callback_head>,
    _file: ARef<File>,
}

impl DeferredFilePut {
    fn schedule(file: &File) -> Result {
        let current = current!();
        // Task works queued with `TWA_RESUME` do not run on kthreads.
        // SAFETY: Reading `flags` from the current task is always valid.
        if unsafe { ((*current.as_ptr()).flags & bindings::PF_KTHREAD) != 0 } {
            return Err(ESRCH);
        }

        let deferred = KBox::new(
            Self {
                twork: MaybeUninit::uninit(),
                _file: ARef::from(file),
            },
            GFP_KERNEL,
        )?;
        let raw = KBox::into_raw(deferred);
        // `twork` is the first field of `#[repr(C)] struct DeferredFilePut`, so casting `raw`
        // yields a valid pointer to `twork`.
        let callback_head = raw.cast::<bindings::callback_head>();

        // SAFETY: We currently have exclusive ownership of the `DeferredFilePut` allocation, so
        // initializing its `twork` field is sound.
        unsafe { bindings::init_task_work(callback_head, Some(Self::do_put_file)) };

        // SAFETY: `current.as_ptr()` is the current task and `callback_head` points to the
        // initialized first field of a `KBox<DeferredFilePut>`. If `task_work_add` succeeds,
        // exclusive ownership of the allocation transfers to the task work queue until
        // `Self::do_put_file` runs on syscall exit.
        let res = unsafe {
            bindings::task_work_add(
                current.as_ptr(),
                callback_head,
                bindings::task_work_notify_mode_TWA_RESUME,
            )
        };
        if res != 0 {
            // SAFETY: `task_work_add` failed, so we retain exclusive ownership of `raw`.
            drop(unsafe { KBox::from_raw(raw) });
            return Err(Error::from_errno(res));
        }

        Ok(())
    }

    /// # Safety
    ///
    /// `work` must point to the `twork` field of a `KBox<DeferredFilePut>` scheduled by
    /// [`Self::schedule`], with exclusive ownership transferred to this callback.
    unsafe extern "C" fn do_put_file(work: *mut bindings::callback_head) {
        // SAFETY: By the safety contract, `work` is the first field (`twork`) of a
        // `#[repr(C)] struct DeferredFilePut` owned by this callback. Reconstructing and
        // dropping the `KBox` releases the `ARef<File>` via `fput()` and frees the allocation.
        drop(unsafe { KBox::from_raw(work.cast::<Self>()) });
    }
}

fn loader_load_fd(file: &File, args: &mut bindings::android_bpf_fd_loader_arg) -> Result {
    if !loader_capable() {
        return Err(EPERM);
    }

    if !current_files_is_unshared() {
        return Err(EBUSY);
    }

    if (args.flags & !ANDROID_BPF_FD_LOADER_VALID_FLAGS) != 0 {
        return Err(EINVAL);
    }

    let use_loader_ctx = (args.flags & bindings::ANDROID_BPF_FD_LOADER_F_LOADER_CTX) != 0;
    let loader_fd = u32::try_from(args.loader_fd).map_err(|_| EINVAL)?;

    let min_ctx_size = if use_loader_ctx {
        size_of::<bindings::bpf_loader_ctx>() as u32
    } else {
        1
    };
    if args.ctx_size < min_ctx_size || args.ctx_size > u16::MAX as u32 {
        return Err(EINVAL);
    }

    let ctx_sz = args.ctx_size as usize;
    let ctx_addr = usize::try_from(args.ctx).map_err(|_| EINVAL)?;
    let (mut ureader, mut uwriter) =
        UserSlice::new(UserPtr::from_addr(ctx_addr), ctx_sz).reader_writer();

    let loader_ctx = if use_loader_ctx {
        let ctx: BpfLoaderCtx = ureader.read()?;
        if ctx.0.flags != 0 || ctx.0.sz != args.ctx_size {
            return Err(EINVAL);
        }
        Some(ctx)
    } else {
        None
    };

    let elf_buf = read_kernel_file(loader_fd, BPF_LOADER_MAX_SIZE)?;
    let elf_info = ElfInfo::parse(&elf_buf)?;

    let insns = elf_info.find_section(BPF_LOADER_PROG_SEC)?;
    if insns.is_empty() || (insns.len() % size_of::<bindings::bpf_insn>()) != 0 {
        pr_debug!("ELF Spec violation: invalid instruction section size\n");
        return Err(ENOEXEC);
    }

    let data = elf_info.find_section(BPF_LOADER_MAP_SEC)?;
    if data.is_empty() {
        pr_debug!("ELF Spec violation: invalid map section size\n");
        return Err(ENOEXEC);
    }

    let license_bytes = elf_info.find_section(BPF_LOADER_LICENSE_SEC)?;
    let license = CStr::from_bytes_with_nul(license_bytes).map_err(|_| {
        pr_debug!("ELF Spec violation: license section isn't a valid C string\n");
        ENOEXEC
    })?;
    if license.is_empty() {
        pr_debug!("ELF Spec violation: license section is empty\n");
        return Err(ENOEXEC);
    }

    let mut kctx = KVVec::<u8>::zeroed(ctx_sz, GFP_KERNEL)?;
    if let Some(ref ctx) = loader_ctx {
        kctx[..size_of::<bindings::bpf_loader_ctx>()].copy_from_slice(ctx.as_bytes());
    }

    let prog = prepare_loader_prog(insns, data, license, loader_ctx.as_ref().map(|c| &c.0))?;

    // Pin the device file until syscall exit so `bpf_sys_close()` inside the loader program
    // cannot drop `file->f_ref` to zero while `ioctl`'s `fdget()` and `file: &File` are live.
    DeferredFilePut::schedule(file)?;

    // Execute the loader program directly via its private kernel reference.
    bpf_run_prog(&prog, &mut kctx, &mut args.prog_retval)?;

    uwriter.write_slice(&kctx)?;

    Ok(())
}
