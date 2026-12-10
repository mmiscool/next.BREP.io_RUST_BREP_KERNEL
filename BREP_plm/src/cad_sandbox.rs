//! The sandbox a CAD session's process runs in (hand-off 3).
//!
//! The PLM applies it to the child between fork and exec, with no privilege:
//! a host where only the PLM's own operating-system account exists, and no
//! user namespaces (Ubuntu 24.04 refuses them to unprivileged processes), can
//! still confine the session. The session keeps the PLM's account; what the
//! account could otherwise reach is cut off:
//!
//! * **Files (Landlock).** Read and run only the system's programs and
//!   libraries (`/usr`, `/bin`, `/lib*`), read `/etc`, `/sys`, the font cache
//!   and a short list of `/proc` files plus the process's own `/proc/<pid>`;
//!   read and write the GPU and the plain character devices; read and run the
//!   session's executable (that file only). Write only the session's folder,
//!   where nothing may be run. The PLM's data, other sessions' folders, the
//!   account's home and keys, `/tmp` and every other process's `/proc` are
//!   out of reach.
//! * **Network (Landlock and seccomp).** A TCP connection only to the PLM's
//!   port, a TCP listener only on a port the kernel picks; no other socket
//!   family or type at all (no Unix sockets: no user bus, container or agent
//!   socket; no UDP, no netlink, no raw sockets; plain TCP only, not MPTCP
//!   or SCTP, which the port rule may not see).
//! * **Other processes (seccomp).** Signals, scheduling, nice levels and
//!   resource limits reach only the session's own process and process group;
//!   no ptrace, no reading or writing another process's memory, no process
//!   handles, no keyrings, no io_uring (which would pass the socket rule), no
//!   namespaces (neither `unshare` nor `clone` with a namespace flag; `clone3`
//!   is refused so the C library uses `clone`) or mounts, no BPF or perf
//!   events, no System V IPC or POSIX message queues (shared with every
//!   process of the account by key or name).
//! * **Session.** Its own session id (`setsid`: no controlling terminal), no
//!   descriptor but stdin, stdout and stderr across the exec, and no core
//!   dumps. `no_new_privs`: a setuid program it runs gains nothing.
//!
//! Every rule is inherited by whatever the session runs, and cannot be
//! loosened from inside. The kernel must offer Landlock ABI 4 (Linux 6.7:
//! files and TCP ports); [`available`] says why not when it does not, and the
//! server then refuses to turn sessions on unless the operator says
//! `--cad-sessions-unsandboxed`.
//!
//! What it does not do: give the session another account, hide the rest of
//! the filesystem's names from `stat`, cap CPU (the nice level does that) or
//! tell which host a TCP connection to the PLM's port goes to (Landlock
//! matches ports, not addresses).

use std::io;
use std::path::Path;

/// The one-line description the settings page and the start-up line show.
pub const DESCRIPTION: &str = "Landlock and seccomp: reads only the system's programs, writes only its own folder, \
                               connects only to this server, cannot signal or inspect other processes";

/// The TCP port a URL names, or its scheme's.
pub fn url_port(url: &str) -> Option<u16> {
    let (scheme, rest) = url.split_once("://")?;
    let authority = rest.split(['/', '?', '#']).next().unwrap_or("");
    let authority = authority.rsplit('@').next().unwrap_or(authority);
    let port = match authority.rfind(':') {
        Some(at) if !authority[at..].contains(']') => Some(authority[at + 1..].parse().ok()?),
        _ => None,
    };
    port.or(match scheme {
        "http" => Some(80),
        "https" => Some(443),
        _ => None,
    })
}

#[cfg(target_os = "linux")]
pub use linux::{available, Prepared};

#[cfg(not(target_os = "linux"))]
pub fn available() -> Result<(), String> {
    Err("the CAD session sandbox needs Linux (Landlock and seccomp)".into())
}

/// Nothing to prepare where there is no sandbox; [`available`] says so first.
#[cfg(not(target_os = "linux"))]
pub struct Prepared;

#[cfg(not(target_os = "linux"))]
impl Prepared {
    pub fn new(_executable: &Path, _session_dir: &Path, _plm_port: u16) -> io::Result<Prepared> {
        Err(io::Error::new(io::ErrorKind::Unsupported, available().unwrap_err()))
    }
    /// # Safety
    /// Never called: [`Prepared::new`] fails.
    pub unsafe fn apply_in_child(&mut self) -> io::Result<()> {
        Err(io::Error::from(io::ErrorKind::Unsupported))
    }
}

#[cfg(target_os = "linux")]
mod linux {
    use super::*;
    use std::ffi::CString;
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
    use std::os::unix::ffi::OsStrExt;

    // Landlock (include/uapi/linux/landlock.h).
    const CREATE_RULESET_VERSION: u32 = 1;
    const RULE_PATH_BENEATH: libc::c_int = 1;
    const RULE_NET_PORT: libc::c_int = 2;
    const EXECUTE: u64 = 1 << 0;
    const WRITE_FILE: u64 = 1 << 1;
    const READ_FILE: u64 = 1 << 2;
    const READ_DIR: u64 = 1 << 3;
    const REMOVE_DIR: u64 = 1 << 4;
    const REMOVE_FILE: u64 = 1 << 5;
    const MAKE_CHAR: u64 = 1 << 6;
    const MAKE_DIR: u64 = 1 << 7;
    const MAKE_REG: u64 = 1 << 8;
    const MAKE_SOCK: u64 = 1 << 9;
    const MAKE_FIFO: u64 = 1 << 10;
    const MAKE_BLOCK: u64 = 1 << 11;
    const MAKE_SYM: u64 = 1 << 12;
    const REFER: u64 = 1 << 13;
    const TRUNCATE: u64 = 1 << 14;
    /// Every file right of ABI 4: all of them are handled, so anything not
    /// granted below is refused.
    const FS_ALL: u64 = (1 << 15) - 1;
    /// The rights a rule on a file (not a directory) may carry.
    const FS_FILE: u64 = EXECUTE | WRITE_FILE | READ_FILE | TRUNCATE;
    const NET_BIND_TCP: u64 = 1 << 0;
    const NET_CONNECT_TCP: u64 = 1 << 1;
    const NEEDED_ABI: libc::c_long = 4;

    const READ: u64 = READ_FILE | READ_DIR;
    const RUN: u64 = READ | EXECUTE;
    const DEVICE: u64 = READ_FILE | WRITE_FILE | READ_DIR;
    /// The session's folder: everything but running what is in it.
    const OWN: u64 = READ | WRITE_FILE | REMOVE_DIR | REMOVE_FILE | MAKE_DIR | MAKE_REG | MAKE_SYM | MAKE_FIFO | REFER | TRUNCATE;
    const _: () = assert!(OWN & (EXECUTE | MAKE_CHAR | MAKE_BLOCK | MAKE_SOCK) == 0);

    #[repr(C)]
    struct RulesetAttr {
        handled_access_fs: u64,
        handled_access_net: u64,
    }
    #[repr(C, packed)]
    struct PathBeneathAttr {
        allowed_access: u64,
        parent_fd: i32,
    }
    #[repr(C)]
    struct NetPortAttr {
        allowed_access: u64,
        port: u64,
    }

    /// The system's programs and libraries.
    const RUN_PATHS: &[&str] = &["/usr", "/bin", "/sbin", "/lib", "/lib32", "/lib64", "/libx32"];
    /// Read only: configuration, devices' descriptions, the font cache, and
    /// the `/proc` files the rendering stack and the runtime read.
    const READ_PATHS: &[&str] = &[
        "/etc",
        "/sys",
        "/var/cache/fontconfig",
        "/proc/cpuinfo",
        "/proc/meminfo",
        "/proc/stat",
        "/proc/filesystems",
        "/proc/sys/vm/overcommit_memory",
        "/proc/sys/kernel/osrelease",
        "/proc/driver/nvidia",
    ];
    /// Plain character devices.
    const DEVICE_PATHS: &[&str] = &["/dev/null", "/dev/zero", "/dev/full", "/dev/random", "/dev/urandom", "/dev/udmabuf", "/dev/dri"];

    /// Why the sandbox cannot be applied here, if it cannot.
    pub fn available() -> Result<(), String> {
        if audit_arch().is_none() {
            return Err(format!("the CAD session sandbox has no seccomp filter for {}", std::env::consts::ARCH));
        }
        let abi = landlock_abi();
        if abi < NEEDED_ABI {
            return Err(if abi <= 0 {
                "this kernel offers no Landlock (the CAD session sandbox needs Linux 6.7 or newer with Landlock on)".into()
            } else {
                format!("this kernel offers Landlock ABI {abi}; the CAD session sandbox needs ABI {NEEDED_ABI} (Linux 6.7)")
            });
        }
        Ok(())
    }

    fn landlock_abi() -> libc::c_long {
        // SAFETY: a version query: no pointer is read.
        unsafe { libc::syscall(libc::SYS_landlock_create_ruleset, std::ptr::null::<RulesetAttr>(), 0usize, CREATE_RULESET_VERSION) }
    }

    fn audit_arch() -> Option<u32> {
        if cfg!(target_arch = "x86_64") {
            Some(0xC000_003E)
        } else if cfg!(target_arch = "aarch64") {
            Some(0xC000_00B7)
        } else {
            None
        }
    }

    /// The ruleset and the filter, built in the parent; [`Prepared::apply_in_child`]
    /// only makes system calls.
    pub struct Prepared {
        ruleset: OwnedFd,
        filter: Vec<libc::sock_filter>,
        /// Instructions whose constant becomes the child's pid, and its negation.
        own_pid: Vec<usize>,
        own_group: Vec<usize>,
    }

    impl Prepared {
        pub fn new(executable: &Path, session_dir: &Path, plm_port: u16) -> io::Result<Prepared> {
            available().map_err(|reason| io::Error::new(io::ErrorKind::Unsupported, reason))?;
            let attr = RulesetAttr { handled_access_fs: FS_ALL, handled_access_net: NET_BIND_TCP | NET_CONNECT_TCP };
            // SAFETY: attr is a live, correctly sized ruleset attribute.
            let fd = unsafe {
                libc::syscall(libc::SYS_landlock_create_ruleset, &attr as *const RulesetAttr, std::mem::size_of::<RulesetAttr>(), 0u32)
            };
            if fd < 0 {
                return Err(io::Error::last_os_error());
            }
            // SAFETY: the kernel just returned this descriptor (close-on-exec).
            let ruleset = unsafe { OwnedFd::from_raw_fd(fd as i32) };
            let mut prepared = Prepared { ruleset, filter: Vec::new(), own_pid: Vec::new(), own_group: Vec::new() };
            for path in RUN_PATHS {
                prepared.allow_if_present(Path::new(path), RUN)?;
            }
            for path in READ_PATHS {
                prepared.allow_if_present(Path::new(path), READ)?;
            }
            for path in DEVICE_PATHS {
                prepared.allow_if_present(Path::new(path), DEVICE)?;
            }
            // `/dev` itself: names only, for the drivers that look for their nodes.
            prepared.allow_if_present(Path::new("/dev"), READ_DIR)?;
            if let Ok(entries) = std::fs::read_dir("/dev") {
                for entry in entries.flatten() {
                    if entry.file_name().as_bytes().starts_with(b"nvidia") {
                        prepared.allow_if_present(&entry.path(), DEVICE)?;
                    }
                }
            }
            prepared.allow(executable, READ_FILE | EXECUTE)?;
            prepared.allow(session_dir, OWN)?;
            prepared.allow_port(NET_CONNECT_TCP, plm_port)?;
            // Port 0: a listener on a port the kernel picks (the stream's).
            prepared.allow_port(NET_BIND_TCP, 0)?;
            prepared.build_filter();
            Ok(prepared)
        }

        fn allow_if_present(&mut self, path: &Path, access: u64) -> io::Result<()> {
            match self.allow(path, access) {
                Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(()),
                other => other,
            }
        }

        fn allow(&mut self, path: &Path, access: u64) -> io::Result<()> {
            let name = CString::new(path.as_os_str().as_bytes()).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
            // SAFETY: name is a NUL-terminated path; the result is checked.
            let fd = unsafe { libc::open(name.as_ptr(), libc::O_PATH | libc::O_CLOEXEC) };
            if fd < 0 {
                return Err(io::Error::last_os_error());
            }
            // SAFETY: just opened.
            let fd = unsafe { OwnedFd::from_raw_fd(fd) };
            let directory = std::fs::metadata(path).map(|m| m.is_dir()).unwrap_or(false);
            let access = if directory { access } else { access & FS_FILE };
            if access == 0 {
                return Ok(());
            }
            add_path_rule(self.ruleset.as_raw_fd(), fd.as_raw_fd(), access).map_err(|error| {
                io::Error::new(error.kind(), format!("sandbox rule for {}: {error}", path.display()))
            })
        }

        fn allow_port(&mut self, access: u64, port: u16) -> io::Result<()> {
            let attr = NetPortAttr { allowed_access: access, port: u64::from(port) };
            // SAFETY: attr is a live net-port rule.
            let result = unsafe {
                libc::syscall(libc::SYS_landlock_add_rule, self.ruleset.as_raw_fd(), RULE_NET_PORT, &attr as *const NetPortAttr, 0u32)
            };
            if result < 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(())
        }

        /// The seccomp program: the native architecture only; a deny list of
        /// calls that reach outside the process; the socket families and types;
        /// calls naming a process only for the session's own.
        fn build_filter(&mut self) {
            use libc::{BPF_ABS, BPF_ALU, BPF_AND, BPF_JEQ, BPF_JGE, BPF_JMP, BPF_JSET, BPF_K, BPF_LD, BPF_RET, BPF_W};
            const ALLOW: u32 = libc::SECCOMP_RET_ALLOW;
            const KILL: u32 = libc::SECCOMP_RET_KILL_PROCESS;
            let errno = |e: i32| libc::SECCOMP_RET_ERRNO | (e as u32 & libc::SECCOMP_RET_DATA);
            let stmt = |code: u32, k: u32| libc::sock_filter { code: code as u16, jt: 0, jf: 0, k };
            let jump = |code: u32, k: u32, jt: u8, jf: u8| libc::sock_filter { code: code as u16, jt, jf, k };
            // struct seccomp_data: nr @0, arch @4, args[i] @16 + 8i (low word first: little-endian).
            let arg_low = |i: u32| 16 + 8 * i;
            let f = &mut self.filter;
            f.push(stmt(BPF_LD | BPF_W | BPF_ABS, 4));
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, audit_arch().unwrap_or(0), 1, 0));
            f.push(stmt(BPF_RET | BPF_K, KILL));
            f.push(stmt(BPF_LD | BPF_W | BPF_ABS, 0));
            if cfg!(target_arch = "x86_64") {
                // x32 calls carry this bit; none is allowed.
                f.push(jump(BPF_JMP | BPF_JGE | BPF_K, 0x4000_0000, 0, 1));
                f.push(stmt(BPF_RET | BPF_K, errno(libc::EPERM)));
            }
            let denied: &[(libc::c_long, i32)] = &[
                (libc::SYS_ptrace, libc::EPERM),
                (libc::SYS_process_vm_readv, libc::EPERM),
                (libc::SYS_process_vm_writev, libc::EPERM),
                (libc::SYS_process_madvise, libc::EPERM),
                (libc::SYS_kcmp, libc::EPERM),
                (libc::SYS_pidfd_open, libc::EPERM),
                (libc::SYS_pidfd_getfd, libc::EPERM),
                (libc::SYS_pidfd_send_signal, libc::EPERM),
                (libc::SYS_tkill, libc::EPERM),
                (libc::SYS_setpriority, libc::EPERM),
                (libc::SYS_ioprio_set, libc::EPERM),
                (libc::SYS_io_uring_setup, libc::ENOSYS),
                (libc::SYS_io_uring_enter, libc::ENOSYS),
                (libc::SYS_io_uring_register, libc::ENOSYS),
                (libc::SYS_keyctl, libc::EPERM),
                (libc::SYS_add_key, libc::EPERM),
                (libc::SYS_request_key, libc::EPERM),
                (libc::SYS_bpf, libc::EPERM),
                (libc::SYS_perf_event_open, libc::EPERM),
                (libc::SYS_userfaultfd, libc::EPERM),
                (libc::SYS_unshare, libc::EPERM),
                (libc::SYS_setns, libc::EPERM),
                (libc::SYS_mount, libc::EPERM),
                (libc::SYS_umount2, libc::EPERM),
                (libc::SYS_pivot_root, libc::EPERM),
                (libc::SYS_open_by_handle_at, libc::EPERM),
                (libc::SYS_name_to_handle_at, libc::EPERM),
                (libc::SYS_fanotify_init, libc::EPERM),
                // System V IPC and POSIX message queues: shared by key or
                // name with every process of the account.
                (libc::SYS_shmget, libc::EPERM),
                (libc::SYS_shmat, libc::EPERM),
                (libc::SYS_shmctl, libc::EPERM),
                (libc::SYS_msgget, libc::EPERM),
                (libc::SYS_msgsnd, libc::EPERM),
                (libc::SYS_msgrcv, libc::EPERM),
                (libc::SYS_msgctl, libc::EPERM),
                (libc::SYS_semget, libc::EPERM),
                (libc::SYS_semop, libc::EPERM),
                (libc::SYS_semtimedop, libc::EPERM),
                (libc::SYS_semctl, libc::EPERM),
                (libc::SYS_mq_open, libc::EPERM),
                (libc::SYS_mq_unlink, libc::EPERM),
                // clone3 passes its flags in memory the filter cannot read:
                // the C library falls back to clone, whose flags it can.
                (libc::SYS_clone3, libc::ENOSYS),
            ];
            for &(nr, e) in denied {
                f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, nr as u32, 0, 1));
                f.push(stmt(BPF_RET | BPF_K, errno(e)));
            }
            // clone(flags, …) with no new namespace.
            const CLONE_NEW: u32 = (libc::CLONE_NEWNS
                | libc::CLONE_NEWCGROUP
                | libc::CLONE_NEWUTS
                | libc::CLONE_NEWIPC
                | libc::CLONE_NEWUSER
                | libc::CLONE_NEWPID
                | libc::CLONE_NEWNET) as u32;
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, libc::SYS_clone as u32, 0, 4));
            f.push(stmt(BPF_LD | BPF_W | BPF_ABS, arg_low(0)));
            f.push(jump(BPF_JMP | BPF_JSET | BPF_K, CLONE_NEW, 0, 1));
            f.push(stmt(BPF_RET | BPF_K, errno(libc::EPERM)));
            f.push(stmt(BPF_RET | BPF_K, ALLOW));
            // socket(domain, type, protocol): TCP over IPv4 or IPv6 only, and
            // plain TCP (protocol 0 or 6: not MPTCP, SCTP or another
            // protocol the port rule may not see).
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, libc::SYS_socket as u32, 0, 11));
            f.push(stmt(BPF_LD | BPF_W | BPF_ABS, arg_low(0)));
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, libc::AF_INET as u32, 1, 0));
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, libc::AF_INET6 as u32, 0, 7));
            f.push(stmt(BPF_LD | BPF_W | BPF_ABS, arg_low(1)));
            // The type without SOCK_NONBLOCK and SOCK_CLOEXEC.
            f.push(stmt(BPF_ALU | BPF_AND | BPF_K, 0xf));
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, libc::SOCK_STREAM as u32, 0, 4));
            f.push(stmt(BPF_LD | BPF_W | BPF_ABS, arg_low(2)));
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, 0, 1, 0));
            f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, libc::IPPROTO_TCP as u32, 0, 1));
            f.push(stmt(BPF_RET | BPF_K, ALLOW));
            f.push(stmt(BPF_RET | BPF_K, errno(libc::EACCES)));
            // Calls whose first argument names a process (or group): 0, the
            // session's pid or its group only. The pid is filled in the child.
            let own: &[libc::c_long] = &[
                libc::SYS_kill,
                libc::SYS_tgkill,
                libc::SYS_rt_sigqueueinfo,
                libc::SYS_rt_tgsigqueueinfo,
                libc::SYS_sched_setaffinity,
                libc::SYS_sched_setscheduler,
                libc::SYS_sched_setparam,
                libc::SYS_sched_setattr,
                libc::SYS_prlimit64,
            ];
            for &nr in own {
                f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, nr as u32, 0, 6));
                f.push(stmt(BPF_LD | BPF_W | BPF_ABS, arg_low(0)));
                f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, 0, 3, 0));
                self.own_pid.push(f.len());
                f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, 0, 2, 0));
                self.own_group.push(f.len());
                f.push(jump(BPF_JMP | BPF_JEQ | BPF_K, 0, 1, 0));
                f.push(stmt(BPF_RET | BPF_K, errno(libc::EPERM)));
                f.push(stmt(BPF_RET | BPF_K, ALLOW));
            }
            f.push(stmt(BPF_RET | BPF_K, ALLOW));
        }

        /// Confine the calling process: run between fork and exec. System
        /// calls only, no allocation.
        ///
        /// # Safety
        /// Only in a `pre_exec` hook (a freshly forked child).
        pub unsafe fn apply_in_child(&mut self) -> io::Result<()> {
            let fail = || Err(io::Error::last_os_error());
            if libc::setsid() < 0 {
                return fail();
            }
            let no_core = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
            if libc::setrlimit(libc::RLIMIT_CORE, &no_core) < 0 {
                return fail();
            }
            // Its own /proc/<pid>, which only it can name before exec.
            let proc_self = libc::open(c"/proc/self".as_ptr(), libc::O_PATH | libc::O_DIRECTORY | libc::O_CLOEXEC);
            if proc_self < 0 {
                return fail();
            }
            let added = add_path_rule(self.ruleset.as_raw_fd(), proc_self, READ);
            libc::close(proc_self);
            added?;
            if libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) < 0 {
                return fail();
            }
            if libc::syscall(libc::SYS_landlock_restrict_self, self.ruleset.as_raw_fd(), 0u32) < 0 {
                return fail();
            }
            // Landlock does not reach a descriptor already open: none above
            // stdin, stdout and stderr survives the exec (whatever the PLM's
            // own launcher left open). Marked, not closed, so the runtime's
            // exec-error pipe still works until the exec.
            const CLOSE_RANGE_CLOEXEC: libc::c_uint = 1 << 2;
            if libc::syscall(libc::SYS_close_range, 3u32, u32::MAX, CLOSE_RANGE_CLOEXEC) < 0 {
                return fail();
            }
            let pid = libc::getpid() as u32;
            for &at in &self.own_pid {
                self.filter[at].k = pid;
            }
            for &at in &self.own_group {
                self.filter[at].k = pid.wrapping_neg();
            }
            let program = libc::sock_fprog { len: self.filter.len() as u16, filter: self.filter.as_mut_ptr() };
            if libc::prctl(libc::PR_SET_SECCOMP, libc::SECCOMP_MODE_FILTER, &program as *const libc::sock_fprog) < 0 {
                return fail();
            }
            Ok(())
        }
    }

    fn add_path_rule(ruleset: i32, parent: i32, access: u64) -> io::Result<()> {
        let attr = PathBeneathAttr { allowed_access: access, parent_fd: parent };
        // SAFETY: attr is a live path-beneath rule; both descriptors are open.
        let result = unsafe { libc::syscall(libc::SYS_landlock_add_rule, ruleset, RULE_PATH_BENEATH, &attr as *const PathBeneathAttr, 0u32) };
        if result < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }
}

