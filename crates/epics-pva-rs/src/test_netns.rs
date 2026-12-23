//! Tests on interfaces of their own: `ip` in a private network namespace.

use std::ffi::CString;
use std::io::{self, Write};
use std::net::SocketAddrV6;
use std::os::unix::process::CommandExt;
use std::process::{Command, Stdio};

/// Run the calling test again in a network namespace that holds a loopback
/// interface and nothing else: true in that child, whose body goes on, false
/// in the parent, whose part is done. Where the host allows no such namespace
/// the parent says so and the test is skipped.
///
/// Call it first, on the test's own thread, as `own_process` needs.
#[must_use = "the test returns when this is false: its body ran in the child"]
pub(crate) fn enter() -> bool {
    if own_process::is_child() {
        ip("link set lo up\n");
        return true;
    }
    let mut probe = Command::new("ip");
    isolate(probe.args(["link", "set", "lo", "up"]));
    match probe.output() {
        Ok(out) if out.status.success() => {}
        refused => {
            epics_base_rs::stderr_println!(
                "skipped: no network namespace of its own here: {refused:?}"
            );
            return false;
        }
    }
    let mut child = own_process::Child::of_this_test();
    isolate(child.command());
    let out = child.output();
    assert!(
        out.status.success(),
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    false
}

/// `unshare -rn`, in the child alone: its user is root in the namespaces it
/// makes, and nobody outside them.
fn isolate(cmd: &mut Command) {
    // SAFETY: both only read the caller's ids.
    let (uid, gid) = unsafe { (libc::getuid(), libc::getgid()) };
    let maps = [
        ("/proc/self/setgroups", "deny".to_owned()),
        ("/proc/self/uid_map", format!("0 {uid} 1")),
        ("/proc/self/gid_map", format!("0 {gid} 1")),
    ];
    // SAFETY: between fork and exec this makes system calls only; the texts
    // were made before the fork.
    unsafe {
        cmd.pre_exec(move || {
            if libc::unshare(libc::CLONE_NEWUSER | libc::CLONE_NEWNET) != 0 {
                return Err(io::Error::last_os_error());
            }
            for (file, text) in &maps {
                std::fs::write(file, text)?;
            }
            Ok(())
        });
    }
}

/// Run `commands`, one a line, by `ip -batch`.
pub(crate) fn ip(commands: &str) {
    let mut ip = Command::new("ip")
        .args(["-batch", "-"])
        .stdin(Stdio::piped())
        .spawn()
        .expect("run ip");
    ip.stdin
        .take()
        .expect("its stdin")
        .write_all(commands.as_bytes())
        .expect("write to ip");
    assert!(ip.wait().expect("ip").success(), "ip refused {commands}");
}

/// Two of [`link`] that only their interfaces tell apart.
pub(crate) fn twin_links() {
    (0..2).for_each(link);
}

/// A link of which the server's end `s{n}` is [`SERVER`] and the client's
/// `c{n}` is [`CLIENT`].
pub(crate) fn link(n: usize) {
    ip(&format!(
        "link add s{n} type veth peer name c{n}\n\
         link set s{n} addrgenmode none up\n\
         link set c{n} addrgenmode none up\n\
         addr add {SERVER}/64 dev s{n} nodad\n\
         addr add {CLIENT}/64 dev c{n} nodad\n"
    ));
}

pub(crate) const SERVER: &str = "fe80::2";
pub(crate) const CLIENT: &str = "fe80::1";

/// The link-local or group address `ip` on the interface `name`.
pub(crate) fn on(ip: &str, name: &str, port: u16) -> SocketAddrV6 {
    let index = {
        let name = CString::new(name).expect("an interface name");
        // SAFETY: `name` is NUL-terminated and outlives the call.
        unsafe { libc::if_nametoindex(name.as_ptr()) }
    };
    assert_ne!(index, 0, "no interface {name}");
    SocketAddrV6::new(ip.parse().expect("an IPv6 address"), port, 0, index)
}
