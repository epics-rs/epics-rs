//! What this build is and how the host's network looks to it.

use crate::cli;

/// The report `pvinfo -D` (`tools/info.cpp:62-64`) and the iocsh `pvxsi`
/// (`ioc/iochooks.cpp:210-214`) print: pvxs `target_information`
/// (`src/describe.cpp:27-133`).
///
/// pvxs's layout, one `indent{}` level being four spaces (`util.cpp:128-139`):
/// Host, Target, Toolchain, Versions, Runtime, then the client and server
/// configs read fresh from the environment. Toolchain carries the compiler
/// and the C library (`describe.cpp:36-75`); `__cplusplus` and the libstdc++
/// macros have no Rust counterpart. Versions is this port's stack.
///
/// An invalid server interface or ignore entry ends the report after the
/// server block's header, as pvxs's `Config::fromEnv` throw does, with that
/// partial report and the throw's `what()`.
pub fn target_information_string() -> Result<String, (String, String)> {
    use epics_base_rs::runtime::build_info;
    use std::fmt::Write;
    const I1: &str = "    ";
    const I2: &str = "        ";
    let mut s = String::new();

    // One binary has no host/target split, so Host is the target too.
    let _ = writeln!(s, "Host: {}", build_info::TARGET_ARCH);
    let _ = writeln!(
        s,
        "Target: {} {} {}",
        build_info::TARGET_ARCH,
        build_info::OS_CLASS,
        build_info::COMPILER_CLASS
    );

    let _ = writeln!(s, "Toolchain");
    let _ = writeln!(s, "{I1}{}", env!("EPICS_PVA_RUSTC_VERSION"));
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        // SAFETY: glibc returns a static NUL-terminated string.
        let glibc = unsafe { std::ffi::CStr::from_ptr(libc::gnu_get_libc_version()) };
        let _ = writeln!(s, "{I1}GLIBC {}", glibc.to_string_lossy());
    }

    let _ = writeln!(s, "Versions");
    for line in cli::version_information().lines() {
        let _ = writeln!(s, "{I1}{line}");
    }

    let _ = writeln!(s, "Runtime");
    // `SockAttach attach;` (`describe.cpp:89`).
    crate::sock_attach::can_ipv6();
    #[cfg(unix)]
    {
        let _ = writeln!(s, "{I1}{}", uname_line());
    }
    let _ = writeln!(
        s,
        "{I1}epicsThreadGetCPUs() -> {}",
        epics_base_rs::runtime::background::callback_executor::cpu_count()
    );
    let _ = writeln!(
        s,
        "{I1}osiLocalAddr() -> {}",
        epics_base_rs::net::iface_v4::osi_local_addr()
    );
    let _ = writeln!(s, "{I1}osiSockDiscoverBroadcastAddresses() ->");
    for addr in epics_base_rs::net::iface_v4::broadcast_addrs() {
        let _ = writeln!(s, "{I2}{addr}");
    }

    let _ = writeln!(s, "Effective Client config from environment");
    let _ = write!(s, "{}", cli::env_client_config_lines(I1));
    let _ = writeln!(s, "Effective Server config from environment");
    match cli::env_server_config_lines(I1) {
        Ok(server) => {
            let _ = write!(s, "{server}");
            Ok(s)
        }
        Err(what) => Err((s, what)),
    }
}

/// pvxs's `uname()` line (`describe.cpp:92-98`).
#[cfg(unix)]
fn uname_line() -> String {
    // SAFETY: `utsname` is plain C data and `uname` only writes it.
    let mut info: libc::utsname = unsafe { std::mem::zeroed() };
    if unsafe { libc::uname(&mut info) } != 0 {
        return format!(
            "uname() error {}",
            std::io::Error::last_os_error().raw_os_error().unwrap_or(0)
        );
    }
    let field = |f: &[libc::c_char]| {
        // SAFETY: `uname` NUL-terminates every field.
        unsafe { std::ffi::CStr::from_ptr(f.as_ptr()) }
            .to_string_lossy()
            .into_owned()
    };
    format!(
        "uname() -> {} {} {} {} {}",
        field(&info.sysname),
        field(&info.nodename),
        field(&info.release),
        field(&info.version),
        field(&info.machine)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The report is the Rust analogue of pvxs `target_information`
    /// (`src/describe.cpp:27-133`): it must carry every section that has a
    /// Rust equivalent — Host, the version stack, Runtime readback, and
    /// BOTH the effective client and the effective server config blocks.
    /// The server (`EPICS_PVAS_*`) block is the piece the narrow pre-fix
    /// network print dropped, and it is what an operator uses to debug why
    /// a server does or does not advertise.
    #[test]
    fn target_information_includes_all_sections() {
        let s = target_information_string().unwrap();
        for needle in [
            "Host: ",
            "Versions",
            // version stack (pvxs/EPICS Base/protocol analogue)
            "epics-pva-rs ",
            "PVA protocol version ",
            "Target: ",
            "Runtime",
            "    epicsThreadGetCPUs() -> ",
            "    osiLocalAddr() -> ",
            "    osiSockDiscoverBroadcastAddresses() ->\n",
            // both config sections present, in pvxs's words
            "\nEffective Client config from environment\n    EPICS_PVA_ADDR_LIST=",
            "\nEffective Server config from environment\n    EPICS_PVAS_",
            // a representative key from each config block
            "EPICS_PVA_BROADCAST_PORT=",
            "EPICS_PVAS_SERVER_PORT=",
        ] {
            assert!(s.contains(needle), "missing {needle:?} in:\n{s}");
        }
    }

    /// pvxs's section order and its `Toolchain` block (`describe.cpp:29-83`):
    /// the compiler, then the C library, then `Versions` with Base as
    /// `EPICS_VERSION_STRING` prints it.
    #[test]
    fn target_information_has_pvxs_toolchain_and_versions() {
        let s = target_information_string().unwrap();
        let heads: Vec<&str> = s
            .lines()
            .filter(|l| !l.starts_with(' '))
            .take(5)
            .map(|l| l.split(':').next().unwrap())
            .collect();
        assert_eq!(
            heads,
            ["Host", "Target", "Toolchain", "Versions", "Runtime"],
            "{s}"
        );
        assert!(s.contains("\nToolchain\n    rustc 1."), "{s}");
        if cfg!(all(target_os = "linux", target_env = "gnu")) {
            assert!(s.contains("\n    GLIBC 2."), "{s}");
        }
        assert!(
            s.contains(&format!(
                "\n    EPICS {}\n",
                epics_base_rs::EPICS_BASE_VERSION
            )),
            "{s}"
        );
    }

    /// `-D` shows the effective *server* config from `EPICS_PVAS_*`, while
    /// the client-only `-v` block does not — the parity contract the
    /// pre-fix print broke by omitting the server section.
    #[test]
    fn target_information_reflects_pvas_env_but_v_stays_client_only() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_SERVER_PORT", "5099"),
            ("EPICS_PVAS_INTF_ADDR_LIST", "10.1.2.3"),
        ]) {
            return;
        }

        let d = target_information_string().unwrap();
        assert!(
            d.contains("EPICS_PVAS_SERVER_PORT=5099"),
            "-D must reflect EPICS_PVAS_SERVER_PORT: {d}"
        );
        assert!(
            d.contains("EPICS_PVAS_INTF_ADDR_LIST=10.1.2.3"),
            "-D must reflect EPICS_PVAS_INTF_ADDR_LIST: {d}"
        );

        // The shared `-v` client block must stay client-only — no server
        // keys leak into it.
        let v = cli::env_client_config_lines("");
        assert!(
            !v.contains("EPICS_PVAS_"),
            "the `-v` client block must not carry server keys: {v}"
        );
    }
}
