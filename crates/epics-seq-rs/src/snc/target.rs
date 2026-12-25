//! What `$(CPP) $(CPPFLAGS)` of the EPICS build defines for a target
//! before a program's first line: the names in `CPPFLAGS`
//! (`configure/os/CONFIG*`) and the C compiler's own for the operating
//! system, the processor and its data layout. None says which compiler it
//! is (`__GNUC__`, `_MSC_VER`): the escaped C such a name chooses is not
//! compiled here.

/// `(name, value)`, with `cfg(key)` the target's `CARGO_CFG_TARGET_<key>`.
pub(super) fn defines(cfg: impl Fn(&str) -> Option<String>) -> Vec<(String, String)> {
    let [os, arch, env, endian, width] =
        ["OS", "ARCH", "ENV", "ENDIAN", "POINTER_WIDTH"].map(|key| cfg(key).unwrap_or_default());
    let (os, arch) = (os.as_str(), arch.as_str());
    let msvc = env == "msvc";

    let mut names = vec![
        // POSIX_, OP_SYS_ and ARCH_DEP_CPPFLAGS
        match os {
            "linux" => "_GNU_SOURCE _DEFAULT_SOURCE UNIX linux",
            "rtems" => "_GNU_SOURCE _DEFAULT_SOURCE UNIX",
            "macos" => "UNIX darwin",
            "windows" if msvc => "_CRT_SECURE_NO_DEPRECATE _CRT_NONSTDC_NO_DEPRECATE",
            "windows" => "_MINGW __USE_MINGW_ANSI_STDIO",
            _ => "",
        },
        match (os, arch) {
            ("linux", "x86_64") => "_X86_64_",
            ("linux", "x86") => "_X86_",
            ("linux", "powerpc") => "_ppc_",
            ("linux", "powerpc64") => "_ppc_64_",
            _ => "",
        },
        // the compiler's
        match os {
            "linux" => "__linux __linux__ unix __unix __unix__",
            "rtems" => "__rtems__",
            "macos" => "__APPLE__ __MACH__",
            "windows" if msvc => "_WIN32",
            "windows" => "WIN32 _WIN32 __WIN32 __WIN32__ WINNT __WINNT __WINNT__ __MINGW32__",
            _ => "",
        },
        match arch {
            "x86_64" if msvc => "_M_X64=100 _M_AMD64=100",
            "x86" if msvc => "_M_IX86=600",
            "aarch64" if msvc => "_M_ARM64",
            "x86_64" => "__x86_64 __x86_64__ __amd64 __amd64__",
            "x86" => "i386 __i386 __i386__",
            "aarch64" if os == "macos" => "__aarch64__ __arm64 __arm64__",
            "aarch64" => "__aarch64__",
            "arm" => "__arm__",
            "powerpc" => "PPC __PPC __PPC__ powerpc __powerpc __powerpc__",
            "powerpc64" => "__PPC__ __PPC64__ __powerpc__ __powerpc64__",
            "riscv64" => "__riscv __riscv_xlen=64",
            _ => "",
        },
    ];
    if os == "linux" && env == "gnu" {
        names.push("__gnu_linux__");
    }
    if width == "64" {
        names.push(match os {
            "windows" if msvc => "_WIN64",
            "windows" => "WIN64 _WIN64 __WIN64 __WIN64__ __MINGW64__",
            _ => "_LP64 __LP64__",
        });
    }
    if !msvc {
        names.push(match endian.as_str() {
            "little" => "__BYTE_ORDER__=__ORDER_LITTLE_ENDIAN__",
            "big" => "__BYTE_ORDER__=__ORDER_BIG_ENDIAN__",
            _ => "",
        });
        names.push(
            "__ORDER_LITTLE_ENDIAN__=1234 __ORDER_BIG_ENDIAN__=4321 __ORDER_PDP_ENDIAN__=3412",
        );
    }
    names
        .iter()
        .flat_map(|group| group.split_whitespace())
        .map(|name| name.split_once('=').unwrap_or((name, "1")))
        .map(|(name, value)| (name.to_string(), value.to_string()))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The defines of the target rustc describes with these cfg values.
    fn of(os: &str, arch: &str, env: &str, endian: &str, width: &str) -> Vec<String> {
        defines(|key| {
            let value = match key {
                "OS" => os,
                "ARCH" => arch,
                "ENV" => env,
                "ENDIAN" => endian,
                "POINTER_WIDTH" => width,
                _ => return None,
            };
            Some(value.to_string())
        })
        .into_iter()
        .map(|(name, value)| match value.as_str() {
            "1" => name,
            _ => format!("{name}={value}"),
        })
        .collect()
    }

    const ORDERS: &str =
        "__ORDER_LITTLE_ENDIAN__=1234 __ORDER_BIG_ENDIAN__=4321 __ORDER_PDP_ENDIAN__=3412";

    fn words(groups: &[&str]) -> Vec<String> {
        groups
            .iter()
            .flat_map(|g| g.split_whitespace())
            .map(String::from)
            .collect()
    }

    /// Each list is `gcc -dM -E` or `clang -target … -dM -E` cut to the
    /// names of the target, behind the `CPPFLAGS` base gives that target.
    #[test]
    fn each_target_has_the_names_its_c_compiler_and_epics_give_it() {
        assert_eq!(
            of("linux", "x86_64", "gnu", "little", "64"),
            words(&[
                "_GNU_SOURCE _DEFAULT_SOURCE UNIX linux _X86_64_",
                "__linux __linux__ unix __unix __unix__",
                "__x86_64 __x86_64__ __amd64 __amd64__ __gnu_linux__ _LP64 __LP64__",
                "__BYTE_ORDER__=__ORDER_LITTLE_ENDIAN__",
                ORDERS,
            ])
        );
        assert_eq!(
            of("linux", "arm", "gnu", "little", "32"),
            words(&[
                "_GNU_SOURCE _DEFAULT_SOURCE UNIX linux",
                "__linux __linux__ unix __unix __unix__ __arm__ __gnu_linux__",
                "__BYTE_ORDER__=__ORDER_LITTLE_ENDIAN__",
                ORDERS,
            ])
        );
        assert_eq!(
            of("rtems", "arm", "newlib", "little", "32"),
            words(&[
                "_GNU_SOURCE _DEFAULT_SOURCE UNIX __rtems__ __arm__",
                "__BYTE_ORDER__=__ORDER_LITTLE_ENDIAN__",
                ORDERS,
            ])
        );
        assert_eq!(
            of("rtems", "powerpc", "newlib", "big", "32"),
            words(&[
                "_GNU_SOURCE _DEFAULT_SOURCE UNIX __rtems__",
                "PPC __PPC __PPC__ powerpc __powerpc __powerpc__",
                "__BYTE_ORDER__=__ORDER_BIG_ENDIAN__",
                ORDERS,
            ])
        );
        assert_eq!(
            of("macos", "aarch64", "", "little", "64"),
            words(&[
                "UNIX darwin __APPLE__ __MACH__ __aarch64__ __arm64 __arm64__",
                "_LP64 __LP64__ __BYTE_ORDER__=__ORDER_LITTLE_ENDIAN__",
                ORDERS,
            ])
        );
        assert_eq!(
            of("windows", "x86_64", "msvc", "little", "64"),
            words(&[
                "_CRT_SECURE_NO_DEPRECATE _CRT_NONSTDC_NO_DEPRECATE",
                "_WIN32 _M_X64=100 _M_AMD64=100 _WIN64",
            ])
        );
        assert_eq!(
            of("windows", "x86_64", "gnu", "little", "64"),
            words(&[
                "_MINGW __USE_MINGW_ANSI_STDIO",
                "WIN32 _WIN32 __WIN32 __WIN32__ WINNT __WINNT __WINNT__ __MINGW32__",
                "__x86_64 __x86_64__ __amd64 __amd64__",
                "WIN64 _WIN64 __WIN64 __WIN64__ __MINGW64__",
                "__BYTE_ORDER__=__ORDER_LITTLE_ENDIAN__",
                ORDERS,
            ])
        );
    }
}
