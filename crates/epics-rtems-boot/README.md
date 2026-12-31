# epics-rtems-boot

Boot code and link flags for RTEMS images of epics-rs IOCs: the C entry task
that starts the console, the clock and the network and then calls `main`, and
what the linker needs for it. On every other target the crate is empty.

## Build an image

Needs `nightly-2026-10-19` with `rust-src` (std of later nightlies does not
compile for this target), `jq`, and a BSP prefix. No RTEMS release has the
libbsd and kernel fixes an image relies on, so the prefix is built from source
once, about 1 h 20 min on 12 cores; it needs `git`, `python3` and the host
packages of the RTEMS Source Builder.

```bash
./scripts/rtems-bsp.sh               # RTEMS 7 into ~/rtems-bsp/7
./scripts/rtems-bsp.sh --series 6    # RTEMS 6 into ~/rtems-bsp/6
```

```bash
source ~/rtems-bsp/7/epics-rs-env.sh
./scripts/embedded-image.sh rtems ca     # Channel Access IOC
./scripts/embedded-image.sh rtems pva    # PVA/QSRV IOC
```

The script ends with the path and size of the image.
`RTEMS_TOOLCHAIN=nightly-2026-10-19 ./scripts/rtems-check.sh` type-checks the
RTEMS code on a machine without a BSP. An image linked without `RTEMS_BSP_PREFIX` fails with the
undefined symbol
`epics_rtems_boot__RTEMS_BSP_PREFIX_was_not_set_at_build_time`.

An IOC of your own calls `epics_rtems_boot::link_anchor()` in its `main` and
`epics_rtems_boot::contract::emit_link_args()` in its `build.rs`.

## Set before the build

| Variable | |
|---|---|
| `RTEMS_BSP_PREFIX` | the BSP prefix; `epics-rs-env.sh` sets it |
| `RTEMS_BSP` | the BSP, default `xilinx_zynq_a9_qemu` |
| `EPICS_RTEMS_CMDLINE` | the boot command line compiled into the image, below 1024 bytes, without `"` and `\` |
| `EPICS_RTEMS_KQUEUE` | `1`: sockets wait with kqueue on RTEMS 6, where the default is select; the `epics-rs-env.sh` of series 6 sets it |
| `RTEMS_USE_STOCK_SPEC` | `1`: build with rustc's own target spec; remove `target/armv7-rtems-eabihf` once when you change it |

The network address comes from DHCP. For a fixed one (the gateway may be left
out):

```bash
export CFLAGS_armv7_rtems_eabihf_tls="-DEPICS_RTEMS_STATIC_IP=\"10.0.0.5\" \
  -DEPICS_RTEMS_STATIC_NETMASK=\"255.255.255.0\" \
  -DEPICS_RTEMS_STATIC_GATEWAY=\"10.0.0.1\""
```

With `RTEMS_USE_STOCK_SPEC=1` the name is `CFLAGS_armv7_rtems_eabihf`. Under a
wrong name the image boots with DHCP and says nothing.

## Boot command line

An image has no startup script and no iocsh. Its command line does their work:
`NAME=VALUE` sets an environment variable, every other word is a `.db` file to
load, and a value with spaces stands in `'…'`. Without a `.db` file the two IOCs
load their built-in demo database.

```bash
EPICS_RTEMS_CMDLINE="EPICS_CA_ADDR_LIST=10.0.2.2" ./scripts/embedded-image.sh rtems ca
```

DHCP option 129 replaces the whole compiled-in line. The server must send it
unasked, with dnsmasq:

```
dhcp-option-force=129,"EPICS_CA_ADDR_LIST=10.0.2.2"
```

QEMU's `-append` has no effect.

## Compiler wrapper

`.cargo/config.toml` sets `scripts/rtems-rustc-wrapper.sh` as the compiler
wrapper of this repository. `RUSTC_WRAPPER` in the environment (sccache)
replaces it, so unset it for RTEMS builds. On Windows set `RUSTC_WRAPPER` to the
empty string for every build of the repository; the script cannot run there.
