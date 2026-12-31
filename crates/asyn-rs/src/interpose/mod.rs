#![allow(dead_code)]
//! Interpose (middleware) framework for layered I/O processing.
//!
//! Currently implements octet-level interpose only. The pattern is designed
//! so that other interface types (e.g., `int32`) can follow the same structure.
//!
//! # Architecture
//!
//! An [`OctetInterposeStack`] holds a chain of [`OctetInterpose`] layers.
//! When I/O is dispatched, an `InterposeChain` cursor walks the stack
//! from outermost to innermost, finally reaching the base driver (which
//! implements [`OctetNext`]).

pub mod com;
pub mod delay;
pub mod echo;
pub mod eos;
pub mod flush;

use bitflags::bitflags;

use crate::error::{AsynError, AsynResult};
use crate::interfaces::InterfaceMask;
use crate::user::AsynUser;

bitflags! {
    /// End-of-message reason flags (mirrors C asyn's asynEomReason).
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct EomReason: u32 {
        /// Transfer completed because byte count was reached.
        const CNT = 0x01;
        /// Transfer completed because EOS character was detected.
        const EOS = 0x02;
        /// Transfer completed because END indicator (e.g. EOI) was asserted.
        const END = 0x04;
        /// Not C's: what this read gave stays in the port, as a value does.
        const LEFT_IN_PORT = 0x08;
        /// Not C's: this read gave no byte, but took something out of the port:
        /// a line end, an empty message or an empty datagram.
        const TOOK_EMPTY = 0x10;
    }
}

impl EomReason {
    /// C's `eomReason`: the flags that asyn.h has.
    pub fn c_reason(self) -> u32 {
        (self & (Self::CNT | Self::EOS | Self::END)).bits()
    }
}

/// Result of an octet read operation: C `asynOctet::read`'s
/// `*nbytesTransferred` and `*eomReason`, and the status returned beside them.
/// A failing read still reports what it transferred (asynInterposeEos.c:242-257),
/// so the count is not on the error side of a `Result` where `?` would drop it.
#[must_use = "a failed octet read still reports the bytes it transferred"]
#[derive(Debug)]
pub struct OctetReadResult {
    /// Number of bytes actually transferred into the buffer.
    pub nbytes_transferred: usize,
    /// Bytes an earlier read already returned that this read takes back: the
    /// lead byte of a two-byte EOS split across reads. C's
    /// `*nbytesTransferred` is `nbytes_transferred - taken_back`, which goes
    /// negative there (asynInterposeEos.c:201-204). Only the EOS layer sets it.
    pub taken_back: usize,
    /// Reason(s) the read terminated.
    pub eom_reason: EomReason,
    /// The read's `asynStatus`.
    pub status: AsynResult<()>,
}

impl OctetReadResult {
    /// A read that succeeded with `nbytes_transferred` bytes.
    pub fn ok(nbytes_transferred: usize, eom_reason: EomReason) -> Self {
        Self {
            nbytes_transferred,
            taken_back: 0,
            eom_reason,
            status: Ok(()),
        }
    }

    /// Panic on a failed read; test-only, where the read must have succeeded.
    #[cfg(test)]
    pub(crate) fn expect_ok(self) -> Self {
        if let Err(e) = &self.status {
            panic!("octet read failed: {e:?}");
        }
        self
    }

    /// The count and eom of a read that must have succeeded; test-only.
    #[cfg(test)]
    pub(crate) fn unwrap(self) -> (usize, EomReason) {
        let r = self.expect_ok();
        (r.nbytes_transferred, r.eom_reason)
    }

    /// The failure of a read that must have failed; test-only.
    #[cfg(test)]
    pub(crate) fn unwrap_err(self) -> AsynError {
        match self.status {
            Err(e) => e,
            Ok(()) => panic!(
                "octet read succeeded with {} bytes",
                self.nbytes_transferred
            ),
        }
    }

    /// The count, or the failure of a read whose failed bytes the test does
    /// not inspect; test-only.
    #[cfg(test)]
    pub(crate) fn into_count(self) -> AsynResult<usize> {
        self.status.map(|()| self.nbytes_transferred)
    }

    /// A read that failed having transferred nothing.
    pub fn failed(e: AsynError) -> Self {
        Self {
            nbytes_transferred: 0,
            taken_back: 0,
            eom_reason: EomReason::empty(),
            status: Err(e),
        }
    }
}

/// A single transfer: it moved `n` bytes, or failed having moved none.
impl From<AsynResult<(usize, EomReason)>> for OctetReadResult {
    fn from(r: AsynResult<(usize, EomReason)>) -> Self {
        match r {
            Ok((n, eom)) => Self::ok(n, eom),
            Err(e) => Self::failed(e),
        }
    }
}

/// "Next layer" interface — implemented by both the base driver adapter
/// and by `InterposeChain` to allow recursive dispatch.
pub trait OctetNext: Send + Sync {
    fn read(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult;
    fn write(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize>;
    fn flush(&mut self, user: &mut AsynUser) -> AsynResult<()>;
}

/// The longest terminator C's EOS interpose can hold: `eosIn[2]` / `eosOut[2]`
/// (asynInterposeEos.c:51-54), which is what its `switch (eoslen)` enforces.
pub const MAX_EOS_LEN: usize = 2;

/// What one terminator write did as it travelled the interpose chain — the
/// three answers C's `setInputEos`/`setOutputEos` can give, which a `bool`
/// could not carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EosSet {
    /// No layer stored it, so the call falls through to the driver's own
    /// method — C's `setInputEosFail`/`setOutputEosFail` on a port that has
    /// none (asynOctetBase.c:115-118, :401-415).
    NotTaken,
    /// A layer validated the length and stored the terminator.
    Stored,
    /// A layer owns the terminator but C refuses this length: the `switch
    /// (eoslen)` in `setInputEos`/`setOutputEos` answers `"<port> illegal
    /// eoslen <n>"` *before* assigning anything (asynInterposeEos.c:299-310,
    /// :353-363), so no layer state moved.
    IllegalLength,
}

/// Interpose layer for octet (byte-stream) I/O.
///
/// Each layer receives the `next` handle to delegate to the layer below.
pub trait OctetInterpose: Send + Sync {
    fn read(
        &mut self,
        user: &AsynUser,
        buf: &mut [u8],
        next: &mut dyn OctetNext,
    ) -> OctetReadResult;

    fn write(
        &mut self,
        user: &mut AsynUser,
        data: &[u8],
        next: &mut dyn OctetNext,
    ) -> AsynResult<usize>;

    fn flush(&mut self, user: &mut AsynUser, next: &mut dyn OctetNext) -> AsynResult<()>;

    /// Told the port's device model when the layer is installed. Default no-op;
    /// only a layer that holds per-device state needs it.
    ///
    /// C creates one interpose instance per (port, addr) — the addr is an
    /// argument of `asynInterposeEosConfig` (asynInterposeEos.c:84-110) — so a
    /// layer's state is per device by construction. A Rust stack is per port, so
    /// a layer with device state keys it by the `asynUser`'s addr instead, and
    /// [`crate::port::eos_device_key`] needs this flag to know whether the port
    /// has devices to key by at all.
    fn attach_port(&mut self, _multi_device: bool) {}

    /// Notify the layer of an input end-of-string change *for the device the
    /// `asynUser` addressed*. Default no-op; only EOS-aware layers
    /// (`eos::EosInterpose`) act on it. C asyn routes `setInputEos` through
    /// the interposes via `pasynOctet->setInputEos`, `asynUser` and all
    /// (asynInterposeEos.c:289); this is the Rust equivalent so a runtime IEOS
    /// change reaches the installed EOS interpose on the right device.
    ///
    /// Returns what **this layer** did with the terminator. C's interpose does
    /// not answer with a flag — it either validates the length and stores the
    /// value, or delegates *downwards* to the next `setInputEos` (:294-296)
    /// and ultimately to the driver's, which `initOverride` has replaced with
    /// `setInputEosFail` when the driver has none (asynOctetBase.c:115,
    /// :401-403). [`EosSet`] is that fall-through made explicit, so
    /// [`crate::port::PortDriver::set_input_eos`]'s default can be the Fail
    /// stub without having to guess whether a layer above it answered first.
    fn set_input_eos(&mut self, _user: &AsynUser, _eos: &[u8]) -> EosSet {
        EosSet::NotTaken
    }

    /// Notify the layer of an output end-of-string change (see
    /// [`Self::set_input_eos`]). Default: not taken.
    fn set_output_eos(&mut self, _user: &AsynUser, _eos: &[u8]) -> EosSet {
        EosSet::NotTaken
    }

    /// The input terminator this layer holds for the device, or `None` when
    /// C's `getInputEos` would delegate to the layer below
    /// (asynInterposeEos.c:319-321) — the read twin of [`EosSet::NotTaken`].
    fn input_eos(&self, _user: &AsynUser) -> Option<&[u8]> {
        None
    }

    /// The output twin of [`Self::input_eos`].
    fn output_eos(&self, _user: &AsynUser) -> Option<&[u8]> {
        None
    }

    /// The interfaces besides asynOctet that this layer gives a port without
    /// them, as C's delay layer registers its asynOption
    /// (asynInterposeDelay.c:203-204).
    fn interfaces(&self) -> InterfaceMask {
        InterfaceMask::NONE
    }

    /// The value of an option of this layer's own; `None` passes the key on.
    /// C's layer interposes asynOption beside asynOctet
    /// (asynInterposeDelay.c:200) and hands a key it does not know to the
    /// interface below.
    fn get_option(&self, _user: &AsynUser, _key: &str) -> Option<AsynResult<String>> {
        None
    }

    /// The write half of [`Self::get_option`].
    fn set_option(&mut self, _user: &AsynUser, _key: &str, _value: &str) -> Option<AsynResult<()>> {
        None
    }

    /// Drop every piece of state scoped to the *current* link, because the
    /// port's connection state just changed (connected → disconnected or
    /// back). Default no-op: a layer whose state is pure configuration
    /// (`delay`, `flush`, `echo`) survives a reconnect unchanged.
    ///
    /// C parity: `asynInterposeEos.c:110` registers `eosInExceptionHandler`
    /// via `exceptionCallbackAdd`, and `:142-151` clears `inBufHead`,
    /// `inBufTail` and `eosInMatch` on `asynExceptionConnect` — which
    /// `exceptionConnect` (asynManager.c:2161) *and* `exceptionDisconnect`
    /// (asynManager.c:2187) both fire, so the reset happens on either edge.
    /// [`crate::port::PortDriverBase::set_connected`] is the Rust owner of
    /// that transition and drives this hook for the whole stack.
    fn connection_changed(&mut self) {}

    /// Whether C's layer registers an exception callback on its `dpCommon`
    /// (asynInterposeEos.c:110, asynInterposeCom.c:856), one of the
    /// `exceptionUsers` the port report counts (asynManager.c:1067-1071).
    fn exception_user(&self) -> bool {
        false
    }
}

/// The key of the port's own interpose chain — C's `pport->dpc`, the
/// `dpCommon` every addr that names no device resolves to
/// (`findDpCommon`/`findInterface`, asynManager.c:538-553, 1495-1503).
pub const PORT_CHAIN: i32 = -1;

/// The octet interpose layers of one port — C's `dpCommon.interposeInterfaceList`,
/// which exists once per *device* as well as once per port.
///
/// `interposeInterface` takes an `addr` (asynManager.c:2192-2222): `addr >= 0` on
/// a multi-device port puts the layer on that DEVICE's list (:2204-2208), and
/// `findInterface` resolves a request device-first, port-second (:1495-1503). So
/// `asynInterposeDelay("gpib", 4, 0.01)` slows device 4 and nothing else — a
/// single port-wide chain slowed every device on the bus (R15-48).
///
/// A device's chain **shadows** the port's rather than extending it, because
/// that is what C builds: a layer installed on a device whose list was empty
/// takes its `pPrev` from the *driver's* `interfaceList` (:2213-2217), not from
/// the port's interposes, so it delegates straight down to the driver.
pub struct OctetInterposeStack {
    /// [`PORT_CHAIN`] plus one entry per device that has an interpose of its own.
    chains: std::collections::BTreeMap<i32, Vec<Box<dyn OctetInterpose>>>,
    /// The port's device model, handed to every layer at install time
    /// ([`OctetInterpose::attach_port`]) and what decides whether an addr can
    /// name a device at all — C `locateDevice` returns none for a port that is
    /// not `ASYN_MULTIDEVICE` (asynManager.c:576).
    multi_device: bool,
}

impl OctetInterposeStack {
    pub fn new(multi_device: bool) -> Self {
        Self {
            chains: std::collections::BTreeMap::new(),
            multi_device,
        }
    }

    /// Install an interpose layer on the device `addr` names — C
    /// `interposeInterface` (asynManager.c:2192-2222). `addr < 0`, or any addr on
    /// a port that is not multi-device, installs on the port itself
    /// ([`crate::port::eos_device_key`], C's `locateDevice` at :576).
    ///
    /// The new layer *becomes* that `dpCommon`'s octet interface (C overwrites the
    /// interpose node's `pasynInterface` with it, :2219) and the interface it
    /// displaced — the previously installed interpose at the same level, or the
    /// driver's own interface when there was none — becomes the one it delegates
    /// down to (C hands it back as `pPrev`, :2211-2218).
    ///
    /// So the **last layer installed is the outermost**: a caller enters it first,
    /// and it calls down through the earlier layers to the driver. An
    /// `asynInterposeEcho` installed from iocsh after the driver's configure-time
    /// EOS layer therefore sits *above* EOS, exactly as in C. Dispatch walks index
    /// 0 first, so the new layer goes to the front.
    pub fn install(&mut self, addr: i32, mut layer: Box<dyn OctetInterpose>) {
        layer.attach_port(self.multi_device);
        self.chains
            .entry(crate::port::eos_device_key(self.multi_device, addr))
            .or_default()
            .insert(0, layer);
    }

    /// The chain a request on `addr` runs through — C `findInterface`
    /// (asynManager.c:1494-1503): the device's own interposes if it has any,
    /// otherwise the port's.
    fn chain_key(&self, addr: i32) -> i32 {
        let key = crate::port::eos_device_key(self.multi_device, addr);
        if key != PORT_CHAIN && self.chains.get(&key).is_some_and(|c| !c.is_empty()) {
            key
        } else {
            PORT_CHAIN
        }
    }

    fn chain(&self, addr: i32) -> Option<&Vec<Box<dyn OctetInterpose>>> {
        self.chains.get(&self.chain_key(addr))
    }

    fn chain_mut(&mut self, addr: i32) -> Option<&mut Vec<Box<dyn OctetInterpose>>> {
        let key = self.chain_key(addr);
        self.chains.get_mut(&key).filter(|c| !c.is_empty())
    }

    /// Total number of interpose layers on the port, across every device's chain
    /// — what `reportPrintInterfaceList` (asynManager.c:995-1007) prints, once
    /// for the port's own `dpCommon` (:1079) and again for each device's
    /// (:1107), under the `asynReport` iocsh command.
    pub fn len(&self) -> usize {
        self.chains.values().map(Vec::len).sum()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Number of layers on the chain the given addr resolves to.
    pub fn len_for(&self, addr: i32) -> usize {
        self.chains
            .get(&self.chain_key(addr))
            .map_or(0, |c| c.len())
    }

    /// Forward an input EOS change to the chain the addressed device resolves to,
    /// where the outermost layer that takes terminators stores it. C routes
    /// `setInputEos` through the `asynOctet` interface `findInterface` returned
    /// for that `asynUser`, so it reaches the layers that will serve the
    /// device's reads.
    /// Returns what the chain did with it — C's chain either terminates in a
    /// layer that stores the value, refuses the length, or falls through to
    /// the driver's method.
    pub fn set_input_eos(&mut self, user: &AsynUser, eos: &[u8]) -> EosSet {
        self.first_to_take(user.addr, |layer| layer.set_input_eos(user, eos))
    }

    /// Forward an output EOS change (see [`Self::set_input_eos`]).
    pub fn set_output_eos(&mut self, user: &AsynUser, eos: &[u8]) -> EosSet {
        self.first_to_take(user.addr, |layer| layer.set_output_eos(user, eos))
    }

    /// The answer of the outermost layer that does not pass the call on; the
    /// layers below it are not asked, as in C, where each layer holds the next.
    fn first_to_take(
        &mut self,
        addr: i32,
        mut ask: impl FnMut(&mut dyn OctetInterpose) -> EosSet,
    ) -> EosSet {
        self.chain_mut(addr)
            .into_iter()
            .flatten()
            .map(|layer| ask(layer.as_mut()))
            .find(|answer| *answer != EosSet::NotTaken)
            .unwrap_or(EosSet::NotTaken)
    }

    /// The input terminator the addressed device's chain answers with: the
    /// outermost layer that holds one, `None` when every layer delegates to
    /// the driver.
    pub fn input_eos(&self, user: &AsynUser) -> Option<Vec<u8>> {
        let chain = self.chain(user.addr)?;
        chain
            .iter()
            .find_map(|l| l.input_eos(user))
            .map(<[u8]>::to_vec)
    }

    /// The output twin of [`Self::input_eos`].
    pub fn output_eos(&self, user: &AsynUser) -> Option<Vec<u8>> {
        let chain = self.chain(user.addr)?;
        chain
            .iter()
            .find_map(|l| l.output_eos(user))
            .map(<[u8]>::to_vec)
    }

    /// The chains an option on `addr` is looked for in: the device's, then the
    /// port's. C resolves an interface per type (`findInterface`,
    /// asynManager.c:1494-1503), so a device whose layers have no options uses
    /// those of the port's layers, unlike its octet transfers.
    fn option_chains(&self, addr: i32) -> impl Iterator<Item = i32> + use<> {
        let device = crate::port::eos_device_key(self.multi_device, addr);
        std::iter::once(device).chain((device != PORT_CHAIN).then_some(PORT_CHAIN))
    }

    /// The answer of the outermost layer that has the option, `None` when it
    /// is the driver's to answer.
    pub fn get_option(&self, user: &AsynUser, key: &str) -> Option<AsynResult<String>> {
        self.option_chains(user.addr)
            .filter_map(|chain| self.chains.get(&chain))
            .flatten()
            .find_map(|layer| layer.get_option(user, key))
    }

    /// The write half of [`Self::get_option`].
    pub fn set_option(
        &mut self,
        user: &AsynUser,
        key: &str,
        value: &str,
    ) -> Option<AsynResult<()>> {
        self.option_chains(user.addr).find_map(|chain| {
            let layers = self.chains.get_mut(&chain)?;
            layers
                .iter_mut()
                .find_map(|layer| layer.set_option(user, key, value))
        })
    }

    /// Tell every layer, on every device's chain, that the port's connection
    /// state changed, so any link-scoped state (read-ahead buffers, partial
    /// terminator match position) is dropped before the new link delivers its
    /// first byte. Mirrors C's per-interpose `asynExceptionConnect` handlers
    /// (`asynInterposeEos.c:142-151`); the only caller is the transition owner
    /// [`crate::port::PortDriverBase::set_connected`], and the link it moved is
    /// the one under *all* of them.
    /// The layers on `addr`'s own chain that C counts among its `dpCommon`'s
    /// exception users ([`OctetInterpose::exception_user`]); -1 is the port's.
    pub fn exception_users(&self, addr: i32) -> usize {
        let key = crate::port::eos_device_key(self.multi_device, addr);
        self.chains
            .get(&key)
            .map_or(0, |c| c.iter().filter(|l| l.exception_user()).count())
    }

    pub fn connection_changed(&mut self) {
        for chain in self.chains.values_mut() {
            for layer in chain {
                layer.connection_changed();
            }
        }
    }

    /// Dispatch a read through the addressed device's interpose chain, ending at
    /// `base`.
    pub fn dispatch_read(
        &mut self,
        user: &AsynUser,
        buf: &mut [u8],
        base: &mut dyn OctetNext,
    ) -> OctetReadResult {
        let addr = user.addr;
        let Some(layers) = self.chain_mut(addr) else {
            return base.read(user, buf);
        };
        InterposeChain {
            layers: layers.as_mut_slice(),
            base,
        }
        .read(user, buf)
    }

    /// Dispatch a write through the addressed device's interpose chain.
    pub fn dispatch_write(
        &mut self,
        user: &mut AsynUser,
        data: &[u8],
        base: &mut dyn OctetNext,
    ) -> AsynResult<usize> {
        let addr = user.addr;
        let Some(layers) = self.chain_mut(addr) else {
            return base.write(user, data);
        };
        InterposeChain {
            layers: layers.as_mut_slice(),
            base,
        }
        .write(user, data)
    }

    /// Dispatch a flush through the addressed device's interpose chain.
    pub fn dispatch_flush(
        &mut self,
        user: &mut AsynUser,
        base: &mut dyn OctetNext,
    ) -> AsynResult<()> {
        let addr = user.addr;
        let Some(layers) = self.chain_mut(addr) else {
            return base.flush(user);
        };
        InterposeChain {
            layers: layers.as_mut_slice(),
            base,
        }
        .flush(user)
    }
}

impl Default for OctetInterposeStack {
    /// A stack on a single-device port — the common case, and the one where
    /// every addr collapses onto one EOS entry.
    fn default() -> Self {
        Self::new(false)
    }
}

/// Cursor that walks the interpose stack via recursive `split_first_mut`.
struct InterposeChain<'a> {
    layers: &'a mut [Box<dyn OctetInterpose>],
    base: &'a mut dyn OctetNext,
}

impl OctetNext for InterposeChain<'_> {
    fn read(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        if let Some((first, rest)) = self.layers.split_first_mut() {
            let mut next = InterposeChain {
                layers: rest,
                base: self.base,
            };
            first.read(user, buf, &mut next)
        } else {
            self.base.read(user, buf)
        }
    }

    fn write(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        if let Some((first, rest)) = self.layers.split_first_mut() {
            let mut next = InterposeChain {
                layers: rest,
                base: self.base,
            };
            first.write(user, data, &mut next)
        } else {
            self.base.write(user, data)
        }
    }

    fn flush(&mut self, user: &mut AsynUser) -> AsynResult<()> {
        if let Some((first, rest)) = self.layers.split_first_mut() {
            let mut next = InterposeChain {
                layers: rest,
                base: self.base,
            };
            first.flush(user, &mut next)
        } else {
            self.base.flush(user)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::user::AsynUser;

    /// A base driver that just records calls.
    struct MockBase {
        read_data: Vec<u8>,
        written: Vec<u8>,
        flushed: bool,
    }

    impl MockBase {
        fn new(data: &[u8]) -> Self {
            Self {
                read_data: data.to_vec(),
                written: Vec::new(),
                flushed: false,
            }
        }
    }

    impl OctetNext for MockBase {
        fn read(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
            let n = self.read_data.len().min(buf.len());
            buf[..n].copy_from_slice(&self.read_data[..n]);
            OctetReadResult {
                nbytes_transferred: n,
                eom_reason: EomReason::CNT,
                taken_back: 0,
                status: Ok(()),
            }
        }

        fn write(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            self.written.extend_from_slice(data);
            Ok(data.len())
        }

        fn flush(&mut self, _user: &mut AsynUser) -> AsynResult<()> {
            self.flushed = true;
            Ok(())
        }
    }

    /// A simple pass-through interpose layer.
    struct PassthroughInterpose;

    impl OctetInterpose for PassthroughInterpose {
        fn read(
            &mut self,
            user: &AsynUser,
            buf: &mut [u8],
            next: &mut dyn OctetNext,
        ) -> OctetReadResult {
            next.read(user, buf)
        }
        fn write(
            &mut self,
            user: &mut AsynUser,
            data: &[u8],
            next: &mut dyn OctetNext,
        ) -> AsynResult<usize> {
            next.write(user, data)
        }
        fn flush(&mut self, user: &mut AsynUser, next: &mut dyn OctetNext) -> AsynResult<()> {
            next.flush(user)
        }
    }

    /// An interpose that uppercases data on write.
    struct UppercaseInterpose;

    impl OctetInterpose for UppercaseInterpose {
        fn read(
            &mut self,
            user: &AsynUser,
            buf: &mut [u8],
            next: &mut dyn OctetNext,
        ) -> OctetReadResult {
            next.read(user, buf)
        }
        fn write(
            &mut self,
            user: &mut AsynUser,
            data: &[u8],
            next: &mut dyn OctetNext,
        ) -> AsynResult<usize> {
            let upper: Vec<u8> = data.iter().map(|b| b.to_ascii_uppercase()).collect();
            next.write(user, &upper)
        }
        fn flush(&mut self, user: &mut AsynUser, next: &mut dyn OctetNext) -> AsynResult<()> {
            next.flush(user)
        }
    }

    #[test]
    fn test_empty_stack_passthrough() {
        let mut stack = OctetInterposeStack::new(false);
        let mut base = MockBase::new(b"hello");
        let user = AsynUser::default();
        let mut buf = [0u8; 32];

        let result = stack.dispatch_read(&user, &mut buf, &mut base).expect_ok();
        assert_eq!(result.nbytes_transferred, 5);
        assert_eq!(&buf[..5], b"hello");
    }

    #[test]
    fn test_single_passthrough_layer() {
        let mut stack = OctetInterposeStack::new(false);
        stack.install(-1, Box::new(PassthroughInterpose));

        let mut base = MockBase::new(b"world");
        let user = AsynUser::default();
        let mut buf = [0u8; 32];

        let result = stack.dispatch_read(&user, &mut buf, &mut base).expect_ok();
        assert_eq!(result.nbytes_transferred, 5);
        assert_eq!(&buf[..5], b"world");
    }

    #[test]
    fn test_uppercase_interpose_write() {
        let mut stack = OctetInterposeStack::new(false);
        stack.install(-1, Box::new(UppercaseInterpose));

        let mut base = MockBase::new(b"");
        let mut user = AsynUser::default();

        let n = stack
            .dispatch_write(&mut user, b"hello", &mut base)
            .unwrap();
        assert_eq!(n, 5);
        assert_eq!(&base.written, b"HELLO");
    }

    #[test]
    fn test_multi_layer_chain() {
        let mut stack = OctetInterposeStack::new(false);
        stack.install(-1, Box::new(PassthroughInterpose));
        stack.install(-1, Box::new(UppercaseInterpose));
        assert_eq!(stack.len(), 2);

        let mut base = MockBase::new(b"");
        let mut user = AsynUser::default();

        // UppercaseInterpose (installed last, so outermost) -> Passthrough -> base
        stack.dispatch_write(&mut user, b"test", &mut base).unwrap();
        assert_eq!(&base.written, b"TEST");
    }

    #[test]
    fn test_flush_dispatch() {
        let mut stack = OctetInterposeStack::new(false);
        stack.install(-1, Box::new(PassthroughInterpose));

        let mut base = MockBase::new(b"");
        let mut user = AsynUser::default();

        stack.dispatch_flush(&mut user, &mut base).unwrap();
        assert!(base.flushed);
    }

    use eos::{EosConfig, EosInterpose};

    /// The driver's EOS layer and one an `asynInterposeEosConfig` put above it.
    fn two_eos_layers(outer_process_in: bool) -> OctetInterposeStack {
        let mut stack = OctetInterposeStack::new(false);
        stack.install(-1, Box::new(EosInterpose::default()));
        stack.install(
            -1,
            Box::new(EosInterpose::with_processing(
                EosConfig::default(),
                outer_process_in,
                true,
            )),
        );
        stack
    }

    #[test]
    fn only_the_outermost_eos_layer_takes_an_output_terminator() {
        let mut user = AsynUser::default();
        let mut stack = two_eos_layers(true);
        assert_eq!(stack.set_output_eos(&user, b"\r"), EosSet::Stored);

        let mut base = MockBase::new(b"");
        stack.dispatch_write(&mut user, b"cmd", &mut base).unwrap();
        assert_eq!(base.written, b"cmd\r");
    }

    #[test]
    fn the_first_layer_that_takes_an_input_terminator_keeps_it() {
        let user = AsynUser::default();
        for (outer_takes, seen_below) in [(true, None), (false, Some(b"\r".to_vec()))] {
            let mut stack = two_eos_layers(outer_takes);
            stack.install(-1, Box::new(PassthroughInterpose));
            assert_eq!(stack.set_input_eos(&user, b"\r"), EosSet::Stored);

            let inner = stack.chain(-1).unwrap()[2].input_eos(&user);
            assert_eq!(
                inner.filter(|eos| !eos.is_empty()).map(<[u8]>::to_vec),
                seen_below
            );
        }
    }

    #[test]
    fn a_terminator_no_layer_takes_is_the_driver_s() {
        let user = AsynUser::default();
        let mut stack = OctetInterposeStack::new(false);
        assert_eq!(stack.set_input_eos(&user, b"\r"), EosSet::NotTaken);
        stack.install(-1, Box::new(PassthroughInterpose));
        assert_eq!(stack.set_input_eos(&user, b"\r"), EosSet::NotTaken);
        assert_eq!(stack.set_output_eos(&user, b"\r"), EosSet::NotTaken);
    }

    /// R9-56. C `interposeInterface` (asynManager.c:2209-2219) makes each newly
    /// installed layer the port's octet interface and hands it the one it
    /// displaced to call down into, so the *last* install is the *outermost*.
    /// This stack appended and dispatched from index 0, so a later install landed
    /// *innermost* — the exact inverse. Under the inverted rule an
    /// `asynInterposeEcho`/`asynInterposeDelay` installed from iocsh sank *below*
    /// the EOS layer the driver installs at configure time, when C puts it above.
    #[test]
    fn the_last_layer_installed_is_the_outermost() {
        /// Marks the payload with its own tag on the way down, so the base's
        /// buffer records the order the layers ran in.
        struct Tag(u8);
        impl OctetInterpose for Tag {
            fn read(
                &mut self,
                user: &AsynUser,
                buf: &mut [u8],
                next: &mut dyn OctetNext,
            ) -> OctetReadResult {
                next.read(user, buf)
            }
            fn write(
                &mut self,
                user: &mut AsynUser,
                data: &[u8],
                next: &mut dyn OctetNext,
            ) -> AsynResult<usize> {
                let mut tagged = vec![self.0];
                tagged.extend_from_slice(data);
                next.write(user, &tagged)
            }
            fn flush(&mut self, user: &mut AsynUser, next: &mut dyn OctetNext) -> AsynResult<()> {
                next.flush(user)
            }
        }

        let mut stack = OctetInterposeStack::new(false);
        stack.install(-1, Box::new(Tag(b'A')));
        stack.install(-1, Box::new(Tag(b'B')));
        stack.install(-1, Box::new(Tag(b'C')));

        let mut base = MockBase::new(b"");
        let mut user = AsynUser::default();
        stack.dispatch_write(&mut user, b"x", &mut base).unwrap();

        // C's chain is C -> B -> A -> driver: the caller enters the last-installed
        // layer first, and each calls down into the one it displaced, so the
        // driver sees the tags in install order. The inverted stack ran A first
        // and delivered b"CBAx".
        assert_eq!(&base.written, b"ABCx");
    }

    /// R15-48: an interpose installed with an `addr` serves that DEVICE, not the
    /// whole port.
    ///
    /// C `interposeInterface(portName, addr, ...)` puts the layer on the device's
    /// `dpCommon.interposeInterfaceList` when `addr >= 0` (asynManager.c:2204-2208),
    /// and `findInterface` resolves a request device-first, port-second
    /// (:1495-1503). Both iocsh interposes pass their addr
    /// (asynInterposeEcho.c:176, asynInterposeDelay.c:187) — so
    /// `asynInterposeDelay("gpib",4,0.01)` slows device 4 and nothing else. The
    /// stack was one port-wide chain, so it slowed every device on the bus.
    ///
    /// One case per boundary: the addressed device, an unaddressed sibling, the
    /// port-level chain as fallback, and the single-device port that collapses
    /// every addr onto one chain.
    #[test]
    fn a_device_addressed_interpose_serves_only_that_device() {
        struct Tag(u8);
        impl OctetInterpose for Tag {
            fn read(
                &mut self,
                user: &AsynUser,
                buf: &mut [u8],
                next: &mut dyn OctetNext,
            ) -> OctetReadResult {
                next.read(user, buf)
            }
            fn write(
                &mut self,
                user: &mut AsynUser,
                data: &[u8],
                next: &mut dyn OctetNext,
            ) -> AsynResult<usize> {
                let mut tagged = vec![self.0];
                tagged.extend_from_slice(data);
                next.write(user, &tagged)
            }
            fn flush(&mut self, user: &mut AsynUser, next: &mut dyn OctetNext) -> AsynResult<()> {
                next.flush(user)
            }
        }

        let write_from = |stack: &mut OctetInterposeStack, addr: i32| {
            let mut base = MockBase::new(b"");
            let mut user = AsynUser::new(0).with_addr(addr);
            stack.dispatch_write(&mut user, b"x", &mut base).unwrap();
            base.written
        };

        // A multi-device port: a layer on device 4, another on device 2.
        let mut stack = OctetInterposeStack::new(true);
        stack.install(4, Box::new(Tag(b'D')));
        stack.install(2, Box::new(Tag(b'E')));

        assert_eq!(
            write_from(&mut stack, 4),
            b"Dx",
            "device 4 runs its own layer"
        );
        assert_eq!(
            write_from(&mut stack, 2),
            b"Ex",
            "device 2 runs its own layer"
        );
        assert_eq!(
            write_from(&mut stack, 7),
            b"x",
            "a device with no interpose of its own runs none — C's findInterface \
             falls back to the port's list, which is empty here"
        );
        assert_eq!(stack.len(), 2, "two layers on the port, one per device");
        assert_eq!(stack.len_for(4), 1);
        assert_eq!(stack.len_for(7), 0);

        // The port's own chain (addr < 0) is what every unaddressed device falls
        // back to — C `findInterface`'s second lookup (:1500-1502).
        stack.install(PORT_CHAIN, Box::new(Tag(b'P')));
        assert_eq!(
            write_from(&mut stack, 7),
            b"Px",
            "a device with no chain of its own falls back to the port's"
        );
        assert_eq!(
            write_from(&mut stack, 4),
            b"Dx",
            "...and a device WITH one keeps running only its own: C gives it the \
             driver's interface as pPrev, not the port's interposes (:2211-2215)"
        );

        // A port that never declared ASYN_MULTIDEVICE has no devices to key by:
        // C's `locateDevice` returns none for it (:576), so every addr — the
        // iocsh default 0 included — lands on the port itself.
        let mut single = OctetInterposeStack::new(false);
        single.install(0, Box::new(Tag(b'S')));
        assert_eq!(write_from(&mut single, 0), b"Sx");
        assert_eq!(write_from(&mut single, 4), b"Sx");
        assert_eq!(write_from(&mut single, -1), b"Sx");
    }

    /// The EOS layer's read below every other layer: what each passes up is
    /// what it got, `taken_back` included.
    #[test]
    fn every_layer_above_eos_passes_taken_back_up() {
        struct TakesBack;
        impl OctetNext for TakesBack {
            fn read(&mut self, _: &AsynUser, _: &mut [u8]) -> OctetReadResult {
                OctetReadResult {
                    nbytes_transferred: 0,
                    eom_reason: EomReason::EOS,
                    taken_back: 1,
                    status: Ok(()),
                }
            }
            fn write(&mut self, _: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
                Ok(data.len())
            }
            fn flush(&mut self, _: &mut AsynUser) -> AsynResult<()> {
                Ok(())
            }
        }
        let layers: [fn() -> Box<dyn OctetInterpose>; 4] = [
            || Box::new(com::ComInterpose::new()),
            || Box::new(echo::EchoInterpose::new()),
            || Box::new(delay::DelayInterpose::new(std::time::Duration::ZERO)),
            || Box::new(flush::FlushTimeoutInterpose::new(std::time::Duration::ZERO)),
        ];
        for layer in layers {
            let mut stack = OctetInterposeStack::new(false);
            stack.install(-1, layer());
            let mut buf = [0u8; 4];
            let r = stack
                .dispatch_read(&AsynUser::default(), &mut buf, &mut TakesBack)
                .expect_ok();
            assert_eq!((r.nbytes_transferred, r.taken_back), (0, 1));
        }
    }

    #[test]
    fn c_is_shown_only_its_own_reasons() {
        let c = EomReason::CNT | EomReason::EOS | EomReason::END;
        assert_eq!(c.c_reason(), 7);
        assert_eq!(EomReason::all().c_reason(), 7);
        let own = EomReason::LEFT_IN_PORT | EomReason::TOOK_EMPTY;
        assert_eq!(own.c_reason(), 0);
        assert_eq!((own | EomReason::END).c_reason(), 4);
    }
}
