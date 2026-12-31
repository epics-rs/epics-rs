use std::collections::VecDeque;

use asyn_rs::interfaces::motor::PostMessage;
use epics_base_rs::server::device_support::DevicePost;
use epics_base_rs::types::PvString;

use crate::asked::Asked;
use crate::flags::*;

/// Position-related fields.
#[derive(Debug, Clone)]
pub struct PositionFields {
    pub val: f64,
    pub rbv: f64,
    pub rlv: f64,
    pub off: f64,
    pub diff: f64,
    /// Raw step difference (DBF_LONG).
    pub rdif: i32,
    pub dval: f64,
    pub drbv: f64,
    pub rval: i32,
    pub rrbv: i32,
    pub rmp: i32,
    pub rep: i32,
}

impl Default for PositionFields {
    fn default() -> Self {
        Self {
            val: 0.0,
            rbv: 0.0,
            rlv: 0.0,
            off: 0.0,
            diff: 0.0,
            rdif: 0,
            dval: 0.0,
            drbv: 0.0,
            rval: 0,
            rrbv: 0,
            rmp: 0,
            rep: 0,
        }
    }
}

/// Coordinate conversion fields.
#[derive(Debug, Clone)]
pub struct ConversionFields {
    pub dir: MotorDir,
    pub foff: FreezeOffset,
    /// FOF/VOF momentary command fields (C special, motorRecord.cc:
    /// 2975-2984): any write forces FOFF to Frozen/Variable. The cells
    /// only echo the last written value back on reads, like the C
    /// fields the special() handler leaves untouched.
    pub fof: i16,
    pub vof: i16,
    pub set: i16,
    /// SSET/SUSE momentary command fields (C special, motorRecord.cc:
    /// 2963-2972): any write forces SET to Set/Use mode.
    pub sset: i16,
    pub suse: i16,
    pub igset: i16,
    pub mres: f64,
    pub eres: f64,
    pub srev: i32,
    pub urev: f64,
    pub ueip: i16,
    pub urip: i16,
    pub rres: f64,
    pub rdbl_value: Option<f64>,
    /// Restore mode for autosaved DVAL at init (C: `2906f3d8`, PR #160).
    pub rstm: RestoreMode,
    /// External URIP readback link is in error. C: `db5da2f0` (2017-05),
    /// `7493d50b` (2018-04). When `urip` is true and this flag is set, the
    /// record stops any in-progress motion and refuses to start new ones.
    pub rdbl_error: bool,
    /// Block LOAD_POS (SetPosition). epics-modules/motor issue #231 — for
    /// absolute-encoder axes where redefining the position would leave
    /// DVAL/OFF inconsistent with the controller. When set, SET-mode
    /// coordinate redefinition and RSTM restore are both refused.
    pub loadpos_blocked: bool,
}

impl Default for ConversionFields {
    fn default() -> Self {
        Self {
            dir: MotorDir::POS,
            foff: FreezeOffset::VARIABLE,
            fof: 0,
            vof: 0,
            set: 0,
            sset: 0,
            suse: 0,
            igset: 0,
            // dbd-true default — MRES has no initial(); init sets 1.0 and
            // marks M_MRES (motorRecord.cc:3917-3921).
            mres: 0.0,
            eres: 0.0,
            srev: 200,
            // dbd-true default — UREV has no initial(). The init-time
            // resolution reconcile (C check_speed_and_resolution,
            // motorRecord.cc:3912-3916) treats a nonzero UREV as
            // "configured by the .db" and derives MRES from it; a
            // nonzero default here would clobber every loaded MRES.
            urev: 0.0,
            ueip: 0,
            urip: 0,
            rres: 0.0,
            rdbl_value: None,
            rstm: RestoreMode::NEAR_ZERO,
            rdbl_error: false,
            loadpos_blocked: false,
        }
    }
}

/// Velocity and acceleration fields.
#[derive(Debug, Clone)]
pub struct VelocityFields {
    pub velo: f64,
    pub vbas: f64,
    pub vmax: f64,
    pub s: f64,
    pub sbas: f64,
    pub smax: f64,
    pub accl: f64,
    /// Acceleration in EGU/sec² (C: `36177f7b`, PR #122 / #203).
    /// Cross-calculated with ACCL via `(velo - vbas) / accl` when ACCU is `Accl`,
    /// or `(velo - vbas) / accs` when ACCU is `Accs`.
    pub accs: f64,
    /// Which of ACCL/ACCS is the master (autosave target). C: `63bfe5d0`.
    pub accu: AccsUsed,
    pub bvel: f64,
    pub bacc: f64,
    pub hvel: f64,
    pub jvel: f64,
    pub jar: f64,
    pub sbak: f64,
}

impl Default for VelocityFields {
    fn default() -> Self {
        Self {
            // VELO/BVEL/ACCS have no initial() in motorRecord.dbd — they
            // load as 0.0 like JVEL/HVEL below; only ACCL ("0.2") and
            // BACC ("0.5") carry dbd initials. The init pass derives the
            // speed family from the configured side (S/SBAK drive
            // VELO/BVEL when nonzero, ACCS derives from ACCL) in
            // check_speed_and_resolution (C 3954-4067).
            velo: 0.0,
            vbas: 0.0,
            vmax: 0.0,
            s: 0.0,
            sbas: 0.0,
            smax: 0.0,
            accl: 0.2,
            accs: 0.0,
            accu: AccsUsed::ACCL,
            bvel: 0.0,
            bacc: 0.5,
            // JVEL/HVEL have no initial() in motorRecord.dbd — 0.0 means
            // "not configured"; init derives JVEL from VELO and HVEL from
            // VBAS (C check_speed_and_resolution, motorRecord.cc:4055-4067,
            // ported in motor_sync_speed_at_init).
            hvel: 0.0,
            jvel: 0.0,
            jar: 0.0,
            sbak: 0.0,
        }
    }
}

/// Retry and backlash fields.
#[derive(Debug, Clone)]
pub struct RetryFields {
    pub bdst: f64,
    pub frac: f32,
    pub rdbd: f64,
    pub spdb: f64,
    pub rtry: i16,
    pub rmod: RetryMode,
    pub rcnt: i16,
    pub miss: i16,
}

impl Default for RetryFields {
    fn default() -> Self {
        Self {
            bdst: 0.0,
            frac: 1.0,
            rdbd: 0.0,
            spdb: 0.0,
            rtry: 10,
            rmod: RetryMode::DEFAULT,
            rcnt: 0,
            miss: 0,
        }
    }
}

/// Limit fields.
#[derive(Debug, Clone)]
pub struct LimitFields {
    pub hlm: f64,
    pub llm: f64,
    pub dhlm: f64,
    pub dllm: f64,
    /// Raw high limit (in motor steps) — invariant for MRES changes
    pub rhlm: f64,
    /// Raw low limit (in motor steps) — invariant for MRES changes
    pub rllm: f64,
    pub lvio: i16,
    pub hls: i16,
    pub lls: i16,
    /// Raw high limit switch readback (C 3727: `rhls = msta.Bits.RA_PLUS_LS`),
    /// unmapped by DIR/MRES polarity — HLS/LLS derive from these (C 3733-3734).
    pub rhls: i16,
    /// Raw low limit switch readback (C 3728: `rlls = msta.Bits.RA_MINUS_LS`).
    pub rlls: i16,
    pub hlsv: i16,
}

impl Default for LimitFields {
    fn default() -> Self {
        Self {
            hlm: 0.0,
            llm: 0.0,
            dhlm: 0.0,
            dllm: 0.0,
            rhlm: 0.0,
            rllm: 0.0,
            // C dbd initial("1"); init_record resets it before the
            // initial-readback check (motorRecord.cc:734-743).
            lvio: 1,
            hls: 0,
            lls: 0,
            rhls: 0,
            rlls: 0,
            hlsv: 0,
        }
    }
}

/// Control fields (user commands).
#[derive(Debug, Clone)]
pub struct ControlFields {
    pub spmg: SpmgMode,
    pub stop: i16,
    pub homf: i16,
    pub homr: i16,
    pub jogf: i16,
    pub jogr: i16,
    pub twf: i16,
    pub twr: i16,
    pub twv: f64,
    pub cnen: i16,
}

impl Default for ControlFields {
    fn default() -> Self {
        Self {
            spmg: SpmgMode::GO,
            stop: 0,
            homf: 0,
            homr: 0,
            jogf: 0,
            jogr: 0,
            twf: 0,
            twr: 0,
            twv: 0.0,
            cnen: 0,
        }
    }
}

/// Status fields.
#[derive(Debug, Clone)]
pub struct StatusFields {
    pub dmov: i16,
    pub movn: i16,
    pub msta: MstaFlags,
    pub mip: MipFlags,
    pub cdir: i16,
    pub tdir: i16,
    pub athm: i16,
    pub stup: i16,
    /// Raw velocity reported by the driver, in motor steps/sec.
    /// C: `motorRecord.dbd` `field(RVEL,DBF_LONG)` "Raw Velocity"; devMotorAsyn
    /// fills it with `floor(status.velocity)`.
    pub rvel: i32,
    /// The driver ignores a base velocity, so accel math drops VBAS
    /// (epics-modules/motor #76, unmerged). Not on MSTA: C never sets
    /// bit 15.
    pub vbas_unsupported: bool,
}

impl Default for StatusFields {
    fn default() -> Self {
        Self {
            dmov: 1,
            movn: 0,
            msta: MstaFlags::empty(),
            mip: MipFlags::empty(),
            cdir: 0,
            tdir: 0,
            athm: 0,
            stup: 0,
            rvel: 0,
            vbas_unsupported: false,
        }
    }
}

/// PID fields (placeholder).
#[derive(Debug, Clone, Default)]
pub struct PidFields {
    pub pcof: f64,
    pub icof: f64,
    pub dcof: f64,
}

/// Display fields.
#[derive(Debug, Clone)]
pub struct DisplayFields {
    pub egu: PvString,
    pub prec: i16,
    pub adel: f64,
    pub mdel: f64,
    pub alst: f64,
    pub mlst: f64,
    /// High operating range (C `motorRecord.dbd` HOPR, DBF_DOUBLE).
    pub hopr: f64,
    /// Low operating range (C `motorRecord.dbd` LOPR, DBF_DOUBLE).
    pub lopr: f64,
}

impl Default for DisplayFields {
    fn default() -> Self {
        Self {
            egu: PvString::new(),
            prec: 0,
            adel: 0.0,
            mdel: 0.0,
            alst: 0.0,
            mlst: 0.0,
            hopr: 0.0,
            lopr: 0.0,
        }
    }
}

/// Database-link and menu fields imported from the public C `motorRecord.dbd`
/// surface (motorRecord.dbd:233-265, 739-760). The link strings hold the
/// `DBF_INLINK` / `DBF_OUTLINK` specification clients open by C name; `init`,
/// `prem` and `post` are the `DBF_STRING` startup, pre-move and post-move
/// commands. `omsl` is the `menuOmsl` selector (0 = supervisory, 1 =
/// closed_loop).
#[derive(Debug, Clone, Default)]
pub struct LinkFields {
    pub out: PvString,
    /// `field(CARD,DBF_SHORT)` (motorRecord.dbd:239-243), the one field that is
    /// a pure function of [`Self::out`]: `init_record` switches on the OUT link
    /// TYPE and stores the card number, -1, or 0 (`motorRecord.cc:653-670`).
    /// It lives beside the link it is derived from; `motor_derive_card`
    /// writes it, and `motor_failed_dset_init` forces C's -1 after it.
    pub card: i16,
    pub rdbl: PvString,
    pub dol: PvString,
    pub rlnk: PvString,
    pub stoo: PvString,
    pub dinp: PvString,
    /// `menuYesNo`: a move DINP reports that is not the record's own is
    /// ignored.
    pub lock: i16,
    pub rinp: PvString,
    pub init: PvString,
    pub prem: PvString,
    /// Shared with the device a move armed with it, which reads it when
    /// that move is done.
    pub post: PostMessage,
    pub omsl: i16,
}

/// Alarm-limit fields imported from the public C `motorRecord.dbd` surface
/// (motorRecord.dbd:396-441). `hhsv` / `llsv` are `menuAlarmSevr` selectors
/// (0 = NO_ALARM, 1 = MINOR, 2 = MAJOR, 3 = INVALID).
#[derive(Debug, Clone, Default)]
pub struct AlarmFields {
    pub hihi: f64,
    pub high: f64,
    pub low: f64,
    pub lolo: f64,
    pub hhsv: i16,
    pub llsv: i16,
}

/// Timing fields.
#[derive(Debug, Clone)]
pub struct TimingFields {
    pub dly: f64,
    pub ntm: i16,
    /// C motorRecord.dbd:789 — NTMF is DBF_USHORT, not a float.
    pub ntmf: u16,
}

impl Default for TimingFields {
    fn default() -> Self {
        Self {
            dly: 0.0,
            ntm: 1,
            ntmf: 2,
        }
    }
}

/// A row of the record's post table: C `mmap_field`'s bits as they sit in
/// MMAP, `nmap_field`'s 32 up (motorRecord.cc:334-392), and between and past
/// them the posts C makes without a mark.
pub mod m {
    pub const VAL: u64 = 1 << 0;
    pub const DVAL: u64 = 1 << 1;
    pub const HLM: u64 = 1 << 2;
    pub const LLM: u64 = 1 << 3;
    pub const DMOV: u64 = 1 << 4;
    pub const SPMG: u64 = 1 << 5;
    pub const RCNT: u64 = 1 << 6;
    pub const MRES: u64 = 1 << 7;
    pub const ERES: u64 = 1 << 8;
    pub const UEIP: u64 = 1 << 9;
    pub const STOP: u64 = 1 << 10;
    pub const LVIO: u64 = 1 << 11;
    pub const RVAL: u64 = 1 << 12;
    pub const RLV: u64 = 1 << 13;
    pub const OFF: u64 = 1 << 14;
    pub const RBV: u64 = 1 << 15;
    pub const DHLM: u64 = 1 << 16;
    pub const DLLM: u64 = 1 << 17;
    pub const DRBV: u64 = 1 << 18;
    pub const MOVN: u64 = 1 << 19;
    pub const HLS: u64 = 1 << 20;
    pub const LLS: u64 = 1 << 21;
    pub const RRBV: u64 = 1 << 22;
    pub const MSTA: u64 = 1 << 23;
    pub const ATHM: u64 = 1 << 24;
    pub const TDIR: u64 = 1 << 25;
    pub const MIP: u64 = 1 << 26;
    pub const DIFF: u64 = 1 << 27;
    pub const RDIF: u64 = 1 << 28;
    /// The raw switch `monitor()` posts beside HLS or LLS (3576-3589).
    pub const RHLS: u64 = 1 << 29;
    pub const RLLS: u64 = 1 << 30;
    /// `process_motor_info`'s own UEIP post (3671-3675), no `MARK`.
    pub const UEIP_POSTED: u64 = 1 << 31;
    pub const SBAS: u64 = 1 << 32;
    pub const SREV: u64 = 1 << 33;
    pub const UREV: u64 = 1 << 34;
    pub const VELO: u64 = 1 << 35;
    pub const VBAS: u64 = 1 << 36;
    pub const MISS: u64 = 1 << 37;
    pub const STUP: u64 = 1 << 38;
    pub const JOGF: u64 = 1 << 39;
    pub const JOGR: u64 = 1 << 40;
    pub const HOMF: u64 = 1 << 41;
    pub const HOMR: u64 = 1 << 42;
    pub const RHLM: u64 = 1 << 43;
    pub const RLLM: u64 = 1 << 44;
    /// The rows `MARK` / `MARK_AUX` name, as they sit in MMAP and NMAP.
    pub const MMAP: u64 = (1 << 29) - 1;
    pub const NMAP: u64 = ((1 << 13) - 1) << 32;
    /// What `monitor()` posts above its short circuit (3462-3549).
    pub const UPPER: u64 = RBV | RRBV | DRBV | DIFF | RDIF | MSTA;
    // `special()`'s literal posts, drained by the put.
    pub const PUT_DMOV: u64 = 1 << 45;
    pub const PUT_STUP: u64 = 1 << 46;
    /// `monitor()`'s own CNEN post (3541-3548), raised and drained inside the
    /// take that derives it.
    pub const CNEN: u64 = 1 << 47;
    // The literal posts made on the way to `monitor()`: devMotorAsyn's
    // update_values (devMotorAsyn.c:452-474), do_work's tweak and SYNC
    // releases (motorRecord.cc:2171-2180, 2544) and enforceMinRetryDeadband
    // (566).
    pub const POST_RMP: u64 = 1 << 48;
    pub const POST_REP: u64 = 1 << 49;
    pub const POST_RVEL: u64 = 1 << 50;
    pub const POST_TWF: u64 = 1 << 51;
    pub const POST_TWR: u64 = 1 << 52;
    pub const POST_SYNC: u64 = 1 << 53;
    pub const POST_RDBD: u64 = 1 << 54;
}

/// A `load_pos` on its way to the controller, and what the record goes back to
/// when it is refused. A put that shifts the user frame shifts this one too.
#[derive(Debug, Clone, PartialEq)]
pub struct PositionLoad {
    /// What its SetPosition carries.
    pub position: f64,
    /// Where the axis stands once it is taken.
    pub(crate) to: f64,
    /// The last target without it.
    pub dval: f64,
    /// The target sent last without it.
    pub(crate) sent: f64,
    pub off: f64,
    /// What DOL gave in a closed loop, until an OFF put makes that value ask
    /// for another place.
    pub dol: Option<f64>,
    /// What DOL gave for it, whatever was put since.
    pub(crate) sent_for: Option<f64>,
}

/// A position on its way to the controller, the MRES it is counted in, and what
/// the encoder read before it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LoadSent {
    pub place: f64,
    pub mres: f64,
    pub rep: i32,
}

impl LoadSent {
    /// As the controller gets it.
    pub(crate) fn position(&self) -> f64 {
        self.place / self.mres
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct DolGave {
    pub(crate) value: f64,
    pub(crate) order: DolOrder,
}

/// What the value is until DOL gives another one. Only a motion, a refusal or an
/// axis sent to the value last makes less of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum DolOrder {
    /// The device refused, in a COMM alarm, the command that was to bring the axis
    /// there, and nothing has served it or given it up since. A target, though it
    /// be the last one.
    Refused,
    /// A target, wherever it is not the last one.
    Open,
    /// VAL stays there, but no motion goes on to it: a stop gave it up, at the
    /// STOP or read before the motion it stopped has ended.
    GivenUp,
    /// No target, whatever limit was set since: SET mode used it up beside
    /// another place.
    UsedUp,
}

/// What one count of the motor and of the encoder is worth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Resolution {
    pub mres: f64,
    pub eres: f64,
}

/// A controller whose position is not counted in the record's resolution yet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct OtherCounts {
    /// Of RMP and REP.
    pub now: Resolution,
    pub loading: Option<Loading>,
    /// A soft limit went out in them.
    pub limits: bool,
}

/// What a count is worth after the load on its way there, which no status comes
/// before.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Loading {
    pub taken: Resolution,
    pub refused: Resolution,
}

/// What ends a motion short of its target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum End {
    /// The record's own stop (NTM): the axis tries again.
    WrongWay,
    /// SPMG Pause: Go sends it on. Where C ends the motion with the stop (its
    /// `pp`: a leg was to follow, 2523) that holds until the axis rests.
    Pause,
    /// STOP, SPMG Stop, a target past a limit, an RDBL that cannot be read.
    Stop,
    /// A jog or a home asked for while the axis moves, or a jog let go.
    Button,
    LimitSwitch,
}

/// The last target the axis was sent to, and what became of the motion there.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Sent {
    pub to: f64,
    pub phase: Phase,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Phase {
    /// On its way, the legs still to come included.
    Running,
    /// Over by itself, a jog or a home since then included; a retry may go on
    /// with it.
    #[default]
    Rested,
    /// Ended short of the target, and nothing takes it up again: refused, paused
    /// with no retry to come, or left for a newer one.
    Short,
    /// Ended short of the target by a Pause; Go takes it up again.
    Paused,
    /// Ended short of the target by NTM or a button; a retry takes it up again.
    GivenUp,
    /// Given up for good by a stop that is under way until DMOV is 1, DLY
    /// included: `end_stop` alone says what VAL, DVAL and RVAL are from then on.
    Stopping,
    /// Refused to Go or Move while DOL drives the record and the axis still slows
    /// down: no retry goes on to it, and it is `Short` once DMOV is 1. If the loop is
    /// open when the axis stops, the place of the axis is the target instead.
    Refused,
    /// Given up for the place where the axis rests, which is still to be read:
    /// it becomes the last target, while DOL drives the record too.
    Left,
    /// Given up for good, and VAL stays.
    Dropped,
    /// Given up at a limit switch and no STOP while DOL drives the record: its
    /// next value sends the axis on from there, as in C.
    Barred,
    /// Missed, and given up by a STOP of the axis at rest, which moves no VAL.
    Missed,
}

impl Sent {
    pub(crate) fn running(to: f64) -> Self {
        Self {
            to,
            phase: Phase::Running,
        }
    }

    pub(crate) fn rested(to: f64) -> Self {
        Self {
            to,
            phase: Phase::Rested,
        }
    }

    /// What was sent ends at the count it was sent with, now worth `by` times as
    /// much.
    pub(crate) fn recount(&mut self, by: f64) {
        if self.phase == Phase::Running || self.is_rested() {
            self.to *= by;
        }
    }

    /// Given up for good, and nothing went to another target since.
    pub(crate) fn is_over(&self) -> bool {
        matches!(
            self.phase,
            Phase::Stopping
                | Phase::Refused
                | Phase::Left
                | Phase::Dropped
                | Phase::Barred
                | Phase::Missed
        )
    }

    pub(crate) fn is_rested(&self) -> bool {
        matches!(self.phase, Phase::Rested | Phase::Short)
    }

    /// Ended short of the target, which the axis is still to go on to.
    pub(crate) fn is_held(&self) -> bool {
        matches!(self.phase, Phase::Paused | Phase::GivenUp)
    }

    /// Ended short of the target, whether or not anything is to take it up again.
    pub(crate) fn ended_short(&self) -> bool {
        self.is_held() || self.phase == Phase::Short
    }

    pub(crate) fn rest(&mut self) {
        if self.phase == Phase::Running {
            self.phase = Phase::Rested;
        }
    }

    /// Neither Go nor a refused put is to start the paused motion again.
    pub(crate) fn end_pause(&mut self) {
        if self.is_held() {
            self.phase = Phase::Short;
        }
    }

    pub(crate) fn end_refusal(&mut self) {
        if self.phase == Phase::Refused {
            self.phase = Phase::Short;
        }
    }

    /// Nothing is to go on to it, and nothing owes a readback.
    pub(crate) fn leave(&mut self) {
        self.phase = Phase::Rested;
    }
}

/// Internal bookkeeping fields (not directly exposed as PVs).
#[derive(Debug, Clone, Default)]
pub struct InternalFields {
    pub lval: f64,
    pub ldvl: f64,
    pub lrvl: i32,
    /// What C's `currpos`, "where we are" (2268), is made of; only
    /// `MotorRecord::place` says where that is. C takes LDVL, which a target
    /// too close to go to becomes too, unchecked by the limits.
    pub(crate) sent: Sent,
    /// What was put last, as long as it waits for do_work to serve it.
    pub(crate) asked: Asked,
    /// The value DOL gave last since the loop is closed; the last target's beside
    /// one the port refused.
    pub(crate) dol: Option<DolGave>,
    /// The last value DOL gave since the loop is closed that an axis can have:
    /// in SET mode the same one is no order again.
    pub(crate) dol_seen: Option<f64>,
    pub(crate) in_flight: InFlight,
    /// Last RLV value posted (C `motorRecord.dbd` LRLV, DBF_DOUBLE, SPC_NOMOD).
    pub lrlv: f64,
    /// C `pmr->vers` (DBF_FLOAT, SPC_NOMOD): a `.db` value until
    /// `init_record` pass 0 stamps the version (motorRecord.cc:608).
    pub vers: f32,
    /// C `mmap` and `nmap` (DBF_ULONG): the fields the next `monitor()`
    /// posts, set by `MotorRecord::mark` at C's `MARK` sites and drained
    /// by the cycle ([`m`] has the bits). A loaded word keeps all 32 bits.
    pub mmap: u32,
    pub nmap: u32,
    /// The record's STAT is COMM_ALARM, as the last pass committed it and as
    /// a put finds it: what C `build_trans` reads in `do_work`, ahead of
    /// `alarm_sub`, and in `special()`. Not that of a refusal, which
    /// says nothing about the controller: the next command must reach the
    /// port to find it enabled.
    pub comm_alarm: bool,
    /// The newest status has the COMM bit. It refuses nothing: a command
    /// refused now stays owed, as the return brings a pass that may send it.
    pub away: bool,
    /// This pass took a status.
    pub polled: bool,
    /// The COMM_ALARM in STAT, if it is one, is that of a refusal alone.
    pub(crate) refusal_shown: bool,
    /// DISA was DISV as the last field was put: a put then makes no pass.
    pub(crate) disabled: bool,
    /// The commands the last pass learned the port's queue refused, its own or
    /// an earlier pass's. `None`: it learned nothing, or a move still pends.
    pub refused: Option<Vec<MotorCommand>>,
    /// COMM_ALARM for a refused command that acts on the axis, from its pass up
    /// to a later one the queue takes or the end of a motion.
    pub refusal_stands: bool,
    /// The `load_pos` sent and not yet answered, oldest first.
    pub loads: Vec<PositionLoad>,
    pub(crate) load_sent: Option<LoadSent>,
    /// What a count of an encoder that is the motor's own counter is worth, from
    /// a load to the record's next motion: MRES then, whatever ERES says.
    pub(crate) motor_counter: Option<f64>,
    /// The value DOL gave for a load the port refused: no new target as long as
    /// DOL gives it, LVAL is the target the refusal went back to, and no put
    /// asks for DOL's value.
    pub dol_refused: Option<f64>,
    /// The literal `DBE_VAL_LOG` posts `special()` and `process()` make
    /// themselves ([`m`]'s `PUT_*` and `POST_*` bits), drained by the put or
    /// the `monitor()` that follows.
    pub put_posted: u64,
    /// The posts a put's `special()` made, in its order and with the value
    /// C's call copied, drained by the put after its marks.
    pub put_post_values: VecDeque<DevicePost>,
    pub lspg: SpmgMode,
    /// C `pmr->sync` — latched SYNC request. Set by a nonzero SYNC put,
    /// consumed by `apply_latent_sync` only when the record is idle under
    /// SPMG Go/Move on a pass that dispatched nothing
    /// (motorRecord.cc:2540-2544 chain end).
    pub sync: i16,
    /// C `pmr->pp` — post-process this motion when the axis stops. Armed by
    /// the commanded stop while moving (motorRecord.cc:1892), jog/home
    /// arming (2025, 2110, 2125), jog stop (2152) and backlash arming
    /// (2523); cleared by the NTM stop-and-replan (1341, "Don't post
    /// process the previous move") and consumed at completion. A Pause
    /// never sets it — that is what keeps a paused move's target alive in
    /// VAL/DVAL for the Go resume instead of syncing it back to readback.
    pub pp: i16,
    /// The MIP_MOVE leg in flight ends at the backlash pretarget, so its
    /// completion dispatches the MIP_MOVE_BL final leg.
    pub backlash_pending: bool,
    /// A jog/home command that arrived while the axis was already moving.
    /// The record stops the current motion first and re-issues this once the
    /// driver reports done. Kept separate from the MIP JOGF/JOGR/HOMF/HOMR
    /// bits so a plain STOP on an *active* jog/home is not mistaken for a
    /// queued request.
    pub queued_motion: Option<QueuedMotion>,
    /// Remember jog direction for backlash (cleared by stop_jog)
    pub jog_was_forward: bool,
    /// Set once `init_record` pass 1 has reconciled the load-time
    /// invariants: raw limits (RHLM/RLLM derived from the loaded DHLM/DLLM
    /// at the final MRES) and the rev↔EGU speed pairs (S/VELO, SBAS/VBAS,
    /// SMAX/VMAX, SBAK/BVEL).
    ///
    /// Until then — i.e. while `dbLoadRecords` is still applying `field()`
    /// entries through `put_field` — the MRES/UREV/SREV cascade and the
    /// speed cross-calcs must stay inert: C applies `field()` as raw struct
    /// writes and reconciles once in `init_record`
    /// (`check_speed_and_resolution` / `set_dial_highlimit`). The standard
    /// `motor.template` lists `field(VELO,…)` and `field(DHLM,…)` before
    /// `field(MRES,…)`, so cascading mid-load would derive S against the
    /// default UREV (and then rewrite VELO from that stale S), or rescale a
    /// freshly-loaded DHLM against the pre-MRES default resolution.
    ///
    /// Crate-private: a put while it is false stores raw, past the
    /// velocity admit, so only `init_record` may set it.
    pub(crate) init_invariants_synced: bool,
    /// C `MARK(M_MRES)` / `M_ERES` / `M_UEIP` — a runtime resolution (or
    /// encoder-use) change is pending its do_work re-anchor pass
    /// (motorRecord.cc:1937-1991). Armed by the MRES/SREV/UREV/ERES put
    /// arms (and the UEIP/URIP override paths) once init has completed;
    /// consumed by the next process pass.
    pub res_reanchor: bool,
    /// The controller counts in another resolution than the record's.
    pub(crate) other_counts: Option<OtherCounts>,
    /// The device callback consumed this pass acknowledges a BUSY STUP, which
    /// C process_exit (1498-1502) returns to OFF. The done branch applies the
    /// C 1345 gate off it — a GET_INFO acknowledgement is not a motion
    /// completion — and `after_outputs` consumes it.
    pub stup_ack: bool,
    /// The UDF do_work's closed-loop DOL read leaves (1999-2005), which
    /// `before_outputs` hands to the framework.
    pub dol_udf: Option<bool>,
}

impl InternalFields {
    /// The port refused a position, known since the last pass.
    pub(crate) fn load_refused(&self) -> bool {
        let load = |c: &MotorCommand| matches!(c, MotorCommand::SetPosition { .. });
        self.refused.iter().flatten().any(load)
    }

    /// A load on its way would leave the axis at another place if refused.
    pub(crate) fn place_hangs_on_a_load(&self) -> bool {
        let recounts = |c: OtherCounts| c.loading.is_some_and(|l| l.refused != c.now);
        !self.loads.is_empty() || self.other_counts.is_some_and(recounts)
    }

    /// LVAL's one writer: beside another target a refused DOL value is new.
    pub(crate) fn set_lval(&mut self, lval: f64) {
        if self.lval != lval {
            self.dol_refused = None;
        }
        self.lval = lval;
    }
}
