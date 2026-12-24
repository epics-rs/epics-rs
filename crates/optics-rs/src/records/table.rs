// table.rs — EPICS 6-DOF optical table record
//
// Ported from EPICS synApps optics `tableRecord.c` (v5.14, Tim Mooney, APS).
// Supports SRI, GEOCARS, NEWPORT, and PNC geometry modes with full coordinate
// transformation between user space (Ax,Ay,Az,X,Y,Z) and motor space
// (M0X,M0Y,M1Y,M2X,M2Y,M2Z).

use epics_base_rs::server::record::{RecordFields, record_impl};
use std::any::Any;
use std::f64::consts::PI;

use super::dbd_generated;
use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::log::errlog_printf;
use epics_base_rs::server::database::AsyncDbHandle;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::recgbl::simm::LinkFetch;
use epics_base_rs::server::record::{
    CycleHooks, CycleMarks, CyclePostMask, FieldDeclaration, FieldDesc, FieldMetadataOverride,
    InputLinkRequest, LinkRead, LinkReadAs, LinkType, OutTarget, OwnFrame, ProcessAction,
    ProcessActions, ProcessOutcome, Record, StampPoint,
};
use epics_base_rs::types::{EpicsValue, PvString};

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

const VERSION: f32 = 5.14;

/// Degrees to radians.  The table record uses its own constant, separate from
/// the orient module.
const D2R: f64 = PI / 180.0;

/// Threshold below which a value is considered zero for limit checks.
const SMALL: f64 = 1.0e-6;

/// "Infinite" sentinel for user limits.
const LARGE: f64 = 1.0e9;

/// How far rounding may put a sine past 1; up to 3e-13 was measured.
const ROUNDING: f64 = 1.0e-9;

/// Number of trajectory samples used in the binary-search limit finder.
const NTRAJ: usize = 13;

/// Initial angular step (degrees) for the limit search.
const DELTA_START: f64 = 10.0;

// User-coordinate indices
const AX_6: usize = 0;
const AY_6: usize = 1;
const AZ_6: usize = 2;
const X_6: usize = 3;
const Y_6: usize = 4;
const Z_6: usize = 5;

// Pivot-point component indices
const X: usize = 0;
const Y: usize = 1;
const Z: usize = 2;

// Motor indices
const M0X: usize = 0;
const M0Y: usize = 1;
const M1Y: usize = 2;
const M2X: usize = 3;
const M2Y: usize = 4;
const M2Z: usize = 5;

// Motor field name lookup tables
const MOTOR_DRIVE_LINK: [&str; 6] = ["M0XL", "M0YL", "M1YL", "M2XL", "M2YL", "M2ZL"];
#[allow(dead_code)]
const MOTOR_DRIVE_VAL: [&str; 6] = ["M0X", "M0Y", "M1Y", "M2X", "M2Y", "M2Z"];
const MOTOR_RBV_LINK: [&str; 6] = ["R0XI", "R0YI", "R1YI", "R2XI", "R2YI", "R2ZI"];
const MOTOR_RBV_VAL: [&str; 6] = ["R0X", "R0Y", "R1Y", "R2X", "R2Y", "R2Z"];
const ENCODER_LINK: [&str; 6] = ["E0XI", "E0YI", "E1YI", "E2XI", "E2YI", "E2ZI"];
const ENCODER_VAL: [&str; 6] = ["E0X", "E0Y", "E1Y", "E2X", "E2Y", "E2Z"];
const SPEED_OUT_LINK: [&str; 6] = ["V0XL", "V0YL", "V1YL", "V2XL", "V2YL", "V2ZL"];
const SPEED_IN_LINK: [&str; 6] = ["V0XI", "V0YI", "V1YI", "V2XI", "V2YI", "V2ZI"];
const HI_LIMIT_LINK: [&str; 6] = ["H0XL", "H0YL", "H1YL", "H2XL", "H2YL", "H2ZL"];
const HI_LIMIT_VAL: [&str; 6] = ["H0X", "H0Y", "H1Y", "H2X", "H2Y", "H2Z"];
const LO_LIMIT_LINK: [&str; 6] = ["L0XL", "L0YL", "L1YL", "L2XL", "L2YL", "L2ZL"];
const LO_LIMIT_VAL: [&str; 6] = ["L0X", "L0Y", "L1Y", "L2X", "L2Y", "L2Z"];

/// The link `GetMotorLimits`' read `k` of 12 takes and the field it fills:
/// axis `k / 2`'s high limit, then its low one.
fn limit_read(k: usize) -> (&'static str, &'static str) {
    let i = k / 2;
    if k.is_multiple_of(2) {
        (HI_LIMIT_LINK[i], HI_LIMIT_VAL[i])
    } else {
        (LO_LIMIT_LINK[i], LO_LIMIT_VAL[i])
    }
}

// ---------------------------------------------------------------------------
// Enums
// ---------------------------------------------------------------------------

/// Table SET mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum SetMode {
    Use = 0,
    Set = 1,
}

impl SetMode {
    fn from_u16(v: u16) -> Self {
        if v == 0 { SetMode::Use } else { SetMode::Set }
    }
}

/// Geometry selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Geometry {
    Sri = 0,
    Geocars = 1,
    Newport = 2,
    Pnc = 3,
}

impl Geometry {
    fn from_u16(v: u16) -> Self {
        match v {
            0 => Geometry::Sri,
            1 => Geometry::Geocars,
            2 => Geometry::Newport,
            3 => Geometry::Pnc,
            _ => Geometry::Sri,
        }
    }
}

/// Angle unit selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum AngleUnit {
    Degrees = 0,
    Microradians = 1,
}

impl AngleUnit {
    fn from_u16(v: u16) -> Self {
        if v == 0 {
            AngleUnit::Degrees
        } else {
            AngleUnit::Microradians
        }
    }

    fn torad(self) -> f64 {
        match self {
            AngleUnit::Degrees => PI / 180.0,
            AngleUnit::Microradians => 1.0e-6,
        }
    }

    fn label(self) -> &'static str {
        match self {
            AngleUnit::Degrees => "degrees",
            AngleUnit::Microradians => "ur",
        }
    }
}

// ---------------------------------------------------------------------------
// Link status per motor
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default)]
struct LinkStatus {
    can_rw_drive: bool,
    can_read_position: bool,
    can_read_limits: bool,
    can_rw_speed: bool,
}

/// One link's resolved kind — C `plink->type` plus `dbCaIsLinkConnected`,
/// the only two things `checkLinks` (tableRecord.c:2318-2352) ever asks a
/// link. The link's TEXT answers neither: `dbLink.c:118-128` turns a name no
/// record on this IOC carries into a permanently unconnected `CA_LINK`, and a
/// `CONSTANT` link is a non-empty string.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
enum LinkKind {
    /// C `CONSTANT`: no target to read or write. An empty link, a literal
    /// value, and — because the record can do nothing with either — a link
    /// this IOC cannot address at all.
    #[default]
    Constant,
    /// Neither `CONSTANT` nor `CA_LINK`, which `checkLinks` treats alike: a
    /// `DB_LINK` to a field of a record on this IOC, a PV Access `JSON_LINK`,
    /// or the `PV_LINK` a removed link keeps.
    Db,
    /// C `CA_LINK` with `dbCaIsLinkConnected() == 1`.
    CaConnected,
    /// C `CA_LINK` with `dbCaIsLinkConnected() == 0`.
    CaDisconnected,
}

impl LinkKind {
    /// Read the kind out of the framework's own link resolution
    /// (`PvDatabase::resolve_out_target`), which is the port's single owner of
    /// this question. `link_type` is C's `plink->type`, and `field_type` is
    /// `Some` only for a target the IOC can address right now — so a
    /// `CA_LINK` with no cached value is exactly C's
    /// `dbCaIsLinkConnected() == 0`.
    fn from_target(target: &OutTarget) -> Self {
        match target.link_type {
            LinkType::Ca if target.field_type.is_some() => LinkKind::CaConnected,
            LinkType::Ca => LinkKind::CaDisconnected,
            LinkType::Constant => LinkKind::Constant,
            LinkType::Db | LinkType::Json | LinkType::Other => LinkKind::Db,
        }
    }
}

/// Index of each link group in [`TableRecord::link_kinds`], in the order C
/// `checkLinks` declares them (tableRecord.c:2306-2311).
const LK_DRIVE: usize = 0;
const LK_RBV: usize = 1;
const LK_SPD_OUT: usize = 2;
const LK_SPD_IN: usize = 3;
const LK_ENC: usize = 4;
const LK_HLM: usize = 5;
const LK_LLM: usize = 6;

/// The seven links per axis whose kind `check_links` reads, grouped by the
/// `LK_*` indices. Also the list the record asks the framework to resolve
/// before every `process()`.
const CHECKED_LINKS: [[&str; 6]; 7] = [
    MOTOR_DRIVE_LINK,
    MOTOR_RBV_LINK,
    SPEED_OUT_LINK,
    SPEED_IN_LINK,
    ENCODER_LINK,
    HI_LIMIT_LINK,
    LO_LIMIT_LINK,
];

/// Locate a link field in [`CHECKED_LINKS`].
fn checked_link_slot(link_field: &str) -> Option<(usize, usize)> {
    CHECKED_LINKS
        .iter()
        .enumerate()
        .find_map(|(group, fields)| {
            fields
                .iter()
                .position(|f| *f == link_field)
                .map(|axis| (group, axis))
        })
}

/// C `checkLinks`'s two-link test, statement for statement
/// (tableRecord.c:2320-2325 and its two copies for `hl`/`ll` and `vl`/`vi`).
///
/// The middle statement ASSIGNS rather than clears, so a connected CA primary
/// re-enables the pair even after a `CONSTANT` partner cleared it. That is C's
/// ordering and it is reproduced deliberately: the port would otherwise report
/// a five-motor table differently from the IOC it is replacing.
fn pair_usable(primary: LinkKind, partner: LinkKind) -> bool {
    let mut usable = true;
    if primary == LinkKind::Constant || partner == LinkKind::Constant {
        usable = false;
    }
    if matches!(primary, LinkKind::CaConnected | LinkKind::CaDisconnected) {
        usable = primary == LinkKind::CaConnected;
    }
    if partner == LinkKind::CaDisconnected {
        usable = false;
    }
    usable
}

/// C `checkLinks`'s one-link test for the encoder link (tableRecord.c:2338-2342).
fn single_usable(link: LinkKind) -> bool {
    matches!(link, LinkKind::Db | LinkKind::CaConnected)
}

// ---------------------------------------------------------------------------
// Trajectory point (for limit search)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct Trajectory {
    user: f64,
    motor: [f64; 6],
    lvio: bool,
}

impl Default for Trajectory {
    fn default() -> Self {
        Self {
            user: 0.0,
            motor: [0.0; 6],
            lvio: false,
        }
    }
}

// ---------------------------------------------------------------------------
// TableRecord
// ---------------------------------------------------------------------------

/// EPICS 6-DOF optical table record.
#[derive(RecordFields)]
#[record(
    type = "table",
    crate_path = "epics_base_rs",
    slots = "crate::records::dbd_generated::slots"
)]
pub struct TableRecord {
    // --- Version ---
    pub vers: f32,
    pub val: f64,

    // --- Geometry parameters ---
    pub lx: f64,
    pub lz: f64,
    pub sx: f64,
    pub sy: f64,
    pub sz: f64,
    pub rx: f64,
    pub ry: f64,
    pub rz: f64,
    pub yang: f64,

    // --- User coordinates (drive) ---
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,

    // --- User offsets ---
    pub ax0: f64,
    pub ay0: f64,
    pub az0: f64,
    pub x0: f64,
    pub y0: f64,
    pub z0: f64,

    // --- True values (drive + offset) ---
    pub axl: f64,
    pub ayl: f64,
    pub azl: f64,
    pub xl: f64,
    pub yl: f64,
    pub zl: f64,

    // --- Readback (user coords) ---
    pub axrb: f64,
    pub ayrb: f64,
    pub azrb: f64,
    pub xrb: f64,
    pub yrb: f64,
    pub zrb: f64,

    // --- Encoder user coords ---
    pub eax: f64,
    pub eay: f64,
    pub eaz: f64,
    pub ex: f64,
    pub ey: f64,
    pub ez: f64,

    // --- Calculated user limits (from motor limits) ---
    pub hlax: f64,
    pub hlay: f64,
    pub hlaz: f64,
    pub hlx: f64,
    pub hly: f64,
    pub hlz: f64,
    pub llax: f64,
    pub llay: f64,
    pub llaz: f64,
    pub llx: f64,
    pub lly: f64,
    pub llz: f64,

    // --- User limits (absolute) ---
    pub uhax: f64,
    pub uhay: f64,
    pub uhaz: f64,
    pub uhx: f64,
    pub uhy: f64,
    pub uhz: f64,
    pub ulax: f64,
    pub ulay: f64,
    pub ulaz: f64,
    pub ulx: f64,
    pub uly: f64,
    pub ulz: f64,

    // --- User limits (relative, varies with offset) ---
    pub uhaxr: f64,
    pub uhayr: f64,
    pub uhazr: f64,
    pub uhxr: f64,
    pub uhyr: f64,
    pub uhzr: f64,
    pub ulaxr: f64,
    pub ulayr: f64,
    pub ulazr: f64,
    pub ulxr: f64,
    pub ulyr: f64,
    pub ulzr: f64,

    // --- Motor drive output links (PV names) ---
    pub m0xl: PvString,
    pub m0yl: PvString,
    pub m1yl: PvString,
    pub m2xl: PvString,
    pub m2yl: PvString,
    pub m2zl: PvString,

    // --- Motor drive values ---
    pub m0x: f64,
    pub m0y: f64,
    pub m1y: f64,
    pub m2x: f64,
    pub m2y: f64,
    pub m2z: f64,

    // --- Motor readback input links ---
    pub r0xi: PvString,
    pub r0yi: PvString,
    pub r1yi: PvString,
    pub r2xi: PvString,
    pub r2yi: PvString,
    pub r2zi: PvString,

    // --- Motor readback values ---
    pub r0x: f64,
    pub r0y: f64,
    pub r1y: f64,
    pub r2x: f64,
    pub r2y: f64,
    pub r2z: f64,

    // --- Encoder input links ---
    pub e0xi: PvString,
    pub e0yi: PvString,
    pub e1yi: PvString,
    pub e2xi: PvString,
    pub e2yi: PvString,
    pub e2zi: PvString,

    // --- Encoder values ---
    pub e0x: f64,
    pub e0y: f64,
    pub e1y: f64,
    pub e2x: f64,
    pub e2y: f64,
    pub e2z: f64,

    // --- Speed output links ---
    pub v0xl: PvString,
    pub v0yl: PvString,
    pub v1yl: PvString,
    pub v2xl: PvString,
    pub v2yl: PvString,
    pub v2zl: PvString,

    // --- Speed values ---
    pub v0x: f64,
    pub v0y: f64,
    pub v1y: f64,
    pub v2x: f64,
    pub v2y: f64,
    pub v2z: f64,

    // --- Speed input links ---
    pub v0xi: PvString,
    pub v0yi: PvString,
    pub v1yi: PvString,
    pub v2xi: PvString,
    pub v2yi: PvString,
    pub v2zi: PvString,

    // --- Motor high limit input links ---
    pub h0xl: PvString,
    pub h0yl: PvString,
    pub h1yl: PvString,
    pub h2xl: PvString,
    pub h2yl: PvString,
    pub h2zl: PvString,

    // --- Motor high limit values ---
    pub h0x: f64,
    pub h0y: f64,
    pub h1y: f64,
    pub h2x: f64,
    pub h2y: f64,
    pub h2z: f64,

    // --- Motor low limit input links ---
    pub l0xl: PvString,
    pub l0yl: PvString,
    pub l1yl: PvString,
    pub l2xl: PvString,
    pub l2yl: PvString,
    pub l2zl: PvString,

    // --- Motor low limit values ---
    pub l0x: f64,
    pub l0y: f64,
    pub l1y: f64,
    pub l2x: f64,
    pub l2y: f64,
    pub l2z: f64,

    // --- Control fields ---
    pub init: i16,
    pub zero: i16,
    pub sync: i16,
    pub read: i16,
    #[field(hand, get = Self::get_set, put = Self::put_set)]
    pub set: SetMode,
    pub sset: i16,
    pub suse: i16,
    pub lvio: i16,

    // --- Display ---
    pub legu: PvString,
    pub aegu: PvString,
    pub prec: i16,
    pub mmap: u32,
    #[field(hand, get = Self::get_geom, put = Self::put_geom)]
    pub geom: Geometry,
    pub torad: f64,
    #[field(hand, get = Self::get_aunit, put = Self::put_aunit)]
    pub aunit: AngleUnit,

    // --- Internal: pivot points ---
    #[field(hand, get = Self::get_pp0, put = Self::put_pp0)]
    pp0: [f64; 3],
    #[field(hand, get = Self::get_pp1, put = Self::put_pp1)]
    pp1: [f64; 3],
    #[field(hand, get = Self::get_pp2, put = Self::put_pp2)]
    pp2: [f64; 3],
    #[field(hand, get = Self::get_ppo0, put = Self::put_ppo0)]
    ppo0: [f64; 3],
    #[field(hand, get = Self::get_ppo1, put = Self::put_ppo1)]
    ppo1: [f64; 3],
    #[field(hand, get = Self::get_ppo2, put = Self::put_ppo2)]
    ppo2: [f64; 3],

    // --- Internal: rotation matrix (user→motor) and inverse ---
    #[field(hand, get = Self::get_a, put = Self::put_a)]
    a: [[f64; 3]; 3],
    #[field(hand, get = Self::get_b, put = Self::put_b)]
    b: [[f64; 3]; 3],

    // --- Internal: link status ---
    #[state]
    lnk_stat: [LinkStatus; 6],

    // --- Internal: resolved kind of every link in `CHECKED_LINKS` ---
    // Written only from a framework resolution (`set_resolved_out_target` per
    // cycle, `seed_link_kinds` at init); `check_links` is its only reader.
    #[state]
    link_kinds: [[LinkKind; 6]; 7],

    // --- Internal: this record's name and database handle ---
    #[state]
    async_ctx: Option<(epics_base_rs::types::RecordName, AsyncDbHandle)>,

    // --- Internal: previous angle unit (for conversion) ---
    #[state]
    curr_aunit: AngleUnit,

    /// YANG as the put in progress found it; `None` for a put that found the
    /// record active, from which nothing is derived.
    #[state]
    put_from_yang: Option<f64>,

    /// The literal posts `special()` and `process()` made, a bit per
    /// [`SPECIAL_POSTS`] row; the put or the `monitor()` that follows drains
    /// them.
    #[state]
    special_posts: u64,

    /// [`TableRecord::monitored`] and LVIO as `process()` found them, C's
    /// `SaveRecordValues` (tableRecord.c:440).
    #[state]
    entry: [[f64; 6]; 13],
    #[state]
    entry_lvio: i16,

    // --- Internal: where the cycle resumes after its link-stage read ---
    #[state]
    resume: Resume,

    /// The speeds still to be put back, each until a move does it.
    #[state]
    speeds_left: [Option<SpeedLeft>; 6],

    // --- Internal: where init pass 1 resumes after its read ---
    #[state]
    init_at: InitAt,
}

/// The `dbGetLink` C `init_record` pass 1 (`tableRecord.c:383-403`) has in
/// flight: the framework makes each read the pass names, and
/// [`Record::init_record_step`] picks the pass up again here.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum InitAt {
    /// No read in flight.
    #[default]
    Idle,
    /// `GetReadback`'s read of axis `i` (`:1101-1108`).
    Readback(usize),
    /// `ReadEncoders`' read of axis `i` (`:1125-1132`).
    Encoder(usize),
    /// `GetMotorLimits`' read `k`, [`limit_read`]'s (`:1020-1031`).
    Limit(usize),
}

/// The read or put a cycle has in flight: C's `process()` reads and puts its
/// links inline, the port in the link stage, one at a time, and picks the
/// cycle up again from [`Record::link_read_result`] or
/// [`Record::set_out_link_write_status`] at step `at` of `stage`'s loop.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Resume {
    stage: Stage,
    at: usize,
}

/// A loop of `dbGetLink`s or `dbPutLink`s C's `process()` makes. Each returns
/// at its first failure, leaving the later axes as they were, but `Limits`,
/// `Speeds` and the speeds a `Move` puts back.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Stage {
    /// No read in flight.
    #[default]
    Idle,
    /// `GetMotorLimits` (`tableRecord.c:442`), ahead of every branch: step
    /// `at` is [`limit_read`]'s, and a failed one zeroes its limit (`:1026`,
    /// `:1031`).
    Limits,
    /// `GetReadback` ahead of SYNC's or INIT's branch (`tableRecord.c:461`,
    /// `:494`), which runs after it.
    Branch { init: bool },
    /// `SaveMotorSpeeds` (`:536`) into `saved`, then the move from the motor
    /// positions `sm` the cycle started at.
    Speeds {
        sm: [f64; 6],
        saved: [Option<f64>; 6],
    },
    /// The move's `dbPutLink`s, one per step `at`: `ProcessOutputLinks`'s
    /// speeds (0-5) and drives (6-11), then `RestoreMotorSpeeds`'s saved
    /// speeds (12-17) (`tableRecord.c:573-574`).
    Move(Move),
    /// The closing `GetReadback` (`:587`).
    Readbacks,
    /// The closing `ReadEncoders` (`:591`).
    Encoders,
}

/// [`Stage::Move`]'s: the speeds read, the motors' own ones to put back, the
/// axes that move, and the ones whose speed first failed to go back. A motor
/// whose speed was not read gets none, where C puts what its stack held
/// (`tableRecord.c:419`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Move {
    read: [Option<f64>; 6],
    own: [Option<f64>; 6],
    mask: u8,
    left: u8,
}

/// A motor's own speed that could not be put back, and the ones the motor may
/// be left at: what it had, and the move's.
#[derive(Clone, Copy, Debug, PartialEq)]
struct SpeedLeft {
    own: f64,
    at: [f64; 2],
}

impl SpeedLeft {
    /// The own speed of the motor that reads `read`, which is somebody's new
    /// one unless the table left it there. As `f32`: the target may be one.
    fn own(self, read: f64) -> f64 {
        match self.at.iter().any(|&at| at as f32 == read as f32) {
            true => self.own,
            false => read,
        }
    }
}

impl Default for TableRecord {
    fn default() -> Self {
        Self {
            vers: VERSION,
            val: 0.0,
            lx: 0.0,
            lz: 0.0,
            sx: 0.0,
            sy: 0.0,
            sz: 0.0,
            rx: 0.0,
            ry: 0.0,
            rz: 0.0,
            yang: 0.0,
            ax: 0.0,
            ay: 0.0,
            az: 0.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            ax0: 0.0,
            ay0: 0.0,
            az0: 0.0,
            x0: 0.0,
            y0: 0.0,
            z0: 0.0,
            axl: 0.0,
            ayl: 0.0,
            azl: 0.0,
            xl: 0.0,
            yl: 0.0,
            zl: 0.0,
            axrb: 0.0,
            ayrb: 0.0,
            azrb: 0.0,
            xrb: 0.0,
            yrb: 0.0,
            zrb: 0.0,
            eax: 0.0,
            eay: 0.0,
            eaz: 0.0,
            ex: 0.0,
            ey: 0.0,
            ez: 0.0,
            hlax: 0.0,
            hlay: 0.0,
            hlaz: 0.0,
            hlx: 0.0,
            hly: 0.0,
            hlz: 0.0,
            llax: 0.0,
            llay: 0.0,
            llaz: 0.0,
            llx: 0.0,
            lly: 0.0,
            llz: 0.0,
            uhax: 0.0,
            uhay: 0.0,
            uhaz: 0.0,
            uhx: 0.0,
            uhy: 0.0,
            uhz: 0.0,
            ulax: 0.0,
            ulay: 0.0,
            ulaz: 0.0,
            ulx: 0.0,
            uly: 0.0,
            ulz: 0.0,
            uhaxr: 0.0,
            uhayr: 0.0,
            uhazr: 0.0,
            uhxr: 0.0,
            uhyr: 0.0,
            uhzr: 0.0,
            ulaxr: 0.0,
            ulayr: 0.0,
            ulazr: 0.0,
            ulxr: 0.0,
            ulyr: 0.0,
            ulzr: 0.0,
            m0xl: PvString::new(),
            m0yl: PvString::new(),
            m1yl: PvString::new(),
            m2xl: PvString::new(),
            m2yl: PvString::new(),
            m2zl: PvString::new(),
            m0x: 0.0,
            m0y: 0.0,
            m1y: 0.0,
            m2x: 0.0,
            m2y: 0.0,
            m2z: 0.0,
            r0xi: PvString::new(),
            r0yi: PvString::new(),
            r1yi: PvString::new(),
            r2xi: PvString::new(),
            r2yi: PvString::new(),
            r2zi: PvString::new(),
            r0x: 0.0,
            r0y: 0.0,
            r1y: 0.0,
            r2x: 0.0,
            r2y: 0.0,
            r2z: 0.0,
            e0xi: PvString::new(),
            e0yi: PvString::new(),
            e1yi: PvString::new(),
            e2xi: PvString::new(),
            e2yi: PvString::new(),
            e2zi: PvString::new(),
            e0x: 0.0,
            e0y: 0.0,
            e1y: 0.0,
            e2x: 0.0,
            e2y: 0.0,
            e2z: 0.0,
            v0xl: PvString::new(),
            v0yl: PvString::new(),
            v1yl: PvString::new(),
            v2xl: PvString::new(),
            v2yl: PvString::new(),
            v2zl: PvString::new(),
            v0x: 0.0,
            v0y: 0.0,
            v1y: 0.0,
            v2x: 0.0,
            v2y: 0.0,
            v2z: 0.0,
            v0xi: PvString::new(),
            v0yi: PvString::new(),
            v1yi: PvString::new(),
            v2xi: PvString::new(),
            v2yi: PvString::new(),
            v2zi: PvString::new(),
            h0xl: PvString::new(),
            h0yl: PvString::new(),
            h1yl: PvString::new(),
            h2xl: PvString::new(),
            h2yl: PvString::new(),
            h2zl: PvString::new(),
            h0x: 0.0,
            h0y: 0.0,
            h1y: 0.0,
            h2x: 0.0,
            h2y: 0.0,
            h2z: 0.0,
            l0xl: PvString::new(),
            l0yl: PvString::new(),
            l1yl: PvString::new(),
            l2xl: PvString::new(),
            l2yl: PvString::new(),
            l2zl: PvString::new(),
            l0x: 0.0,
            l0y: 0.0,
            l1y: 0.0,
            l2x: 0.0,
            l2y: 0.0,
            l2z: 0.0,
            init: 0,
            zero: 0,
            sync: 0,
            read: 0,
            set: SetMode::Use,
            sset: 0,
            suse: 0,
            lvio: 0,
            legu: PvString::new(),
            aegu: "degrees".into(),
            prec: 0,
            mmap: 0,
            geom: Geometry::Sri,
            torad: D2R,
            aunit: AngleUnit::Degrees,
            pp0: [0.0; 3],
            pp1: [0.0; 3],
            pp2: [0.0; 3],
            ppo0: [0.0; 3],
            ppo1: [0.0; 3],
            ppo2: [0.0; 3],
            a: [[0.0; 3]; 3],
            b: [[0.0; 3]; 3],
            lnk_stat: [LinkStatus::default(); 6],
            link_kinds: [[LinkKind::Constant; 6]; 7],
            async_ctx: None,
            curr_aunit: AngleUnit::Degrees,
            put_from_yang: None,
            special_posts: 0,
            entry: [[0.0; 6]; 13],
            entry_lvio: 0,
            resume: Resume::default(),
            speeds_left: [None; 6],
            init_at: InitAt::default(),
        }
    }
}

// ===========================================================================
// Helper: array access for the 6-element user/motor fields
// ===========================================================================

#[allow(dead_code)]
impl TableRecord {
    /// Get the 6-element user drive array [ax, ay, az, x, y, z].
    fn user_drive(&self) -> [f64; 6] {
        [self.ax, self.ay, self.az, self.x, self.y, self.z]
    }

    fn set_user_drive(&mut self, u: &[f64; 6]) {
        self.ax = u[0];
        self.ay = u[1];
        self.az = u[2];
        self.x = u[3];
        self.y = u[4];
        self.z = u[5];
    }

    fn user_offset(&self) -> [f64; 6] {
        [self.ax0, self.ay0, self.az0, self.x0, self.y0, self.z0]
    }

    fn set_user_offset(&mut self, o: &[f64; 6]) {
        self.ax0 = o[0];
        self.ay0 = o[1];
        self.az0 = o[2];
        self.x0 = o[3];
        self.y0 = o[4];
        self.z0 = o[5];
    }

    fn user_last(&self) -> [f64; 6] {
        [self.axl, self.ayl, self.azl, self.xl, self.yl, self.zl]
    }

    fn set_user_last(&mut self, l: &[f64; 6]) {
        self.axl = l[0];
        self.ayl = l[1];
        self.azl = l[2];
        self.xl = l[3];
        self.yl = l[4];
        self.zl = l[5];
    }

    fn user_readback(&self) -> [f64; 6] {
        [
            self.axrb, self.ayrb, self.azrb, self.xrb, self.yrb, self.zrb,
        ]
    }

    fn set_user_readback(&mut self, rb: &[f64; 6]) {
        self.axrb = rb[0];
        self.ayrb = rb[1];
        self.azrb = rb[2];
        self.xrb = rb[3];
        self.yrb = rb[4];
        self.zrb = rb[5];
    }

    fn encoder_user(&self) -> [f64; 6] {
        [self.eax, self.eay, self.eaz, self.ex, self.ey, self.ez]
    }

    fn set_encoder_user(&mut self, eu: &[f64; 6]) {
        self.eax = eu[0];
        self.eay = eu[1];
        self.eaz = eu[2];
        self.ex = eu[3];
        self.ey = eu[4];
        self.ez = eu[5];
    }

    fn motor_drive(&self) -> [f64; 6] {
        [self.m0x, self.m0y, self.m1y, self.m2x, self.m2y, self.m2z]
    }

    fn set_motor_drive(&mut self, m: &[f64; 6]) {
        self.m0x = m[0];
        self.m0y = m[1];
        self.m1y = m[2];
        self.m2x = m[3];
        self.m2y = m[4];
        self.m2z = m[5];
    }

    fn motor_readback(&self) -> [f64; 6] {
        [self.r0x, self.r0y, self.r1y, self.r2x, self.r2y, self.r2z]
    }

    fn set_motor_readback(&mut self, r: &[f64; 6]) {
        self.r0x = r[0];
        self.r0y = r[1];
        self.r1y = r[2];
        self.r2x = r[3];
        self.r2y = r[4];
        self.r2z = r[5];
    }

    fn encoder_motor(&self) -> [f64; 6] {
        [self.e0x, self.e0y, self.e1y, self.e2x, self.e2y, self.e2z]
    }

    /// C `monitor()`'s compares against the saved record, in its order.
    fn moved_since_entry(&self, mut post: impl FnMut(epics_base_rs::server::record::FieldIx)) {
        let now = self.monitored();
        for i in 0..6 {
            for (group, (entry, now)) in self.entry.iter().zip(&now).enumerate() {
                if entry[i] != now[i] {
                    post(MONITORED[group * 6 + i]);
                }
            }
        }
        if self.entry_lvio != self.lvio {
            post(MONITORED[78]);
        }
    }

    /// The arrays C `monitor()` compares, in [`MONITOR_FIELDS`] order.
    fn monitored(&self) -> [[f64; 6]; 13] {
        [
            self.user_drive(),
            self.user_readback(),
            self.calc_hi_limit(),
            self.calc_lo_limit(),
            self.motor_drive(),
            self.encoder_motor(),
            self.encoder_user(),
            self.user_offset(),
            self.user_last(),
            self.user_hi_abs(),
            self.user_hi_rel(),
            self.user_lo_abs(),
            self.user_lo_rel(),
        ]
    }

    fn set_encoder_motor(&mut self, e: &[f64; 6]) {
        self.e0x = e[0];
        self.e0y = e[1];
        self.e1y = e[2];
        self.e2x = e[3];
        self.e2y = e[4];
        self.e2z = e[5];
    }

    fn speed_val(&self) -> [f64; 6] {
        [self.v0x, self.v0y, self.v1y, self.v2x, self.v2y, self.v2z]
    }

    fn set_speed_val(&mut self, v: &[f64; 6]) {
        self.v0x = v[0];
        self.v0y = v[1];
        self.v1y = v[2];
        self.v2x = v[3];
        self.v2y = v[4];
        self.v2z = v[5];
    }

    fn hi_motor_limit(&self) -> [f64; 6] {
        [self.h0x, self.h0y, self.h1y, self.h2x, self.h2y, self.h2z]
    }

    fn set_hi_motor_limit(&mut self, h: &[f64; 6]) {
        self.h0x = h[0];
        self.h0y = h[1];
        self.h1y = h[2];
        self.h2x = h[3];
        self.h2y = h[4];
        self.h2z = h[5];
    }

    fn lo_motor_limit(&self) -> [f64; 6] {
        [self.l0x, self.l0y, self.l1y, self.l2x, self.l2y, self.l2z]
    }

    fn set_lo_motor_limit(&mut self, l: &[f64; 6]) {
        self.l0x = l[0];
        self.l0y = l[1];
        self.l1y = l[2];
        self.l2x = l[3];
        self.l2y = l[4];
        self.l2z = l[5];
    }

    fn user_hi_abs(&self) -> [f64; 6] {
        [
            self.uhax, self.uhay, self.uhaz, self.uhx, self.uhy, self.uhz,
        ]
    }

    fn set_user_hi_abs(&mut self, u: &[f64; 6]) {
        self.uhax = u[0];
        self.uhay = u[1];
        self.uhaz = u[2];
        self.uhx = u[3];
        self.uhy = u[4];
        self.uhz = u[5];
    }

    fn user_lo_abs(&self) -> [f64; 6] {
        [
            self.ulax, self.ulay, self.ulaz, self.ulx, self.uly, self.ulz,
        ]
    }

    fn set_user_lo_abs(&mut self, u: &[f64; 6]) {
        self.ulax = u[0];
        self.ulay = u[1];
        self.ulaz = u[2];
        self.ulx = u[3];
        self.uly = u[4];
        self.ulz = u[5];
    }

    fn user_hi_rel(&self) -> [f64; 6] {
        [
            self.uhaxr, self.uhayr, self.uhazr, self.uhxr, self.uhyr, self.uhzr,
        ]
    }

    fn set_user_hi_rel(&mut self, u: &[f64; 6]) {
        self.uhaxr = u[0];
        self.uhayr = u[1];
        self.uhazr = u[2];
        self.uhxr = u[3];
        self.uhyr = u[4];
        self.uhzr = u[5];
    }

    fn user_lo_rel(&self) -> [f64; 6] {
        [
            self.ulaxr, self.ulayr, self.ulazr, self.ulxr, self.ulyr, self.ulzr,
        ]
    }

    fn set_user_lo_rel(&mut self, u: &[f64; 6]) {
        self.ulaxr = u[0];
        self.ulayr = u[1];
        self.ulazr = u[2];
        self.ulxr = u[3];
        self.ulyr = u[4];
        self.ulzr = u[5];
    }

    fn calc_hi_limit(&self) -> [f64; 6] {
        [
            self.hlax, self.hlay, self.hlaz, self.hlx, self.hly, self.hlz,
        ]
    }

    fn set_calc_hi_limit(&mut self, h: &[f64; 6]) {
        self.hlax = h[0];
        self.hlay = h[1];
        self.hlaz = h[2];
        self.hlx = h[3];
        self.hly = h[4];
        self.hlz = h[5];
    }

    fn calc_lo_limit(&self) -> [f64; 6] {
        [
            self.llax, self.llay, self.llaz, self.llx, self.lly, self.llz,
        ]
    }

    fn set_calc_lo_limit(&mut self, l: &[f64; 6]) {
        self.llax = l[0];
        self.llay = l[1];
        self.llaz = l[2];
        self.llx = l[3];
        self.lly = l[4];
        self.llz = l[5];
    }
}

// ===========================================================================
// Core geometry/math — pure functions
// ===========================================================================

/// Initialize pivot-point vectors and inverse matrix based on geometry.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn init_geometry(
    geom: Geometry,
    lx: f64,
    lz: f64,
    sx: f64,
    sy: f64,
    sz: f64,
    rx: f64,
    ry: f64,
    rz: f64,
) -> (
    [f64; 3],
    [f64; 3],
    [f64; 3],
    [f64; 3],
    [f64; 3],
    [f64; 3],
    [[f64; 3]; 3],
) {
    let fx = rx + sx;
    let fy = ry + sy;
    let fz = rz + sz;

    let (pp0, pp1, pp2) = match geom {
        Geometry::Geocars => (
            [-fx, -fy, lz / 2.0 - fz],
            [lx - fx, -fy, lz - fz],
            [lx - fx, -fy, -fz],
        ),
        Geometry::Newport => (
            [lx - fx, -fy, -fz],
            [-fx, -fy, lz / 2.0 - fz],
            [lx - fx, -fy, lz - fz],
        ),
        Geometry::Pnc => (
            [-fx, -fy, -fz],
            [lx - fx, -fy, -fz],
            [lx / 2.0 - fx, -fy, lz - fz],
        ),
        Geometry::Sri => (
            [lx - fx, -fy, -fz],
            [-fx, -fy, -fz],
            [lx / 2.0 - fx, -fy, lz - fz],
        ),
    };

    let ppo0 = pp0;
    let ppo1 = pp1;
    let ppo2 = pp2;

    // Build matrix from vectors in the space spanned by pivot-point vectors
    let av = ppo1[X] - ppo0[X];
    let bv = ppo1[Y] - ppo0[Y];
    let cv = ppo1[Z] - ppo0[Z];
    let dv = ppo2[X] - ppo1[X];
    let ev = ppo2[Y] - ppo1[Y];
    let fv = ppo2[Z] - ppo1[Z];
    let gv = bv * fv - cv * ev;
    let hv = cv * dv - av * fv;
    let iv = av * ev - bv * dv;

    // Inverse matrix
    let det = av * (ev * iv - hv * fv) + bv * (fv * gv - iv * dv) + cv * (dv * hv - gv * ev);

    let bb = [
        [
            (ev * iv - fv * hv) / det,
            (cv * hv - bv * iv) / det,
            (bv * fv - cv * ev) / det,
        ],
        [
            (fv * gv - dv * iv) / det,
            (av * iv - cv * gv) / det,
            (cv * dv - av * fv) / det,
        ],
        [
            (dv * hv - ev * gv) / det,
            (bv * gv - av * hv) / det,
            (av * ev - bv * dv) / det,
        ],
    ];

    (pp0, pp1, pp2, ppo0, ppo1, ppo2, bb)
}

/// Build the 3x3 rotation matrix from user angles (in user units).
fn make_rotation_matrix(torad: f64, u: &[f64; 6]) -> [[f64; 3]; 3] {
    let cx = (torad * u[AX_6]).cos();
    let sx = (torad * u[AX_6]).sin();
    let cy = (torad * u[AY_6]).cos();
    let sy = (torad * u[AY_6]).sin();
    let cz = (torad * u[AZ_6]).cos();
    let sz = (torad * u[AZ_6]).sin();

    [
        [cy * cz, cy * sz, -sy],
        [sx * sy * cz - cx * sz, sx * sy * sz + cx * cz, sx * cy],
        [cx * sy * cz + sx * sz, cx * sy * sz - sx * cz, cx * cy],
    ]
}

/// Y-axis rotation of a 6-element user vector (rotates X/Z and AX/AZ).
fn rot_y(inp: &[f64; 6], angle: f64) -> [f64; 6] {
    let ca = angle.cos();
    let sa = angle.sin();
    let mut out = *inp;
    out[X_6] = inp[X_6] * ca + inp[Z_6] * sa;
    out[AX_6] = inp[AX_6] * ca + inp[AZ_6] * sa;
    out[Z_6] = inp[X_6] * (-sa) + inp[Z_6] * ca;
    out[AZ_6] = inp[AX_6] * (-sa) + inp[AZ_6] * ca;
    out[Y_6] = inp[Y_6];
    out[AY_6] = inp[AY_6];
    out
}

/// Convert from lab coordinates to local table coordinates.
fn lab_to_local(yang: f64, lab: &[f64; 6]) -> [f64; 6] {
    rot_y(lab, yang * D2R)
}

/// Convert from local table coordinates to lab coordinates.
fn local_to_lab(yang: f64, local: &[f64; 6]) -> [f64; 6] {
    rot_y(local, -yang * D2R)
}

/// Naive motor-to-pivot-point-vector mapping.  For non-Newport geometries this
/// gives the directly measurable components; the rest must be solved for.
/// For Newport, this requires a pre-computed rotation matrix.
fn naive_motor_to_pivot_point_vector(
    geom: Geometry,
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &[[f64; 3]; 3],
    m: &[f64; 6],
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    match geom {
        Geometry::Sri | Geometry::Pnc | Geometry::Geocars => {
            let q0 = [
                ppo0[X] + m[M0X],
                ppo0[Y] + m[M0Y],
                0.0, /* to be solved */
            ];
            let q1 = [
                0.0, /* to be solved */
                ppo1[Y] + m[M1Y],
                0.0, /* to be solved */
            ];
            let q2 = [ppo2[X] + m[M2X], ppo2[Y] + m[M2Y], ppo2[Z] + m[M2Z]];
            (q0, q1, q2)
        }
        Geometry::Newport => {
            let norm = [a[X][Y], a[Y][Y], a[Z][Y]];
            let q0 = [
                ppo0[X] + m[M0X] + norm[X] * m[M0Y],
                ppo0[Y] + norm[Y] * m[M0Y],
                0.0, // to be calculated
            ];
            let q1 = [
                0.0, // to be calculated
                ppo1[Y] + norm[Y] * m[M1Y],
                0.0, // to be calculated
            ];
            let q2 = [
                ppo2[X] + m[M2X] + norm[X] * m[M2Y],
                ppo2[Y] + norm[Y] * m[M2Y],
                ppo2[Z] + m[M2Z] + norm[Z] * m[M2Y],
            ];
            (q0, q1, q2)
        }
    }
}

/// Full motor-to-pivot-point-vector with constraint solving.
/// Used for SRI, GEOCARS, PNC (not Newport).
fn motor_to_pivot_point_vector(
    geom: Geometry,
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &[[f64; 3]; 3],
    m: &[f64; 6],
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let (mut q0, mut q1, q2) = naive_motor_to_pivot_point_vector(geom, ppo0, ppo1, ppo2, a, m);

    // Solve q0[Z] from |q0-q2| == |p0-p2|
    let d0x = ppo2[X] - ppo0[X];
    let d0y = ppo2[Y] - ppo0[Y];
    let d0z = ppo2[Z] - ppo0[Z];
    let dx = q2[X] - q0[X];
    let dy = q2[Y] - q0[Y];

    let dist_sq = d0x * d0x + d0y * d0y + d0z * d0z - (dx * dx + dy * dy);
    let dist = dist_sq.max(0.0).sqrt();

    q0[Z] = match geom {
        Geometry::Geocars => q2[Z] + dist, // root where q2[Z] < q0[Z]
        _ => q2[Z] - dist,                 // root where q2[Z] > q0[Z]
    };

    // Solve q1[X] and q1[Z] from:
    //   (q1-q0).(q2-q0) == (p1-p0).(p2-p0)
    //   |q1-q0| == |p1-p0|
    let mut p10p20: f64 = 0.0;
    for i in X..=Z {
        p10p20 += (ppo1[i] - ppo0[i]) * (ppo2[i] - ppo0[i]);
    }

    let s = -(q0[Z] - q2[Z]) / (q0[X] - q2[X]);
    let t = (-p10p20
        + q0[X] * (q0[X] - q2[X])
        + (q0[Y] - q1[Y]) * (q0[Y] - q2[Y])
        + q0[Z] * (q0[Z] - q2[Z]))
        / (q0[X] - q2[X]);

    let mut p10p10: f64 = 0.0;
    for i in X..=Z {
        p10p10 += (ppo1[i] - ppo0[i]) * (ppo1[i] - ppo0[i]);
    }

    let discriminant = (2.0 * s * t - 2.0 * s * q0[X] - 2.0 * q0[Z]).powi(2)
        - 4.0
            * (1.0 + s * s)
            * (t * t - p10p10 - 2.0 * t * q0[X] + q0[X] * q0[X] + q0[Y] * q0[Y] + q0[Z] * q0[Z]
                - 2.0 * q0[Y] * q1[Y]
                + q1[Y] * q1[Y]);
    let alpha = discriminant.max(0.0).sqrt();

    let denom = 2.0 * (1.0 + s * s);
    let q1z_p = (-2.0 * s * t + 2.0 * s * q0[X] + 2.0 * q0[Z] + alpha) / denom;
    let q1z_m = (-2.0 * s * t + 2.0 * s * q0[X] + 2.0 * q0[Z] - alpha) / denom;

    // Take root representing smaller motion
    q1[Z] = if (q1z_p - ppo1[Z]).abs() > (q1z_m - ppo1[Z]).abs() {
        q1z_m
    } else {
        q1z_p
    };
    q1[X] = s * q1[Z] + t;

    (q0, q1, q2)
}

/// Extract local user angles from pivot-point vectors.
/// Used for SRI, GEOCARS, PNC geometries.
fn pivot_point_vector_to_local_user_angles(
    bb: &[[f64; 3]; 3],
    torad: f64,
    q0: &[f64; 3],
    q1: &[f64; 3],
    q2: &[f64; 3],
) -> [f64; 6] {
    let av = q1[X] - q0[X];
    let bv = q1[Y] - q0[Y];
    let cv = q1[Z] - q0[Z];
    let dv = q2[X] - q1[X];
    let ev = q2[Y] - q1[Y];
    let fv = q2[Z] - q1[Z];
    let gv = bv * fv - cv * ev;
    let hv = cv * dv - av * fv;
    let _iv = av * ev - bv * dv;

    // Rotated y axis (jp)
    let jp_x = bb[1][0] * av + bb[1][1] * dv + bb[1][2] * gv;
    // Rotated z axis (kp)
    let kp_x = bb[2][0] * av + bb[2][1] * dv + bb[2][2] * gv;
    let kp_y = bb[2][0] * bv + bb[2][1] * ev + bb[2][2] * hv;

    // Farther past 1 than a rounding, the motors stand where no table can:
    // that stays NaN.
    let mut sin_ay = -kp_x;
    if (1.0..=1.0 + ROUNDING).contains(&sin_ay.abs()) {
        sin_ay = sin_ay.signum();
    }

    let mut u = [0.0f64; 6];
    u[AY_6] = sin_ay.asin();
    let cos_ay = u[AY_6].cos();
    if cos_ay.abs() > SMALL {
        u[AX_6] = (kp_y / cos_ay).clamp(-1.0, 1.0).asin() / torad;
        u[AZ_6] = (jp_x / cos_ay).clamp(-1.0, 1.0).asin() / torad;
    }
    u[AY_6] /= torad;
    u
}

/// Newport-specific: extract angles from motor positions using
/// Mathematica-derived formulas.
fn motor_to_local_user_angles(
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    torad: f64,
    m: &[f64; 6],
) -> [f64; 6] {
    let p0x = ppo0[X];
    let p0y = ppo0[Y];
    let p0z = ppo0[Z];
    let p1x = ppo1[X];
    let p1y = ppo1[Y];
    let p1z = ppo1[Z];
    let p2x = ppo2[X];
    let p2y = ppo2[Y];
    let p2z = ppo2[Z];
    let p10x = p1x - p0x;
    let p10y = p1y - p0y;
    let p10z = p1z - p0z;
    let p20x = p2x - p0x;
    let p20y = p2y - p0y;
    let p20z = p2z - p0z;
    let p02x = p0x - p2x;
    let p02y = p0y - p2y;
    let p02z = p0z - p2z;
    let p02x_2 = p02x * p02x;
    let p02y_2 = p02y * p02y;
    let p02z_2 = p02z * p02z;

    let l0 = m[M0Y];
    let _l1 = m[M1Y];
    let _l2 = m[M2Y];
    let l10 = m[M1Y] - m[M0Y];
    let l20 = m[M2Y] - m[M0Y];
    let l02 = m[M0Y] - m[M2Y];
    let l02_2 = l02 * l02;

    let n0x = m[M0X];
    let n2x = m[M2X];
    let n02x = n0x - n2x;
    let n02x_2 = n02x * n02x;

    // Normal vector to table
    let npx = p10y * p20z - p10z * p20y - p20z * l10 + p10z * l20;
    let npy = p10z * p20x - p10x * p20z;
    let npz = p10x * p20y - p10y * p20x + p20x * l10 - p10x * l20;

    let ryy = npy / (npx * npx + npy * npy + npz * npz).sqrt();
    let ryy_2 = ryy * ryy;

    // Determinant for Mathematica solutions
    let det_base = p0z * (p1x - p2x) + p1z * p2x - p1x * p2z + p0x * (-p1z + p2z);

    let ryx = (p1z * p2y - p1y * p2z + p0y * (p1z - p2z) * (-1.0 + ryy)
        - (p1z * (l0 - _l2 + p2y) - (l0 - _l1 + p1y) * p2z) * ryy
        + p0z * (p1y - p2y + (_l1 - _l2 - p1y + p2y) * ryy))
        / det_base;
    let ryx_2 = ryx * ryx;

    let ryz = (p1y * p2x - p1x * p2y - p0y * (p1x - p2x) * (-1.0 + ryy)
        + (l0 * p1x - _l2 * p1x - l0 * p2x + _l1 * p2x - p1y * p2x + p1x * p2y) * ryy
        + p0x * (-p1y + p2y + (-_l1 + _l2 + p1y - p2y) * ryy))
        / det_base;
    let ryz_2 = ryz * ryz;

    let mut u = [0.0f64; 6];
    u[Y_6] = (-(p0x * p1z * p2y) + p0x * p1y * p2z
        - p0y * (p1z * p2x - p1x * p2z) * (-1.0 + ryy)
        - _l2 * p0x * p1z * ryy
        + l0 * p1z * p2x * ryy
        + p0x * p1z * p2y * ryy
        + _l1 * p0x * p2z * ryy
        - l0 * p1x * p2z * ryy
        - p0x * p1y * p2z * ryy
        + p0z
            * (p1y * p2x * (-1.0 + ryy) - (_l1 * p2x + p1x * p2y) * ryy + p1x * (p2y + _l2 * ryy)))
        / det_base;

    // Solve for Rxx, Rxy, Rxz using rotation-matrix identities
    let a_coef = (n02x + p02x)
        * (l02 * ryx * ryy - p02y * ryx * ryy - p02z * ryx * ryz + p02x * (ryy_2 + ryz_2));

    let b_coef = -p02x_2 * ryx_2 + p02y_2 * ryx_2 + p02z_2 * ryx_2 - 2.0 * p02x * p02y * ryx * ryy
        + p02z_2 * ryy_2
        - 2.0 * p02z * (p02x * ryx + p02y * ryy) * ryz
        + p02y_2 * ryz_2
        + l02_2 * (ryx_2 + ryz_2)
        - n02x_2 * (ryx_2 + ryy_2 + ryz_2)
        - 2.0 * n02x * p02x * (ryx_2 + ryy_2 + ryz_2)
        - 2.0 * l02 * (-ryy * (p02x * ryx + p02z * ryz) + p02y * (ryx_2 + ryz_2));

    let c_coef = l02_2 * ryx_2 - 2.0 * l02 * p02y * ryx_2
        + p02y_2 * ryx_2
        + p02z_2 * ryx_2
        + 2.0 * l02 * p02x * ryx * ryy
        - 2.0 * p02x * p02y * ryx * ryy
        + p02x_2 * ryy_2
        + p02z_2 * ryy_2
        - 2.0 * p02z * (p02x * ryx + (-l02 + p02y) * ryy) * ryz
        + (p02x_2 + (l02 - p02y) * (l02 - p02y)) * ryz_2;

    let sqrt_b = b_coef.max(0.0).sqrt();

    let rxx_1 = (a_coef - (p02z * ryy + (l02 - p02y) * ryz) * sqrt_b) / c_coef;
    let rxx_2 = (a_coef + (p02z * ryy + (l02 - p02y) * ryz) * sqrt_b) / c_coef;
    let rxx = if (rxx_2 - 1.0).abs() < (rxx_1 - 1.0).abs() {
        rxx_2
    } else {
        rxx_1
    };

    let a2 = (n02x + p02x) * (p02z * (ryx_2 + ryy_2) - (p02x * ryx + (-l02 + p02y) * ryy) * ryz);
    let rxz = (a2 + (l02 * ryx - p02y * ryx + p02x * ryy) * sqrt_b) / c_coef;

    let a3 = -(n02x + p02x)
        * (ryx * (l02 * ryx - p02y * ryx + p02x * ryy) + p02z * ryy * ryz + (l02 - p02y) * ryz_2);
    let rxy_1 = (a3 + (p02z * ryx - p02x * ryz) * sqrt_b) / c_coef;
    let rxy_2 = (a3 - (p02z * ryx - p02x * ryz) * sqrt_b) / c_coef;
    let tmp1 = (1.0 - (rxx * rxx + rxz * rxz)).max(0.0).sqrt();
    let rxy = if (rxy_1.abs() - tmp1).abs() - (rxy_2.abs() - tmp1).abs() > 1.0e-6
        && (rxy_2.abs() - tmp1).abs() < (rxy_1.abs() - tmp1).abs()
    {
        rxy_2
    } else {
        rxy_1
    };

    u[AY_6] = (-rxz).clamp(-1.0, 1.0).asin();
    let cos_ay = u[AY_6].cos();
    if cos_ay.abs() > SMALL {
        u[AX_6] = (ryz / cos_ay).clamp(-1.0, 1.0).asin() / torad;
        u[AZ_6] = (rxy / cos_ay).clamp(-1.0, 1.0).asin() / torad;
    }
    u[AY_6] /= torad;
    u
}

/// Full motor-to-user conversion.  Returns user coordinates in lab frame,
/// with offsets subtracted.
#[allow(clippy::too_many_arguments)]
fn motor_to_user(
    geom: Geometry,
    torad: f64,
    yang: f64,
    pp0: &mut [f64; 3],
    pp1: &mut [f64; 3],
    pp2: &mut [f64; 3],
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &mut [[f64; 3]; 3],
    b: &[[f64; 3]; 3],
    lnk_stat: &[LinkStatus; 6],
    ax0: &[f64; 6],
    m: &[f64; 6],
) -> [f64; 6] {
    let mut u = match geom {
        Geometry::Sri | Geometry::Geocars | Geometry::Pnc => {
            let (q0, q1, q2) = motor_to_pivot_point_vector(geom, ppo0, ppo1, ppo2, a, m);
            pivot_point_vector_to_local_user_angles(b, torad, &q0, &q1, &q2)
        }
        Geometry::Newport => motor_to_local_user_angles(ppo0, ppo1, ppo2, torad, m),
    };

    // Recover rotation matrix to get translations
    *a = make_rotation_matrix(torad, &u);

    // Rotate pivot points
    let mut rpp0 = [0.0; 3];
    let mut rpp1 = [0.0; 3];
    let mut rpp2 = [0.0; 3];
    for j in X..=Z {
        for k in X..=Z {
            rpp0[j] += ppo0[k] * a[j][k];
            rpp1[j] += ppo1[k] * a[j][k];
            rpp2[j] += ppo2[k] * a[j][k];
        }
    }

    if geom == Geometry::Newport {
        rpp0[Y] += u[Y_6];
        rpp1[Y] += u[Y_6];
        rpp2[Y] += u[Y_6];
    }

    // Compare rotated pivot points with motors to get translations
    let (m_try, u_from_pp) =
        pivot_point_vector_to_motor(geom, ppo0, ppo1, ppo2, a, lnk_stat, &rpp0, &rpp1, &rpp2, &u);

    // Check special case of 5-motor Newport table
    if geom == Geometry::Newport && !lnk_stat[M2X].can_rw_drive {
        u[X_6] = u_from_pp[X_6]; // calculated by PivotPointVectorToMotor
    } else {
        u[X_6] = m[M2X] - m_try[M2X];
    }

    if geom != Geometry::Newport {
        u[Y_6] = m[M2Y] - m_try[M2Y];
    }

    if !lnk_stat[M2Z].can_rw_drive {
        u[Z_6] = u_from_pp[Z_6]; // calculated by PivotPointVectorToMotor
    } else {
        u[Z_6] = m[M2Z] - m_try[M2Z];
    }

    // Convert to lab frame
    u = local_to_lab(yang, &u);

    // Subtract user offsets
    for i in 0..6 {
        u[i] -= ax0[i];
    }

    // Update stored pivot points
    *pp0 = rpp0;
    *pp1 = rpp1;
    *pp2 = rpp2;

    u
}

/// Go from local user coordinates to rotated, translated pivot-point vectors.
fn local_user_to_pivot_point_vector(
    _torad: f64,
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    u: &[f64; 6],
    a: &[[f64; 3]; 3],
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let mut pp0 = [0.0; 3];
    let mut pp1 = [0.0; 3];
    let mut pp2 = [0.0; 3];

    for i in X..=Z {
        let k = i + X_6; // translation index
        for j in X..=Z {
            pp0[i] += ppo0[j] * a[i][j];
            pp1[i] += ppo1[j] * a[i][j];
            pp2[i] += ppo2[j] * a[i][j];
        }
        pp0[i] += u[k];
        pp1[i] += u[k];
        pp2[i] += u[k];
    }

    (pp0, pp1, pp2)
}

/// Calculate motor positions from rotated, translated pivot-point vectors
/// (in local table coordinates).  Enforces constraints from missing motors.
/// Returns (motor_values, user_values_possibly_modified).
#[allow(clippy::too_many_arguments)]
fn pivot_point_vector_to_motor(
    geom: Geometry,
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &[[f64; 3]; 3],
    lnk_stat: &[LinkStatus; 6],
    pp0: &[f64; 3],
    pp1: &[f64; 3],
    pp2: &[f64; 3],
    u: &[f64; 6],
) -> ([f64; 6], [f64; 6]) {
    let mut m = [0.0f64; 6];
    let mut u_out = *u;

    match geom {
        Geometry::Sri | Geometry::Geocars | Geometry::Pnc => {
            m[M0X] = pp0[X] - ppo0[X];
            m[M0Y] = pp0[Y] - ppo0[Y];
            m[M1Y] = pp1[Y] - ppo1[Y];
            m[M2X] = pp2[X] - ppo2[X];
            m[M2Y] = pp2[Y] - ppo2[Y];
            if lnk_stat[M2Z].can_rw_drive {
                m[M2Z] = pp2[Z] - ppo2[Z];
            } else {
                u_out[Z_6] = -(a[Z][X] * ppo2[X] + a[Z][Y] * ppo2[Y] + (a[Z][Z] - 1.0) * ppo2[Z]);
                m[M2Z] = 0.0;
            }
        }
        Geometry::Newport => {
            let norm = [a[X][Y], a[Y][Y], a[Z][Y]];

            m[M0Y] = (pp0[Y] - ppo0[Y]) / norm[Y];
            m[M1Y] = (pp1[Y] - ppo1[Y]) / norm[Y];
            m[M2Y] = (pp2[Y] - ppo2[Y]) / norm[Y];

            m[M2Z] = (pp2[Z] - ppo2[Z]) - norm[Z] * m[M2Y];

            if lnk_stat[M2X].can_rw_drive {
                // 6-motor table
                m[M0X] = (pp0[X] - ppo0[X]) - norm[X] * m[M0Y];
                m[M2X] = (pp2[X] - ppo2[X]) - norm[X] * m[M2Y];
            } else {
                // 5-motor table: x is constrained by missing motor
                u_out[X_6] = -((a[X][X] - 1.0) * ppo2[X] + a[X][Y] * ppo2[Y] + a[X][Z] * ppo2[Z]
                    - norm[X] * m[M2Y]);
                m[M0X] = (a[X][X] - 1.0) * ppo0[X] + a[X][Y] * ppo0[Y] + a[X][Z] * ppo0[Z]
                    - norm[X] * m[M0Y]
                    + u_out[X_6];
                m[M2X] = 0.0;
            }
        }
    }

    (m, u_out)
}

/// Full user-to-motor conversion.
#[allow(clippy::too_many_arguments)]
fn user_to_motor(
    geom: Geometry,
    torad: f64,
    yang: f64,
    pp0: &mut [f64; 3],
    pp1: &mut [f64; 3],
    pp2: &mut [f64; 3],
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &mut [[f64; 3]; 3],
    lnk_stat: &[LinkStatus; 6],
    ax0: &[f64; 6],
    user: &[f64; 6],
) -> [f64; 6] {
    // Get user coordinates into local coordinate system
    let mut u = [0.0f64; 6];
    for i in 0..6 {
        u[i] = user[i] + ax0[i];
    }
    u = lab_to_local(yang, &u);

    *a = make_rotation_matrix(torad, &u);
    let (lpp0, lpp1, lpp2) = local_user_to_pivot_point_vector(torad, ppo0, ppo1, ppo2, &u, a);
    *pp0 = lpp0;
    *pp1 = lpp1;
    *pp2 = lpp2;

    let (m, _u_out) =
        pivot_point_vector_to_motor(geom, ppo0, ppo1, ppo2, a, lnk_stat, pp0, pp1, pp2, &u);
    m
}

/// Zero the table: make current rotation/translation appear as zero.
fn zero_table(
    ax: &mut [f64; 6],
    ax0: &mut [f64; 6],
    axl: &[f64; 6],
    uhax: &[f64; 6],
    ulax: &[f64; 6],
    uhaxr: &mut [f64; 6],
    ulaxr: &mut [f64; 6],
) {
    for i in 0..6 {
        ax[i] = 0.0;
        ax0[i] = axl[i];
        uhaxr[i] = uhax[i] - ax0[i];
        ulaxr[i] = ulax[i] - ax0[i];
    }
}

/// Neville polynomial interpolation (Numerical Recipes).
/// 0-based indexing Rust port.
fn polint(xa: &[f64], ya: &[f64], x: f64) -> Option<(f64, f64)> {
    let n = xa.len().min(NTRAJ);
    if n == 0 {
        return None;
    }
    let mut c = vec![0.0f64; n];
    let mut d = vec![0.0f64; n];

    let mut ns = 0usize;
    let mut dif = (x - xa[0]).abs();

    for i in 0..n {
        let dift = (x - xa[i]).abs();
        if dift < dif {
            ns = i;
            dif = dift;
        }
        c[i] = ya[i];
        d[i] = ya[i];
    }

    // C is 1-based throughout (tableRecord.c:1918 `int i,m,ns=1;`): `ns` ends the
    // search loop holding the 1-based index of the closest sample, and
    // `*y=ya[ns--]` (:1934) then leaves it one lower. That post-decrement value
    // is exactly the **0-based** index of the closest sample, so `ns` below is
    // C's decremented `ns` with no further adjustment.
    let mut y = ya[ns];
    let mut dy = 0.0f64;

    for m in 1..n {
        for i in 0..n - m {
            let ho = xa[i] - x;
            let hp = xa[i + m] - x;
            let w = c[i + 1] - d[i];
            let den = ho - hp;
            if den == 0.0 {
                return None;
            }
            let den = w / den;
            d[i] = hp * den;
            c[i] = ho * den;
        }
        // C: `*y += (*dy=(2*ns < (n-m) ? c[ns+1] : d[ns--]));` (:1945), with
        // 1-based c/d — so C's `c[ns+1]` is 0-based `c[ns]` and C's `d[ns]` is
        // 0-based `d[ns-1]`.
        //
        // The `d` branch cannot be reached at ns == 0: the test is then
        // `0 < n-m`, and m only runs to n-1, so it always holds. (That is why C
        // never reads its `d[0]`, which would alias the `c` half of `room[]`.)
        dy = if 2 * ns < n - m {
            c[ns]
        } else {
            let v = d[ns - 1];
            ns -= 1;
            v
        };
        y += dy;
    }

    Some((y, dy))
}

/// Sort trajectory array.  First element is already in place; determines
/// ascending/descending order.
fn sort_trajectory(traj: &mut [Trajectory]) {
    if traj.len() < 3 {
        return;
    }
    let ascending = traj[1].user > traj[0].user;
    // Insertion sort starting from index 2 (index 0 is anchor, index 1 in place)
    for j in 2..traj.len() {
        let key = traj[j].clone();
        let mut i = j as isize - 1;
        while i >= 0 && (traj[i as usize].user > key.user) == ascending {
            traj[(i + 1) as usize] = traj[i as usize].clone();
            i -= 1;
        }
        traj[(i + 1) as usize] = key;
    }
}

/// Find the user-coordinate value at which a motor limit is first crossed.
fn find_limit(
    hm: &[f64; 6],
    lm: &[f64; 6],
    lnk_stat: &[LinkStatus; 6],
    traj: &mut [Trajectory],
    n: usize,
) -> Option<f64> {
    sort_trajectory(&mut traj[..n]);

    // Make sure a limit violation occurred somewhere
    if !traj[..n].iter().any(|t| t.lvio) {
        return None;
    }

    let user: Vec<f64> = traj[..n].iter().map(|t| t.user).collect();
    let mut user_limit = user[n - 1];
    let mut found = false;

    for i in M0X..=M2Z {
        if !lnk_stat[i].can_read_limits {
            continue;
        }
        let motor: Vec<f64> = traj[..n].iter().map(|t| t.motor[i]).collect();

        // Check if high motor limit was crossed
        if (hm[i] > motor[0]) != (hm[i] > motor[n - 1])
            && let Some((limit, _err)) = polint(&motor, &user, hm[i])
        {
            found = true;
            if (limit - user[0]).abs() < (user_limit - user[0]).abs() {
                user_limit = limit;
            }
        }

        // Check if low motor limit was crossed
        if (lm[i] > motor[0]) != (lm[i] > motor[n - 1])
            && let Some((limit, _err)) = polint(&motor, &user, lm[i])
        {
            found = true;
            if (limit - user[0]).abs() < (user_limit - user[0]).abs() {
                user_limit = limit;
            }
        }
    }

    if found { Some(user_limit) } else { None }
}

/// Check if any motor drive value violates its limits.
fn motor_limit_viol(
    m: &[f64; 6],
    hm: &[f64; 6],
    lm: &[f64; 6],
    lnk_stat: &[LinkStatus; 6],
) -> bool {
    for i in 0..6 {
        if lnk_stat[i].can_read_limits
            && lnk_stat[i].can_rw_drive
            && (hm[i].abs() > SMALL || lm[i].abs() > SMALL)
            && (m[i] > hm[i] || m[i] < lm[i])
        {
            return true;
        }
    }
    false
}

/// Check if any user coordinate violates the calculated user limits.
fn user_limit_viol(ax: &[f64; 6], hlax: &[f64; 6], llax: &[f64; 6]) -> bool {
    for i in 0..6 {
        if (hlax[i].abs() > SMALL || llax[i].abs() > SMALL) && (ax[i] < llax[i] || ax[i] > hlax[i])
        {
            return true;
        }
    }
    false
}

/// Calculate local user limits via trajectory-based binary search.
#[allow(clippy::too_many_arguments)]
fn calc_local_user_limits(
    geom: Geometry,
    torad: f64,
    yang: f64,
    aunit: AngleUnit,
    pp0: &mut [f64; 3],
    pp1: &mut [f64; 3],
    pp2: &mut [f64; 3],
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &mut [[f64; 3]; 3],
    _b: &[[f64; 3]; 3],
    lnk_stat: &[LinkStatus; 6],
    ax: &mut [f64; 6],
    ax0: &[f64; 6],
    m0x: &mut [f64; 6],
    hm: &[f64; 6],
    lm: &[f64; 6],
) -> ([f64; 6], [f64; 6]) {
    // Recompute motors from current user coords
    *m0x = user_to_motor(
        geom, torad, yang, pp0, pp1, pp2, ppo0, ppo1, ppo2, a, lnk_stat, ax0, ax,
    );

    // Get naive pivot points for motor hi and lo limits.
    // For Newport, C NaiveMotorToPivotPointVector rebuilds the rotation matrix
    // from the RAW user angles (MakeRotationMatrix(&ptbl->ax), tableRecord.c:1281)
    // -- not the offset+yaw matrix user_to_motor left in `a` -- and the rebuild
    // clobbers ptbl->a for the rest of the cycle. Mirror both: overwrite `a`
    // from raw ax so the Newport `norm` (a[*][Y]) matches C. Other geometries
    // ignore the matrix in naive_motor_to_pivot_point_vector, so leave `a` as is.
    if geom == Geometry::Newport {
        *a = make_rotation_matrix(torad, ax);
    }
    let (pp0h, pp1h, pp2h) = naive_motor_to_pivot_point_vector(geom, ppo0, ppo1, ppo2, a, hm);
    let (pp0l, pp1l, pp2l) = naive_motor_to_pivot_point_vector(geom, ppo0, ppo1, ppo2, a, lm);

    let mut hu = [LARGE; 6];
    let mut lu = [-LARGE; 6];

    let mut u = [0.0f64; 6];
    for i in 0..6 {
        u[i] = ax[i] + ax0[i];
    }
    u = lab_to_local(yang, &u);

    // Translation limits from motor limits
    if lnk_stat[M0X].can_read_limits {
        hu[X_6] = hu[X_6].min(u[X_6] + pp0h[X] - pp0[X]);
        lu[X_6] = lu[X_6].max(u[X_6] + pp0l[X] - pp0[X]);
    }
    if lnk_stat[M2X].can_read_limits {
        hu[X_6] = hu[X_6].min(u[X_6] + pp2h[X] - pp2[X]);
        lu[X_6] = lu[X_6].max(u[X_6] + pp2l[X] - pp2[X]);
    }
    if lnk_stat[M0Y].can_read_limits {
        hu[Y_6] = hu[Y_6].min(u[Y_6] + pp0h[Y] - pp0[Y]);
        lu[Y_6] = lu[Y_6].max(u[Y_6] + pp0l[Y] - pp0[Y]);
    }
    if lnk_stat[M1Y].can_read_limits {
        hu[Y_6] = hu[Y_6].min(u[Y_6] + pp1h[Y] - pp1[Y]);
        lu[Y_6] = lu[Y_6].max(u[Y_6] + pp1l[Y] - pp1[Y]);
    }
    if lnk_stat[M2Y].can_read_limits {
        hu[Y_6] = hu[Y_6].min(u[Y_6] + pp2h[Y] - pp2[Y]);
        lu[Y_6] = lu[Y_6].max(u[Y_6] + pp2l[Y] - pp2[Y]);
    }
    if lnk_stat[M2Z].can_read_limits {
        hu[Z_6] = hu[Z_6].min(u[Z_6] + pp2h[Z] - pp2[Z]);
        lu[Z_6] = lu[Z_6].max(u[Z_6] + pp2l[Z] - pp2[Z]);
    }

    // Add offsets and limit sentinel values
    for i in X_6..=Z_6 {
        hu[i] -= ax0[i];
        lu[i] -= ax0[i];
        if hu[i] >= LARGE {
            hu[i] = u[i] + SMALL;
        }
        if lu[i] <= -LARGE {
            lu[i] = u[i] - SMALL;
        }
    }

    // Rotation limits via trajectory-based binary search
    let delta_init = DELTA_START * D2R / torad;
    let angle_max = match aunit {
        AngleUnit::Degrees => 89.0,
        AngleUnit::Microradians => 1.55e6,
    };

    for i in AX_6..=AZ_6 {
        let save = ax[i];

        // Try to find a legal value for this coordinate
        if motor_limit_viol(m0x, hm, lm, lnk_stat) {
            ax[i] = 0.0;
            *m0x = user_to_motor(
                geom, torad, yang, pp0, pp1, pp2, ppo0, ppo1, ppo2, a, lnk_stat, ax0, ax,
            );
            if motor_limit_viol(m0x, hm, lm, lnk_stat) {
                hu[i] = save;
                lu[i] = save;
                ax[i] = save;
                *m0x = user_to_motor(
                    geom, torad, yang, pp0, pp1, pp2, ppo0, ppo1, ppo2, a, lnk_stat, ax0, ax,
                );
                continue;
            }
        }

        // Search for high limit, then low limit
        for (ii, sign) in [(0usize, 1.0f64), (1usize, -1.0f64)] {
            let mut delta = sign * delta_init;
            let mut traj = vec![Trajectory::default(); NTRAJ];
            let mut limit_crossings: u16 = 0;
            let mut j = 0;

            while j < NTRAJ && limit_crossings < 2 {
                traj[j].user = ax[i];
                traj[j].motor = *m0x;
                traj[j].lvio = motor_limit_viol(m0x, hm, lm, lnk_stat);

                if j > 0 {
                    if traj[j].lvio != traj[j - 1].lvio {
                        limit_crossings += 1;
                        delta = -delta;
                    }
                    if limit_crossings > 0 {
                        delta *= 0.5;
                    }
                }

                ax[i] += delta;
                // Clamp to max angle
                if ax[i].abs() > angle_max {
                    ax[i] = angle_max * ax[i].signum();
                }

                *m0x = user_to_motor(
                    geom, torad, yang, pp0, pp1, pp2, ppo0, ppo1, ppo2, a, lnk_stat, ax0, ax,
                );
                j += 1;
            }

            if limit_crossings > 0 {
                if let Some(limit) = find_limit(hm, lm, lnk_stat, &mut traj, j) {
                    if ii == 0 {
                        hu[i] = limit;
                    } else {
                        lu[i] = limit;
                    }
                } else {
                    let val = if ii == 1 { -angle_max } else { angle_max };
                    if ii == 0 {
                        hu[i] = val;
                    } else {
                        lu[i] = val;
                    }
                }
            } else {
                let val = if ii == 1 { -angle_max } else { angle_max };
                if ii == 0 {
                    hu[i] = val;
                } else {
                    lu[i] = val;
                }
            }

            // Restore user coordinate
            ax[i] = save;
            *m0x = user_to_motor(
                geom, torad, yang, pp0, pp1, pp2, ppo0, ppo1, ppo2, a, lnk_stat, ax0, ax,
            );
        }
    }

    (hu, lu)
}

/// Convert translation limits from local user coords to lab user coords,
/// accounting for the YANG rotation quadrant.
fn user_limits_local_to_lab(yang: f64, hu: &mut [f64; 6], lu: &mut [f64; 6]) {
    let sa = (yang * D2R).sin();
    let ca = (yang * D2R).cos();

    let quadrant: u8 =
        ((if sa >= 0.0 { 0x10 } else { 0x00 }) | (if ca >= 0.0 { 0x01 } else { 0x00 })) as u8;

    let (hi_x, lo_x, hi_z, lo_z) = match quadrant {
        0x11 => (
            ca * hu[X_6] - sa * lu[Z_6],
            ca * lu[X_6] - sa * hu[Z_6],
            sa * hu[X_6] + ca * hu[Z_6],
            sa * lu[X_6] + ca * lu[Z_6],
        ),
        0x10 => (
            ca * lu[X_6] - sa * lu[Z_6],
            ca * hu[X_6] - sa * hu[Z_6],
            sa * hu[X_6] + ca * lu[Z_6],
            sa * lu[X_6] + ca * hu[Z_6],
        ),
        0x00 => (
            ca * lu[X_6] - sa * hu[Z_6],
            ca * hu[X_6] - sa * lu[Z_6],
            sa * lu[X_6] + ca * lu[Z_6],
            sa * hu[X_6] + ca * hu[Z_6],
        ),
        _ => (
            // 0x01 and default
            ca * hu[X_6] - sa * hu[Z_6],
            ca * lu[X_6] - sa * lu[Z_6],
            sa * lu[X_6] + ca * hu[Z_6],
            sa * hu[X_6] + ca * lu[Z_6],
        ),
    };

    hu[X_6] = hi_x;
    lu[X_6] = lo_x;
    hu[Z_6] = hi_z;
    lu[Z_6] = lo_z;
}

/// Full user limits calculation: local limits + lab conversion + user limit enforcement.
#[allow(clippy::too_many_arguments)]
fn calc_user_limits(
    geom: Geometry,
    torad: f64,
    yang: f64,
    aunit: AngleUnit,
    pp0: &mut [f64; 3],
    pp1: &mut [f64; 3],
    pp2: &mut [f64; 3],
    ppo0: &[f64; 3],
    ppo1: &[f64; 3],
    ppo2: &[f64; 3],
    a: &mut [[f64; 3]; 3],
    _b: &[[f64; 3]; 3],
    lnk_stat: &[LinkStatus; 6],
    ax: &mut [f64; 6],
    ax0: &[f64; 6],
    m0x: &mut [f64; 6],
    hm: &[f64; 6],
    lm: &[f64; 6],
    uhax: &[f64; 6],
    ulax: &[f64; 6],
    uhaxr: &[f64; 6],
    ulaxr: &[f64; 6],
) -> ([f64; 6], [f64; 6]) {
    let (mut hu, mut lu) = calc_local_user_limits(
        geom, torad, yang, aunit, pp0, pp1, pp2, ppo0, ppo1, ppo2, a, _b, lnk_stat, ax, ax0, m0x,
        hm, lm,
    );

    user_limits_local_to_lab(yang, &mut hu, &mut lu);

    // Enforce user's limits
    for i in 0..6 {
        if uhax[i].abs() > SMALL || ulax[i].abs() > SMALL {
            hu[i] = hu[i].min(uhaxr[i]);
            lu[i] = lu[i].max(ulaxr[i]);
        }
    }

    (hu, lu)
}

// ===========================================================================
// Record impl - process and link I/O
// ===========================================================================

impl TableRecord {
    pub fn new() -> Self {
        Self::default()
    }

    /// Initialize geometry from current parameters.
    fn do_init_geometry(&mut self) {
        let (pp0, pp1, pp2, ppo0, ppo1, ppo2, bb) = init_geometry(
            self.geom, self.lx, self.lz, self.sx, self.sy, self.sz, self.rx, self.ry, self.rz,
        );
        self.pp0 = pp0;
        self.pp1 = pp1;
        self.pp2 = pp2;
        self.ppo0 = ppo0;
        self.ppo1 = ppo1;
        self.ppo2 = ppo2;
        self.b = bb;
    }

    /// Perform MotorToUser on the record's current state.
    fn do_motor_to_user(&mut self, m: &[f64; 6]) -> [f64; 6] {
        let ax0 = self.user_offset();
        motor_to_user(
            self.geom,
            self.torad,
            self.yang,
            &mut self.pp0,
            &mut self.pp1,
            &mut self.pp2,
            &self.ppo0,
            &self.ppo1,
            &self.ppo2,
            &mut self.a,
            &self.b,
            &self.lnk_stat,
            &ax0,
            m,
        )
    }

    /// Perform UserToMotor on the record's current state.
    fn do_user_to_motor(&mut self, user: &[f64; 6]) -> [f64; 6] {
        let ax0 = self.user_offset();
        user_to_motor(
            self.geom,
            self.torad,
            self.yang,
            &mut self.pp0,
            &mut self.pp1,
            &mut self.pp2,
            &self.ppo0,
            &self.ppo1,
            &self.ppo2,
            &mut self.a,
            &self.lnk_stat,
            &ax0,
            user,
        )
    }

    /// SYNC's branch after its `GetReadback` (`tableRecord.c:462-478`): the
    /// drive follows the readbacks.
    fn sync_to_readbacks(&mut self) {
        let r = self.motor_readback();
        let rb = self.do_motor_to_user(&r);
        self.set_user_readback(&rb);

        let ax0 = self.user_offset();
        let mut ax = [0.0; 6];
        let mut axl = [0.0; 6];
        let mut m0x = [0.0; 6];
        for i in 0..6 {
            m0x[i] = r[i];
            ax[i] = rb[i];
            axl[i] = ax[i] + ax0[i];
        }
        self.set_user_drive(&ax);
        self.set_motor_drive(&m0x);
        self.set_user_last(&axl);
        self.sync = 0;
        self.special_posts |= 1 << 1;
    }

    /// INIT's branch (`tableRecord.c:480-503`): offsets zeroed, the drive
    /// taken from the readbacks.
    fn init_from_readbacks(&mut self) {
        let ax0 = [0.0f64; 6];
        let uhax = self.user_hi_abs();
        let ulax = self.user_lo_abs();
        let mut uhaxr = [0.0f64; 6];
        let mut ulaxr = [0.0f64; 6];
        for i in 0..6 {
            uhaxr[i] = uhax[i] - ax0[i];
            ulaxr[i] = ulax[i] - ax0[i];
        }
        self.set_user_offset(&ax0);
        self.set_user_hi_rel(&uhaxr);
        self.set_user_lo_rel(&ulaxr);

        let r = self.motor_readback();
        let rb = self.do_motor_to_user(&r);
        self.set_user_readback(&rb);

        let mut ax = [0.0; 6];
        let mut axl = [0.0; 6];
        let mut m0x = [0.0; 6];
        for i in 0..6 {
            m0x[i] = r[i];
            ax[i] = rb[i];
            axl[i] = ax[i] + ax0[i];
        }
        self.set_user_drive(&ax);
        self.set_motor_drive(&m0x);
        self.set_user_last(&axl);
        self.init = 0;
        self.special_posts |= 1 << 2;
    }

    /// The move after `SaveMotorSpeeds` (`tableRecord.c:537-574`): speeds
    /// scaled so every motor stops at once, then the writes. A motor whose
    /// speed was not read counts as one without speed links.
    fn move_motors(&mut self, sm: &[f64; 6], read: [Option<f64>; 6]) -> Vec<ProcessAction> {
        let unread = (0..6).filter(|&i| self.lnk_stat[i].can_rw_speed && read[i].is_none());
        self.name_speeds("not read", SPEED_IN_LINK, unread.fold(0, |m, i| m | 1 << i));

        let own: [Option<f64>; 6] = std::array::from_fn(|i| {
            read[i].map(|read| self.speeds_left[i].map_or(read, |left| left.own(read)))
        });
        let m = self.motor_drive();
        let dist: [f64; 6] = std::array::from_fn(|i| (m[i] - sm[i]).abs());

        // Find which motors must move and max distance/speed
        let mut mask: u8 = 0;
        let mut velo: f64 = 0.0;
        let mut move_max: f64 = 0.0;
        for i in 0..6 {
            if let Some(speed) = own[i]
                && dist[i] > SMALL
            {
                mask |= 1 << i;
                move_max = move_max.max(dist[i]);
                velo = velo.max(speed);
            }
        }

        let mut v = own;
        if move_max > SMALL {
            let mut speed_ratio: f64 = 1.0;
            for (v, dist) in v.iter_mut().zip(dist) {
                if let Some(v) = v {
                    let speed = std::mem::replace(v, velo * dist / move_max);
                    if *v > 0.0 {
                        speed_ratio = speed_ratio.min(speed / *v);
                    }
                }
            }
            for v in v.iter_mut().flatten() {
                *v *= speed_ratio;
            }
        }
        let shown = self.speed_val();
        self.set_speed_val(&std::array::from_fn(|i| v[i].unwrap_or(shown[i])));

        self.next_write(
            Move {
                read,
                own,
                mask,
                left: 0,
            },
            0,
        )
    }

    /// The move's put from step `from` on (see [`Stage::Move`]); past the
    /// last, the tail every branch reaches.
    fn next_write(&mut self, mv: Move, from: usize) -> Vec<ProcessAction> {
        for at in from..18 {
            let i = at % 6;
            let (value, link_field) = match at / 6 {
                0 => (
                    (mv.mask & (1 << i) != 0).then(|| self.speed_val()[i]),
                    SPEED_OUT_LINK[i],
                ),
                1 => (
                    self.lnk_stat[i].can_rw_drive.then(|| self.motor_drive()[i]),
                    MOTOR_DRIVE_LINK[i],
                ),
                // Every speed-capable motor, moved or not (`:998-1006`).
                _ => (mv.own[i], SPEED_OUT_LINK[i]),
            };
            if let Some(value) = value {
                self.resume = Resume {
                    stage: Stage::Move(mv),
                    at,
                };
                return vec![ProcessAction::WriteDbLink {
                    link_field,
                    value: EpicsValue::Double(value),
                }];
            }
        }
        self.resume = Resume::default();
        self.name_speeds("not restored", SPEED_OUT_LINK, mv.left);
        self.close_cycle()
    }

    /// Says which of the speed links in `axes` failed, if any.
    fn name_speeds(&self, what: &str, link: [&'static str; 6], axes: u8) {
        if axes == 0 {
            return;
        }
        let links: Vec<String> = (0..6)
            .filter(|i| axes & (1 << i) != 0)
            .map(|i| {
                let text = self
                    .get_field(link[i])
                    .map_or_else(String::new, |v| v.text_g());
                format!("{} '{text}'", link[i])
            })
            .collect();
        let name = self.async_ctx.as_ref().map(|(name, _)| name.to_str_lossy());
        errlog_printf(&format!(
            "table {}: speed {what} through {}\n",
            name.unwrap_or_default(),
            links.join(", ")
        ));
    }

    /// `stage`'s next read from axis `from`, zeroing the readback or encoder
    /// of each axis its loop passes as C does; past the loop's end, what
    /// follows it.
    fn next_read(&mut self, stage: Stage, from: usize) -> Vec<ProcessAction> {
        let steps = if stage == Stage::Limits { 12 } else { 6 };
        for i in from..steps {
            let read = match stage {
                Stage::Idle | Stage::Move(_) => None,
                Stage::Limits => self.lnk_stat[i / 2].can_read_limits.then(|| limit_read(i)),
                Stage::Branch { .. } | Stage::Readbacks => {
                    let mut r = self.motor_readback();
                    r[i] = 0.0;
                    self.set_motor_readback(&r);
                    self.lnk_stat[i]
                        .can_rw_drive
                        .then_some((MOTOR_RBV_LINK[i], MOTOR_RBV_VAL[i]))
                }
                Stage::Speeds { .. } => {
                    if !self.lnk_stat[i].can_rw_speed {
                        continue;
                    }
                    self.resume = Resume { stage, at: i };
                    return vec![ProcessAction::GetLink {
                        link_field: SPEED_IN_LINK[i],
                    }];
                }
                Stage::Encoders => {
                    let mut e = self.encoder_motor();
                    e[i] = 0.0;
                    self.set_encoder_motor(&e);
                    self.lnk_stat[i]
                        .can_read_position
                        .then_some((ENCODER_LINK[i], ENCODER_VAL[i]))
                }
            };
            if let Some((link_field, target_field)) = read {
                self.resume = Resume { stage, at: i };
                return vec![ProcessAction::ReadDbLink {
                    link_field,
                    target_field,
                }];
            }
        }
        self.resume = Resume::default();
        match stage {
            Stage::Idle | Stage::Move(_) => Vec::new(),
            Stage::Limits => self.run_branch(),
            Stage::Branch { init } => {
                if init {
                    self.init_from_readbacks();
                } else {
                    self.sync_to_readbacks();
                }
                self.close_cycle()
            }
            Stage::Speeds { sm, saved } => self.move_motors(&sm, saved),
            Stage::Readbacks => self.next_read(Stage::Encoders, 0),
            Stage::Encoders => {
                let r = self.motor_readback();
                let rb = self.do_motor_to_user(&r);
                self.set_user_readback(&rb);
                let e = self.encoder_motor();
                let eu = self.do_motor_to_user(&e);
                self.set_encoder_user(&eu);
                Vec::new()
            }
        }
    }

    /// The branch of the button that is set, or the move (`tableRecord.c:444-578`).
    /// SYNC, INIT and a move read first; every other branch closes the cycle.
    fn run_branch(&mut self) -> Vec<ProcessAction> {
        if self.zero != 0 {
            // --- Zero table ---
            let mut ax = self.user_drive();
            let mut ax0 = self.user_offset();
            let axl = self.user_last();
            let uhax = self.user_hi_abs();
            let ulax = self.user_lo_abs();
            let mut uhaxr = self.user_hi_rel();
            let mut ulaxr = self.user_lo_rel();

            zero_table(
                &mut ax, &mut ax0, &axl, &uhax, &ulax, &mut uhaxr, &mut ulaxr,
            );

            self.set_user_drive(&ax);
            self.set_user_offset(&ax0);
            self.set_user_hi_rel(&uhaxr);
            self.set_user_lo_rel(&ulaxr);
            self.zero = 0;
            self.special_posts |= 1 << 3;
        } else if self.read != 0 {
            // --- Read motors (readback done below) ---
            self.read = 0;
            self.special_posts |= 1 << 4;
        } else if self.sync != 0 {
            return self.next_read(Stage::Branch { init: false }, 0);
        } else if self.init != 0 {
            return self.next_read(Stage::Branch { init: true }, 0);
        } else if self.set == SetMode::Set {
            // --- SET mode: update offsets ---
            let ax = self.user_drive();
            let axl = self.user_last();
            let uhax = self.user_hi_abs();
            let ulax = self.user_lo_abs();
            let mut ax0 = [0.0; 6];
            let mut uhaxr = [0.0; 6];
            let mut ulaxr = [0.0; 6];
            for i in 0..6 {
                ax0[i] = axl[i] - ax[i];
                uhaxr[i] = uhax[i] - ax0[i];
                ulaxr[i] = ulax[i] - ax0[i];
            }
            self.set_user_offset(&ax0);
            self.set_user_hi_rel(&uhaxr);
            self.set_user_lo_rel(&ulaxr);
        } else {
            // --- Calc & Move ---
            let sm = self.motor_drive();
            let ax = self.user_drive();
            let m = self.do_user_to_motor(&ax);
            self.set_motor_drive(&m);

            let hlax = self.calc_hi_limit();
            let llax = self.calc_lo_limit();
            let hm = self.hi_motor_limit();
            let lm = self.lo_motor_limit();

            if user_limit_viol(&ax, &hlax, &llax) || motor_limit_viol(&m, &hm, &lm, &self.lnk_stat)
            {
                // Limit violation: restore
                self.lvio = 1;
                self.set_motor_drive(&sm);
                let axl = self.user_last();
                let ax0 = self.user_offset();
                let mut ax_restored = [0.0; 6];
                for i in 0..6 {
                    ax_restored[i] = axl[i] - ax0[i];
                }
                self.set_user_drive(&ax_restored);
            } else {
                let saved = [None; 6];
                return self.next_read(Stage::Speeds { sm, saved }, 0);
            }
        }
        self.close_cycle()
    }

    /// The tail every branch reaches (`tableRecord.c:580-592`): the user-
    /// coordinate copies and limits, then the closing reads.
    fn close_cycle(&mut self) -> Vec<ProcessAction> {
        let ax = self.user_drive();
        let ax0 = self.user_offset();
        let mut axl = [0.0; 6];
        for i in 0..6 {
            axl[i] = ax[i] + ax0[i];
        }
        self.set_user_last(&axl);
        self.do_calc_user_limits();
        self.next_read(Stage::Readbacks, 0)
    }

    /// C `checkLinks` (tableRecord.c:2306-2352) — which axes the table may
    /// drive, read, limit-check and re-speed this cycle.
    ///
    /// Reads only [`Self::link_kinds`]: the answer is the link's KIND, and a
    /// link's text cannot supply it. `table.db:145-156` declares a five-motor
    /// table by leaving the sixth axis's macro empty, which still expands to
    /// link TEXT, and `dbLink.c:118-128` makes a name no local record carries
    /// a `CA_LINK` that never connects — so both of C's "this axis is not
    /// there" cases are non-empty strings.
    fn check_links(&mut self) {
        let k = self.link_kinds;
        for (i, stat) in self.lnk_stat.iter_mut().enumerate() {
            stat.can_rw_drive = pair_usable(k[LK_DRIVE][i], k[LK_RBV][i]);
            stat.can_read_limits = pair_usable(k[LK_HLM][i], k[LK_LLM][i]);
            stat.can_read_position = single_usable(k[LK_ENC][i]);
            stat.can_rw_speed = pair_usable(k[LK_SPD_OUT][i], k[LK_SPD_IN][i]);
        }
    }

    /// Classify every checked link from the local database, for the one call
    /// of `check_links` the framework cannot resolve links for: `init_record`.
    ///
    /// C runs its `init_record` `checkLinks` (tableRecord.c:383) at `iocInit`,
    /// with `dbInitLink` done and no CA channel connected yet. A `.db` record's
    /// `init_record` also waits for `iocInit`, past `db_init_record_links`
    /// (`drain_deferred_record_inits`), so a motor loaded after the table is a
    /// DB link here as in C. A JSON link is neither `CONSTANT` nor `CA_LINK`,
    /// so C counts it usable.
    fn seed_link_kinds(&mut self) {
        let Some((_, handle)) = &self.async_ctx else {
            return;
        };
        for (group, fields) in CHECKED_LINKS.iter().enumerate() {
            for (axis, field) in fields.iter().enumerate() {
                let link = match self.get_field(field) {
                    Some(EpicsValue::String(s)) => s.as_str_lossy().into_owned(),
                    _ => String::new(),
                };
                self.link_kinds[group][axis] = match handle.link_type_after_init(&link) {
                    // No CA channel is connected yet at `iocInit`.
                    Some(LinkType::Ca) => LinkKind::CaDisconnected,
                    Some(LinkType::Constant) | None => LinkKind::Constant,
                    Some(LinkType::Db | LinkType::Json | LinkType::Other) => LinkKind::Db,
                };
            }
        }
    }

    /// One step of C `init_record` pass 1 (tableRecord.c:383-403): `answer`
    /// is the answer to the read the last step named, `None` to begin. Returns
    /// the link C reads next.
    fn init_pass1_step(&mut self, answer: Option<LinkFetch>) -> Option<&'static str> {
        let Some(answer) = answer else {
            self.seed_link_kinds();
            self.check_links();
            return self.init_readbacks(0);
        };
        // What the read wrote: an unset link writes nothing.
        let wrote = match &answer {
            LinkFetch::Value(v) => Some(v.to_f64().unwrap_or(0.0)),
            LinkFetch::NoData | LinkFetch::Failed => None,
        };
        let failed = !answer.is_ok();
        match std::mem::take(&mut self.init_at) {
            InitAt::Idle => None,
            // GetReadback and ReadEncoders return at their first failed read
            // (:1109, :1133); the axes after it keep what they held.
            InitAt::Readback(i) => {
                if let Some(v) = wrote {
                    let mut r = self.motor_readback();
                    r[i] = v;
                    self.set_motor_readback(&r);
                }
                self.init_readbacks(if failed { 6 } else { i + 1 })
            }
            InitAt::Encoder(i) => {
                if let Some(v) = wrote {
                    let mut e = self.encoder_motor();
                    e[i] = v;
                    self.set_encoder_motor(&e);
                }
                self.init_encoders(if failed { 6 } else { i + 1 })
            }
            // GetMotorLimits zeroes a failed limit and goes on (:1026, :1031).
            InitAt::Limit(k) => {
                if let Some(v) = wrote.or(failed.then_some(0.0)) {
                    self.set_motor_limit(k, v);
                }
                self.init_limits(k + 1)
            }
        }
    }

    /// `GetReadback` from axis `from` (`:1094-1112`), then `MotorToUser` into
    /// the user drive (`:387`) and `ReadEncoders`.
    fn init_readbacks(&mut self, from: usize) -> Option<&'static str> {
        for i in from..6 {
            let mut r = self.motor_readback();
            r[i] = 0.0;
            self.set_motor_readback(&r);
            if self.lnk_stat[i].can_rw_drive {
                self.init_at = InitAt::Readback(i);
                return Some(MOTOR_RBV_LINK[i]);
            }
        }
        let r = self.motor_readback();
        let u = self.do_motor_to_user(&r);
        self.set_user_drive(&u);
        self.init_encoders(0)
    }

    /// `ReadEncoders` from axis `from` (`:1118-1136`), then `MotorToUser` into
    /// the encoder user values (`:391`), the readback propagation (`:394-398`)
    /// and `GetMotorLimits`.
    fn init_encoders(&mut self, from: usize) -> Option<&'static str> {
        for i in from..6 {
            let mut e = self.encoder_motor();
            e[i] = 0.0;
            self.set_encoder_motor(&e);
            if self.lnk_stat[i].can_read_position {
                self.init_at = InitAt::Encoder(i);
                return Some(ENCODER_LINK[i]);
            }
        }
        let e = self.encoder_motor();
        let eu = self.do_motor_to_user(&e);
        self.set_encoder_user(&eu);

        let r = self.motor_readback();
        let u = self.user_drive();
        let ax0 = self.user_offset();
        self.set_motor_drive(&r);
        self.set_user_readback(&u);
        self.set_user_last(&std::array::from_fn(|i| u[i] + ax0[i]));
        self.init_limits(0)
    }

    /// `GetMotorLimits` from read `from` (`:1012-1035`), then
    /// `CalcUserLimits` (`:402`).
    fn init_limits(&mut self, from: usize) -> Option<&'static str> {
        for k in from..12 {
            if self.lnk_stat[k / 2].can_read_limits {
                self.init_at = InitAt::Limit(k);
                return Some(limit_read(k).0);
            }
        }
        self.do_calc_user_limits();
        None
    }

    /// The limit `GetMotorLimits`' read `k` lands in.
    fn set_motor_limit(&mut self, k: usize, v: f64) {
        let i = k / 2;
        if k.is_multiple_of(2) {
            let mut h = self.hi_motor_limit();
            h[i] = v;
            self.set_hi_motor_limit(&h);
        } else {
            let mut l = self.lo_motor_limit();
            l[i] = v;
            self.set_lo_motor_limit(&l);
        }
    }

    /// Perform the full user-limit calculation and store results.
    fn do_calc_user_limits(&mut self) {
        let mut ax = self.user_drive();
        let ax0 = self.user_offset();
        let mut m0x = self.motor_drive();
        let hm = self.hi_motor_limit();
        let lm = self.lo_motor_limit();
        let uhax = self.user_hi_abs();
        let ulax = self.user_lo_abs();
        let uhaxr = self.user_hi_rel();
        let ulaxr = self.user_lo_rel();

        let (hu, lu) = calc_user_limits(
            self.geom,
            self.torad,
            self.yang,
            self.aunit,
            &mut self.pp0,
            &mut self.pp1,
            &mut self.pp2,
            &self.ppo0,
            &self.ppo1,
            &self.ppo2,
            &mut self.a,
            &self.b,
            &self.lnk_stat,
            &mut ax,
            &ax0,
            &mut m0x,
            &hm,
            &lm,
            &uhax,
            &ulax,
            &uhaxr,
            &ulaxr,
        );

        self.set_calc_hi_limit(&hu);
        self.set_calc_lo_limit(&lu);
        // Restore user drive and motors (calc_local_user_limits may have modified them temporarily)
        self.set_user_drive(&ax);
        self.set_motor_drive(&m0x);
    }
}

// ===========================================================================
// Record trait implementation
// ===========================================================================

/// `special()`'s and `process()`'s literal-`DBE_VALUE` posts, in
/// [`TableRecord::special_posts`] bit order.
static SPECIAL_POSTS: [(epics_base_rs::server::record::FieldIx, CyclePostMask); 36] =
    epics_base_rs::server::record::uniform_post_table(
        dbd_generated::TABLE_FIELDS,
        &[
            "SET", "SYNC", "INIT", "ZERO", "READ", "AEGU", //
            "UHAX", "ULAX", "UHAXR", "ULAXR", "AX0", //
            "UHAY", "ULAY", "UHAYR", "ULAYR", "AY0", //
            "UHAZ", "ULAZ", "UHAZR", "ULAZR", "AZ0", //
            "UHX", "ULX", "UHXR", "ULXR", "X0", //
            "UHY", "ULY", "UHYR", "ULYR", "Y0", //
            "UHZ", "ULZ", "UHZR", "ULZR", "Z0",
        ],
        CyclePostMask::Value,
    );

/// The [`SPECIAL_POSTS`] bits of what `special()` derives for one axis.
#[derive(Clone, Copy)]
enum AxisPost {
    Hi,
    Lo,
    HiRel,
    LoRel,
    Offset,
}

impl AxisPost {
    const fn bit(self, axis: usize) -> u64 {
        1 << (6 + 5 * axis + self as usize)
    }
}

/// The fields C `monitor()` posts when they moved since `process()` saved
/// them (tableRecord.c:882-915), the thirteen six-element arrays in their
/// declared order, then LVIO.
const MONITOR_FIELDS: [&str; 79] = [
    "AX", "AY", "AZ", "X", "Y", "Z", "AXRB", "AYRB", "AZRB", "XRB", "YRB", "ZRB", "HLAX", "HLAY",
    "HLAZ", "HLX", "HLY", "HLZ", "LLAX", "LLAY", "LLAZ", "LLX", "LLY", "LLZ", "M0X", "M0Y", "M1Y",
    "M2X", "M2Y", "M2Z", "E0X", "E0Y", "E1Y", "E2X", "E2Y", "E2Z", "EAX", "EAY", "EAZ", "EX", "EY",
    "EZ", "AX0", "AY0", "AZ0", "X0", "Y0", "Z0", "AXL", "AYL", "AZL", "XL", "YL", "ZL", "UHAX",
    "UHAY", "UHAZ", "UHX", "UHY", "UHZ", "UHAXR", "UHAYR", "UHAZR", "UHXR", "UHYR", "UHZR", "ULAX",
    "ULAY", "ULAZ", "ULX", "ULY", "ULZ", "ULAXR", "ULAYR", "ULAZR", "ULXR", "ULYR", "ULZR", "LVIO",
];
static MONITORED: [epics_base_rs::server::record::FieldIx; 79] =
    epics_base_rs::server::record::declared_set(dbd_generated::TABLE_FIELDS, MONITOR_FIELDS);

/// Angle-class fields for which C `tableRecord.c::get_units` reports the
/// angular engineering units `aegu` (tableRecord.c:758-768); every other
/// field reports the linear units `legu` (the default branch, :770).
const TABLE_ANGULAR_UNIT_FIELDS: &[&str] = &[
    "AX", "AY", "AZ", "AX0", "AY0", "AZ0", "AXL", "AYL", "AZL", "AXRB", "AYRB", "AZRB", "EAX",
    "EAY", "EAZ", "HLAX", "HLAY", "HLAZ", "LLAX", "LLAY", "LLAZ", "YANG",
];

/// The index of a menu put, as an Enum or a Short.
fn enum_index(name: &str, value: &EpicsValue) -> CaResult<u16> {
    match *value {
        EpicsValue::Enum(v) => Ok(v),
        EpicsValue::Short(v) => Ok(v as u16),
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

/// Copy into an `SPC_DBADDR` channel's cells, C's array-row put: from element
/// 0, truncated to whichever runs out first (`dbAccess.c:1360`).
fn put_dbaddr_array<'a>(
    cells: impl Iterator<Item = &'a mut f64>,
    value: &EpicsValue,
    name: &str,
) -> CaResult<()> {
    let src: &[f64] = match value {
        EpicsValue::DoubleArray(v) => v.as_slice(),
        EpicsValue::Double(v) => std::slice::from_ref(v),
        _ => return Err(CaError::TypeMismatch(name.into())),
    };
    for (cell, v) in cells.zip(src.iter()) {
        *cell = *v;
    }
    Ok(())
}

impl TableRecord {
    #[inline(always)]
    fn get_set(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Enum(self.set as u16))
    }

    #[inline(always)]
    fn get_geom(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Enum(self.geom as u16))
    }

    #[inline(always)]
    fn get_aunit(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Enum(self.aunit as u16))
    }

    #[inline(always)]
    fn put_set(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.set = SetMode::from_u16(enum_index(name, &value)?);
        Ok(())
    }

    #[inline(always)]
    fn put_geom(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.geom = Geometry::from_u16(enum_index(name, &value)?);
        Ok(())
    }

    #[inline(always)]
    fn put_aunit(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.aunit = AngleUnit::from_u16(enum_index(name, &value)?);
        Ok(())
    }

    // The eight `special(SPC_DBADDR)` fields. `tableRecord.dbd` declares each
    // `DBF_NOACCESS` and C's `cvt_dbaddr` (`tableRecord.c:727-745`) supplies
    // the real channel: the two matrices flatten row-major to nine
    // `DBF_DOUBLE` elements (`paddr->pfield = ptbl->a[0]`, `no_elements = 9`)
    // and each pivot point serves three. Serving the array here IS the
    // redirect — an array `EpicsValue` already carries the element type
    // `cvt_dbaddr` sets and the count it reports, so no separate
    // `Special::DbAddr` path is needed for the value.
    #[inline(always)]
    fn get_a(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.a.concat().into()))
    }

    #[inline(always)]
    fn get_b(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.b.concat().into()))
    }

    #[inline(always)]
    fn get_pp0(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.pp0.to_vec().into()))
    }

    #[inline(always)]
    fn get_pp1(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.pp1.to_vec().into()))
    }

    #[inline(always)]
    fn get_pp2(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.pp2.to_vec().into()))
    }

    #[inline(always)]
    fn get_ppo0(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.ppo0.to_vec().into()))
    }

    #[inline(always)]
    fn get_ppo1(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.ppo1.to_vec().into()))
    }

    #[inline(always)]
    fn get_ppo2(&self) -> Option<EpicsValue> {
        Some(EpicsValue::DoubleArray(self.ppo2.to_vec().into()))
    }

    // The write half of the eight `special(SPC_DBADDR)` fields, the same
    // channels their `get` hooks serve. `tableRecord.dbd:828-883` declares
    // each of them `DBF_NOACCESS` and `cvt_dbaddr` (`tableRecord.c:727-745`)
    // redirects the channel to the record's own storage, so the put is an
    // ordinary array write into that memory:
    //
    //   - `dbAccess.c:1350` sends a put to an `SPC_DBADDR` field down the ARRAY
    //     row whatever its element count is, so a one-element put writes
    //     element 0 rather than taking the scalar row.
    //   - `:1360` truncates to the channel's `no_elements` — 9 for the
    //     matrices, 3 for a pivot point — and copies from element 0, so a
    //     short put leaves the tail of the field standing.
    //   - `tableRecord.c:171-172` defines neither `get_array_info` nor
    //     `put_array_info`, so there is no offset and no stored count.
    //   - SPC_DBADDR is 2, below `SPC_MOD` (`special.h:27,33`), and
    //     `dbPutSpecial` (`dbAccess.c:122-135`) matches none of its three
    //     sub-100 arms — no `special()` callback runs. The elements land and
    //     nothing else happens, which is why these hooks recompute nothing.
    #[inline(always)]
    fn put_a(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.a.iter_mut().flatten(), &value, name)
    }

    #[inline(always)]
    fn put_b(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.b.iter_mut().flatten(), &value, name)
    }

    #[inline(always)]
    fn put_pp0(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.pp0.iter_mut(), &value, name)
    }

    #[inline(always)]
    fn put_pp1(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.pp1.iter_mut(), &value, name)
    }

    #[inline(always)]
    fn put_pp2(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.pp2.iter_mut(), &value, name)
    }

    #[inline(always)]
    fn put_ppo0(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.ppo0.iter_mut(), &value, name)
    }

    #[inline(always)]
    fn put_ppo1(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.ppo1.iter_mut(), &value, name)
    }

    #[inline(always)]
    fn put_ppo2(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        put_dbaddr_array(self.ppo2.iter_mut(), &value, name)
    }
}

#[record_impl(crate_path = "epics_base_rs")]
impl Record for TableRecord {
    fn record_type(&self) -> &'static str {
        "table"
    }

    /// `tableRecord.c:594`, after the motor puts.
    fn stamp_point(&self) -> StampPoint {
        StampPoint::AfterLinkWrites
    }

    fn dbaddr_capacity_inputs(&self) -> Option<&'static [&'static str]> {
        Some(&[])
    }

    fn set_async_context(&mut self, name: epics_base_rs::types::RecordName, db: AsyncDbHandle) {
        self.async_ctx = Some((name, db));
    }

    fn set_resolved_out_target(&mut self, link_field: &str, target: OutTarget) {
        if let Some((group, axis)) = checked_link_slot(link_field) {
            self.link_kinds[group][axis] = LinkKind::from_target(&target);
        }
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.check_links();
        self.entry = self.monitored();
        self.entry_lvio = self.lvio;
        self.lvio = 0;
        Ok(ProcessOutcome::complete_with(
            self.next_read(Stage::Limits, 0),
        ))
    }

    /// Also where every link `check_links` classifies is resolved.
    ///
    /// C reads `plink->type` and `dbCaIsLinkConnected` inline at the top of
    /// `process` (tableRecord.c:439) because the link struct carries both
    /// already. The port has to ask the database for them, and resolving a
    /// link takes the TARGET record's lock while `process()` runs under this
    /// record's — so the question is asked here, where the framework answers
    /// it with no lock held and hands the answers back through
    /// `set_resolved_out_target`. What the cycle reads depends on them, so no
    /// read belongs here: `process()` starts the first.
    fn pre_process_actions(&mut self) -> ProcessActions {
        CHECKED_LINKS
            .iter()
            .flatten()
            .copied()
            .map(|link_field| ProcessAction::ResolveOutTarget { link_field })
            .collect::<Vec<_>>()
            .into()
    }

    /// Every `dbGetLink` table makes asks for `DBR_DOUBLE`.
    fn input_link_request(&self, _link_field: &str) -> InputLinkRequest {
        InputLinkRequest::As(LinkReadAs::Double)
    }

    /// Resumes the cycle after the read `Resume` holds; never asks which
    /// link reported, so the cycle path compares no names.
    fn link_read_result(&mut self, _link_field: &'static str, read: LinkRead) -> ProcessActions {
        let Resume { mut stage, at } = self.resume;
        let from = match (read, &mut stage) {
            (LinkRead::Failed, Stage::Limits) => {
                self.set_motor_limit(at, 0.0);
                at + 1
            }
            (read, Stage::Speeds { saved, .. }) => {
                if let LinkRead::Value(speed) = read {
                    saved[at] = speed.to_f64();
                }
                at + 1
            }
            (LinkRead::Failed, _) => 6,
            _ => at + 1,
        };
        self.next_read(stage, from).into()
    }

    /// Resumes the move after the put `Resume` holds. A failed put ends
    /// `ProcessOutputLinks` (`tableRecord.c:937-950`), whose status `process()`
    /// discards. Deliberate deviation: a speed that cannot be put back is noted
    /// and the next one is put, where C returns with PACT set, for good
    /// (`:575-576`).
    fn set_out_link_write_status(
        &mut self,
        _link_field: &'static str,
        _value: &EpicsValue,
        status: epics_base_rs::error::DbResult,
        _dpvt: &mut epics_base_rs::server::device_support::Dpvt,
    ) -> ProcessActions {
        let Resume {
            stage: Stage::Move(mut mv),
            at,
        } = self.resume
        else {
            return ProcessActions::new();
        };
        let from = if let Some(i) = at.checked_sub(12) {
            let left = mv.own[i].zip(mv.read[i]).filter(|_| status.is_err());
            let left = left.map(|(own, read)| SpeedLeft {
                own,
                at: [read, self.speed_val()[i]],
            });
            let before = std::mem::replace(&mut self.speeds_left[i], left);
            if left.is_some() && before.is_none() {
                mv.left |= 1 << i;
            }
            at + 1
        } else if status.is_ok() {
            at + 1
        } else {
            12
        };
        self.next_write(mv, from).into()
    }

    fn cycle_hooks(&self) -> CycleHooks {
        CycleHooks::ALL.union(CycleHooks::OWN_FRAME)
    }

    /// C `special()` returns at its top while the record is active
    /// (tableRecord.c:612-615): what a motor's chain puts in the middle of a
    /// move is stored, and derives nothing. The rest of it is [`Self::on_put`],
    /// which a refused store does not reach.
    fn special_own(&mut self, _field: &str, after: bool, own: OwnFrame<'_>) -> CaResult<()> {
        if !after {
            self.put_from_yang = (!own.of(self).pact()).then_some(self.yang);
        }
        Ok(())
    }

    fn on_put(&mut self, field: &str) {
        let Some(old_yang) = self.put_from_yang.take() else {
            return;
        };
        match field {
            // Geometry parameter changes -> re-initialize
            "LX" | "LZ" | "SX" | "SY" | "SZ" | "RX" | "RY" | "RZ" => {
                self.do_init_geometry();
                self.sync = 1;
            }
            "GEOM" => {
                self.do_init_geometry();
                self.sync = 1;
            }
            "YANG" => {
                // C special() runs two passes around the YANG write:
                //   before (old yang): LabToLocal(ax0)  = RotY(ax0, +old*D2R)
                //   after  (new yang): LocalToLab(ax0)  = RotY(ax0, -new*D2R)
                // Net: ax0 := RotY(ax0, (old - new)*D2R), mixing the X/Z and
                // AX/AZ offset components so the user offsets stay physically
                // fixed as the table yaw changes.
                if old_yang != self.yang {
                    let ax0 = self.user_offset();
                    let tmp = lab_to_local(old_yang, &ax0);
                    let rotated = local_to_lab(self.yang, &tmp);
                    self.set_user_offset(&rotated);
                }
                self.sync = 1;
            }
            // Absolute user limits -> update relative
            "UHAX" | "UHAY" | "UHAZ" | "UHX" | "UHY" | "UHZ" | "ULAX" | "ULAY" | "ULAZ" | "ULX"
            | "ULY" | "ULZ" => {
                // Map field name to index in the 12-element absolute limit space
                let abs_hi = ["UHAX", "UHAY", "UHAZ", "UHX", "UHY", "UHZ"];
                let abs_lo = ["ULAX", "ULAY", "ULAZ", "ULX", "ULY", "ULZ"];
                let ax0 = self.user_offset();

                if let Some(idx) = abs_hi.iter().position(|&f| f == field) {
                    let uhax = self.user_hi_abs();
                    let mut uhaxr = self.user_hi_rel();
                    uhaxr[idx] = uhax[idx] - ax0[idx];
                    self.set_user_hi_rel(&uhaxr);
                    self.special_posts |= AxisPost::HiRel.bit(idx);
                } else if let Some(idx) = abs_lo.iter().position(|&f| f == field) {
                    let ulax = self.user_lo_abs();
                    let mut ulaxr = self.user_lo_rel();
                    ulaxr[idx] = ulax[idx] - ax0[idx];
                    self.set_user_lo_rel(&ulaxr);
                    self.special_posts |= AxisPost::LoRel.bit(idx);
                }
            }
            // Relative user limits -> update absolute
            "UHAXR" | "UHAYR" | "UHAZR" | "UHXR" | "UHYR" | "UHZR" | "ULAXR" | "ULAYR"
            | "ULAZR" | "ULXR" | "ULYR" | "ULZR" => {
                let rel_hi = ["UHAXR", "UHAYR", "UHAZR", "UHXR", "UHYR", "UHZR"];
                let rel_lo = ["ULAXR", "ULAYR", "ULAZR", "ULXR", "ULYR", "ULZR"];
                let ax0 = self.user_offset();

                if let Some(idx) = rel_hi.iter().position(|&f| f == field) {
                    let uhaxr = self.user_hi_rel();
                    let mut uhax = self.user_hi_abs();
                    uhax[idx] = uhaxr[idx] + ax0[idx];
                    self.set_user_hi_abs(&uhax);
                    self.special_posts |= AxisPost::Hi.bit(idx);
                } else if let Some(idx) = rel_lo.iter().position(|&f| f == field) {
                    let ulaxr = self.user_lo_rel();
                    let mut ulax = self.user_lo_abs();
                    ulax[idx] = ulaxr[idx] + ax0[idx];
                    self.set_user_lo_abs(&ulax);
                    self.special_posts |= AxisPost::Lo.bit(idx);
                }
            }
            "SSET" => {
                self.set = SetMode::Set;
                self.special_posts |= 1;
            }
            "SUSE" => {
                self.set = SetMode::Use;
                self.special_posts |= 1;
            }
            "SYNC" => {
                self.sync = 1;
                self.special_posts |= 1 << 1;
            }
            "INIT" => {
                self.init = 1;
                self.special_posts |= 1 << 2;
            }
            "ZERO" => {
                self.zero = 1;
                self.special_posts |= 1 << 3;
            }
            "READ" => {
                self.read = 1;
                self.special_posts |= 1 << 4;
            }
            "AUNIT" => {
                // Update angle unit label and conversion
                self.aegu = self.aunit.label().into();
                self.torad = self.aunit.torad();
                self.special_posts |= 1 << 5;

                // Convert user limits if unit changed
                if self.curr_aunit != self.aunit {
                    let convert_fact = match self.curr_aunit {
                        AngleUnit::Degrees => 1.0e6 * D2R,
                        AngleUnit::Microradians => 1.0e-6 / D2R,
                    };
                    // Convert angle-related absolute/relative limits and offsets
                    let mut uhax = self.user_hi_abs();
                    let mut ulax = self.user_lo_abs();
                    let mut uhaxr = self.user_hi_rel();
                    let mut ulaxr = self.user_lo_rel();
                    let mut ax0 = self.user_offset();

                    for i in 0..3 {
                        uhax[i] *= convert_fact;
                        ulax[i] *= convert_fact;
                        uhaxr[i] *= convert_fact;
                        ulaxr[i] *= convert_fact;
                        ax0[i] *= convert_fact;
                        for derived in [
                            AxisPost::Hi,
                            AxisPost::Lo,
                            AxisPost::HiRel,
                            AxisPost::LoRel,
                            AxisPost::Offset,
                        ] {
                            self.special_posts |= derived.bit(i);
                        }
                    }

                    self.set_user_hi_abs(&uhax);
                    self.set_user_lo_abs(&ulax);
                    self.set_user_hi_rel(&uhaxr);
                    self.set_user_lo_rel(&ulaxr);
                    self.set_user_offset(&ax0);
                }

                self.sync = 1;
                self.curr_aunit = self.aunit;
            }
            _ => {}
        }
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        dbd_generated::TABLE_FIELDS
    }

    fn declared_dbaddr_fields(&self) -> Option<&'static [&'static str]> {
        Some(dbd_generated::TABLE_DBADDR)
    }

    /// C `monitor()` (tableRecord.c:882-915): each field that moved since
    /// `process()` saved it, with `recGblResetAlarms | DBE_VALUE`.
    fn monitor(&mut self, m: &mut epics_base_rs::server::record::Monitor<'_>) {
        let mask = m.alarm_mask() | EventMask::VALUE;
        self.moved_since_entry(|ix| m.post_ix(ix, mask));
        let marks = self.take_cycle_posted_fields();
        m.post_marks(marks, mask);
    }

    /// C `tableRecord.c::special()` posts SET on an `SSET`/`SUSE` write, SYNC,
    /// INIT, ZERO or READ on its own write and what it derives from a limit or
    /// AUNIT, each with a literal `DBE_VALUE` (tableRecord.c:634-712);
    /// `process()` posts the one it clears (449-503).
    fn take_cycle_posted_fields(&mut self) -> CycleMarks {
        CycleMarks::of(
            &SPECIAL_POSTS,
            u128::from(std::mem::take(&mut self.special_posts)),
        )
    }

    /// Per-field metadata C `tableRecord.c` serves through its RSET callbacks:
    /// `get_units` (angle-class fields → `aegu`, all others → `legu`;
    /// tableRecord.c:758-772), `get_graphic_double` / `get_control_double`
    /// (the six user coordinates AX,AY,AZ,X,Y,Z report disp & ctrl limits =
    /// `(hlax[i], llax[i])`; :784-787, :801-804), and `get_precision`
    /// (`VERS` → 2, every other record-specific field → the `PREC` field,
    /// dbCommon → `recGblGetPrec`; :819-826). The framework has no record-level
    /// metadata for
    /// the `table` type, so without this hook a DBR_GR/CTRL/units request
    /// returned no units and default (unset) limits.
    fn field_metadata_override(&self, field: &str) -> Option<FieldMetadataOverride> {
        // C get_units: angle-class fields → aegu, every other field → legu.
        let units = if TABLE_ANGULAR_UNIT_FIELDS
            .iter()
            .any(|f| f.eq_ignore_ascii_case(field))
        {
            self.aegu.clone()
        } else {
            self.legu.clone()
        };
        let mut ov = FieldMetadataOverride {
            units: Some(units),
            ..Default::default()
        };

        // C get_precision (tableRecord.c:813-828): VERS reports precision 2;
        // every other record-specific field (fieldIndex >= tableRecordVAL)
        // reports the record's PREC field; dbCommon fields (index < VAL) fall
        // through to the framework's recGblGetPrec. `field_list()` holds exactly
        // the record-specific fields (no dbCommon names), so membership is the
        // `>= tableRecordVAL` boundary.
        if field.eq_ignore_ascii_case("VERS") {
            ov.precision = Some(2);
        } else if self
            .field_list()
            .iter()
            .any(|d| d.name.eq_ignore_ascii_case(field))
        {
            ov.precision = Some(self.prec);
        }

        // C get_graphic_double / get_control_double: the six user-coordinate
        // fields (the first six after AX) report disp & ctrl limits drawn from
        // the calculated user limits hlax[i] (upper) / llax[i] (lower).
        const COORDS: [&str; 6] = ["AX", "AY", "AZ", "X", "Y", "Z"];
        if let Some(i) = COORDS.iter().position(|c| c.eq_ignore_ascii_case(field)) {
            let limits = (self.calc_hi_limit()[i], self.calc_lo_limit()[i]);
            ov.disp_limits = Some(limits);
            ov.ctrl_limits = Some(limits);
        }

        Some(ov)
    }

    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 0 {
            self.vers = VERSION;
            self.val = 0.0;

            if self.aunit == AngleUnit::Degrees {
                self.aegu = "degrees".into();
                self.torad = D2R;
            } else {
                self.aegu = "ur".into();
                self.torad = 1.0e-6;
            }
            self.curr_aunit = self.aunit;

            // Initialize geometry
            self.do_init_geometry();

            // Init user and internal motor values to zero
            let ax0 = self.user_offset();
            let uhax = self.user_hi_abs();
            let ulax = self.user_lo_abs();
            let mut uhaxr = [0.0; 6];
            let mut ulaxr = [0.0; 6];
            for i in 0..6 {
                uhaxr[i] = uhax[i] - ax0[i];
                ulaxr[i] = ulax[i] - ax0[i];
            }

            self.set_user_drive(&[0.0; 6]);
            self.set_motor_drive(&[0.0; 6]);

            let mut axl = [0.0; 6];
            axl.copy_from_slice(&ax0);
            self.set_user_last(&axl);

            self.set_user_hi_rel(&uhaxr);
            self.set_user_lo_rel(&ulaxr);

            return Ok(());
        }

        // Pass 1 with each read answered as an unset link's.
        let mut answer = None;
        while self.init_pass1_step(answer.take()).is_some() {
            answer = Some(LinkFetch::NoData);
        }
        Ok(())
    }

    fn init_record_step(
        &mut self,
        answer: Option<LinkFetch>,
    ) -> CaResult<Option<(&'static str, LinkReadAs)>> {
        Ok(self
            .init_pass1_step(answer)
            .map(|link| (link, LinkReadAs::Double)))
    }

    /// C `init_record` ends in `monitor(ptbl)` (`tableRecord.c:405`), whose
    /// `recGblResetAlarms` (`:882`) clears the born UDF/INVALID with no
    /// `checkAlarms` before it; UDF stays 1 until `process()` (`:437`).
    fn init_resets_alarms(&self) -> bool {
        true
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}

// ===========================================================================
// Tests
// ===========================================================================

#[cfg(test)]
#[allow(clippy::excessive_precision, clippy::needless_range_loop)]
mod tests {
    use super::*;

    /// The declared name a post table entry `ix` stands for.
    fn name(ix: epics_base_rs::server::record::FieldIx) -> &'static str {
        epics_base_rs::server::record::field_at(dbd_generated::TABLE_FIELDS, ix)
            .expect("declared")
            .name
    }

    /// The link a read result names is never looked at: the cycle resumes
    /// from the read [`Resume`] holds, so no name is compared on the way.
    #[test]
    fn link_read_result_resumes_from_its_own_cursor() {
        let mut t = TableRecord::default();
        t.lnk_stat[0].can_rw_drive = true;
        t.lnk_stat[1].can_rw_drive = true;
        let reads = |actions: Vec<ProcessAction>| -> Vec<&'static str> {
            actions
                .iter()
                .map(|a| match a {
                    ProcessAction::ReadDbLink { link_field, .. } => *link_field,
                    other => panic!("{other:?}"),
                })
                .collect()
        };
        assert_eq!(reads(t.next_read(Stage::Readbacks, 0)), ["R0XI"]);
        let next = t.link_read_result("not a link", LinkRead::Succeeded);
        assert_eq!(reads(next.into_vec()), ["R0YI"]);
        let next = t.link_read_result("not a link", LinkRead::Failed);
        assert!(next.into_vec().is_empty());
        assert_eq!(t.resume, Resume::default());
    }

    /// `field_is_dbaddr` answers from the generated `SPC_DBADDR` list, which
    /// is the `.dbd`'s declared special on every field.
    #[test]
    fn the_dbaddr_list_is_the_generated_one() {
        use epics_base_rs::server::record::{FieldDeclaration, Special};

        let rec = TableRecord::new();
        assert!(std::ptr::eq(
            rec.declared_dbaddr_fields().unwrap(),
            dbd_generated::record_dbaddr_fields("table").unwrap()
        ));
        for desc in rec.field_list() {
            assert_eq!(
                rec.field_is_dbaddr(desc.name),
                desc.declared_special == Special::DbAddr,
                "{}",
                desc.name
            );
        }
    }

    /// Helper: create a table record with SRI geometry and typical dimensions.
    fn make_sri_table() -> TableRecord {
        let mut t = TableRecord::new();
        t.geom = Geometry::Sri;
        t.lx = 200.0;
        t.lz = 300.0;
        t.sx = 100.0;
        t.sy = 50.0;
        t.sz = 150.0;
        t.yang = 0.0;
        t.torad = D2R;
        t.aunit = AngleUnit::Degrees;
        // All motors connected
        for s in &mut t.lnk_stat {
            s.can_rw_drive = true;
            s.can_read_limits = true;
            s.can_read_position = true;
            s.can_rw_speed = true;
        }
        t.do_init_geometry();
        t
    }

    fn make_geocars_table() -> TableRecord {
        let mut t = make_sri_table();
        t.geom = Geometry::Geocars;
        t.do_init_geometry();
        t
    }

    fn make_pnc_table() -> TableRecord {
        let mut t = make_sri_table();
        t.geom = Geometry::Pnc;
        t.do_init_geometry();
        t
    }

    #[test]
    fn a_sine_past_one_is_a_right_angle_only_by_a_rounding() {
        let ay = |sine: f64| {
            let bb = [[0.0; 3], [0.0; 3], [sine, 0.0, 0.0]];
            let (q, q1) = ([0.0; 3], [-1.0, 0.0, 0.0]);
            pivot_point_vector_to_local_user_angles(&bb, D2R, &q, &q1, &q)[AY_6]
        };
        for past in [0.0, f64::EPSILON, 1.0e-12] {
            assert_eq!([ay(1.0 + past), ay(-1.0 - past)], [90.0, -90.0], "{past}");
        }
        for past in [1.0e-8, 0.5] {
            assert!(
                ay(1.0 + past).is_nan() && ay(-1.0 - past).is_nan(),
                "{past}"
            );
        }
        assert!((ay(0.5) - 30.0).abs() < 1.0e-12);
    }

    /// Tables whose own motor positions at a right angle give a sine past 1.
    #[test]
    fn a_table_at_a_right_angle_reads_back() {
        for (geom, [lx, lz, sx, sy, sz, rx, ry, rz], user) in [
            (
                Geometry::Sri,
                [159.0, 123.0, -1.0, -47.0, 6.0, 40.0, -32.0, -34.0],
                [0.0, 90.0, 0.0, 3.0, -3.0, 0.0],
            ),
            (
                Geometry::Geocars,
                [157.0, 61.0, 7.0, -50.0, 5.0, -34.0, 31.0, 34.0],
                [0.0, 90.0, 0.0, 2.0, -9.0, 2.0],
            ),
            (
                Geometry::Pnc,
                [187.0, 101.0, 27.0, -13.0, 8.0, -35.0, 13.0, -41.0],
                [0.0, -90.0, 0.0, 9.0, 5.0, -4.0],
            ),
        ] {
            let mut t = make_sri_table();
            t.geom = geom;
            (t.lx, t.lz) = (lx, lz);
            (t.sx, t.sy, t.sz) = (sx, sy, sz);
            (t.rx, t.ry, t.rz) = (rx, ry, rz);
            t.do_init_geometry();
            let motors = t.do_user_to_motor(&user);
            let back = t.do_motor_to_user(&motors);
            for (got, want) in back.into_iter().zip(user) {
                assert!((got - want).abs() < 1.0e-4, "{geom:?}: {back:?}");
            }

            let mut torn = motors;
            torn[M2X] += 1000.0;
            assert!(t.do_motor_to_user(&torn)[AY_6].is_nan(), "{geom:?}");
        }
    }

    fn make_newport_table() -> TableRecord {
        let mut t = make_sri_table();
        t.geom = Geometry::Newport;
        t.do_init_geometry();
        t
    }

    #[test]
    fn test_newport_translation_limits_use_raw_angle_norm() {
        // C NaiveMotorToPivotPointVector rebuilds the Newport rotation matrix
        // from the RAW user angles (MakeRotationMatrix(&ptbl->ax),
        // tableRecord.c:1281), so the `norm` (a[*][Y]) used for the X/Z
        // translation limits comes from raw ax -- not the offset+yaw matrix
        // user_to_motor builds. With yaw=30 and AZ=7 the two norms differ, so
        // the translation limits differ. Golden values are the raw-angle-norm
        // (C-faithful) results; the offset+yaw norm would give hlx=21.0287,
        // hlz=13.6376.
        let mut t = make_newport_table();
        t.yang = 30.0;
        t.az = 7.0; // raw user AZ angle
        t.set_hi_motor_limit(&[10.0; 6]);
        t.set_lo_motor_limit(&[-10.0; 6]);

        t.do_calc_user_limits();

        assert!(
            (t.hlx - 21.473_060_058_124_826).abs() < 1e-9,
            "hlx = {}",
            t.hlx
        );
        assert!(
            (t.hlz - 14.244_655_435_846_859).abs() < 1e-9,
            "hlz = {}",
            t.hlz
        );
        assert!(
            (t.llx - -7.958_286_964_191_689).abs() < 1e-9,
            "llx = {}",
            t.llx
        );
        assert!(
            (t.llz - -14.294_546_073_893_386).abs() < 1e-9,
            "llz = {}",
            t.llz
        );
    }

    #[test]
    fn test_rotation_matrix_identity() {
        let u = [0.0; 6];
        let a = make_rotation_matrix(D2R, &u);
        for i in 0..3 {
            for j in 0..3 {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (a[i][j] - expected).abs() < 1e-12,
                    "a[{}][{}] = {}, expected {}",
                    i,
                    j,
                    a[i][j],
                    expected
                );
            }
        }
    }

    #[test]
    fn test_rotation_matrix_small_angle() {
        let ax = 1.0; // 1 degree
        let u = [ax, 0.0, 0.0, 0.0, 0.0, 0.0];
        let a = make_rotation_matrix(D2R, &u);
        // a[1][2] = sin(ax) * cos(0) = sin(1 deg)
        assert!((a[1][2] - (1.0f64).to_radians().sin()).abs() < 1e-12);
        // a[2][2] = cos(ax) * cos(0) = cos(1 deg)
        assert!((a[2][2] - (1.0f64).to_radians().cos()).abs() < 1e-12);
    }

    #[test]
    fn test_lab_to_local_roundtrip() {
        let yang = 30.0;
        let orig = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let local = lab_to_local(yang, &orig);
        let back = local_to_lab(yang, &local);
        for i in 0..6 {
            assert!(
                (back[i] - orig[i]).abs() < 1e-12,
                "component {} mismatch: {} vs {}",
                i,
                back[i],
                orig[i]
            );
        }
    }

    #[test]
    fn test_rot_y_preserves_y() {
        let v = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let out = rot_y(&v, 0.5);
        assert!((out[Y_6] - v[Y_6]).abs() < 1e-12);
        assert!((out[AY_6] - v[AY_6]).abs() < 1e-12);
    }

    #[test]
    fn test_polint_linear() {
        // Interpolate y = 2x + 1
        let xa = [0.0, 1.0, 2.0, 3.0];
        let ya = [1.0, 3.0, 5.0, 7.0];
        let (y, _dy) = polint(&xa, &ya, 1.5).unwrap();
        assert!((y - 4.0).abs() < 1e-10, "polint linear: got {}", y);
    }

    #[test]
    fn test_polint_quadratic() {
        // Interpolate y = x^2
        let xa = [0.0, 1.0, 2.0, 3.0, 4.0];
        let ya = [0.0, 1.0, 4.0, 9.0, 16.0];
        let (y, _dy) = polint(&xa, &ya, 2.5).unwrap();
        assert!((y - 6.25).abs() < 1e-10, "polint quadratic: got {}", y);
    }

    #[test]
    fn test_r6_62_polint_matches_c_at_every_starting_sample() {
        // R6-62 / tableRecord.c:1918,1934,1945. C's `ns` is 1-based and
        // `*y=ya[ns--]` leaves it at the 0-based index of the closest sample.
        // The port decremented a 0-based `ns` a second time and clamped it with
        // saturating_sub, so the c/d walk took the wrong tableau entries — for a
        // target nearest sample 0 (`ns` clamped at 0 instead of going negative),
        // and again whenever the d-branch walked `ns` down to 0 with iterations
        // still to run.
        //
        // Neville's algorithm reconstructs the interpolating polynomial exactly,
        // so a cubic through 4 samples must come back exactly for every x. `dy`
        // (the last correction taken) is path-dependent and pins the index walk:
        // the expected values below are printed by the unmodified C `polint`
        // called as FindLimit does, `polint(&motor[-1], &user[-1], n, ...)`
        // (tableRecord.c:1986).
        let f = |x: f64| 2.0 * x * x * x - 3.0 * x * x + x - 5.0;
        let xa = [0.0, 1.0, 2.0, 3.0];
        let ya = [f(0.0), f(1.0), f(2.0), f(3.0)];

        // (x, dy from C)
        let cases = [
            (0.10, 0.342),                 // nearest sample 0 — the cited case
            (0.25, 0.65625),               // nearest sample 0
            (0.49, 0.754_698_000_000_001), // nearest sample 0, at the tie edge
            (0.90, 0.198),                 // nearest sample 1
            (1.10, -0.198),                // nearest sample 1
            (1.60, -0.768),                // nearest sample 2
            (2.40, 2.688),                 // nearest sample 2
            (2.90, -0.342),                // nearest sample 3 (last)
            (3.40, 2.688),                 // extrapolation above the last sample
            (-0.50, -3.75),                // extrapolation below sample 0
        ];

        for (x, want_dy) in cases {
            let (y, dy) = polint(&xa, &ya, x).unwrap();
            assert!(
                (y - f(x)).abs() < 1e-9,
                "x={x}: y={y}, want {} (Neville must be exact on a cubic)",
                f(x)
            );
            assert!(
                (dy - want_dy).abs() < 1e-9,
                "x={x}: dy={dy}, want {want_dy} (C takes a different tableau path)"
            );
        }
    }

    #[test]
    fn test_r6_62_polint_two_samples_nearest_first() {
        // n == 2 with the target nearest sample 0: only m == 1 runs, the test is
        // `2*0 < 2-1` -> true, so C adds c[0-based 0]. The pre-fix code evaluated
        // `2*(0+1) < 1` -> false and took d[0] instead.
        let xa = [0.0, 10.0];
        let ya = [100.0, 200.0]; // y = 100 + 10x
        let (y, _dy) = polint(&xa, &ya, 1.0).unwrap();
        assert!((y - 110.0).abs() < 1e-9, "got {y}, want 110");
    }

    #[test]
    fn test_sri_zero_motors_give_zero_user() {
        let mut t = make_sri_table();
        let m = [0.0; 6];
        let u = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(u[i].abs() < 1e-10, "SRI zero motors: u[{}] = {}", i, u[i]);
        }
    }

    #[test]
    fn test_geocars_zero_motors_give_zero_user() {
        let mut t = make_geocars_table();
        let m = [0.0; 6];
        let u = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                u[i].abs() < 1e-10,
                "GEOCARS zero motors: u[{}] = {}",
                i,
                u[i]
            );
        }
    }

    #[test]
    fn test_pnc_zero_motors_give_zero_user() {
        let mut t = make_pnc_table();
        let m = [0.0; 6];
        let u = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(u[i].abs() < 1e-10, "PNC zero motors: u[{}] = {}", i, u[i]);
        }
    }

    #[test]
    fn test_newport_zero_motors_give_zero_user() {
        let mut t = make_newport_table();
        let m = [0.0; 6];
        let u = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                u[i].abs() < 1e-10,
                "Newport zero motors: u[{}] = {}",
                i,
                u[i]
            );
        }
    }

    #[test]
    fn test_sri_user_to_motor_roundtrip() {
        let mut t = make_sri_table();
        let user_orig = [0.5, -0.3, 0.2, 1.0, -0.5, 0.8];
        let m = t.do_user_to_motor(&user_orig);
        let user_back = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                (user_back[i] - user_orig[i]).abs() < 1e-6,
                "SRI roundtrip: u[{}] = {} vs {}",
                i,
                user_back[i],
                user_orig[i]
            );
        }
    }

    #[test]
    fn test_geocars_user_to_motor_roundtrip() {
        let mut t = make_geocars_table();
        let user_orig = [0.5, -0.3, 0.2, 1.0, -0.5, 0.8];
        let m = t.do_user_to_motor(&user_orig);
        let user_back = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                (user_back[i] - user_orig[i]).abs() < 1e-6,
                "GEOCARS roundtrip: u[{}] = {} vs {}",
                i,
                user_back[i],
                user_orig[i]
            );
        }
    }

    #[test]
    fn test_pnc_user_to_motor_roundtrip() {
        let mut t = make_pnc_table();
        let user_orig = [0.5, -0.3, 0.2, 1.0, -0.5, 0.8];
        let m = t.do_user_to_motor(&user_orig);
        let user_back = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                (user_back[i] - user_orig[i]).abs() < 1e-6,
                "PNC roundtrip: u[{}] = {} vs {}",
                i,
                user_back[i],
                user_orig[i]
            );
        }
    }

    #[test]
    fn test_newport_user_to_motor_roundtrip() {
        let mut t = make_newport_table();
        let user_orig = [0.5, -0.3, 0.2, 1.0, -0.5, 0.8];
        let m = t.do_user_to_motor(&user_orig);
        let user_back = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                (user_back[i] - user_orig[i]).abs() < 1e-5,
                "Newport roundtrip: u[{}] = {} vs {}",
                i,
                user_back[i],
                user_orig[i]
            );
        }
    }

    #[test]
    fn test_sri_motor_to_user_roundtrip() {
        let mut t = make_sri_table();
        let motor_orig = [0.5, 0.3, -0.2, 0.1, -0.4, 0.6];
        let u = t.do_motor_to_user(&motor_orig);
        let motor_back = t.do_user_to_motor(&u);
        for i in 0..6 {
            assert!(
                (motor_back[i] - motor_orig[i]).abs() < 1e-6,
                "SRI motor roundtrip: m[{}] = {} vs {}",
                i,
                motor_back[i],
                motor_orig[i]
            );
        }
    }

    #[test]
    fn test_geocars_motor_to_user_roundtrip() {
        let mut t = make_geocars_table();
        let motor_orig = [0.5, 0.3, -0.2, 0.1, -0.4, 0.6];
        let u = t.do_motor_to_user(&motor_orig);
        let motor_back = t.do_user_to_motor(&u);
        for i in 0..6 {
            assert!(
                (motor_back[i] - motor_orig[i]).abs() < 1e-6,
                "GEOCARS motor roundtrip: m[{}] = {} vs {}",
                i,
                motor_back[i],
                motor_orig[i]
            );
        }
    }

    #[test]
    fn test_pnc_motor_to_user_roundtrip() {
        let mut t = make_pnc_table();
        let motor_orig = [0.5, 0.3, -0.2, 0.1, -0.4, 0.6];
        let u = t.do_motor_to_user(&motor_orig);
        let motor_back = t.do_user_to_motor(&u);
        for i in 0..6 {
            assert!(
                (motor_back[i] - motor_orig[i]).abs() < 1e-6,
                "PNC motor roundtrip: m[{}] = {} vs {}",
                i,
                motor_back[i],
                motor_orig[i]
            );
        }
    }

    #[test]
    fn test_newport_motor_to_user_roundtrip() {
        let mut t = make_newport_table();
        let motor_orig = [0.5, 0.3, -0.2, 0.1, -0.4, 0.6];
        let u = t.do_motor_to_user(&motor_orig);
        let motor_back = t.do_user_to_motor(&u);
        for i in 0..6 {
            assert!(
                (motor_back[i] - motor_orig[i]).abs() < 1e-4,
                "Newport motor roundtrip: m[{}] = {} vs {}",
                i,
                motor_back[i],
                motor_orig[i]
            );
        }
    }

    #[test]
    fn test_pure_translation_y() {
        let mut t = make_sri_table();
        let user = [0.0, 0.0, 0.0, 0.0, 2.0, 0.0]; // Y translation only
        let m = t.do_user_to_motor(&user);
        // All Y motors should be 2.0, X and Z motors should be 0
        assert!((m[M0Y] - 2.0).abs() < 1e-10, "M0Y = {}", m[M0Y]);
        assert!((m[M1Y] - 2.0).abs() < 1e-10, "M1Y = {}", m[M1Y]);
        assert!((m[M2Y] - 2.0).abs() < 1e-10, "M2Y = {}", m[M2Y]);
        assert!(m[M0X].abs() < 1e-10, "M0X = {}", m[M0X]);
        assert!(m[M2X].abs() < 1e-10, "M2X = {}", m[M2X]);
        assert!(m[M2Z].abs() < 1e-10, "M2Z = {}", m[M2Z]);
    }

    #[test]
    fn test_motor_limit_viol() {
        let m = [5.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let hm = [3.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let lm = [-3.0, -10.0, -10.0, -10.0, -10.0, -10.0];
        let mut lnk = [LinkStatus::default(); 6];
        for s in &mut lnk {
            s.can_rw_drive = true;
            s.can_read_limits = true;
        }
        assert!(motor_limit_viol(&m, &hm, &lm, &lnk));

        let m2 = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(!motor_limit_viol(&m2, &hm, &lm, &lnk));
    }

    #[test]
    fn test_user_limit_viol() {
        let ax = [5.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let hl = [3.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let ll = [-3.0, -10.0, -10.0, -10.0, -10.0, -10.0];
        assert!(user_limit_viol(&ax, &hl, &ll));

        let ax2 = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(!user_limit_viol(&ax2, &hl, &ll));
    }

    #[test]
    fn test_zero_table() {
        let mut ax = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let mut ax0 = [0.0; 6];
        let axl = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let uhax = [10.0; 6];
        let ulax = [-10.0; 6];
        let mut uhaxr = [0.0; 6];
        let mut ulaxr = [0.0; 6];

        zero_table(
            &mut ax, &mut ax0, &axl, &uhax, &ulax, &mut uhaxr, &mut ulaxr,
        );

        for i in 0..6 {
            assert!(ax[i].abs() < 1e-12);
            assert!((ax0[i] - axl[i]).abs() < 1e-12);
            assert!((uhaxr[i] - (uhax[i] - ax0[i])).abs() < 1e-12);
            assert!((ulaxr[i] - (ulax[i] - ax0[i])).abs() < 1e-12);
        }
    }

    #[test]
    fn test_yang_rotation() {
        let mut t = make_sri_table();
        t.yang = 45.0;
        let user = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0]; // X translation
        let m = t.do_user_to_motor(&user);
        let u_back = t.do_motor_to_user(&m);
        for i in 0..6 {
            assert!(
                (u_back[i] - user[i]).abs() < 1e-6,
                "YANG roundtrip: u[{}] = {} vs {}",
                i,
                u_back[i],
                user[i]
            );
        }
    }

    #[test]
    fn test_init_geometry_produces_valid_inverse() {
        let t = make_sri_table();
        // b is the inverse of the matrix formed from pivot-point vectors.
        // Verify that b * (pp1-pp0, pp2-pp1, cross) gives identity-like results.
        let ppo0 = t.ppo0;
        let ppo1 = t.ppo1;
        let ppo2 = t.ppo2;

        let av = ppo1[X] - ppo0[X];
        let bv = ppo1[Y] - ppo0[Y];
        let cv = ppo1[Z] - ppo0[Z];
        let dv = ppo2[X] - ppo1[X];
        let ev = ppo2[Y] - ppo1[Y];
        let fv = ppo2[Z] - ppo1[Z];
        let gv = bv * fv - cv * ev;
        let hv = cv * dv - av * fv;
        let iv = av * ev - bv * dv;

        // b * [row0, row1, row2] should give identity
        let mat = [[av, bv, cv], [dv, ev, fv], [gv, hv, iv]];
        for i in 0..3 {
            for j in 0..3 {
                let mut val = 0.0;
                for k in 0..3 {
                    val += t.b[i][k] * mat[k][j];
                }
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (val - expected).abs() < 1e-10,
                    "b*M[{}][{}] = {}, expected {}",
                    i,
                    j,
                    val,
                    expected
                );
            }
        }
    }

    #[test]
    fn test_get_put_field() {
        let mut t = TableRecord::new();
        t.put_field("AX", EpicsValue::Double(1.5)).unwrap();
        assert_eq!(t.get_field("AX"), Some(EpicsValue::Double(1.5)));

        // A SPC_NOMOD field is stored; the database's gate refuses a client put.
        t.put_field("AXRB", EpicsValue::Double(1.0)).unwrap();
        assert_eq!(t.get_field("AXRB"), Some(EpicsValue::Double(1.0)));
        t.put_field_internal("R0X", EpicsValue::Double(3.0))
            .unwrap();
        assert_eq!(t.get_field("R0X"), Some(EpicsValue::Double(3.0)));

        // Field not found
        assert!(t.put_field("NOPE", EpicsValue::Double(0.0)).is_err());
        assert_eq!(t.get_field("NOPE"), None);
    }

    #[test]
    fn test_set_mode_updates_offsets() {
        let mut t = make_sri_table();
        // Simulate having moved: set AXL to something nonzero
        t.axl = 1.0;
        t.ax = 0.5; // current drive
        // Switch to SET mode
        t.set = SetMode::Set;
        // Process should update offsets
        let _ = t.process();
        // Offset should be AXL - AX = 1.0 - 0.5 = 0.5
        assert!((t.ax0 - 0.5).abs() < 1e-10, "ax0 = {}", t.ax0);
    }

    /// `dbPut` of an idle record's field.
    fn put(t: &mut TableRecord, field: &str, value: EpicsValue) {
        t.put_from_yang = Some(t.yang);
        t.put_field(field, value).unwrap();
        t.on_put(field);
    }

    #[test]
    fn test_aunit_conversion_on_put() {
        let mut t = TableRecord::new();
        t.aunit = AngleUnit::Degrees;
        t.curr_aunit = AngleUnit::Degrees;
        t.uhax = 10.0; // 10 degrees
        t.ulax = -10.0;

        // Switch to microradians
        put(&mut t, "AUNIT", EpicsValue::Enum(1));

        let expected_factor = 1.0e6 * D2R;
        assert!(
            (t.uhax - 10.0 * expected_factor).abs() < 1e-3,
            "uhax after conversion: {}",
            t.uhax
        );
        assert!((t.torad - 1.0e-6).abs() < 1e-15);
        assert_eq!(t.aegu, "ur");
    }

    #[test]
    fn test_yang_rotates_user_offsets() {
        // C special() rotates the ax0 user-offset block by (old_yang - new_yang)
        // around Y (mixing X<->Z and AX<->AZ). With old=0, new=90deg the net is
        // RotY(ax0, -90deg): an X/AX offset rotates fully into Z/AZ.
        let mut t = TableRecord::new();
        t.yang = 0.0;
        t.ax0 = 1.0;
        t.az0 = 0.0;
        t.x0 = 2.0;
        t.z0 = 0.0;

        put(&mut t, "YANG", EpicsValue::Double(90.0));

        assert!(t.ax0.abs() < 1e-9, "ax0 = {}", t.ax0);
        assert!((t.az0 - 1.0).abs() < 1e-9, "az0 = {}", t.az0);
        assert!(t.x0.abs() < 1e-9, "x0 = {}", t.x0);
        assert!((t.z0 - 2.0).abs() < 1e-9, "z0 = {}", t.z0);
    }

    fn moving(own: [f64; 2], mask: u8) -> Move {
        let [x, y] = own.map(Some);
        let own = [x, y, None, None, None, None];
        Move {
            read: own,
            own,
            mask,
            left: 0,
        }
    }

    /// Runs the move's put chain from `next`, failing the puts `fails` names
    /// by their place in the chain: (link, value) per put.
    fn run_puts(
        t: &mut TableRecord,
        mut next: Vec<ProcessAction>,
        fails: &[usize],
    ) -> Vec<(&'static str, f64)> {
        let mut puts = Vec::new();
        while let [ProcessAction::WriteDbLink { link_field, value }] = next.as_slice() {
            puts.push((*link_field, value.to_f64().unwrap()));
            next = t
                .set_out_link_write_status(
                    link_field,
                    &value.clone(),
                    match fails.contains(&(puts.len() - 1)) {
                        true => Err(epics_base_rs::error::DbStatus::FAILED),
                        false => Ok(()),
                    },
                    &mut epics_base_rs::server::device_support::Dpvt::Null,
                )
                .into_vec();
        }
        puts
    }

    #[test]
    fn test_speed_restore_covers_all_speed_capable_motors() {
        // C RestoreMotorSpeeds restores the saved speed on EVERY can_RW_speed
        // motor (tableRecord.c:998-1006), not just the ones in motor_move_mask.
        let mut t = TableRecord::new();
        for i in 0..6 {
            t.lnk_stat[i].can_rw_speed = i < 2; // motors 0 and 1 speed-capable
            t.lnk_stat[i].can_rw_drive = false;
        }
        t.v0x = 5.0;
        let saved = [11.0, 22.0];

        // Only motor 0 is in the move mask; motor 1 stays put.
        let next = t.next_write(moving(saved, 0b01), 0);
        assert_eq!(
            run_puts(&mut t, next, &[]),
            [("V0XL", 5.0), ("V0XL", 11.0), ("V0YL", 22.0)]
        );
    }

    /// ProcessOutputLinks returns at a failed put (tableRecord.c:937-950);
    /// every speed is put back that can be.
    #[test]
    fn a_failed_put_ends_the_move_and_a_failed_restore_nothing() {
        let mut t = TableRecord::new();
        for i in 0..6 {
            t.lnk_stat[i].can_rw_speed = i < 2;
            t.lnk_stat[i].can_rw_drive = i < 2;
        }
        t.v0x = 5.0;
        t.v0y = 6.0;
        t.m0x = 1.0;
        t.m0y = 2.0;
        let saved = [11.0, 22.0];
        let left = |t: &TableRecord| [0, 1].map(|i| t.speeds_left[i].is_some());

        let next = t.next_write(moving(saved, 0b11), 0);
        assert_eq!(
            run_puts(&mut t, next, &[0, 1]),
            [("V0XL", 5.0), ("V0XL", 11.0), ("V0YL", 22.0)]
        );
        assert_eq!(left(&t), [true, false]);
        assert_eq!(t.resume.stage, Stage::Readbacks);

        let next = t.next_write(moving(saved, 0b11), 12);
        run_puts(&mut t, next, &[1]);
        assert_eq!(left(&t), [false, true]);

        let next = t.next_write(moving(saved, 0b11), 12);
        run_puts(&mut t, next, &[]);
        assert_eq!(left(&t), [false; 2]);
    }

    /// A move that does not read the speed puts none, so the motor's own one
    /// waits for the move that does.
    #[test]
    fn a_speed_left_behind_outlasts_a_move_that_does_not_read_it() {
        let mut t = TableRecord::new();
        t.lnk_stat[0].can_rw_speed = true;
        t.lnk_stat[0].can_rw_drive = true;
        t.speeds_left[0] = Some(SpeedLeft {
            own: 5.0,
            at: [5.0, 1.0],
        });

        let mut read = [None; 6];
        t.m0x = 1.0;
        let next = t.move_motors(&[0.0; 6], read);
        assert_eq!(run_puts(&mut t, next, &[]), [("M0XL", 1.0)]);

        read[0] = Some(1.0);
        t.m0x = 1.0;
        let next = t.move_motors(&[0.0; 6], read);
        assert_eq!(
            run_puts(&mut t, next, &[]),
            [("V0XL", 5.0), ("M0XL", 1.0), ("V0XL", 5.0)]
        );
        assert_eq!(t.speeds_left[0], None);
    }

    /// GetMotorLimits zeroes a limit its read fails and goes on with the next
    /// (`tableRecord.c:1020-1031`); an axis with no usable pair keeps its own.
    #[test]
    fn a_failed_limit_read_zeroes_that_limit_and_goes_on() {
        let mut t = TableRecord::new();
        (t.h0x, t.l0x, t.h0y, t.l0y) = (50.0, -50.0, 99.0, -99.0);
        t.lnk_stat[0].can_read_limits = true;
        t.lnk_stat[2].can_read_limits = true;
        let link = |actions: &[ProcessAction]| match actions {
            [ProcessAction::ReadDbLink { link_field, .. }] => *link_field,
            other => panic!("{other:?}"),
        };

        assert_eq!(link(&t.next_read(Stage::Limits, 0)), "H0XL");
        assert_eq!(link(&t.link_read_result("H0XL", LinkRead::Failed)), "L0XL");
        assert_eq!((t.h0x, t.l0x), (0.0, -50.0));
        assert_eq!(
            link(&t.link_read_result("L0XL", LinkRead::Succeeded)),
            "H1YL"
        );
        assert_eq!((t.h0x, t.l0x), (0.0, -50.0));
        assert_eq!((t.h0y, t.l0y), (99.0, -99.0));
    }

    #[test]
    fn test_field_list_completeness() {
        let t = TableRecord::new();
        let fields = t.field_list();
        // Should have a substantial number of fields
        assert!(fields.len() > 100, "field count = {}", fields.len());

        // Spot-check some fields exist
        let names: Vec<&str> = fields.iter().map(|f| f.name).collect();
        assert!(names.contains(&"AX"));
        assert!(names.contains(&"M2ZL"));
        assert!(names.contains(&"GEOM"));
        assert!(names.contains(&"AUNIT"));
        assert!(names.contains(&"VERS"));
    }

    #[test]
    fn test_user_limits_local_to_lab_identity() {
        // With yang=0, local and lab are the same
        let mut hu = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0];
        let mut lu = [-10.0, -20.0, -30.0, -40.0, -50.0, -60.0];
        let hu_save = hu;
        let lu_save = lu;
        user_limits_local_to_lab(0.0, &mut hu, &mut lu);
        for i in 0..6 {
            assert!((hu[i] - hu_save[i]).abs() < 1e-10);
            assert!((lu[i] - lu_save[i]).abs() < 1e-10);
        }
    }

    #[test]
    fn test_sort_trajectory() {
        let mut traj = vec![
            Trajectory {
                user: 0.0,
                motor: [0.0; 6],
                lvio: false,
            },
            Trajectory {
                user: 3.0,
                motor: [0.0; 6],
                lvio: false,
            },
            Trajectory {
                user: 1.0,
                motor: [0.0; 6],
                lvio: false,
            },
            Trajectory {
                user: 2.0,
                motor: [0.0; 6],
                lvio: false,
            },
        ];
        sort_trajectory(&mut traj);
        assert!((traj[0].user - 0.0).abs() < 1e-10);
        assert!((traj[1].user - 1.0).abs() < 1e-10);
        assert!((traj[2].user - 2.0).abs() < 1e-10);
        assert!((traj[3].user - 3.0).abs() < 1e-10);
    }

    #[test]
    fn test_record_type() {
        let t = TableRecord::new();
        assert_eq!(t.record_type(), "table");
    }

    #[test]
    fn test_monitor_posts_what_moved_since_process_entry() {
        // C monitor() posts each array element and LVIO that differs from
        // SaveRecordValues' copy, element index outermost
        // (tableRecord.c:886-915); a NaN never equals its copy.
        let mut t = TableRecord::new();
        t.zl = f64::NAN;
        t.entry = t.monitored();
        t.entry_lvio = t.lvio;
        t.ax = 1.0;
        t.e2z = 2.0;
        t.lvio = 1;
        let mut posted = Vec::new();
        t.moved_since_entry(|ix| {
            let desc = epics_base_rs::server::record::field_at(dbd_generated::TABLE_FIELDS, ix);
            posted.push(desc.expect("declared").name);
        });
        assert_eq!(posted, ["AX", "E2Z", "ZL", "LVIO"]);
    }

    #[test]
    fn test_special_posts_its_flag_as_side_effect() {
        let mut t = TableRecord::new();

        // C special() posts SET on SSET/SUSE, and SYNC/INIT/ZERO/READ on their
        // own put, each with a literal DBE_VALUE (tableRecord.c:658-679).
        for (field, want) in [
            ("SSET", Some("SET")),
            ("SUSE", Some("SET")),
            ("AX", None),
            ("SYNC", Some("SYNC")),
            ("INIT", Some("INIT")),
            ("ZERO", Some("ZERO")),
            ("READ", Some("READ")),
        ] {
            t.put_from_yang = Some(t.yang);
            t.on_put(field);
            let posts: Vec<_> = t
                .take_cycle_posted_fields()
                .map(|(f, m)| (name(f), m))
                .collect();
            let want: Vec<_> = want
                .map(|f| (f, CyclePostMask::Value))
                .into_iter()
                .collect();
            assert_eq!(posts, want, "{field}");
        }
    }

    #[test]
    fn test_field_metadata_override_units_limits_precision() {
        let mut t = TableRecord::new();
        t.aegu = "degrees".into();
        t.legu = "mm".into();
        t.prec = 4;
        t.set_calc_hi_limit(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        t.set_calc_lo_limit(&[-1.0, -2.0, -3.0, -4.0, -5.0, -6.0]);
        let deg: PvString = "degrees".into();
        let mm: PvString = "mm".into();

        // Angular coordinate AX (i=0): aegu units + (hlax[0], llax[0]) limits.
        // AX is a record-specific field (>= tableRecordVAL), so C get_precision
        // serves the PREC field (4 here), not VERS's fixed 2.
        let ax = t.field_metadata_override("AX").unwrap();
        assert_eq!(ax.units, Some(deg.clone()));
        assert_eq!(ax.disp_limits, Some((1.0, -1.0)));
        assert_eq!(ax.ctrl_limits, Some((1.0, -1.0)));
        assert_eq!(ax.precision, Some(4));

        // Linear coordinate X (i=3): legu units + (hlax[3], llax[3]) limits.
        let x = t.field_metadata_override("X").unwrap();
        assert_eq!(x.units, Some(mm.clone()));
        assert_eq!(x.disp_limits, Some((4.0, -4.0)));
        assert_eq!(x.ctrl_limits, Some((4.0, -4.0)));

        // Angular non-coordinate field: aegu units, no limit override.
        let axrb = t.field_metadata_override("AXRB").unwrap();
        assert_eq!(axrb.units, Some(deg.clone()));
        assert_eq!(axrb.disp_limits, None);
        assert_eq!(axrb.ctrl_limits, None);

        // Linear non-coordinate field: legu units.
        let llz = t.field_metadata_override("LLZ").unwrap();
        assert_eq!(llz.units, Some(mm.clone()));

        // VERS: precision 2 (C get_precision special-case), legu units, no
        // limits — VERS is NOT served the PREC field even though it is
        // record-specific.
        let vers = t.field_metadata_override("VERS").unwrap();
        assert_eq!(vers.precision, Some(2));
        assert_eq!(vers.units, Some(mm.clone()));
        assert_eq!(vers.disp_limits, None);

        // Linear coordinate X is also record-specific → PREC field, not VERS's 2.
        assert_eq!(t.field_metadata_override("X").unwrap().precision, Some(4));

        // dbCommon field (index < tableRecordVAL, not in field_list()): C falls
        // through to recGblGetPrec, so the hook serves no precision override
        // (units are still served, matching C get_units for all fields).
        let phas = t.field_metadata_override("PHAS").unwrap();
        assert_eq!(phas.precision, None);
        assert_eq!(phas.units, Some(mm));
    }

    #[test]
    fn test_microradians_roundtrip() {
        let mut t = make_sri_table();
        t.aunit = AngleUnit::Microradians;
        t.torad = 1.0e-6;
        // 1000 microradians ~ 0.057 degrees
        let user = [1000.0, -500.0, 200.0, 1.0, -0.5, 0.8];
        let m = t.do_user_to_motor(&user);
        let u_back = t.do_motor_to_user(&m);
        for i in 0..6 {
            let tol = if i < 3 { 1.0 } else { 1e-5 };
            assert!(
                (u_back[i] - user[i]).abs() < tol,
                "urad SRI roundtrip: u[{}] = {} vs {}",
                i,
                u_back[i],
                user[i]
            );
        }
    }

    // =======================================================================
    // Golden tests — Rust output compared against C tableRecord.c reference
    // =======================================================================
    //
    // Reference values generated by golden_gen.c compiled from the original
    // EPICS tableRecord.c implementation. See tests/golden_values.txt.
    //
    // All geometries use: lx=200, lz=300, sx=100, sy=50, sz=150, yang=0
    // Tolerance for motor comparison: 1e-10
    // Round-trip check: C round-trip must be close to original user (eps < 1e-6)

    /// Helper: assert motor values match C reference, with round-trip check.
    fn assert_golden(
        label: &str,
        t: &mut TableRecord,
        user: &[f64; 6],
        c_motor: &[f64; 6],
        c_roundtrip: &[f64; 6],
    ) {
        let m = t.do_user_to_motor(user);
        let eps = 1e-10;
        for i in 0..6 {
            assert!(
                (m[i] - c_motor[i]).abs() < eps,
                "{}: motor[{}] = {:.15e}, C = {:.15e}, diff = {:.2e}",
                label,
                i,
                m[i],
                c_motor[i],
                (m[i] - c_motor[i]).abs()
            );
        }
        // Verify round-trip: motor->user should recover original user coords
        // Only check where C round-trip itself is close to original (eps < 1e-6)
        let u_back = t.do_motor_to_user(&m);
        let rt_eps = 1e-6;
        for i in 0..6 {
            if (c_roundtrip[i] - user[i]).abs() < rt_eps {
                assert!(
                    (u_back[i] - user[i]).abs() < rt_eps,
                    "{}: roundtrip[{}] = {:.15e}, expected {:.15e}",
                    label,
                    i,
                    u_back[i],
                    user[i]
                );
            }
        }
    }

    // -----------------------------------------------------------------------
    // SRI geometry: 9 test cases
    // -----------------------------------------------------------------------

    #[test]
    fn golden_c_sri_zeros() {
        // SRI geometry, user=[0,0,0,0,0,0]
        let mut t = make_sri_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            -2.341876692568690e-15,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI zeros", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_ax2() {
        // SRI geometry, user=[2,0,0,0,0,0] — pure AX rotation
        let mut t = make_sri_table();
        let user = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            -5.204465856329932e+00,
            -5.204465856329932e+00,
            0.000000000000000e+00,
            5.265383154420363e+00,
            1.653598887989403e+00,
        ];
        let c_rt = [
            2.000000000000001e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            -2.341876692568690e-15,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI AX=2", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_ay1p5() {
        // SRI geometry, user=[0,1.5,0,0,0,0] — pure AY rotation
        let mut t = make_sri_table();
        let user = [0.0, 1.5, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            3.892274743736692e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            -3.926542246180973e+00,
            0.000000000000000e+00,
            -5.140125366639836e-02,
        ];
        let c_rt = [
            0.000000000000000e+00,
            1.499999999999996e+00,
            0.000000000000000e+00,
            -1.110223024625157e-14,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI AY=1.5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_az_neg1() {
        // SRI geometry, user=[0,0,-1,0,0,0] — pure AZ rotation
        let mut t = make_sri_table();
        let user = [0.0, 0.0, -1.0, 0.0, 0.0, 0.0];
        let c_motor = [
            8.573898375033053e-01,
            1.752855885908787e+00,
            -1.737625401547916e+00,
            8.726203218641756e-01,
            7.615242180435189e-03,
            0.000000000000000e+00,
        ];
        let c_rt = [
            1.372478793193544e-17,
            1.607318644072144e-15,
            -1.000000000000000e+00,
            4.107825191113079e-15,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI AZ=-1", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_x3() {
        // SRI geometry, user=[0,0,0,3,0,0] — pure X translation
        let mut t = make_sri_table();
        let user = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let c_motor = [
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            2.999999999999998e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI X=3", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_y5() {
        // SRI geometry, user=[0,0,0,0,5,0] — pure Y translation
        let mut t = make_sri_table();
        let user = [0.0, 0.0, 0.0, 0.0, 5.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            5.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            -2.341876692568690e-15,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI Y=5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_z7() {
        // SRI geometry, user=[0,0,0,0,0,7] — pure Z translation
        let mut t = make_sri_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 7.0];
        let c_motor = [
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            -2.341876692568690e-15,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        assert_golden("SRI Z=7", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_combined() {
        // SRI geometry, user=[1,-0.5,0.3,2,1,-1] — combined motion
        let mut t = make_sri_table();
        let user = [1.0, -0.5, 0.3, 2.0, 1.0, -1.0];
        let c_motor = [
            4.240530355006058e-01,
            -2.148167220972560e+00,
            -1.070674555893262e+00,
            3.047192101658052e+00,
            3.626101682504157e+00,
            -1.536637935618046e-01,
        ];
        let c_rt = [
            1.000000000000001e+00,
            -5.000000000000027e-01,
            3.000000000000005e-01,
            1.999999999999993e+00,
            1.000000000000000e+00,
            -1.000000000000000e+00,
        ];
        assert_golden("SRI combined", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_sri_large_combined() {
        // SRI geometry, user=[3,2,-1,-2,3,1.5] — large combined motion
        let mut t = make_sri_table();
        let user = [3.0, 2.0, -1.0, -2.0, 3.0, 1.5];
        let c_motor = [
            4.030874746064924e+00,
            -2.842418394250295e+00,
            -6.693360167962638e+00,
            -6.362835760233637e+00,
            1.092333309663479e+01,
            3.849991028658991e+00,
        ];
        let c_rt = [
            3.000000000000000e+00,
            2.000000000000009e+00,
            -1.000000000000001e+00,
            -1.999999999999978e+00,
            3.000000000000000e+00,
            1.500000000000000e+00,
        ];
        assert_golden("SRI large combined", &mut t, &user, &c_motor, &c_rt);
    }

    // -----------------------------------------------------------------------
    // GEOCARS geometry: 9 test cases
    // -----------------------------------------------------------------------

    #[test]
    fn golden_c_geocars_zeros() {
        // GEOCARS geometry, user=[0,0,0,0,0,0]
        let mut t = make_geocars_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("GEOCARS zeros", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_ax2() {
        // GEOCARS geometry, user=[2,0,0,0,0,0] — pure AX rotation
        let mut t = make_geocars_table();
        let user = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            3.045864904521522e-02,
            5.265383154420363e+00,
            0.000000000000000e+00,
            -5.204465856329932e+00,
            1.836350782260695e+00,
        ];
        let c_rt = [
            2.000000000000001e+00,
            -0.000000000000000e+00,
            -6.425168390553124e-17,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("GEOCARS AX=2", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_ay1p5() {
        // GEOCARS geometry, user=[0,1.5,0,0,0,0] — pure AY rotation
        let mut t = make_geocars_table();
        let user = [0.0, 1.5, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            3.426750244427978e-02,
            0.000000000000000e+00,
            0.000000000000000e+00,
            3.892274743736692e+00,
            0.000000000000000e+00,
            2.669096084453713e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            1.499999999999989e+00,
            0.000000000000000e+00,
            2.842170943040401e-14,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("GEOCARS AY=1.5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_az_neg1() {
        // GEOCARS geometry, user=[0,0,-1,0,0,0] — pure AZ rotation
        let mut t = make_geocars_table();
        let user = [0.0, 0.0, -1.0, 0.0, 0.0, 0.0];
        let c_motor = [
            8.878508062250461e-01,
            -1.737625401547916e+00,
            1.752855885908787e+00,
            8.573898375033053e-01,
            1.752855885908787e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            2.714073328182201e-15,
            -1.000000000000000e+00,
            -1.421085471520200e-14,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("GEOCARS AZ=-1", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_x3() {
        // GEOCARS geometry, user=[0,0,0,3,0,0] — pure X translation
        let mut t = make_geocars_table();
        let user = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let c_motor = [
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("GEOCARS X=3", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_y5() {
        // GEOCARS geometry, user=[0,0,0,0,5,0] — pure Y translation
        let mut t = make_geocars_table();
        let user = [0.0, 0.0, 0.0, 0.0, 5.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            5.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("GEOCARS Y=5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_z7() {
        // GEOCARS geometry, user=[0,0,0,0,0,7] — pure Z translation
        let mut t = make_geocars_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 7.0];
        let c_motor = [
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        assert_golden("GEOCARS Z=7", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_combined() {
        // GEOCARS geometry, user=[1,-0.5,0.3,2,1,-1] — combined motion
        let mut t = make_geocars_table();
        let user = [1.0, -0.5, 0.3, 2.0, 1.0, -1.0];
        let c_motor = [
            1.743390193547228e+00,
            1.547086729575270e+00,
            3.087355349964504e+00,
            4.240530355006058e-01,
            -2.148167220972560e+00,
            -9.599216628112970e-01,
        ];
        let c_rt = [
            1.000000000000000e+00,
            -4.999999999999927e-01,
            3.000000000000004e-01,
            1.999999999999972e+00,
            1.000000000000000e+00,
            -1.000000000000000e+00,
        ];
        assert_golden("GEOCARS combined", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_geocars_large_combined() {
        // GEOCARS geometry, user=[3,2,-1,-2,3,1.5] — large combined motion
        let mut t = make_geocars_table();
        let user = [3.0, 2.0, -1.0, -2.0, 3.0, 1.5];
        let c_motor = [
            -1.051772750406755e+00,
            1.152251020907990e+00,
            1.284880398349096e+01,
            4.030874746064924e+00,
            -2.842418394250295e+00,
            7.836929211206836e+00,
        ];
        let c_rt = [
            3.000000000000000e+00,
            2.000000000000009e+00,
            -1.000000000000000e+00,
            -2.000000000000028e+00,
            3.000000000000000e+00,
            1.499999999999972e+00,
        ];
        assert_golden("GEOCARS large combined", &mut t, &user, &c_motor, &c_rt);
    }

    // -----------------------------------------------------------------------
    // NEWPORT geometry: 9 test cases
    // -----------------------------------------------------------------------

    #[test]
    fn golden_c_newport_zeros() {
        // NEWPORT geometry, user=[0,0,0,0,0,0]
        let mut t = make_newport_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("NEWPORT zeros", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_ax2() {
        // NEWPORT geometry, user=[2,0,0,0,0,0] — pure AX rotation
        let mut t = make_newport_table();
        let user = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            -5.207638208821071e+00,
            3.047721494109055e-02,
            0.000000000000000e+00,
            5.268592638703252e+00,
            1.837470119410648e+00,
        ];
        let c_rt = [
            2.000000000000001e+00,
            -1.201757375809365e-17,
            3.441382859828896e-16,
            3.164499123031242e-17,
            3.387867764104158e-15,
            0.000000000000000e+00,
        ];
        assert_golden("NEWPORT AX=2", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_ay1p5() {
        // NEWPORT geometry, user=[0,1.5,0,0,0,0] — pure AY rotation
        let mut t = make_newport_table();
        let user = [0.0, 1.5, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            3.892274743736692e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            -3.960809748625252e+00,
            0.000000000000000e+00,
            2.566293577120916e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            1.500000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("NEWPORT AY=1.5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_az_neg1() {
        // NEWPORT geometry, user=[0,0,-1,0,0,0] — pure AZ rotation
        let mut t = make_newport_table();
        let user = [0.0, 0.0, -1.0, 0.0, 0.0, 0.0];
        let c_motor = [
            8.879860508016516e-01,
            1.753122895017139e+00,
            -1.737890090626378e+00,
            8.879860508016516e-01,
            1.753122895017139e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            1.373999622392239e-16,
            -0.000000000000000e+00,
            -9.999999999999990e-01,
            2.220446049250313e-16,
            -8.932380760976835e-15,
            -4.203491680913012e-18,
        ];
        assert_golden("NEWPORT AZ=-1", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_x3() {
        // NEWPORT geometry, user=[0,0,0,3,0,0] — pure X translation
        let mut t = make_newport_table();
        let user = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let c_motor = [
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("NEWPORT X=3", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_y5() {
        // NEWPORT geometry, user=[0,0,0,0,5,0] — pure Y translation
        let mut t = make_newport_table();
        let user = [0.0, 0.0, 0.0, 0.0, 5.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            5.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("NEWPORT Y=5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_z7() {
        // NEWPORT geometry, user=[0,0,0,0,0,7] — pure Z translation
        let mut t = make_newport_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 7.0];
        let c_motor = [
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        assert_golden("NEWPORT Z=7", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_combined() {
        // NEWPORT geometry, user=[1,-0.5,0.3,2,1,-1] — combined motion
        let mut t = make_newport_table();
        let user = [1.0, -0.5, 0.3, 2.0, 1.0, -1.0];
        let c_motor = [
            4.353022095460802e-01,
            -2.148525612105483e+00,
            1.547344838981432e+00,
            3.025846322745595e+00,
            3.087870431272331e+00,
            -9.630033568368596e-01,
        ];
        let c_rt = [
            1.000000000000000e+00,
            -5.000000000000008e-01,
            3.000000000000010e-01,
            2.000000000000000e+00,
            1.000000000000003e+00,
            -1.000000000000000e+00,
        ];
        assert_golden("NEWPORT combined", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_newport_large_combined() {
        // NEWPORT geometry, user=[3,2,-1,-2,3,1.5] — large combined motion
        let mut t = make_newport_table();
        let user = [3.0, 2.0, -1.0, -2.0, 3.0, 1.5];
        let c_motor = [
            3.981220740171423e+00,
            -2.846843636621184e+00,
            1.154044912352661e+00,
            -6.214519416654817e+00,
            1.286880774926943e+01,
            7.924514374289184e+00,
        ];
        let c_rt = [
            3.000000000000000e+00,
            2.000000000000001e+00,
            -1.000000000000001e+00,
            -2.000000000000000e+00,
            3.000000000000000e+00,
            1.500000000000000e+00,
        ];
        assert_golden("NEWPORT large combined", &mut t, &user, &c_motor, &c_rt);
    }

    // -----------------------------------------------------------------------
    // PNC geometry: 9 test cases
    // -----------------------------------------------------------------------

    #[test]
    fn golden_c_pnc_zeros() {
        // PNC geometry, user=[0,0,0,0,0,0]
        let mut t = make_pnc_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_rt = [
            0.000000000000000e+00,
            8.945310041616140e-16,
            0.000000000000000e+00,
            2.341876692568690e-15,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("PNC zeros", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_ax2() {
        // PNC geometry, user=[2,0,0,0,0,0] — pure AX rotation
        let mut t = make_pnc_table();
        let user = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            -5.204465856329932e+00,
            -5.204465856329932e+00,
            0.000000000000000e+00,
            5.265383154420363e+00,
            1.653598887989403e+00,
        ];
        let c_rt = [
            2.000000000000001e+00,
            8.945310041616140e-16,
            0.000000000000000e+00,
            2.341876692568690e-15,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("PNC AX=2", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_ay1p5() {
        // PNC geometry, user=[0,1.5,0,0,0,0] — pure AY rotation
        let mut t = make_pnc_table();
        let user = [0.0, 1.5, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            3.960809748625252e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            -3.926542246180973e+00,
            0.000000000000000e+00,
            -5.140125366639836e-02,
        ];
        let c_rt = [
            0.000000000000000e+00,
            1.499999999999992e+00,
            0.000000000000000e+00,
            -2.131628207280301e-14,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("PNC AY=1.5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_az_neg1() {
        // PNC geometry, user=[0,0,-1,0,0,0] — pure AZ rotation
        let mut t = make_pnc_table();
        let user = [0.0, 0.0, -1.0, 0.0, 0.0, 0.0];
        let c_motor = [
            8.878508062250461e-01,
            -1.737625401547916e+00,
            1.752855885908787e+00,
            8.726203218641756e-01,
            7.615242180435189e-03,
            0.000000000000000e+00,
        ];
        let c_rt = [
            -1.372478793193544e-17,
            -1.607318644072144e-15,
            -1.000000000000000e+00,
            -4.329869796038111e-15,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("PNC AZ=-1", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_x3() {
        // PNC geometry, user=[0,0,0,3,0,0] — pure X translation
        let mut t = make_pnc_table();
        let user = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let c_motor = [
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            3.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            8.945310041616140e-16,
            0.000000000000000e+00,
            3.000000000000002e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("PNC X=3", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_y5() {
        // PNC geometry, user=[0,0,0,0,5,0] — pure Y translation
        let mut t = make_pnc_table();
        let user = [0.0, 0.0, 0.0, 0.0, 5.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            5.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            8.945310041616140e-16,
            0.000000000000000e+00,
            2.341876692568690e-15,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("PNC Y=5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_z7() {
        // PNC geometry, user=[0,0,0,0,0,7] — pure Z translation
        let mut t = make_pnc_table();
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 7.0];
        let c_motor = [
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            8.945310041616140e-16,
            0.000000000000000e+00,
            2.341876692568690e-15,
            0.000000000000000e+00,
            7.000000000000000e+00,
        ];
        assert_golden("PNC Z=7", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_combined() {
        // PNC geometry, user=[1,-0.5,0.3,2,1,-1] — combined motion
        let mut t = make_pnc_table();
        let user = [1.0, -0.5, 0.3, 2.0, 1.0, -1.0];
        let c_motor = [
            4.344098687911355e-01,
            -1.070674555893262e+00,
            -2.148167220972560e+00,
            3.047192101658052e+00,
            3.626101682504157e+00,
            -1.536637935618046e-01,
        ];
        let c_rt = [
            1.000000000000001e+00,
            -5.000000000000121e-01,
            3.000000000000005e-01,
            1.999999999999969e+00,
            1.000000000000000e+00,
            -1.000000000000000e+00,
        ];
        assert_golden("PNC combined", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_pnc_large_combined() {
        // PNC geometry, user=[3,2,-1,-2,3,1.5] — large combined motion
        let mut t = make_pnc_table();
        let user = [3.0, 2.0, -1.0, -2.0, 3.0, 1.5];
        let c_motor = [
            4.183151754968392e+00,
            -6.693360167962638e+00,
            -2.842418394250295e+00,
            -6.362835760233637e+00,
            1.092333309663479e+01,
            3.849991028658991e+00,
        ];
        let c_rt = [
            3.000000000000000e+00,
            2.000000000000004e+00,
            -1.000000000000001e+00,
            -1.999999999999990e+00,
            3.000000000000000e+00,
            1.500000000000000e+00,
        ];
        assert_golden("PNC large combined", &mut t, &user, &c_motor, &c_rt);
    }

    // -----------------------------------------------------------------------
    // SRI with YANG=30: 9 test cases
    // -----------------------------------------------------------------------

    #[test]
    fn golden_c_yang30_zeros() {
        // SRI with YANG=30, user=[0,0,0,0,0,0]
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            -2.028124708295165e-15,
            0.000000000000000e+00,
            -1.170938346284345e-15,
        ];
        assert_golden("YANG30 zeros", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_ax2() {
        // SRI with YANG=30, user=[2,0,0,0,0,0] — pure AX rotation
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            8.573898375033053e-01,
            -2.758908210602897e+00,
            -6.247794727408483e+00,
            8.726203218641754e-01,
            4.564264128072779e+00,
            1.442505392476704e+00,
        ];
        let c_rt = [
            1.999999999999999e+00,
            4.787873325535661e-15,
            -1.761482671256913e-15,
            1.009555410351371e-14,
            0.000000000000000e+00,
            5.828670879282071e-15,
        ];
        assert_golden("YANG30 AX=2", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_ay1p5() {
        // SRI with YANG=30, user=[0,1.5,0,0,0,0] — pure AY rotation
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [0.0, 1.5, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            3.892274743736692e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            -3.926542246180973e+00,
            0.000000000000000e+00,
            -5.140125366639836e-02,
        ];
        let c_rt = [
            0.000000000000000e+00,
            1.499999999999996e+00,
            0.000000000000000e+00,
            -9.614813431917821e-15,
            0.000000000000000e+00,
            -5.551115123125782e-15,
        ];
        assert_golden("YANG30 AY=1.5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_az_neg1() {
        // SRI with YANG=30, user=[0,0,-1,0,0,0] — pure AZ rotation
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [0.0, 0.0, -1.0, 0.0, 0.0, 0.0];
        let c_motor = [
            7.442980228465785e-01,
            2.827979788095959e+00,
            -1.947889441883532e-01,
            7.557209586095223e-01,
            -1.301365227558378e+00,
            -4.419884739657789e-01,
        ];
        let c_rt = [
            6.810079829184314e-16,
            -5.644299355257259e-15,
            -1.000000000000002e+00,
            -1.403762761060002e-14,
            0.000000000000000e+00,
            -8.104628079763641e-15,
        ];
        assert_golden("YANG30 AZ=-1", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_x3() {
        // SRI with YANG=30, user=[0,0,0,3,0,0] — pure X translation
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let c_motor = [
            2.598076211353316e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            2.598076211353316e+00,
            0.000000000000000e+00,
            -1.500000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            2.999999999999998e+00,
            0.000000000000000e+00,
            -1.254445226103924e-15,
        ];
        assert_golden("YANG30 X=3", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_y5() {
        // SRI with YANG=30, user=[0,0,0,0,5,0] — pure Y translation
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [0.0, 0.0, 0.0, 0.0, 5.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            5.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
            5.000000000000000e+00,
            0.000000000000000e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            -8.945310041616140e-16,
            0.000000000000000e+00,
            -2.028124708295165e-15,
            5.000000000000000e+00,
            -1.170938346284345e-15,
        ];
        assert_golden("YANG30 Y=5", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_z7() {
        // SRI with YANG=30, user=[0,0,0,0,0,7] — pure Z translation
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 7.0];
        let c_motor = [
            3.500000000000000e+00,
            0.000000000000000e+00,
            0.000000000000000e+00,
            3.500000000000000e+00,
            0.000000000000000e+00,
            6.062177826491080e+00,
        ];
        let c_rt = [
            0.000000000000000e+00,
            2.752505030583218e-15,
            0.000000000000000e+00,
            1.605551716806355e-15,
            0.000000000000000e+00,
            7.000000000000012e+00,
        ];
        assert_golden("YANG30 Z=7", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_combined() {
        // SRI with YANG=30, user=[1,-0.5,0.3,2,1,-1] — combined motion
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [1.0, -0.5, 0.3, 2.0, 1.0, -1.0];
        let c_motor = [
            1.279829161379098e-01,
            -1.247765652272335e+00,
            -2.055113327510050e+00,
            2.750629929667285e+00,
            3.667975718941413e+00,
            -1.010553527862072e+00,
        ];
        let c_rt = [
            9.999999999999991e-01,
            -5.000000000000132e-01,
            2.999999999999990e-01,
            1.999999999999974e+00,
            1.000000000000000e+00,
            -1.000000000000026e+00,
        ];
        assert_golden("YANG30 combined", &mut t, &user, &c_motor, &c_rt);
    }

    #[test]
    fn golden_c_yang30_large_combined() {
        // SRI with YANG=30, user=[3,2,-1,-2,3,1.5] — large combined motion
        let mut t = make_sri_table();
        t.yang = 30.0;
        let user = [3.0, 2.0, -1.0, -2.0, 3.0, 1.5];
        let c_motor = [
            6.169659339879800e+00,
            1.843786315304051e+00,
            -6.662635570021543e+00,
            -4.154072844876737e+00,
            8.566931234521761e+00,
            4.008104005764238e+00,
        ];
        let c_rt = [
            3.000000000000000e+00,
            1.999999999999986e+00,
            -9.999999999999988e-01,
            -2.000000000000029e+00,
            3.000000000000000e+00,
            1.499999999999983e+00,
        ];
        assert_golden("YANG30 large combined", &mut t, &user, &c_motor, &c_rt);
    }

    // -----------------------------------------------------------------------
    // SRI with offset ax0=5: 1 test case
    // -----------------------------------------------------------------------

    #[test]
    fn golden_c_offset_ax0_5() {
        // SRI with ax0=[5,0,0,0,0,0], user=[0,0,0,0,0,0]
        // The offset makes user=0 correspond to a real angle of 5 degrees
        let mut t = make_sri_table();
        t.ax0 = 5.0;
        let user = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let c_motor = [
            0.000000000000000e+00,
            -1.288309631673601e+01,
            -1.288309631673601e+01,
            0.000000000000000e+00,
            1.326362650756145e+01,
            3.786991851144734e+00,
        ];
        let c_rt = [
            1.776356839400250e-15,
            -8.655084426932594e-15,
            0.000000000000000e+00,
            -2.265895804320905e-14,
            0.000000000000000e+00,
            0.000000000000000e+00,
        ];
        assert_golden("SRI offset ax0=5", &mut t, &user, &c_motor, &c_rt);
    }
}

#[cfg(test)]
mod menu_choice_tests {
    use super::{Geometry, TableRecord};
    use epics_base_rs::server::record::RecordInstance;
    use epics_base_rs::types::EpicsValue;

    // GEOM is already served as DBR_ENUM; the menu_field_choices override
    // supplies the wire-visible labels that the base snapshot path attaches
    // (without it the enum had no choice strings).
    #[test]
    fn table_geom_snapshot_carries_labels() {
        let mut rec = TableRecord::new();
        rec.geom = Geometry::Newport; // index 2
        let inst = RecordInstance::new("TBL:GEOM", rec);

        let snap = inst.snapshot_for_field("GEOM").unwrap();
        assert_eq!(snap.value, EpicsValue::Enum(2));
        assert_eq!(
            snap.enums.as_ref().unwrap().strings,
            vec!["SRI", "GEOCARS", "NEWPORT", "PNC"]
        );
    }

    /// The choices a client sees are the DECLARATION's — `tableRecord.dbd`'s
    /// `menu()` on each field. This used to assert them through
    /// `Record::menu_field_choices`, a hand-written table that declared the
    /// same menus a second time.
    #[test]
    fn table_menu_choices_come_from_the_declaration() {
        use epics_base_rs::server::record::FieldDeclaration;
        let rec = TableRecord::new();
        let menu = |name: &str| {
            rec.field_list()
                .iter()
                .find(|f| f.name == name)
                .unwrap_or_else(|| panic!("{name} is declared"))
                .menu
        };
        assert_eq!(menu("SET"), Some(&["Use", "Set"][..]));
        assert_eq!(
            menu("GEOM"),
            Some(&["SRI", "GEOCARS", "NEWPORT", "PNC"][..])
        );
        assert_eq!(menu("AUNIT"), Some(&["degrees", "ur"][..]));
        assert_eq!(menu("VAL"), None);
    }
}

#[cfg(test)]
mod init_alarm_tests {
    use super::TableRecord;
    use epics_base_rs::server::ioc_builder::IocBuilder;
    use epics_base_rs::types::EpicsValue;
    use std::collections::HashMap;

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.

    /// oracleTableIoc `table.db` (one default table): after iocInit `T.UDF`
    /// reads 1 and `T.STAT`/`T.SEVR` read NO_ALARM, and a `caput T.SSET 1`
    /// leaves them so — `init_record`'s `monitor()` (`tableRecord.c:405`)
    /// runs `recGblResetAlarms` (`:882`) without `checkAlarms`.
    #[tokio::test]
    async fn init_resets_alarms_but_keeps_udf() {
        let (db, _autosave) = IocBuilder::new()
            .register_record_type("table", || Box::new(TableRecord::default()))
            .db_string("record(table, \"T\") {}\n", &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.put_record_field_from_ca("T", "SSET", EpicsValue::Short(1))
            .await
            .unwrap();
        let rec = db.get_record("T").expect("table record loaded");
        let inst = rec.read();
        assert_eq!(inst.get_common_field("UDF"), Some(EpicsValue::UChar(1)));
        assert_eq!(inst.get_common_field("STAT"), Some(EpicsValue::Short(0)));
        assert_eq!(inst.get_common_field("SEVR"), Some(EpicsValue::Short(0)));
    }
}

#[cfg(test)]
mod rset_routing_tests {
    use super::TableRecord;
    use epics_base_rs::server::record::RecordInstance;

    /// `tableRecord.c:778-792` / `:795-810` list ONE window — the six user
    /// coordinates `AX`..`Z`, answered from `hlax[i]`/`llax[i]` — and hand
    /// every other field to `recGblGetGraphicDouble` /
    /// `recGblGetControlDouble`. `VAL` is not in that window, so C serves it
    /// the DBF_DOUBLE type range (`recGbl.c:413-416` `getMaxRangeValues`), and the
    /// port served the record-level cache instead — which `table` never
    /// populates, so the wire carried 0/0 on a channel that declares both
    /// leaves.
    #[test]
    fn table_val_takes_the_recgbl_range_not_an_empty_cache() {
        let inst = RecordInstance::new("TBL:LIM", TableRecord::new());
        let snap = inst.snapshot_for_field("VAL").unwrap();

        assert!(
            snap.properties.graphic_double && snap.properties.control_double,
            "table declares both slots (tableRecord.c:175-182 NULLs only \
             get_enum_str and get_alarm_double)"
        );
        assert_eq!(snap.display_limits(), Some((-1e300, 1e300)));
        assert_eq!(snap.control_limits(), Some((-1e300, 1e300)));
    }

    /// The window itself keeps answering from the record, through
    /// `field_metadata_override` — the routing change must not cost `AX` its
    /// limits.
    #[test]
    fn table_coordinate_window_keeps_its_own_limits() {
        let mut rec = TableRecord::new();
        rec.set_calc_hi_limit(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        rec.set_calc_lo_limit(&[-1.0, -2.0, -3.0, -4.0, -5.0, -6.0]);
        let inst = RecordInstance::new("TBL:LIM", rec);

        let snap = inst.snapshot_for_field("AX").unwrap();
        assert_eq!(snap.display_limits(), Some((-1.0, 1.0)));
        assert_eq!(snap.control_limits(), Some((-1.0, 1.0)));
    }
}
