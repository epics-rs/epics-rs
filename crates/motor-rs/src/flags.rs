use std::sync::Arc;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::AsynMotor;
use asyn_rs::user::AsynUser;
use bitflags::bitflags;
use epics_base_rs::types::PvString;

pub use asyn_rs::interfaces::motor::{PidGainKind, PostMessage, RecordFields};

bitflags! {
    /// MIP (Motion In Progress) flags — exposed as a PV field.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
    pub struct MipFlags: u16 {
        const JOGF      = 0x0001;
        const JOGR      = 0x0002;
        const JOG_BL1   = 0x0004;
        const HOMF      = 0x0008;
        const HOMR      = 0x0010;
        const MOVE      = 0x0020;
        const RETRY     = 0x0040;
        const LOAD_P    = 0x0080;
        const MOVE_BL   = 0x0100;
        const STOP      = 0x0200;
        const DELAY_REQ = 0x0400;
        const DELAY_ACK = 0x0800;
        const JOG_REQ   = 0x1000;
        const JOG_STOP  = 0x2000;
        const JOG_BL2   = 0x4000;
        const EXTERNAL  = 0x8000;
    }
}

impl MipFlags {
    /// The motions whose end keeps VAL (motorRecord.cc:827-829).
    pub(crate) const ON_TARGET: Self = Self::MOVE
        .union(Self::MOVE_BL)
        .union(Self::JOG_BL1)
        .union(Self::JOG_BL2);
    /// The parts of a motion to VAL.
    pub(crate) const TARGETED: Self = Self::MOVE
        .union(Self::MOVE_BL)
        .union(Self::RETRY)
        .union(Self::JOG_BL1)
        .union(Self::JOG_BL2);
}

bitflags! {
    /// Motor status flags (MSTA field).
    /// Bit positions match C motorRecord msta_field for wire compatibility.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
    pub struct MstaFlags: u32 {
        const DIRECTION       = 0x0001; // bit 0: RA_DIRECTION
        const DONE            = 0x0002; // bit 1: RA_DONE
        const PLUS_LS         = 0x0004; // bit 2: RA_PLUS_LS
        const HOME_LS         = 0x0008; // bit 3: RA_HOME
        const SLIP            = 0x0010; // bit 4: EA_SLIP
        const POSITION        = 0x0020; // bit 5: EA_POSITION
        const SLIP_STALL      = 0x0040; // bit 6: EA_SLIP_STALL
        const EA_HOME         = 0x0080; // bit 7: EA_HOME
        const ENCODER_PRESENT = 0x0100; // bit 8: EA_PRESENT
        const PROBLEM         = 0x0200; // bit 9: RA_PROBLEM
        const MOVING          = 0x0400; // bit 10: RA_MOVING
        const GAIN_SUPPORT    = 0x0800; // bit 11: GAIN_SUPPORT
        const COMM_ERR        = 0x1000; // bit 12: CNTRL_COMM_ERR
        const MINUS_LS        = 0x2000; // bit 13: RA_MINUS_LS
        const HOMED           = 0x4000; // bit 14: RA_HOMED
    }
}

impl MstaFlags {
    /// The driver's status word, C `MotorStatus.status`: what
    /// `update_values` copies to MSTA (devMotorAsyn.c:467).
    pub fn from_status(status: &asyn_rs::interfaces::motor::MotorStatus) -> Self {
        let mut msta = Self::empty();
        if status.direction {
            msta |= Self::DIRECTION;
        }
        if status.done {
            msta |= Self::DONE;
        }
        if status.msta_moving {
            msta |= Self::MOVING;
        }
        if status.high_limit {
            msta |= Self::PLUS_LS;
        }
        if status.low_limit {
            msta |= Self::MINUS_LS;
        }
        if status.home {
            msta |= Self::HOME_LS;
        }
        if status.encoder_home {
            msta |= Self::EA_HOME;
        }
        if status.powered {
            msta |= Self::POSITION;
        }
        if status.problem {
            msta |= Self::PROBLEM;
        }
        if status.slip {
            msta |= Self::SLIP;
        }
        if status.slip_stall {
            msta |= Self::SLIP_STALL;
        }
        if status.comms_error {
            msta |= Self::COMM_ERR;
        }
        if status.gain_support {
            msta |= Self::GAIN_SUPPORT;
        }
        if status.has_encoder {
            msta |= Self::ENCODER_PRESENT;
        }
        // RA_HOMED (bit 14) mirrors the driver status word like every
        // other MSTA bit. C copies pmr->msta wholesale from the driver
        // each poll (devMotorAsyn.c:467) and never record-manages
        // RA_HOMED — motorRecord.cc writes it nowhere. A record-side
        // sticky latch would report a permanently-homed axis after the
        // driver de-asserts homed (re-home, controller reset, a
        // SetPosition redefine the controller treats as un-homed).
        if status.homed {
            msta |= Self::HOMED;
        }
        msta
    }
}

/// A motor menu field as C stores it: the raw `epicsEnum16` ordinal the
/// put converter delivered, out-of-range values included (dbConvert.c
/// `putDoubleEnum`). Each reader applies its own motorRecord.cc test, so no
/// value is collapsed onto a choice here.
macro_rules! menu_ordinal {
    ($(#[$meta:meta])* $name:ident default $default:ident { $($choice:ident = $ord:literal),+ $(,)? }) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $name(pub i16);

        impl $name {
            $(pub const $choice: Self = Self($ord);)+
        }

        impl Default for $name {
            fn default() -> Self {
                Self::$default
            }
        }
    };
}

menu_ordinal! {
    /// SPMG / LSPG — menu(motorSPMG). C tests each choice with `==`, so an
    /// out-of-range ordinal matches none (motorRecord.cc:1097, 1487, 1810,
    /// 1913) and takes the top block's `else` arm with Move (1927).
    SpmgMode default GO { STOP = 0, PAUSE = 1, MOVE = 2, GO = 3 }
}

menu_ordinal! {
    /// DIR — menu(motorDIR). C only ever tests `dir == motorDIR_Pos`
    /// (motorRecord.cc:3662, 4336), so every other ordinal acts Neg.
    MotorDir default POS { POS = 0, NEG = 1 }
}

impl MotorDir {
    pub fn sign(&self) -> f64 {
        if *self == Self::POS { 1.0 } else { -1.0 }
    }
}

menu_ordinal! {
    /// FOFF — menu(motorFOFF). C tests it for truth (motorRecord.cc:2207,
    /// 2770, 3782), so every nonzero ordinal acts Frozen.
    FreezeOffset default VARIABLE { VARIABLE = 0, FROZEN = 1 }
}

impl FreezeOffset {
    pub fn is_frozen(self) -> bool {
        self != Self::VARIABLE
    }
}

/// A home queued behind an in-progress motion (stop-then-home, C 2028).
/// Tracked outside the MIP bitflags so it cannot be confused with an active
/// home that a plain STOP has just halted. A jog has no queued form: C
/// postProcess re-fires only a home (856-891).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QueuedMotion {
    Home { forward: bool },
}

menu_ordinal! {
    /// RSTM — menu(motorRSTM). C: `2906f3d8` (2020-06) / PR #160.
    RestoreMode default NEAR_ZERO { NEVER = 0, ALWAYS = 1, NEAR_ZERO = 2, CONDITIONAL = 3 }
}

impl RestoreMode {
    /// Whether the device support should write the autosaved DVAL back to the
    /// driver at init. `use_rel` is true when the driver supports incremental
    /// (relative) moves only; `dval_non_zero_pos_near_zero` is true when the
    /// autosaved DVAL is non-zero and the driver's current readback is near
    /// zero (matches C: `devMotorAsyn.c:199`, whose switch has no default
    /// arm, so an out-of-range ordinal restores nothing).
    pub fn should_restore(self, use_rel: bool, dval_non_zero_pos_near_zero: bool) -> bool {
        match self {
            Self::ALWAYS => true,
            Self::NEAR_ZERO => dval_non_zero_pos_near_zero,
            Self::CONDITIONAL => use_rel || dval_non_zero_pos_near_zero,
            _ => false,
        }
    }
}

menu_ordinal! {
    /// ACCU — menu(motorACCU): `Accl` (time-to-velocity, sec) or `Accs`
    /// (EGU/sec²). C tests `accu == motorACCU_Accs` (motorRecord.cc:489,
    /// 525), so every other ordinal acts Accl.
    AccsUsed default ACCL { ACCL = 0, ACCS = 1 }
}

menu_ordinal! {
    /// RMOD — menu(motorRMOD).
    RetryMode default DEFAULT { DEFAULT = 0, ARITHMETIC = 1, GEOMETRIC = 2, IN_POSITION = 3 }
}

/// Motor event — why was process() called?
#[derive(Debug, Clone)]
pub enum MotorEvent {
    UserWrite(CommandSource),
    DeviceUpdate(asyn_rs::interfaces::motor::MotorStatus),
    DelayExpired,
}

/// Which field triggered the command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandSource {
    Val,
    Dval,
    Rval,
    Rlv,
    Stop,
    Jogf,
    Jogr,
    Homf,
    Homr,
    Twf,
    Twr,
    Spmg,
    Sync,
    Set,
    Cnen,
}

/// Commands to send to the motor driver, in C's raw units as
/// motorRecord's `build_trans` calls carry them: positions in steps
/// (`dial / mres`), speeds in steps/s and accelerations in steps/s²
/// (`egu / fabs(mres)`).
#[derive(Debug, Clone, PartialEq)]
pub enum MotorCommand {
    MoveAbsolute {
        position: f64,
        /// Base/start velocity (VBAS) sent to the driver ahead of the
        /// move — canonical asyn `SET_VEL_BASE`/`minVelocity`.
        min_velocity: f64,
        velocity: f64,
        acceleration: f64,
    },
    MoveRelative {
        distance: f64,
        min_velocity: f64,
        velocity: f64,
        acceleration: f64,
    },
    MoveVelocity {
        min_velocity: f64,
        /// Signed: C's `jogv = (jvel * dir) / mres` (motorRecord.cc:2119).
        velocity: f64,
        acceleration: f64,
    },
    /// C's JOG_VELOCITY: special()'s JVEL retune of a running jog
    /// (motorRecord.cc:3059-3072). A device runs it as the jog itself
    /// (devMotorAsyn.c motorMoveVel) but builds it without PREM or POST.
    JogVelocity {
        min_velocity: f64,
        velocity: f64,
        acceleration: f64,
    },
    Home {
        forward: bool,
        min_velocity: f64,
        velocity: f64,
        acceleration: f64,
    },
    /// C `writeInt32(motorMoveToHome_, 1)`: the controller's moveToHome
    /// thread runs the axis's `doMoveToHome` (asynMotorController.cpp:236-242).
    MoveToHome,
    Stop {
        acceleration: f64,
    },
    SetPosition {
        position: f64,
    },
    /// C init_controller's position load (devMotorAsyn.c:216-231): a
    /// SyncIO write that init_controller reports itself rather than through
    /// asynCallback.
    InitPosition {
        position: f64,
    },
    /// MOTOR_ENCODER_POSITION written to the controller port
    /// (asynMotorController.cpp:367-372); no record command sends it.
    SetEncoderPosition {
        position: f64,
    },
    /// do_work's SET_ENC_RATIO (motorRecord.cc:1975-1980): encoder and
    /// motor pulses per scaled count, C's `ep_mp`, which devMotorAsyn's
    /// build_trans divides.
    SetEncoderRatio {
        pulses: [f64; 2],
    },
    /// C init_controller's encoder-ratio write (devMotorAsyn.c:186-198),
    /// reported by init_controller like [`InitPosition`](Self::InitPosition).
    InitEncoderRatio {
        ratio: f64,
    },
    SetClosedLoop {
        enable: bool,
    },
    DeferMoves {
        defer: bool,
    },
    Poll,
    /// A model-1 record's OUT parm, `mr->out.value.vmeio.parm`, sent when
    /// the record binds its axis.
    OutParm {
        parm: PvString,
    },
    /// A model-1 record's INIT text, C `build_trans(PRIMITIVE)` at init
    /// (motordevCom.cc:309-327); no model-2/3 device sends it.
    Primitive {
        init: PvString,
    },
    /// The record's PREM and POST, ahead of the move they belong to: C
    /// `build_trans` reads PREM at each move it builds, and arms the move
    /// with the POST field itself when it is set then.
    MoveStrings {
        prem: PvString,
        post: Option<PostMessage>,
    },
    /// The record's CDIR, ahead of the move it belongs to: what a model-1
    /// driver polling that move reads as `mr->cdir`.
    MoveDirection {
        forward: bool,
    },
    /// The record's fields a model-1 device reads in `build_trans`, ahead
    /// of a transaction that moves.
    RecordFields(RecordFields),
    ProfileInitialize {
        max_points: usize,
    },
    /// The axis's profile in controller units, as a C `defineProfile`
    /// override has it once the base has converted it.
    ProfileDefine {
        positions: Vec<f64>,
    },
    ProfileBuild,
    ProfileExecute,
    ProfileAbort,
    ProfileReadback,
    /// Forward a closed-loop gain coefficient (C special pidcof,
    /// motorRecord.cc 3003-3026: GAIN_SUPPORT-gated, clamped 0.0–1.0
    /// before emission → SET_PGAIN/SET_IGAIN/SET_DGAIN).
    SetPidGain {
        kind: PidGainKind,
        gain: f64,
    },
    /// The controller's high raw limit (SET_HIGH_LIMIT): the dial high
    /// limit, or the dial low one under a negative MRES (C
    /// set_dial_highlimit / set_dial_lowlimit, motorRecord.cc 4236-4328).
    SetHighLimit {
        position: f64,
    },
    /// The controller's low raw limit (SET_LOW_LIMIT).
    SetLowLimit {
        position: f64,
    },
    /// The record's SET_VELOCITY: stored on the axis for its next move
    /// (devMotorAsyn.c:549-552).
    SetVelocity {
        velocity: f64,
    },
    /// The record's SET_VEL_BASE (devMotorAsyn.c:545-548).
    SetVelBase {
        velocity: f64,
    },
    /// The record's SET_ACCEL (devMotorAsyn.c:553-556).
    SetAccel {
        acceleration: f64,
    },
    /// A driver's own call on its axis, which its parameter write runs
    /// through [`AxisUser::run`](crate::controller_port::AxisUser::run).
    Driver(DriverCall),
}

/// The call a [`MotorCommand::Driver`] runs with the axis locked.
#[derive(Clone)]
pub struct DriverCall(Arc<dyn Fn(&mut dyn AsynMotor, &AsynUser) -> AsynResult<()> + Send + Sync>);

impl DriverCall {
    pub fn new(
        call: impl Fn(&mut dyn AsynMotor, &AsynUser) -> AsynResult<()> + Send + Sync + 'static,
    ) -> Self {
        Self(Arc::new(call))
    }

    pub(crate) fn run(&self, motor: &mut dyn AsynMotor, user: &AsynUser) -> AsynResult<()> {
        (self.0)(motor, user)
    }
}

impl std::fmt::Debug for DriverCall {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("DriverCall")
    }
}

impl PartialEq for DriverCall {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

/// Which of SET_VELOCITY, SET_VEL_BASE and SET_ACCEL a motorRecord call site
/// writes ahead of its move or jog.
#[derive(Debug, Clone, Copy)]
pub struct SpeedWrites {
    velocity: bool,
    vel_base: bool,
    /// SET_ACCEL only at a positive acceleration, else always.
    accel_if_positive: bool,
}

impl SpeedWrites {
    /// A move, a home, and the jog backlash take-out leg (motorRecord.cc:
    /// 872-875, :938-941, :2052-2055, :2527-2530).
    pub const MOVE: Self = Self {
        velocity: true,
        vel_base: true,
        accel_if_positive: true,
    };
    /// A backlash final leg, which writes no SET_VEL_BASE (:955-958,
    /// :1004-1007).
    pub const BACKLASH: Self = Self {
        velocity: true,
        vel_base: false,
        accel_if_positive: true,
    };
    /// A jog start (:2140-2142).
    pub const JOG: Self = Self {
        velocity: false,
        vel_base: true,
        accel_if_positive: false,
    };
    /// A JVEL write retuning a running jog (:3068-3069).
    pub const JOG_RETUNE: Self = Self {
        velocity: false,
        vel_base: false,
        accel_if_positive: false,
    };
}

/// The speeds an axis moves on: what the record's speed writes stored
/// last, C's `motorVelBase_` / `motorVelocity_` / `motorAccel_` parameters
/// or drvMotorAsyn's `min_velocity` / `max_velocity` / `accel`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StoredSpeeds {
    pub min_velocity: f64,
    pub velocity: f64,
    pub acceleration: f64,
}

/// One of the speeds a move runs on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    MinVelocity,
    Velocity,
    Acceleration,
}

impl StoredSpeeds {
    pub fn get(&self, speed: Speed) -> f64 {
        match speed {
            Speed::MinVelocity => self.min_velocity,
            Speed::Velocity => self.velocity,
            Speed::Acceleration => self.acceleration,
        }
    }
}

/// What went out and no status knows of yet.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum InFlight {
    #[default]
    Nothing,
    Load,
    /// A command that can set the axis going.
    Motion,
}

impl MotorCommand {
    /// devMotorAsyn's `commandIsMove` (devMotorAsyn.c:686-691): a command
    /// whose completion processes the record, counted in
    /// `moveRequestPending` from `build_trans` on.
    pub fn is_move(&self) -> bool {
        matches!(
            self,
            Self::MoveAbsolute { .. }
                | Self::MoveRelative { .. }
                | Self::MoveVelocity { .. }
                | Self::JogVelocity { .. }
                | Self::Home { .. }
                | Self::SetPosition { .. }
        )
    }

    /// What is on its way with it; a new jog speed begins no motion.
    pub(crate) fn in_flight(&self) -> InFlight {
        match self {
            Self::SetPosition { .. } => InFlight::Load,
            Self::JogVelocity { .. } => InFlight::Nothing,
            _ if self.is_move() => InFlight::Motion,
            _ => InFlight::Nothing,
        }
    }

    /// A command whose answer the record waits for. A put that `special()`
    /// answers waits for none.
    pub(crate) fn is_awaited(&self) -> bool {
        self.acts_on_axis() || matches!(self, Self::Poll)
    }

    /// A command whose refusal leaves the axis other than it was told to be.
    pub(crate) fn acts_on_axis(&self) -> bool {
        self.is_move() || matches!(self, Self::Stop { .. })
    }

    /// Whether this command closes its C transaction: every INIT_MSG ..
    /// SEND_MSG in motorRecord.cc, and each of motordevCom.cc's init
    /// transactions (:326-376), carries one such command, after the speed
    /// writes, CDIR and PREM/POST it reads.
    pub fn ends_transaction(&self) -> bool {
        match self {
            Self::SetVelocity { .. }
            | Self::SetVelBase { .. }
            | Self::SetAccel { .. }
            | Self::MoveDirection { .. }
            | Self::MoveStrings { .. }
            | Self::RecordFields(_) => false,
            Self::MoveAbsolute { .. }
            | Self::MoveRelative { .. }
            | Self::MoveVelocity { .. }
            | Self::JogVelocity { .. }
            | Self::Home { .. }
            | Self::MoveToHome
            | Self::Stop { .. }
            | Self::SetPosition { .. }
            | Self::InitPosition { .. }
            | Self::SetEncoderPosition { .. }
            | Self::SetEncoderRatio { .. }
            | Self::InitEncoderRatio { .. }
            | Self::SetClosedLoop { .. }
            | Self::DeferMoves { .. }
            | Self::Poll
            | Self::OutParm { .. }
            | Self::Primitive { .. }
            | Self::ProfileInitialize { .. }
            | Self::ProfileDefine { .. }
            | Self::ProfileBuild
            | Self::ProfileExecute
            | Self::ProfileAbort
            | Self::ProfileReadback
            | Self::SetPidGain { .. }
            | Self::SetHighLimit { .. }
            | Self::SetLowLimit { .. }
            | Self::Driver(_) => true,
        }
    }

    /// The ratio an encoder-ratio write carries.
    pub fn encoder_ratio(&self) -> Option<f64> {
        match *self {
            Self::SetEncoderRatio {
                pulses: [encoder, motor],
            } => Some(encoder / motor),
            Self::InitEncoderRatio { ratio } => Some(ratio),
            _ => None,
        }
    }

    /// The record's STOP_AXIS, which carries no SET_ACCEL (motorRecord.cc:
    /// 1337, :1886, :1909, :2031, :2114, :2156): the axis stops on its
    /// stored acceleration.
    pub const fn stop_axis() -> Self {
        Self::Stop { acceleration: 0.0 }
    }

    /// `self` preceded by the speed writes its call site makes, valued from
    /// its own fields, in motorRecord.cc's order.
    pub fn after_speeds(self, writes: SpeedWrites) -> Vec<MotorCommand> {
        let (min_velocity, velocity, acceleration) = match self {
            Self::MoveAbsolute {
                min_velocity,
                velocity,
                acceleration,
                ..
            }
            | Self::MoveRelative {
                min_velocity,
                velocity,
                acceleration,
                ..
            }
            | Self::Home {
                min_velocity,
                velocity,
                acceleration,
                ..
            } => (min_velocity, Some(velocity), acceleration),
            // A jog's velocity is its own message's value.
            Self::MoveVelocity {
                min_velocity,
                acceleration,
                ..
            }
            | Self::JogVelocity {
                min_velocity,
                acceleration,
                ..
            } => (min_velocity, None, acceleration),
            _ => return vec![self],
        };
        let mut commands = Vec::with_capacity(4);
        if let (true, Some(velocity)) = (writes.velocity, velocity) {
            commands.push(Self::SetVelocity { velocity });
        }
        if writes.vel_base {
            commands.push(Self::SetVelBase {
                velocity: min_velocity,
            });
        }
        if !writes.accel_if_positive || acceleration > 0.0 {
            commands.push(Self::SetAccel { acceleration });
        }
        commands.push(self);
        commands
    }

    /// This move or stop on the speeds `speed` reads in place of its own;
    /// a jog keeps its velocity, which is its message's value. Only the
    /// speeds the command runs on are read, in C's VEL_BASE, VELOCITY,
    /// ACCEL order (asynMotorController.cpp:207, :297-299, :329-330).
    pub fn on_speeds(&self, mut speed: impl FnMut(Speed) -> f64) -> Self {
        let mut command = self.clone();
        match &mut command {
            Self::MoveAbsolute {
                min_velocity,
                velocity,
                acceleration,
                ..
            }
            | Self::MoveRelative {
                min_velocity,
                velocity,
                acceleration,
                ..
            }
            | Self::Home {
                min_velocity,
                velocity,
                acceleration,
                ..
            } => {
                *min_velocity = speed(Speed::MinVelocity);
                *velocity = speed(Speed::Velocity);
                *acceleration = speed(Speed::Acceleration);
            }
            Self::MoveVelocity {
                min_velocity,
                acceleration,
                ..
            }
            | Self::JogVelocity {
                min_velocity,
                acceleration,
                ..
            } => {
                *min_velocity = speed(Speed::MinVelocity);
                *acceleration = speed(Speed::Acceleration);
            }
            Self::Stop { acceleration } => *acceleration = speed(Speed::Acceleration),
            _ => {}
        }
        command
    }

    /// A move or stop, which an axis with a speed store runs on its stored
    /// speeds.
    pub fn runs_on_speeds(&self) -> bool {
        matches!(
            self,
            Self::MoveAbsolute { .. }
                | Self::MoveRelative { .. }
                | Self::MoveVelocity { .. }
                | Self::JogVelocity { .. }
                | Self::Home { .. }
                | Self::Stop { .. }
        )
    }

    /// The record's SET_VELOCITY, SET_VEL_BASE or SET_ACCEL.
    pub fn is_speed_write(&self) -> bool {
        matches!(
            self,
            Self::SetVelocity { .. } | Self::SetVelBase { .. } | Self::SetAccel { .. }
        )
    }

    /// Store this speed write in `speeds`; whether it is one.
    pub fn store_speed(&self, speeds: &mut StoredSpeeds) -> bool {
        match *self {
            Self::SetVelocity { velocity } => speeds.velocity = velocity,
            Self::SetVelBase { velocity } => speeds.min_velocity = velocity,
            Self::SetAccel { acceleration } => speeds.acceleration = acceleration,
            _ => return false,
        }
        true
    }
}

/// Effects returned by process logic.
#[derive(Debug, Clone, Default)]
pub struct ProcessEffects {
    pub commands: Vec<MotorCommand>,
    pub schedule_delay: Option<std::time::Duration>,
    /// A forced poll no C GET_INFO asks for: it prints nothing and posts
    /// even an unchanged status. The record core sets it nowhere: a C GET_INFO
    /// is a [`MotorCommand::Poll`].
    pub request_poll: bool,
    /// The pass leaves through C `goto process_exit` (motorRecord.cc:1379,
    /// 1425, 1454), past do_work and the RLNK put at 1495.
    pub process_exit: bool,
    /// Not consulted: FLNK is gated solely on DMOV at process exit
    /// (C motorRecord.cc:1509-1510, `if (dmov != 0) recGblFwdLink`) —
    /// the record core neither sets nor reads this. Retained only so
    /// the public struct shape is unchanged.
    pub suppress_forward_link: bool,
}

/// Motor record errors.
#[derive(Debug)]
pub enum MotorError {
    CommunicationError(String),
    LimitViolation,
    InvalidFieldValue(String),
}

impl std::fmt::Display for MotorError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::CommunicationError(s) => write!(f, "communication error: {s}"),
            Self::LimitViolation => write!(f, "soft limit violation"),
            Self::InvalidFieldValue(s) => write!(f, "invalid field value: {s}"),
        }
    }
}

impl std::error::Error for MotorError {}

#[cfg(test)]
mod msta_tests {
    use super::*;
    use asyn_rs::interfaces::motor::MotorStatus;

    /// asynMotorController's status params are the MSTA bits in order, so
    /// motorStatusSlip_ is bit 4 and motorStatusFollowingError_ bit 6
    /// (asynMotorController.cpp:85-99).
    #[test]
    fn slip_and_following_error_are_bits_4_and_6() {
        let slip = MotorStatus {
            slip: true,
            done: false,
            ..MotorStatus::default()
        };
        let stall = MotorStatus {
            slip_stall: true,
            done: false,
            ..MotorStatus::default()
        };
        assert_eq!(MstaFlags::from_status(&slip).bits(), 0x10);
        assert_eq!(MstaFlags::from_status(&stall).bits(), 0x40);
    }
}
