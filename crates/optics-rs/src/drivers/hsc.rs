//! Asyn port driver for the XIA HSC-1 slit controller.
//!
//! Provides `HscDriver` (the port driver with parameter cache and poll loop),
//! `SimHsc` (in-memory simulation without serial I/O), and `HscHolder`
//! (IOC startup command registration).

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::param::ParamType;
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{DrvUserRequest, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_app::{InitHookState, init_hook_register};
use epics_base_rs::types::EpicsValue;

// ---------------------------------------------------------------------------
// Slit geometry calculations (pure functions)
// ---------------------------------------------------------------------------

/// Compute slit width from left and right blade positions.
pub fn width_from_blades(left: f64, right: f64) -> f64 {
    left + right
}

/// Compute horizontal center from left and right blade positions.
pub fn h_center_from_blades(left: f64, right: f64) -> f64 {
    (right - left) / 2.0
}

/// Compute slit height from top and bottom blade positions.
pub fn height_from_blades(top: f64, bottom: f64) -> f64 {
    top + bottom
}

/// Compute vertical center from top and bottom blade positions.
pub fn v_center_from_blades(top: f64, bottom: f64) -> f64 {
    (top - bottom) / 2.0
}

/// Compute left and right blade positions from width and horizontal center.
pub fn blades_from_width_center(width: f64, h_center: f64) -> (f64, f64) {
    let left = width / 2.0 - h_center;
    let right = width / 2.0 + h_center;
    (left, right)
}

/// Compute top and bottom blade positions from height and vertical center.
pub fn blades_from_height_center(height: f64, v_center: f64) -> (f64, f64) {
    let top = height / 2.0 + v_center;
    let bottom = height / 2.0 - v_center;
    (top, bottom)
}

// ---------------------------------------------------------------------------
// Parameter indices
// ---------------------------------------------------------------------------

/// A setpoint param and the two holding the `LOPR`/`HOPR` of the record that
/// writes it: the soft limits `xiahsc.st:125-154` monitors and `:899-905`
/// tests a move against.
#[derive(Debug, Clone, Copy)]
pub struct SetpointParams {
    pub value: usize,
    pub lopr: usize,
    pub hopr: usize,
}

/// Parameter index constants for the HSC driver.
#[derive(Debug, Clone, Copy)]
pub struct HscParams {
    pub h_gap: SetpointParams,
    pub h_center: SetpointParams,
    pub v_gap: SetpointParams,
    pub v_center: SetpointParams,
    pub top: SetpointParams,
    pub bottom: SetpointParams,
    pub left: SetpointParams,
    pub right: SetpointParams,
    pub top_rbv: usize,
    pub bottom_rbv: usize,
    pub left_rbv: usize,
    pub right_rbv: usize,
    pub h_gap_rbv: usize,
    pub h_center_rbv: usize,
    pub v_gap_rbv: usize,
    pub v_center_rbv: usize,
    pub busy: usize,
    pub power_level: usize,
    /// Write-only trigger: a write runs one [`HscDriver::poll`] inside the
    /// port actor. The poll loop owns only a `PortHandle`, so this is how it
    /// reaches the driver the actor owns — the same route C's `readPoller`
    /// takes through `P_Read` (drvModbusAsyn.cpp:1631-1640).
    pub poll: usize,
    pub error: usize,
    pub err_msg: usize,
}

impl HscParams {
    /// Create all parameters on the given port driver base.
    fn create(base: &mut PortDriverBase) -> AsynResult<Self> {
        let mut setpoint = |name: &str| -> AsynResult<SetpointParams> {
            Ok(SetpointParams {
                value: base.create_param(name, ParamType::Float64)?,
                lopr: base.create_param(&format!("{name}_LOPR"), ParamType::Float64)?,
                hopr: base.create_param(&format!("{name}_HOPR"), ParamType::Float64)?,
            })
        };
        Ok(Self {
            h_gap: setpoint("H_GAP")?,
            h_center: setpoint("H_CENTER")?,
            v_gap: setpoint("V_GAP")?,
            v_center: setpoint("V_CENTER")?,
            top: setpoint("TOP")?,
            bottom: setpoint("BOTTOM")?,
            left: setpoint("LEFT")?,
            right: setpoint("RIGHT")?,
            top_rbv: base.create_param("TOP_RBV", ParamType::Float64)?,
            bottom_rbv: base.create_param("BOTTOM_RBV", ParamType::Float64)?,
            left_rbv: base.create_param("LEFT_RBV", ParamType::Float64)?,
            right_rbv: base.create_param("RIGHT_RBV", ParamType::Float64)?,
            h_gap_rbv: base.create_param("H_GAP_RBV", ParamType::Float64)?,
            h_center_rbv: base.create_param("H_CENTER_RBV", ParamType::Float64)?,
            v_gap_rbv: base.create_param("V_GAP_RBV", ParamType::Float64)?,
            v_center_rbv: base.create_param("V_CENTER_RBV", ParamType::Float64)?,
            busy: base.create_param("BUSY", ParamType::Int32)?,
            power_level: base.create_param("POWER_LEVEL", ParamType::Int32)?,
            poll: base.create_param("POLL", ParamType::Int32)?,
            error: base.create_param("ERROR", ParamType::Int32)?,
            err_msg: base.create_param("ERR_MSG", ParamType::Octet)?,
        })
    }

    /// The axis whose setpoint `reason` is, if it is one.
    fn axis_of(&self, reason: usize) -> Option<AxisParams> {
        self.axes()
            .into_iter()
            .find(|a| a.setpoints().iter().any(|s| s.value == reason))
    }

    fn setpoint(&self, reason: usize) -> Option<SetpointParams> {
        self.axes()
            .iter()
            .flat_map(AxisParams::setpoints)
            .find(|s| s.value == reason)
    }

    fn axes(&self) -> [AxisParams; 2] {
        let h = AxisParams {
            axis: Axis::H,
            gap: self.h_gap,
            center: self.h_center,
            minus: self.left,
            plus: self.right,
        };
        let v = AxisParams {
            axis: Axis::V,
            gap: self.v_gap,
            center: self.v_center,
            minus: self.bottom,
            plus: self.top,
        };
        [h, v]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Axis {
    H,
    V,
}

/// The four setpoint params of one axis. Its blade pair and its gap/center
/// pair are one position in two coordinates, so a write to any of the four
/// rewrites the other pair (`xiahsc.st:893-897`, `:936-940`).
#[derive(Debug, Clone, Copy)]
struct AxisParams {
    axis: Axis,
    gap: SetpointParams,
    center: SetpointParams,
    /// The blade a positive center moves away from: left, or bottom.
    minus: SetpointParams,
    plus: SetpointParams,
}

impl AxisParams {
    fn setpoints(&self) -> [SetpointParams; 4] {
        [self.gap, self.center, self.minus, self.plus]
    }

    fn with_values(&self, sp: AxisSetpoints) -> [(SetpointParams, f64); 4] {
        [
            (self.gap, sp.gap),
            (self.center, sp.center),
            (self.minus, sp.minus),
            (self.plus, sp.plus),
        ]
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct AxisSetpoints {
    gap: f64,
    center: f64,
    minus: f64,
    plus: f64,
}

impl AxisSetpoints {
    fn from_blades(minus: f64, plus: f64) -> Self {
        Self {
            gap: minus + plus,
            center: (plus - minus) / 2.0,
            minus,
            plus,
        }
    }

    fn from_gap_center(gap: f64, center: f64) -> Self {
        Self {
            gap,
            center,
            minus: gap / 2.0 - center,
            plus: gap / 2.0 + center,
        }
    }
}

/// The `error` codes of `xiahsc.st:246-247`.
const NO_ERROR: i32 = 0;
const ERROR_SOFT_LIMITS: i32 = 15;

// ---------------------------------------------------------------------------
// SimHsc — in-memory blade simulation
// ---------------------------------------------------------------------------

/// Simulated blade state for one blade.
#[derive(Debug, Clone)]
struct SimBlade {
    position: f64,
    target: f64,
    velocity: f64,
    moving: bool,
    move_start: Option<Instant>,
    start_position: f64,
}

impl SimBlade {
    fn new() -> Self {
        Self {
            position: 0.0,
            target: 0.0,
            velocity: 5.0,
            moving: false,
            move_start: None,
            start_position: 0.0,
        }
    }

    fn move_to(&mut self, target: f64) {
        self.target = target;
        self.start_position = self.position;
        self.moving = true;
        self.move_start = Some(Instant::now());
    }

    fn update(&mut self) {
        if !self.moving {
            return;
        }
        let elapsed = self
            .move_start
            .map(|s| s.elapsed().as_secs_f64())
            .unwrap_or(0.0);
        let distance = (self.target - self.start_position).abs();
        let travel_time = if self.velocity > 0.0 {
            distance / self.velocity
        } else {
            0.0
        };
        if elapsed >= travel_time {
            self.position = self.target;
            self.moving = false;
        } else {
            let fraction = elapsed / travel_time;
            self.position = self.start_position + (self.target - self.start_position) * fraction;
        }
    }
}

/// In-memory simulation of a 4-blade slit system.
///
/// Stores four blade positions and moves them with time-based interpolation,
/// analogous to `SimMotor` in motor-rs.
pub struct SimHsc {
    top: SimBlade,
    bottom: SimBlade,
    left: SimBlade,
    right: SimBlade,
    power_level: i32,
}

impl SimHsc {
    pub fn new() -> Self {
        Self {
            top: SimBlade::new(),
            bottom: SimBlade::new(),
            left: SimBlade::new(),
            right: SimBlade::new(),
            power_level: 0,
        }
    }

    /// Move individual blades to target positions.
    pub fn move_blades(&mut self, top: f64, bottom: f64, left: f64, right: f64) {
        self.top.move_to(top);
        self.bottom.move_to(bottom);
        self.left.move_to(left);
        self.right.move_to(right);
    }

    fn move_axis(&mut self, axis: Axis, minus: f64, plus: f64) {
        let (minus_blade, plus_blade) = match axis {
            Axis::H => (&mut self.left, &mut self.right),
            Axis::V => (&mut self.bottom, &mut self.top),
        };
        minus_blade.move_to(minus);
        plus_blade.move_to(plus);
    }

    /// The axis's (minus, plus) blade positions, or `None` while either moves.
    fn idle_axis(&self, axis: Axis) -> Option<(f64, f64)> {
        let (minus, plus) = match axis {
            Axis::H => (&self.left, &self.right),
            Axis::V => (&self.bottom, &self.top),
        };
        (!minus.moving && !plus.moving).then_some((minus.position, plus.position))
    }

    /// Move horizontal blades based on gap and center.
    pub fn move_h_gap_center(&mut self, gap: f64, center: f64) {
        let (left, right) = blades_from_width_center(gap, center);
        self.left.move_to(left);
        self.right.move_to(right);
    }

    /// Move vertical blades based on gap and center.
    pub fn move_v_gap_center(&mut self, gap: f64, center: f64) {
        let (top, bottom) = blades_from_height_center(gap, center);
        self.top.move_to(top);
        self.bottom.move_to(bottom);
    }

    /// Advance the simulation.
    pub fn update(&mut self) {
        self.top.update();
        self.bottom.update();
        self.left.update();
        self.right.update();
    }

    /// Whether any blade is still moving.
    pub fn is_moving(&self) -> bool {
        self.top.moving || self.bottom.moving || self.left.moving || self.right.moving
    }

    /// Current blade positions (top, bottom, left, right).
    pub fn positions(&self) -> (f64, f64, f64, f64) {
        (
            self.top.position,
            self.bottom.position,
            self.left.position,
            self.right.position,
        )
    }

    /// Set power level.
    pub fn set_power_level(&mut self, level: i32) {
        self.power_level = level.clamp(0, 2);
    }

    /// Get power level.
    pub fn power_level(&self) -> i32 {
        self.power_level
    }
}

impl Default for SimHsc {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// HscDriver — asyn port driver
// ---------------------------------------------------------------------------

/// Asyn port driver for the XIA HSC-1 slit controller.
///
/// Uses a `SimHsc` for in-memory simulation or can be extended for real serial I/O.
/// A poll loop periodically reads positions from the sim and updates parameter readbacks.
pub struct HscDriver {
    base: PortDriverBase,
    params: HscParams,
    sim: Arc<Mutex<SimHsc>>,
}

impl HscDriver {
    /// Create a new driver with the given port name and simulation backend.
    pub fn new(port_name: &str, sim: Arc<Mutex<SimHsc>>) -> AsynResult<Self> {
        let flags = PortFlags {
            multi_device: false,
            can_block: false,
            destructible: true,
        };
        let mut base = PortDriverBase::new(
            port_name,
            1,
            flags,
            // rs-only simulation port: optics has no C driver for it
            // (xiahsc.st talks to the serial port itself).
            InterfaceMask::INT32
                | InterfaceMask::FLOAT64
                | InterfaceMask::OCTET
                | InterfaceMask::DRV_USER,
            InterfaceMask::INT32 | InterfaceMask::FLOAT64 | InterfaceMask::OCTET,
        );
        let params = HscParams::create(&mut base)?;

        // Initialize all params to 0
        for sp in params.axes().iter().flat_map(AxisParams::setpoints) {
            for index in [sp.value, sp.lopr, sp.hopr] {
                base.set_float64_param(index, 0, 0.0)?;
            }
        }
        base.set_float64_param(params.top_rbv, 0, 0.0)?;
        base.set_float64_param(params.bottom_rbv, 0, 0.0)?;
        base.set_float64_param(params.left_rbv, 0, 0.0)?;
        base.set_float64_param(params.right_rbv, 0, 0.0)?;
        base.set_float64_param(params.h_gap_rbv, 0, 0.0)?;
        base.set_float64_param(params.h_center_rbv, 0, 0.0)?;
        base.set_float64_param(params.v_gap_rbv, 0, 0.0)?;
        base.set_float64_param(params.v_center_rbv, 0, 0.0)?;
        base.set_int32_param(params.busy, 0, 0)?;
        base.set_int32_param(params.power_level, 0, 0)?;
        base.set_int32_param(params.error, 0, NO_ERROR)?;
        base.set_string_param(params.err_msg, 0, "no error")?;

        Ok(Self { base, params, sim })
    }

    /// Get the parameter index set.
    pub fn params(&self) -> &HscParams {
        &self.params
    }

    /// Poll the simulation and update readback parameters.
    pub fn poll(&mut self) -> AsynResult<()> {
        let (top, bottom, left, right, moving, power_level, idle) = {
            let mut sim = self.sim.lock().unwrap();
            sim.update();
            let (t, b, l, r) = sim.positions();
            let idle = self.params.axes().map(|ax| {
                sim.idle_axis(ax.axis)
                    .map(|(minus, plus)| (ax, AxisSetpoints::from_blades(minus, plus)))
            });
            (t, b, l, r, sim.is_moving(), sim.power_level(), idle)
        };

        self.base.set_float64_param(self.params.top_rbv, 0, top)?;
        self.base
            .set_float64_param(self.params.bottom_rbv, 0, bottom)?;
        self.base.set_float64_param(self.params.left_rbv, 0, left)?;
        self.base
            .set_float64_param(self.params.right_rbv, 0, right)?;

        let h_gap = width_from_blades(left, right);
        let h_center = h_center_from_blades(left, right);
        let v_gap = height_from_blades(top, bottom);
        let v_center = v_center_from_blades(top, bottom);

        self.base
            .set_float64_param(self.params.h_gap_rbv, 0, h_gap)?;
        self.base
            .set_float64_param(self.params.h_center_rbv, 0, h_center)?;
        self.base
            .set_float64_param(self.params.v_gap_rbv, 0, v_gap)?;
        self.base
            .set_float64_param(self.params.v_center_rbv, 0, v_center)?;

        self.base
            .set_int32_param(self.params.busy, 0, if moving { 1 } else { 0 })?;
        self.base
            .set_int32_param(self.params.power_level, 0, power_level)?;

        // An idle axis's setpoints follow its readbacks (`xiahsc.st:731-760`).
        for (ax, sp) in idle.into_iter().flatten() {
            self.set_axis_setpoints(&ax, 0, sp)?;
        }

        self.base.call_param_callbacks(0)?;
        Ok(())
    }

    fn set_axis_setpoints(
        &mut self,
        ax: &AxisParams,
        addr: i32,
        sp: AxisSetpoints,
    ) -> AsynResult<()> {
        for (param, v) in ax.with_values(sp) {
            self.base.set_float64_param(param.value, addr, v)?;
        }
        Ok(())
    }

    /// `LIMIT_TEST` on each of the axis's setpoints, against the limits of
    /// the record that writes it (`xiahsc.st:899-905`, `:942-948`).
    fn within_limits(&self, ax: &AxisParams, addr: i32, sp: AxisSetpoints) -> AsynResult<bool> {
        for (param, v) in ax.with_values(sp) {
            let lo = self.base.get_float64_param(param.lopr, addr)?;
            let hi = self.base.get_float64_param(param.hopr, addr)?;
            if !(lo..=hi).contains(&v) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn set_error(&mut self, addr: i32, code: i32, message: &str) -> AsynResult<()> {
        self.base.set_int32_param(self.params.error, addr, code)?;
        self.base
            .set_string_param(self.params.err_msg, addr, message)
    }

    /// The setpoints a write of `value` to `reason` asks of its axis: the
    /// written pair as given, the other pair derived from it.
    fn axis_setpoints(
        &self,
        ax: &AxisParams,
        reason: usize,
        addr: i32,
        value: f64,
    ) -> AsynResult<AxisSetpoints> {
        let get = |param: SetpointParams| self.base.get_float64_param(param.value, addr);
        Ok(if reason == ax.gap.value {
            AxisSetpoints::from_gap_center(value, get(ax.center)?)
        } else if reason == ax.center.value {
            AxisSetpoints::from_gap_center(get(ax.gap)?, value)
        } else if reason == ax.minus.value {
            AxisSetpoints::from_blades(value, get(ax.plus)?)
        } else {
            AxisSetpoints::from_blades(get(ax.minus)?, value)
        })
    }
}

impl asyn_rs::port::PortDriver for HscDriver {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        self.base().check_ready()?;
        let (reason, addr) = (user.reason, user.addr);
        match self.params.axis_of(reason) {
            Some(ax) => {
                // A write that changes no setpoint moves nothing (`xiahsc.st:875-884`).
                if value == self.base.get_float64_param(reason, addr)? {
                    return Ok(());
                }
                let sp = self.axis_setpoints(&ax, reason, addr, value)?;
                if !self.within_limits(&ax, addr, sp)? {
                    let message = format!("{:?} soft limits exceeded", ax.axis);
                    self.set_error(addr, ERROR_SOFT_LIMITS, &message)?;
                    // Repost the unchanged setpoint so its record reverts, as
                    // `xiahsc.st:906-911` puts the old value back.
                    self.base.mark_param_changed(reason, addr)?;
                    self.base.call_param_callbacks(addr)?;
                    return Err(AsynError::Status {
                        status: AsynStatus::Error,
                        message,
                    });
                }
                self.set_error(addr, NO_ERROR, "no error")?;
                self.set_axis_setpoints(&ax, addr, sp)?;
                self.sim
                    .lock()
                    .unwrap()
                    .move_axis(ax.axis, sp.minus, sp.plus);
            }
            None => self.base.set_float64_param(reason, addr, value)?,
        }
        self.base.call_param_callbacks(addr)
    }

    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        self.base().check_ready()?;
        let reason = user.reason;
        self.base_mut().set_int32_param(reason, user.addr, value)?;

        if reason == self.params.poll {
            // `poll` publishes the readbacks and fires the callbacks itself.
            return self.poll();
        }
        if reason == self.params.power_level {
            let mut sim = self.sim.lock().unwrap();
            sim.set_power_level(value);
        }

        self.base_mut().call_param_callbacks(user.addr)
    }
}

// ---------------------------------------------------------------------------
// Poll loop
// ---------------------------------------------------------------------------

/// Commands sent to the HSC poll loop.
#[derive(Debug)]
pub enum HscPollCommand {
    StartPolling,
    Shutdown,
}

/// HSC poll loop: periodically triggers a driver poll through the port.
///
/// The driver itself belongs to the port actor once the port is registered, so
/// the loop holds a `PortHandle` and writes [`HscParams::poll`] rather than
/// locking the driver behind the actor's back.
pub struct HscPollLoop {
    cmd_rx: epics_base_rs::runtime::sync::mpsc::Receiver<HscPollCommand>,
    port: PortHandle,
    params: HscParams,
    poll_interval: Duration,
}

impl HscPollLoop {
    pub fn new(
        cmd_rx: epics_base_rs::runtime::sync::mpsc::Receiver<HscPollCommand>,
        port: PortHandle,
        params: HscParams,
        poll_interval: Duration,
    ) -> Self {
        Self {
            cmd_rx,
            port,
            params,
            poll_interval,
        }
    }

    /// Run the poll loop. Call from a spawned task.
    ///
    /// Starts idle — waits for `StartPolling` before entering the periodic
    /// poll cycle. This avoids CPU load during st.cmd and autosave restore,
    /// matching C EPICS where pollers start after iocInit.
    pub async fn run(mut self) {
        // Wait for StartPolling before entering the active loop.
        match self.cmd_rx.recv().await {
            Some(HscPollCommand::StartPolling) => {}
            Some(HscPollCommand::Shutdown) | None => return,
        }

        // Active polling loop
        loop {
            tokio::select! {
                cmd = self.cmd_rx.recv() => {
                    match cmd {
                        Some(HscPollCommand::StartPolling) => {}
                        Some(HscPollCommand::Shutdown) | None => return,
                    }
                }
                _ = epics_base_rs::runtime::task::sleep(self.poll_interval) => {
                    if self.port.is_closed() {
                        return;
                    }
                    let _ = self.port.write_int32(self.params.poll, 0, 1).await;
                }
            }
        }
    }
}

/// Bind each setpoint's limit params to the `LOPR`/`HOPR` of the record
/// whose asyn link writes it, and keep them following those fields, as
/// `xiahsc.st:125-154` monitors them. Run at `initHookAfterScanInit`, so
/// no record can move the slit before its limits are bound.
fn bind_limits(
    db: &Arc<PvDatabase>,
    port: &PortHandle,
    params: &HscParams,
    bridge: &BlockingBridge,
) {
    for name in db.all_record_names() {
        let Ok(EpicsValue::String(out)) = db.get_pv(format!("{name}.OUT")) else {
            continue;
        };
        let Ok(link) = asyn_rs::adapter::parse_asyn_link(&out.as_str_lossy()) else {
            continue;
        };
        if link.port_name != port.port_name() {
            continue;
        }
        let req = DrvUserRequest::new(link.drv_info, link.addr);
        let Some(sp) = (port.drv_user_create_blocking(&req).ok())
            .and_then(|info| params.setpoint(info.reason))
        else {
            continue;
        };
        for (field, param) in [("LOPR", sp.lopr), ("HOPR", sp.hopr)] {
            let pv = format!("{name}.{field}");
            let Some(value) = db.get_pv(&pv).ok().and_then(|v| v.to_f64()) else {
                continue;
            };
            if port
                .write_float64_blocking(param, link.addr, value)
                .is_err()
            {
                return;
            }
            bridge.spawn(follow_limit(db.clone(), pv, port.clone(), param, link.addr));
        }
    }
}

async fn follow_limit(db: Arc<PvDatabase>, pv: String, port: PortHandle, param: usize, addr: i32) {
    let Ok(mut sub) = DbSubscription::subscribe(&db, &pv).await else {
        return;
    };
    // Read after subscribing: a put between the bind's read and the
    // subscription is in this value, not in any event.
    let mut value = db.get_pv(&pv).ok().and_then(|v| v.to_f64());
    while let Some(v) = value {
        if port.write_float64(param, addr, v).await.is_err() {
            return;
        }
        value = sub.recv_f64().await;
    }
}

// ---------------------------------------------------------------------------
// HscHolder — IOC startup integration
// ---------------------------------------------------------------------------

/// Holds the ports created by startup commands.
pub struct HscHolder {
    ports: Mutex<HashMap<String, asyn_rs::port_handle::PortHandle>>,
    poll_senders: Mutex<Vec<epics_base_rs::runtime::sync::mpsc::Sender<HscPollCommand>>>,
}

impl HscHolder {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            ports: Mutex::new(HashMap::new()),
            poll_senders: Mutex::new(Vec::new()),
        })
    }

    /// Start polling on all registered HSC drivers.
    /// Call after iocInit to match C EPICS behavior.
    pub fn start_all_polling(&self) {
        for tx in self.poll_senders.lock().unwrap().iter() {
            let _ = tx.try_send(HscPollCommand::StartPolling);
        }
    }

    /// Register a `simHscCreate` iocsh command.
    ///
    /// Usage: `simHscCreate("port", [pollMs])`
    ///
    /// Creates a SimHsc-backed HscDriver with the given port name and poll interval,
    /// spawns the poll loop on the tokio runtime.
    pub fn sim_hsc_create_command(
        self: &Arc<Self>,
    ) -> epics_base_rs::server::iocsh::registry::CommandDef {
        use epics_base_rs::server::iocsh::registry::*;

        let holder = self.clone();
        CommandDef::new(
            "simHscCreate",
            vec![
                ArgDesc {
                    name: "port",
                    arg_type: ArgType::String,
                },
                ArgDesc {
                    name: "pollMs",
                    arg_type: ArgType::Int,
                },
            ],
            "simHscCreate(port, [pollMs]) - Create a simulated HSC-1 slit controller",
            move |args: &[ArgValue], ctx: &CommandContext| {
                let port = match &args[0] {
                    ArgValue::String(s) => s.to_str()?.to_owned(),
                    _ => return Err("port must be a string".into()),
                };
                let poll_ms = match &args[1] {
                    ArgValue::Int(v) => *v as u64,
                    ArgValue::Missing => 100,
                    _ => return Err("pollMs must be an integer".into()),
                };
                holder.create_sim(&port, poll_ms, ctx.db(), ctx.bridge())?;
                epics_base_rs::stdout_println!("simHscCreate: port={port} poll={poll_ms}ms");
                Ok(CommandOutcome::Continue)
            },
        )
    }

    /// What `simHscCreate(port, pollMs)` does: register a SimHsc-backed port
    /// on `db`, spawn its poll loop for [`Self::start_all_polling`] to start,
    /// and bind the soft limits to the setpoint records when the IOC build
    /// announces `initHookAfterScanInit`.
    pub fn create_sim(
        &self,
        port: &str,
        poll_ms: u64,
        db: &Arc<PvDatabase>,
        bridge: &BlockingBridge,
    ) -> Result<(), String> {
        let claim = asyn_rs::asyn_record::claim_port(port)
            .map_err(|e| format!("failed to register HSC port: {e}"))?;
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let driver = match HscDriver::new(port, sim) {
            Ok(d) => d,
            Err(e) => return Err(format!("failed to create HscDriver: {e}")),
        };
        let params = driver.params;

        let (runtime, _actor) = match asyn_rs::runtime::port::create_port_runtime(
            &claim,
            driver,
            asyn_rs::runtime::config::RuntimeConfig::default(),
        ) {
            Ok(pair) => pair,
            Err(e) => return Err(format!("failed to start HSC port: {e}")),
        };
        let port_handle = runtime.port_handle().clone();
        let owner = db.scan_control().interrupt_gate();
        if let Err(e) = claim.publish(port_handle.clone(), owner) {
            runtime.shutdown();
            return Err(format!("failed to register HSC port: {e}"));
        }

        let (cmd_tx, cmd_rx) = epics_base_rs::runtime::sync::mpsc::channel(16);
        let poll_loop = HscPollLoop::new(
            cmd_rx,
            port_handle.clone(),
            params,
            Duration::from_millis(poll_ms),
        );

        bridge.spawn(poll_loop.run());

        let (db, limits_port, bridge) = (db.clone(), port_handle.clone(), bridge.clone());
        init_hook_register(Arc::new(move |state| {
            if state == InitHookState::AfterScanInit {
                bind_limits(&db, &limits_port, &params, &bridge);
            }
        }));

        self.poll_senders.lock().unwrap().push(cmd_tx);
        self.ports
            .lock()
            .unwrap()
            .insert(port.to_owned(), port_handle);
        Ok(())
    }

    /// Get a port handle by port name.
    pub fn get_port(&self, port: &str) -> Option<asyn_rs::port_handle::PortHandle> {
        self.ports.lock().unwrap().get(port).cloned()
    }
}

impl Default for HscHolder {
    fn default() -> Self {
        Self {
            ports: Mutex::new(HashMap::new()),
            poll_senders: Mutex::new(Vec::new()),
        }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use asyn_rs::port::PortDriver;

    /// The driver as registration leaves it: its port starts down and the
    /// registration connect brings it up (asynManager.c:523, :2133-2137).
    /// Its limits are those `xiahsc.db` gives the setpoint records.
    fn registered(port_name: &str, sim: Arc<Mutex<SimHsc>>) -> HscDriver {
        let mut driver = HscDriver::new(port_name, sim).unwrap();
        driver.connect(&AsynUser::default()).unwrap();
        let p = driver.params;
        for (sp, lo, hi) in [
            (p.h_gap, 0.0, 20.0),
            (p.v_gap, 0.0, 20.0),
            (p.h_center, -5.5, 5.5),
            (p.v_center, -5.5, 5.5),
            (p.top, -1.0, 10.0),
            (p.bottom, -1.0, 10.0),
            (p.left, -1.0, 10.0),
            (p.right, -1.0, 10.0),
        ] {
            driver.base.set_float64_param(sp.lopr, 0, lo).unwrap();
            driver.base.set_float64_param(sp.hopr, 0, hi).unwrap();
        }
        driver
    }

    /// The port serves Int32, Float64 and Octet params and names them through
    /// drvUser; PortDriverBase adds Common as asynPortDriver does.
    #[test]
    fn test_port_masks_are_the_interfaces_it_serves() {
        let driver = HscDriver::new("HSC_MASKS", Arc::new(Mutex::new(SimHsc::new()))).unwrap();
        let served = InterfaceMask::INT32 | InterfaceMask::FLOAT64 | InterfaceMask::OCTET;
        assert_eq!(driver.base().interrupt_mask(), served);
        assert_eq!(
            driver.base().interface_mask(),
            served | InterfaceMask::DRV_USER | InterfaceMask::COMMON
        );
    }

    #[test]
    fn test_sim_hsc_initial_state() {
        let sim = SimHsc::new();
        let (t, b, l, r) = sim.positions();
        assert_eq!(t, 0.0);
        assert_eq!(b, 0.0);
        assert_eq!(l, 0.0);
        assert_eq!(r, 0.0);
        assert!(!sim.is_moving());
    }

    #[test]
    fn test_sim_hsc_move_completes() {
        let mut sim = SimHsc::new();
        // Set a very high velocity so the move completes quickly
        sim.top.velocity = 100000.0;
        sim.bottom.velocity = 100000.0;
        sim.left.velocity = 100000.0;
        sim.right.velocity = 100000.0;

        sim.move_blades(1.0, 2.0, 3.0, 4.0);
        std::thread::sleep(Duration::from_millis(10));
        sim.update();

        let (t, b, l, r) = sim.positions();
        assert_eq!(t, 1.0);
        assert_eq!(b, 2.0);
        assert_eq!(l, 3.0);
        assert_eq!(r, 4.0);
        assert!(!sim.is_moving());
    }

    #[test]
    fn test_sim_hsc_gap_center_horizontal() {
        let mut sim = SimHsc::new();
        sim.left.velocity = 100000.0;
        sim.right.velocity = 100000.0;

        // gap=2.0, center=0.5 => left = 2.0/2 - 0.5 = 0.5, right = 2.0/2 + 0.5 = 1.5
        sim.move_h_gap_center(2.0, 0.5);
        std::thread::sleep(Duration::from_millis(10));
        sim.update();

        let (_, _, l, r) = sim.positions();
        assert!((l - 0.5).abs() < 1e-9);
        assert!((r - 1.5).abs() < 1e-9);
    }

    #[test]
    fn test_sim_hsc_gap_center_vertical() {
        let mut sim = SimHsc::new();
        sim.top.velocity = 100000.0;
        sim.bottom.velocity = 100000.0;

        // gap=4.0, center=1.0 => top = 4.0/2 + 1.0 = 3.0, bottom = 4.0/2 - 1.0 = 1.0
        sim.move_v_gap_center(4.0, 1.0);
        std::thread::sleep(Duration::from_millis(10));
        sim.update();

        let (t, b, _, _) = sim.positions();
        assert!((t - 3.0).abs() < 1e-9);
        assert!((b - 1.0).abs() < 1e-9);
    }

    #[test]
    fn test_sim_hsc_power_level() {
        let mut sim = SimHsc::new();
        assert_eq!(sim.power_level(), 0);
        sim.set_power_level(2);
        assert_eq!(sim.power_level(), 2);
        sim.set_power_level(5); // clamped to 2
        assert_eq!(sim.power_level(), 2);
        sim.set_power_level(-1); // clamped to 0
        assert_eq!(sim.power_level(), 0);
    }

    #[test]
    fn test_hsc_driver_poll_updates_readbacks() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));

        // Set up initial positions directly
        {
            let mut s = sim.lock().unwrap();
            s.top.position = 3.0;
            s.bottom.position = 1.0;
            s.left.position = 0.5;
            s.right.position = 1.5;
        }

        let mut driver = registered("test_hsc", sim);
        driver.poll().unwrap();

        let p = driver.params();
        assert_eq!(driver.base.get_float64_param(p.top_rbv, 0).unwrap(), 3.0);
        assert_eq!(driver.base.get_float64_param(p.bottom_rbv, 0).unwrap(), 1.0);
        assert_eq!(driver.base.get_float64_param(p.left_rbv, 0).unwrap(), 0.5);
        assert_eq!(driver.base.get_float64_param(p.right_rbv, 0).unwrap(), 1.5);

        // Check computed readbacks: width = left + right = 2.0
        assert!((driver.base.get_float64_param(p.h_gap_rbv, 0).unwrap() - 2.0).abs() < 1e-9);
        // h_center = (right - left) / 2 = 0.5
        assert!((driver.base.get_float64_param(p.h_center_rbv, 0).unwrap() - 0.5).abs() < 1e-9);
        // height = top + bottom = 4.0
        assert!((driver.base.get_float64_param(p.v_gap_rbv, 0).unwrap() - 4.0).abs() < 1e-9);
        // v_center = (top - bottom) / 2 = 1.0
        assert!((driver.base.get_float64_param(p.v_center_rbv, 0).unwrap() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn test_hsc_driver_write_h_gap() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_gap", sim.clone());

        // Write H_CENTER first, then H_GAP
        let p = driver.params;
        driver
            .base
            .set_float64_param(p.h_center.value, 0, 0.5)
            .unwrap();
        let mut user = AsynUser::new(p.h_gap.value);
        driver.write_float64(&mut user, 2.0).unwrap();

        // Sim should have been commanded to move
        {
            let s = sim.lock().unwrap();
            // left target = 2.0/2 - 0.5 = 0.5
            assert!((s.left.target - 0.5).abs() < 1e-9);
            // right target = 2.0/2 + 0.5 = 1.5
            assert!((s.right.target - 1.5).abs() < 1e-9);
        }
    }

    #[test]
    fn test_hsc_driver_write_individual_blades() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_blades", sim.clone());

        let p = driver.params;
        // Pre-set the target params so individual blade writes pick them up
        driver.base.set_float64_param(p.top.value, 0, 1.0).unwrap();
        driver
            .base
            .set_float64_param(p.bottom.value, 0, 2.0)
            .unwrap();
        driver.base.set_float64_param(p.left.value, 0, 3.0).unwrap();

        // Write RIGHT blade
        let mut user = AsynUser::new(p.right.value);
        driver.write_float64(&mut user, 4.0).unwrap();

        let s = sim.lock().unwrap();
        assert_eq!((s.left.target, s.right.target), (3.0, 4.0));
        // A blade moves only its own axis (`xiahsc.st:889-890`).
        assert_eq!((s.top.target, s.bottom.target), (0.0, 0.0));
    }

    fn write(driver: &mut HscDriver, sp: SetpointParams, value: f64) -> AsynResult<()> {
        driver.write_float64(&mut AsynUser::new(sp.value), value)
    }

    fn setpoints(driver: &HscDriver) -> [f64; 8] {
        let p = driver.params;
        [
            p.h_gap, p.h_center, p.v_gap, p.v_center, p.left, p.right, p.top, p.bottom,
        ]
        .map(|sp| driver.base.get_float64_param(sp.value, 0).unwrap())
    }

    /// Each axis's blade pair and gap/center pair stay one position: a write
    /// to either pair rewrites the other (`xiahsc.st:893-897`, `:936-940`),
    /// and the next write on the axis starts from it.
    #[test]
    fn test_hsc_driver_setpoint_pairs_follow_each_other() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_coupling", sim.clone());
        let p = driver.params;

        write(&mut driver, p.h_gap, 4.0).unwrap();
        write(&mut driver, p.h_center, 0.5).unwrap();
        write(&mut driver, p.v_gap, 3.0).unwrap();
        //                          width h0   height v0   l    r    t    b
        assert_eq!(setpoints(&driver), [4.0, 0.5, 3.0, 0.0, 1.5, 2.5, 1.5, 1.5]);

        write(&mut driver, p.top, 2.0).unwrap();
        assert_eq!(
            setpoints(&driver),
            [4.0, 0.5, 3.5, 0.25, 1.5, 2.5, 2.0, 1.5]
        );

        let s = sim.lock().unwrap();
        assert_eq!((s.left.target, s.right.target), (1.5, 2.5));
        assert_eq!((s.top.target, s.bottom.target), (2.0, 1.5));
    }

    /// A write that would take its axis past a soft limit moves nothing and
    /// changes no setpoint (`xiahsc.st:899-913`); a blade at its travel's
    /// end is within it.
    #[test]
    fn test_hsc_driver_refuses_setpoints_past_soft_limits() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_limits", sim.clone());
        let p = driver.params;
        write(&mut driver, p.h_gap, 4.0).unwrap();
        write(&mut driver, p.h_center, 0.5).unwrap();
        let before = setpoints(&driver);

        for (reason, value, axis) in [
            (p.h_gap, 1e6, "H"),
            // Gap at its limit, but the right blade lands at 10.5.
            (p.h_gap, 20.0, "H"),
            (p.left, 11.0, "H"),
            (p.h_center, f64::NAN, "H"),
            // Both blades within travel, gap below 0.
            (p.bottom, -0.5, "V"),
        ] {
            match write(&mut driver, reason, value) {
                Err(AsynError::Status {
                    status: AsynStatus::Error,
                    message,
                }) => assert_eq!(message, format!("{axis} soft limits exceeded")),
                other => panic!("write {value} to {reason:?}: {other:?}"),
            }
            assert_eq!(setpoints(&driver), before, "write {value} to {reason:?}");
        }
        {
            let s = sim.lock().unwrap();
            assert_eq!((s.left.target, s.right.target), (1.5, 2.5));
            assert_eq!((s.top.target, s.bottom.target), (0.0, 0.0));
        }

        write(&mut driver, p.right, 10.0).unwrap();
        assert_eq!(sim.lock().unwrap().right.target, 10.0);
    }

    /// A poll takes an idle axis's setpoints to its readbacks and leaves a
    /// moving axis's alone (`xiahsc.st:731-760`).
    #[test]
    fn test_hsc_driver_idle_axis_setpoints_follow_readbacks() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_sync", sim.clone());
        let p = driver.params;
        {
            let mut s = sim.lock().unwrap();
            s.left.velocity = 0.001;
            s.right.velocity = 0.001;
        }
        write(&mut driver, p.h_gap, 4.0).unwrap();
        {
            let mut s = sim.lock().unwrap();
            s.top.position = 3.0;
            s.bottom.position = 1.0;
        }

        driver.poll().unwrap();
        //                          width h0   height v0   l    r    t    b
        assert_eq!(setpoints(&driver), [4.0, 0.0, 4.0, 1.0, 2.0, 2.0, 3.0, 1.0]);
    }

    /// A write equal to the setpoint it replaces moves no blade
    /// (`xiahsc.st:875-884`); a different value does.
    #[test]
    fn test_hsc_driver_unchanged_setpoint_moves_nothing() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_same", sim.clone());
        let p = driver.params;

        for reason in [p.h_gap, p.h_center, p.left, p.right] {
            write(&mut driver, reason, 0.0).unwrap();
            assert!(!sim.lock().unwrap().is_moving(), "write 0 to {reason:?}");
        }
        write(&mut driver, p.left, 1.0).unwrap();
        assert!(sim.lock().unwrap().is_moving());
    }

    /// A refused write sets `error` 15 and the axis's message; an accepted
    /// one clears them (`xiahsc.st:900-927`, `:943-969`).
    #[test]
    fn test_hsc_driver_reports_soft_limit_error() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_error", sim);
        let p = driver.params;
        let error = |driver: &HscDriver| {
            (
                driver.base.get_int32_param(p.error, 0).unwrap(),
                driver.base.get_string_param(p.err_msg, 0).unwrap().to_vec(),
            )
        };
        assert_eq!(error(&driver), (0, b"no error".to_vec()));

        for (reason, axis) in [(p.h_gap, "H"), (p.v_gap, "V")] {
            write(&mut driver, reason, 1e6).unwrap_err();
            let message = format!("{axis} soft limits exceeded").into_bytes();
            assert_eq!(error(&driver), (15, message));
            write(&mut driver, reason, 1.0).unwrap();
            assert_eq!(error(&driver), (0, b"no error".to_vec()));
        }
    }

    #[test]
    fn test_hsc_driver_write_power_level() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_pwr", sim.clone());

        let p = driver.params;
        let mut user = AsynUser::new(p.power_level);
        driver.write_int32(&mut user, 2).unwrap();

        assert_eq!(sim.lock().unwrap().power_level(), 2);
        assert_eq!(driver.base.get_int32_param(p.power_level, 0).unwrap(), 2);
    }

    #[test]
    fn test_hsc_driver_busy_flag() {
        let sim = Arc::new(Mutex::new(SimHsc::new()));
        let mut driver = registered("test_hsc_busy", sim.clone());

        // Initially not moving
        driver.poll().unwrap();
        assert_eq!(
            driver.base.get_int32_param(driver.params.busy, 0).unwrap(),
            0
        );

        // Start a slow move
        {
            let mut s = sim.lock().unwrap();
            s.left.velocity = 0.001; // very slow
            s.left.move_to(100.0);
        }

        driver.poll().unwrap();
        assert_eq!(
            driver.base.get_int32_param(driver.params.busy, 0).unwrap(),
            1
        );
    }

    #[test]
    fn test_hsc_holder_creation() {
        let holder = HscHolder::new();
        assert!(holder.get_port("nonexistent").is_none());
    }

    #[test]
    fn test_sim_blade_partial_move() {
        let mut blade = SimBlade::new();
        blade.velocity = 1.0; // 1 mm/s
        blade.move_to(10.0);
        // Immediately after starting, position should still be near 0
        blade.update();
        assert!(blade.position < 10.0);
        assert!(blade.moving);
    }

    // -- Slit geometry tests --

    #[test]
    fn width_from_blades_symmetric() {
        assert!((width_from_blades(2.5, 2.5) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn h_center_from_blades_centered() {
        assert!((h_center_from_blades(2.5, 2.5) - 0.0).abs() < 1e-9);
    }

    #[test]
    fn h_center_from_blades_offset() {
        // left=1, right=3 => center = (3-1)/2 = 1.0
        assert!((h_center_from_blades(1.0, 3.0) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn blades_from_width_center_roundtrip() {
        let left = 1.5;
        let right = 3.5;
        let w = width_from_blades(left, right);
        let c = h_center_from_blades(left, right);
        let (l2, r2) = blades_from_width_center(w, c);
        assert!((l2 - left).abs() < 1e-9);
        assert!((r2 - right).abs() < 1e-9);
    }

    #[test]
    fn height_and_v_center_roundtrip() {
        let top = 4.0;
        let bottom = 2.0;
        let h = height_from_blades(top, bottom);
        let c = v_center_from_blades(top, bottom);
        let (t2, b2) = blades_from_height_center(h, c);
        assert!((t2 - top).abs() < 1e-9);
        assert!((b2 - bottom).abs() < 1e-9);
    }
}
