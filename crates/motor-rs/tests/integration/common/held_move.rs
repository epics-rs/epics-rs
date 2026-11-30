//! An axis whose move lands on its target only when the test lands it, so
//! what a test does or reads during the move is in it whatever the
//! scheduling; each poll before then steps on, a moving post. A stop ends
//! the move one step on, as the axis decelerates, so only the done post
//! reads where it stopped.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure};
use asyn_rs::user::AsynUser;

pub struct HeldMove {
    position: f64,
    target: Option<f64>,
    land: Arc<AtomicBool>,
}

impl HeldMove {
    /// The axis at 0, and the flag whose `store(true)` lands its move at
    /// the next poll.
    pub fn new() -> (Self, Arc<AtomicBool>) {
        let land = Arc::new(AtomicBool::new(false));
        let axis = Self {
            position: 0.0,
            target: None,
            land: land.clone(),
        };
        (axis, land)
    }

    /// Where the axis is.
    pub fn position(&self) -> f64 {
        self.position
    }
}

impl AsynMotor for HeldMove {
    fn poll(&mut self, _user: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        match self.target {
            Some(target) if self.land.swap(false, Ordering::SeqCst) => {
                self.position = target;
                self.target = None;
            }
            Some(_) => self.position += 1.0,
            None => {}
        }
        *status = MotorStatus {
            done: self.target.is_none(),
            moving: self.target.is_some(),
            ..MotorStatus::default().with_position(self.position)
        };
        Ok(())
    }
    fn move_absolute(
        &mut self,
        _user: &AsynUser,
        position: f64,
        _min_vel: f64,
        _max_vel: f64,
        _accel: f64,
    ) -> AsynResult<()> {
        self.target = Some(position);
        Ok(())
    }
    fn move_relative(
        &mut self,
        _user: &AsynUser,
        distance: f64,
        _min_vel: f64,
        _max_vel: f64,
        _accel: f64,
    ) -> AsynResult<()> {
        self.target = Some(self.position + distance);
        Ok(())
    }
    fn stop(&mut self, _user: &AsynUser, _accel: f64) -> AsynResult<()> {
        if self.target.take().is_some() {
            self.position += 1.0;
        }
        Ok(())
    }
    fn home(
        &mut self,
        _user: &AsynUser,
        _min_vel: f64,
        _max_vel: f64,
        _accel: f64,
        _forwards: bool,
    ) -> AsynResult<()> {
        Ok(())
    }
    fn set_position(&mut self, _user: &AsynUser, position: f64) -> AsynResult<()> {
        self.position = position;
        Ok(())
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::NONE
    }
}
