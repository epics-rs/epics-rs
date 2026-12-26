//! The programs beside records and motors in another IOC, over a line that
//! can be cut.

use super::*;
use line::Line;

mod line;

struct Far {
    r: Rig,
    line: Line,
    _serving: Serving,
    _client: Arc<PvDatabase>,
}

#[cfg(tokio_backend)]
type Serving = tokio::task::JoinHandle<()>;

#[cfg(tokio_backend)]
async fn serve(db: &Arc<PvDatabase>, port: u16) -> Serving {
    let server = epics_ca_rs::server::CaServerBuilder::serving(db.clone(), None, None)
        .port(port)
        .tcp_port(port)
        .build()
        .await
        .unwrap();
    tokio::spawn(async move {
        let _ = server.run().await;
    })
}

#[cfg(exec_backend)]
type Serving = epics_ca_rs::server::blocking_serving::BlockingCaServing;

#[cfg(exec_backend)]
async fn serve(db: &Arc<PvDatabase>, port: u16) -> Serving {
    Serving::start(port, port, db.clone(), Default::default()).unwrap()
}

impl Far {
    /// The line is cut, `meanwhile` happens, and all channels are back.
    async fn cut(&self, meanwhile: impl AsyncFnOnce(&Rig)) {
        self.line.cut();
        self.back(meanwhile).await;
    }

    /// The same once the line is cut by itself.
    async fn back(&self, meanwhile: impl AsyncFnOnce(&Rig)) {
        let r = &self.r;
        r.until("the line cut", |_| self.line.is_cut()).await;
        r.until("the channels lost", |_| lost_channels() > 0).await;
        meanwhile(r).await;
        self.line.mend();
        r.until("the channels back", |_| lost_channels() == 0).await;
    }
}

impl Scene {
    /// In Auto, at the energy of 10.5 degrees.
    async fn far(&self, ports: [u16; 2]) -> Far {
        let (builder, sims) = with_motors(IocBuilder::new(), &self.axes);
        let (ioc, scan) = load(self.prog, builder).await;
        let line = Line::lay(ports);
        let _serving = serve(&ioc, ports[1]).await;
        let client = crate::guarded_motor::client();
        let _client = client.build_served().await.unwrap().0;
        let running = ScanOwner::start(_client.clone());
        _client.wait_for_pini().await;
        let tid = (self.prog.start)(&_client).expect("the program starts");
        let r = Rig {
            prog: self.prog,
            motors: ioc.clone(),
            ioc,
            sims,
            tid,
            _scans: vec![scan, running],
        };
        self.auto(&r).await;
        self.request(&r, 10.5).await;
        self.ends_there(&r, 10.5).await;
        Far {
            r,
            line,
            _serving,
            _client,
        }
    }

    async fn ends_there(&self, r: &Rig, degrees: f64) {
        r.until("the move over", |r| (self.at(r) - degrees).abs() < 1e-3)
            .await;
        r.rests().await;
        self.there(r, degrees);
    }

    /// The energy reached is shown once the line is back.
    async fn a_readback_not_shown(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let to = self.energy(r, 10.6);
        r.put(r.prog.e, to).await;
        r.until("in the move", |r| self.at(r) > 10.55).await;
        far.cut(async |r| {
            r.until("there", |r| (self.at(r) - 10.6).abs() < 1e-3).await;
        })
        .await;
        self.ends_there(r, 10.6).await;
        r.until("shown", |r| (r.f(r.prog.e_rdbk) - to).abs() < 1e-3)
            .await;
    }

    /// An energy whose read is refused is the one its event told.
    async fn an_energy_not_read(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let pvs = [r.prog.e, r.prog.lambda, r.prog.theta, r.prog.moving];
        far.line.unread(&pvs);
        self.request(r, 10.6).await;
        self.ends_there(r, 10.6).await;
        self.request(r, 10.7).await;
        self.ends_there(r, 10.7).await;
    }

    /// A speed whose read is refused stays as somebody put it.
    async fn speeds_not_read(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.speed_control().await;
        let velo: Vec<_> = r.prog.motors.iter().map(|m| format!("{m}.VELO")).collect();
        r.put(&velo[0], r.f(&velo[0]) * 0.9).await;
        let speeds = r.speeds();
        far.line
            .unread(&velo.iter().map(String::as_str).collect::<Vec<_>>());
        self.request(r, 10.6).await;
        self.ends_there(r, 10.6).await;
        r.idle().await;
        assert_eq!(r.speeds(), speeds, "{}", r.shown());
    }

    /// The speeds of before a move come back though their puts are lost.
    async fn speeds_not_put_back(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.speed_control().await;
        let speeds = r.speeds();
        self.request(r, 10.6).await;
        r.until("in the move", |r| self.at(r) > 10.51).await;
        assert_ne!(r.speeds(), speeds, "{}", r.shown());
        far.line
            .cut_at_a_put_of(&format!("{}.VELO", r.prog.motors[0]));
        far.back(async |_| ()).await;
        r.until("the speeds back", |r| r.speeds() == speeds).await;
        self.ends_there(r, 10.6).await;
    }

    /// A motor's Set, whose read is refused, is that of all motors.
    async fn a_set_not_read(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let sets: Vec<_> = r.prog.motors.iter().map(|m| format!("{m}.SET")).collect();
        far.line.unread(&[&sets[0]]);
        r.put(&sets[0], 1.0).await;
        r.until("all in Set", |r| sets.iter().all(|pv| r.f(pv) == 1.0))
            .await;
    }
}

impl Rig {
    /// ml_mono has no switch for it.
    async fn speed_control(&self) {
        match self.prog.mode {
            "M:KohzuModeBO" => self.put("M:KohzuSpeedCtrl", 1.0).await,
            "M:m:Mode" => self.put("M:m:SpeedCtrl", 1.0).await,
            _ => {}
        }
    }
}

macro_rules! far_cases {
    ($($case:ident: $kohzu:ident $soft:ident $ml:ident $hr:ident;)*) => {
        remote_cases! {
            line::rerun;
            $($kohzu: kohzu().free(), $case;
            $soft: kohzu_soft().free(), $case;
            $ml: ml_mono().free(), $case;
            $hr: hr().free(), $case;)*
        }
    };
}

far_cases! {
    a_readback_not_shown: kohzu_a_readback_not_shown kohzu_soft_a_readback_not_shown ml_mono_a_readback_not_shown hr_a_readback_not_shown;
    an_energy_not_read: kohzu_an_energy_not_read kohzu_soft_an_energy_not_read ml_mono_an_energy_not_read hr_an_energy_not_read;
}

remote_cases! {
    line::rerun;
    kohzu_speeds_not_read: kohzu().free(), speeds_not_read;
    kohzu_soft_speeds_not_read: kohzu_soft().free(), speeds_not_read;
    ml_mono_speeds_not_read: ml_mono().free(), speeds_not_read;
    kohzu_speeds_not_put_back: kohzu().free(), speeds_not_put_back;
    kohzu_soft_speeds_not_put_back: kohzu_soft().free(), speeds_not_put_back;
    ml_mono_speeds_not_put_back: ml_mono().free(), speeds_not_put_back;
    kohzu_a_set_not_read: kohzu().free(), a_set_not_read;
    kohzu_soft_a_set_not_read: kohzu_soft().free(), a_set_not_read;
    ml_mono_a_set_not_read: ml_mono().free(), a_set_not_read;
}
