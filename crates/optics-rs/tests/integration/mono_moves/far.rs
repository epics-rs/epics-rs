//! The programs beside records and motors in another IOC, over a line that
//! can be cut.

use super::*;
use raw_ca::line::Line;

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
        self.in_auto(self.started(ports).await).await
    }

    /// The program is started, and nothing is typed yet.
    async fn started(&self, ports: [u16; 2]) -> Far {
        let (builder, sims) = with_motors(IocBuilder::new(), &self.axes);
        self.beside(builder, crate::guarded_motor::client(), sims, ports)
            .await
    }

    /// The same with the motors beside the program: the line cuts off the records only.
    async fn motors_near(&self, ports: [u16; 2]) -> Far {
        let (client, sims) = with_motors(crate::guarded_motor::client(), &self.axes);
        let (records, _) = with_motors(IocBuilder::new(), &[]);
        self.in_auto(self.beside(records, client, sims, ports).await)
            .await
    }

    async fn beside(
        &self,
        server: IocBuilder,
        client: IocBuilder,
        sims: Sims,
        ports: [u16; 2],
    ) -> Far {
        let (ioc, scan) = load(self.prog, server).await;
        let line = Line::lay(ports);
        let _serving = serve(&ioc, ports[1]).await;
        let _client = client.build_served().await.unwrap().0;
        let running = ScanOwner::start(_client.clone());
        _client.wait_for_pini().await;
        let tid = (self.prog.start)(&_client).expect("the program starts");
        let r = Rig {
            prog: self.prog,
            motors: if ioc.get_pv(format!("{}.VAL", self.prog.motors[0])).is_ok() {
                ioc.clone()
            } else {
                _client.clone()
            },
            ioc,
            sims,
            tid,
            _scans: vec![scan, running],
        };
        Far {
            r,
            line,
            _serving,
            _client,
        }
    }

    async fn in_auto(&self, far: Far) -> Far {
        self.auto(&far.r).await;
        self.request(&far.r, 10.5).await;
        self.ends_there(&far.r, 10.5).await;
        far
    }

    async fn ends_there(&self, r: &Rig, degrees: f64) {
        r.until("the move over", |r| (self.at(r) - degrees).abs() < 1e-3)
            .await;
        r.rests().await;
        self.there(r, degrees);
    }

    /// The start has put its own energy over the one the records came up with. It
    /// covers one typed before that, as in C, though a readback is shown.
    async fn started_with_its_energy(&self, ports: [u16; 2]) -> Far {
        let far = self.started(ports).await;
        let r = &far.r;
        r.until("the energy shown", |r| {
            let at = r.f(r.prog.e_rdbk);
            at > 0.0 && (r.f(r.prog.e) / at - 1.0).abs() < 1e-3
        })
        .await;
        far
    }

    /// An energy typed as soon as the program shows its own stays, and Put
    /// moves there.
    async fn an_energy_at_the_start(self, ports: [u16; 2]) {
        let far = self.started_with_its_energy(ports).await;
        let r = &far.r;
        let mut typed = None;
        for (later, e) in [(0, 11.7), (200, 11.8), (400, 11.9), (350, 12.0)] {
            // not-a-wait: how far behind the start it is typed.
            task::sleep(Duration::from_millis(later)).await;
            if let Some(typed) = typed.replace(e) {
                assert_eq!(r.f(r.prog.e), typed, "{}", r.shown());
                assert_ne!(r.s(r.prog.msg1), LOST_LINE, "{}", r.shown());
            }
            r.put(r.prog.e, e).await;
        }
        r.idle().await;
        assert_eq!(r.f(r.prog.e), 12.0, "{}", r.shown());
        r.put(r.prog.put, 1.0).await;
        self.ends_there(r, 9.4829).await;
    }

    /// The start is no cut: Put behind the first energy shown moves.
    async fn a_put_at_the_start(self, ports: [u16; 2]) {
        let far = self.started_with_its_energy(ports).await;
        let r = &far.r;
        self.request(r, 10.6).await;
        r.put(r.prog.put, 1.0).await;
        self.ends_there(r, 10.6).await;
    }

    /// What is shown is as before the cut, and nothing moved.
    async fn a_cut_at_rest(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let mut starts = Stops::starts(r).await;
        let before = r.shown();
        far.cut(async |r| r.put(r.prog.alert, 1.0).await).await;
        r.until("shown again", |r| r.f(r.prog.alert) == 0.0).await;
        r.rests().await;
        assert_eq!(r.shown(), before);
        r.idle().await;
        assert_eq!(starts.so_far(), vec![0; r.prog.motors.len()], "{before}");
    }

    /// The line back is no change of the lattice, a limit or an offset: Auto stays,
    /// and the next energy moves.
    async fn an_energy_after_the_cut(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        far.cut(async |_| ()).await;
        r.idle().await;
        self.request(r, 10.6).await;
        self.ends_there(r, 10.6).await;
        assert_eq!(r.f(r.prog.mode), 1.0, "{}", r.shown());
    }

    /// A lattice changed while the line is cut is that of what is shown.
    async fn a_lattice_in_the_cut(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let mut starts = Stops::starts(r).await;
        let energy = r.f(r.prog.e);
        far.cut(async |r| r.put(r.prog.lattice, r.f(r.prog.lattice) * 1.01).await)
            .await;
        r.until("the energy of it", |r| {
            (r.f(r.prog.e) * 1.01 - energy).abs() < 1e-3
        })
        .await;
        r.idle().await;
        assert_eq!(r.f(r.prog.mode), 0.0, "{}", r.shown());
        assert_eq!(
            starts.so_far(),
            vec![0; r.prog.motors.len()],
            "{}",
            r.shown()
        );
    }

    /// A motor that ends its move while the line is cut is shown where it is, at rest.
    async fn a_motor_in_the_cut(self, ports: [u16; 2]) {
        let [shown, lamp] = match self.prog.e {
            "M:BraggEAO" => ["M:KohzuThetaRdbkAI", "M:KohzuThetaDmovBI"],
            "M:m:E.VAL" => ["M:m:ThetaMotRdbk", "M:m:ThetaDmov"],
            "M:ml_monoE" => ["M:ml_monoThetaRdbkEcho", "M:ml_monoThetaDmov"],
            _ => ["M:HR1_phi1RdbkAI", "M:HR1_phi1DmovBI"],
        };
        let far = self.motors_near(ports).await;
        let r = &far.r;
        let [at, val, done] = ["RBV", "VAL", "DMOV"].map(|f| format!("{}.{f}", r.prog.motors[0]));
        r.put(&val, r.f(&val) * 0.7).await;
        r.until("under way", |r| r.f(lamp) == 0.0).await;
        far.cut(async |r| r.until("there", |r| r.f(&done) == 1.0).await)
            .await;
        r.until("shown", |r| [r.f(shown), r.f(lamp)] == [r.f(&at), 1.0])
            .await;
    }

    /// A motor moved from start to end while the line is cut is read where it stands.
    async fn a_motor_moved_in_the_cut(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let e = self.energy(r, 10.8);
        far.cut(async |r| {
            self.drive(r, 10.8).await;
            r.until("there", |r| (self.at(r) - 10.8).abs() < 1e-3).await;
            r.until("at rest", |r| r.of_motors("DMOV").iter().all(|d| *d == 1.0))
                .await;
        })
        .await;
        r.until("shown where it stands", |r| {
            (r.f(r.prog.e_rdbk) / e - 1.0).abs() < 1e-3
        })
        .await;
    }

    /// Set, of a motor that got it while the line was cut, stays.
    async fn a_set_in_the_cut(self, ports: [u16; 2]) {
        let ours = match self.prog.e {
            "M:BraggEAO" => "M:KohzuUseSetBO",
            "M:m:E.VAL" => "M:m:UseSet",
            _ => "M:ml_monoUseSet",
        };
        let far = self.motors_near(ports).await;
        let r = &far.r;
        let sets: Vec<_> = r.prog.motors.iter().map(|m| format!("{m}.SET")).collect();
        let all = |r: &Rig| sets.iter().all(|pv| r.f(pv) == 1.0);
        far.cut(async |r| {
            r.put(&sets[0], 1.0).await;
            r.until("all in Set", all).await;
        })
        .await;
        r.until("Set shown", |r| r.f(ours) == 1.0).await;
        r.idle().await;
        assert!(all(r) && r.f(ours) == 1.0, "{}", r.shown());
    }

    /// An energy put while the line is cut is shown and waits for Put.
    async fn an_energy_in_the_cut(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let mut starts = Stops::starts(r).await;
        far.cut(async |r| self.request(r, 10.6).await).await;
        r.until("told", |r| r.s(r.prog.msg1) == LOST_LINE).await;
        r.moving_ends().await;
        r.idle().await;
        assert_eq!(
            starts.so_far(),
            vec![0; r.prog.motors.len()],
            "{}",
            r.shown()
        );
        assert_eq!(r.f(r.prog.mode), 1.0, "{}", r.shown());
        r.put(r.prog.put, 1.0).await;
        self.ends_there(r, 10.6).await;
    }

    /// No motor starts either when the program has only its own look at the cut: the
    /// name, whose event tells of one too, comes back last.
    async fn an_energy_in_the_cut_before_the_name(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        let mut starts = Stops::starts(r).await;
        let energy = r.prog.e.trim_end_matches(".VAL");
        far.line.keep_away(energy);
        far.line.keep_away(r.prog.name);
        far.line.cut();
        // E, its monitored twin and the name.
        r.until("the channels lost", |_| lost_channels() > 3).await;
        self.request(r, 10.6).await;
        far.line.mend();
        r.until("the others back", |_| lost_channels() == 3).await;
        r.told().await;
        far.line.comes(energy);
        r.until("told", |r| r.s(r.prog.msg1) == LOST_LINE).await;
        far.line.comes(r.prog.name);
        r.until("the name back", |_| lost_channels() == 0).await;
        r.moving_ends().await;
        r.idle().await;
        assert_eq!(
            starts.so_far(),
            vec![0; r.prog.motors.len()],
            "{}",
            r.shown()
        );
    }

    /// Put, whose 0 is lost, moves once: not again with what is typed later.
    async fn a_put_not_taken_back(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.ready(0.0).await;
        self.request(r, 10.6).await;
        far.line.cut_at_a_put_of(r.prog.put);
        r.put(r.prog.put, 1.0).await;
        far.back(async |r| self.request(r, 10.7).await).await;
        r.until("Put taken back", |r| r.f(r.prog.put) == 0.0).await;
        r.rests().await;
        assert!(self.at(r) < 10.601, "{}", r.shown());
        self.unless_lost(r, ("Theta", 10.7)).await;
        r.put(r.prog.put, 1.0).await;
        self.ends_there(r, 10.7).await;
    }

    /// The same when no look of the program falls into the cut.
    async fn a_put_not_taken_back_unseen(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.ready(0.0).await;
        self.request(r, 10.6).await;
        far.line.blink_at_a_put_of(r.prog.put);
        r.put(r.prog.put, 1.0).await;
        r.until("Put taken back", |r| r.f(r.prog.put) == 0.0).await;
        self.ends_there(r, 10.6).await;
        self.request(r, 10.7).await;
        r.idle().await;
        r.put(r.prog.put, 1.0).await;
        self.ends_there(r, 10.7).await;
    }

    /// And in a second such cut, as the program puts the lost 0 again.
    async fn a_put_twice_not_taken_back_unseen(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.ready(0.0).await;
        self.request(r, 10.6).await;
        far.line.blink_at_a_put_of(r.prog.put);
        r.put(r.prog.put, 1.0).await;
        r.until("in the move", |r| self.at(r) > 10.52).await;
        far.line.blink_at_a_put_of(r.prog.put);
        self.ends_there(r, 10.6).await;
        r.until("Put taken back", |r| r.f(r.prog.put) == 0.0).await;
    }

    /// The energy's step, its unit and its button.
    fn tweak(&self) -> (&'static str, f64, &'static str) {
        match self.prog.e {
            "M:BraggEAO" => ("M:BraggETweakAI", 1.0, "M:BraggEIncBO"),
            "M:ml_monoE" => ("M:ml_monoETweak", 1.0, "M:ml_monoEInc"),
            _ => ("M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO"),
        }
    }

    /// A tweak whose button's 0 is lost is one tweak.
    async fn a_tweak_not_taken_back(self, ports: [u16; 2]) {
        let (step, unit, up) = self.tweak();
        let far = self.far(ports).await;
        let r = &far.r;
        let e = [10.4, 10.3].map(|degrees| self.energy(r, degrees));
        let shown = r.f(r.prog.e);
        r.put(step, (e[0] - shown) * unit).await;
        r.idle().await;
        far.line.cut_at_a_put_of(up);
        r.put(up, 1.0).await;
        far.back(async |_| ()).await;
        r.until("the button back", |r| r.f(up) == 0.0).await;
        r.rests().await;
        r.idle().await;
        assert!(r.f(r.prog.e) < e[0] + 1e-3, "{}", r.shown());
        assert!(self.at(r) > 10.4 - 1e-3, "{}", r.shown());
    }

    /// The same when no look of the program falls into the cut.
    async fn a_tweak_not_taken_back_unseen(self, ports: [u16; 2]) {
        let (step, unit, up) = self.tweak();
        let far = self.far(ports).await;
        let r = &far.r;
        let by = self.energy(r, 10.4) - r.f(r.prog.e);
        r.put(step, by * unit).await;
        r.idle().await;
        far.line.blink_at_a_put_of(up);
        r.put(up, 1.0).await;
        r.until("the button back", |r| r.f(up) == 0.0).await;
        self.ends_there(r, 10.4).await;
        r.idle().await;
        self.ends_there(r, 10.4).await;
    }

    /// Moving, whose 0 is lost, ends, and nothing goes on because of it.
    async fn a_moving_not_ended(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        far.line.cut_at_a_put_of(r.prog.moving);
        self.request(r, 10.6).await;
        r.until("the line cut", |_| far.line.is_cut()).await;
        let mut starts = Stops::starts(r).await;
        far.back(async |_| ()).await;
        self.ends_there(r, 10.6).await;
        r.idle().await;
        assert_eq!(
            starts.so_far(),
            vec![0; r.prog.motors.len()],
            "{}",
            r.shown()
        );
    }

    /// The program's change to Manual counts though its put is lost.
    async fn a_manual_not_told(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        far.line.cut_at_a_put_of(r.prog.mode);
        r.put(r.prog.lattice, r.f(r.prog.lattice) * 1.01).await;
        far.back(async |_| ()).await;
        r.until("Manual", |r| r.f(r.prog.mode) == 0.0).await;
        r.rests().await;
        assert_eq!(r.f(r.prog.mode), 0.0, "{}", r.shown());
    }

    /// A wavelength that is refused is nobody's request.
    async fn a_wavelength_not_taken(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.put(&of(r.prog.lambda, "DISP"), 1.0).await;
        self.request(r, 10.6).await;
        self.ends_there(r, 10.6).await;
        r.idle().await;
        self.there(r, 10.6);
    }

    /// The wavelength that goes with an energy, its put lost with the line, is
    /// put again.
    async fn a_setpoint_not_taken(self, ports: [u16; 2]) {
        let far = self.far(ports).await;
        let r = &far.r;
        r.ready(0.0).await;
        let [_, (lambda, to), _] = self.all_for(r, 10.6);
        far.line.cut_at_a_put_of(lambda.trim_end_matches(".VAL"));
        self.request(r, 10.6).await;
        far.back(async |_| ()).await;
        let taken = |r: &Rig| (r.f(lambda) / to - 1.0).abs() < 1e-5;
        r.until("the wavelength", taken).await;
        r.until("waitForCmnd", |r| {
            seq_idle_state(r.tid) == Some("waitForCmnd")
        })
        .await;
        assert!(taken(r), "{}", r.shown());
        assert_ne!(r.s(r.prog.msg1), LOST_LINE, "{}", r.shown());
    }

    /// An offset that Set put, lost with the line, is made up when its record
    /// comes back last.
    async fn an_offset_not_taken(self, ports: [u16; 2]) {
        const OFF: &str = "M:HR1_phi1OffAO";
        let far = self.far(ports).await;
        let r = &far.r;
        let was = r.f(OFF);
        r.put("M:HR1_UseSetBO", 1.0).await;
        r.idle().await;
        far.line.late(OFF, Duration::from_millis(400));
        far.line.cut_at_a_put_of(OFF);
        self.request(r, 10.6).await;
        far.back(async |_| ()).await;
        r.until("the offset taken", |r| (r.f(OFF) - was - 0.1).abs() < 1e-3)
            .await;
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

/// What the operator reads when a request was in the line's cut.
const LOST_LINE: &str = "Line was lost, request not done";

scenes! {
    on_two_ports::<1>, ports;
    an_energy_after_the_cut { [kohzu kohzu_soft ml_mono hr] s => s.free().an_energy_after_the_cut(ports); }
    a_cut_at_rest { [kohzu kohzu_soft ml_mono hr] s => s.free().a_cut_at_rest(ports); }
    an_energy_in_the_cut { [kohzu kohzu_soft ml_mono hr] s => s.free().an_energy_in_the_cut(ports); }
    an_energy_in_the_cut_before_the_name { [kohzu kohzu_soft ml_mono hr] s => s.free().an_energy_in_the_cut_before_the_name(ports); }
    a_lattice_in_the_cut { [kohzu kohzu_soft ml_mono hr] s => s.free().a_lattice_in_the_cut(ports); }
    a_motor_in_the_cut { [kohzu kohzu_soft ml_mono hr] s => s.free().a_motor_in_the_cut(ports); }
    a_motor_moved_in_the_cut { [kohzu kohzu_soft ml_mono hr] s => s.free().a_motor_moved_in_the_cut(ports); }
    a_put_not_taken_back { [kohzu kohzu_soft ml_mono hr] s => s.free().a_put_not_taken_back(ports); }
    a_put_not_taken_back_unseen { [kohzu kohzu_soft ml_mono hr] s => s.free().a_put_not_taken_back_unseen(ports); }
    a_put_twice_not_taken_back_unseen { [kohzu kohzu_soft ml_mono hr] s => s.free().a_put_twice_not_taken_back_unseen(ports); }
    a_moving_not_ended { [kohzu kohzu_soft ml_mono hr] s => s.free().a_moving_not_ended(ports); }
    a_manual_not_told { [kohzu kohzu_soft ml_mono hr] s => s.free().a_manual_not_told(ports); }
    a_setpoint_not_taken { [kohzu kohzu_soft ml_mono hr] s => s.free().a_setpoint_not_taken(ports); }
    a_wavelength_not_taken { [kohzu kohzu_soft ml_mono hr] s => s.free().a_wavelength_not_taken(ports); }
    a_readback_not_shown { [kohzu kohzu_soft ml_mono hr] s => s.free().a_readback_not_shown(ports); }
    an_energy_not_read { [kohzu kohzu_soft ml_mono hr] s => s.free().an_energy_not_read(ports); }
}

scenes! {
    on_two_ports::<1>, ports;
    a_tweak_not_taken_back { [kohzu ml_mono hr] s => s.free().a_tweak_not_taken_back(ports); }
    a_tweak_not_taken_back_unseen { [kohzu ml_mono hr] s => s.free().a_tweak_not_taken_back_unseen(ports); }
    an_energy_at_the_start { [hr] s => s.free().an_energy_at_the_start(ports); }
    // Not kohzu_soft: it loses this Put on a whole line too.
    a_put_at_the_start { [kohzu ml_mono hr] s => s.free().a_put_at_the_start(ports); }
    an_offset_not_taken { [hr] s => s.free().an_offset_not_taken(ports); }
    a_set_in_the_cut { [kohzu kohzu_soft ml_mono] s => s.free().a_set_in_the_cut(ports); }
    speeds_not_read { [kohzu kohzu_soft ml_mono] s => s.free().speeds_not_read(ports); }
    speeds_not_put_back { [kohzu kohzu_soft ml_mono] s => s.free().speeds_not_put_back(ports); }
    a_set_not_read { [kohzu kohzu_soft ml_mono] s => s.free().a_set_not_read(ports); }
}
