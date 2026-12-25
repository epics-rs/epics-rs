use std::path::{Path, PathBuf};
use std::sync::mpsc;

use parking_lot::Mutex;

type AtOpen = Box<dyn FnOnce() + Send>;
static AT_OPEN: Mutex<Vec<(PathBuf, usize, AtOpen)>> = Mutex::new(Vec::new());

/// Runs `f` inside the `nth` open from now, counted from 0, that reads `path`
/// through [`crate::named_file::open`].
pub(crate) fn at_open(path: &Path, nth: usize, f: impl FnOnce() + Send + 'static) {
    AT_OPEN.lock().push((path.into(), nth, Box::new(f)));
}

/// Holds the next open that reads `path`. The receiver hears of it, and it
/// goes on once the sender is gone.
pub(crate) fn hold_open(path: &Path) -> (mpsc::Receiver<()>, mpsc::Sender<()>) {
    let (entered, held) = mpsc::channel();
    let (release, released) = mpsc::channel();
    at_open(path, 0, move || {
        let _ = entered.send(());
        let _ = released.recv();
    });
    (held, release)
}

/// Runs `f` with a FIFO whose reader would get `text`, a device, and a
/// directory.
#[cfg(unix)]
pub(crate) fn with_irregular_files(text: &'static [u8], f: impl Fn(&Path)) {
    use std::os::unix::fs::OpenOptionsExt;
    let dir = tempfile::tempdir().unwrap();
    let fifo = dir.path().join("fifo");
    let c = std::ffi::CString::new(fifo.as_os_str().as_encoded_bytes()).unwrap();
    // SAFETY: a NUL-terminated path in a directory this function owns.
    assert_eq!(unsafe { libc::mkfifo(c.as_ptr(), 0o600) }, 0);
    let name = fifo.clone();
    let writer = std::thread::spawn(move || std::fs::write(name, text));
    f(&fifo);
    // The writer's open waits for a reader.
    let mut reader = std::fs::OpenOptions::new();
    reader.read(true).custom_flags(libc::O_NONBLOCK);
    let _reader = reader.open(&fifo).unwrap();
    writer.join().unwrap().unwrap();
    f(Path::new("/dev/null"));
    f(dir.path());
}

pub(crate) fn opening(path: &Path) {
    let mut all = AT_OPEN.lock();
    let Some(at) = all.iter().position(|(p, ..)| p == path) else {
        return;
    };
    if all[at].1 > 0 {
        all[at].1 -= 1;
        return;
    }
    let (.., f) = all.swap_remove(at);
    drop(all);
    f();
}

/// Whether `dir`'s filesystem holds a name that is not UTF-8. APFS, the
/// macOS default, refuses one with EILSEQ, so a byte-path test has nothing
/// to check there; any other refusal, and any refusal off macOS, fails the
/// test, so Linux never skips.
#[cfg(unix)]
pub(crate) fn holds_non_utf8_names(dir: &std::path::Path) -> bool {
    use std::os::unix::ffi::OsStrExt;
    let probe = dir.join(std::ffi::OsStr::from_bytes(b"probe\xff"));
    match std::fs::create_dir(&probe) {
        Ok(()) => {
            std::fs::remove_dir(&probe).unwrap();
            true
        }
        Err(e) if cfg!(target_os = "macos") && e.raw_os_error() == Some(libc::EILSEQ) => {
            epics_libcom_rs::stderr_println!(
                "skipped: {} refuses a non-UTF-8 name: {e}",
                dir.display()
            );
            false
        }
        Err(e) => panic!("{}: {e}", probe.display()),
    }
}

/// Whether `write` returns while `writer` is held, as by a file write in
/// progress.
pub(crate) fn returns_while_busy<W>(writer: &Mutex<W>, write: impl FnOnce() + Send) -> bool {
    let busy = writer.lock();
    std::thread::scope(|scope| {
        let (tx, rx) = mpsc::channel();
        scope.spawn(move || {
            write();
            tx.send(()).unwrap();
        });
        let returned = rx.recv_timeout(fact_budget::FACT_BUDGET).is_ok();
        drop(busy);
        returned
    })
}

/// Whether a write of 1 to `param` of `port` is answered after the callback of
/// `posted` it brings about, on `posts`, has run to its end.
pub(crate) fn answered_after_the_callback(
    (port, param): (&asyn_rs::port_handle::PortHandle, &str),
    (posts, posted): (&asyn_rs::port_handle::PortHandle, &str),
) -> bool {
    use std::sync::atomic::{AtomicBool, Ordering};
    let reason = |port: &asyn_rs::port_handle::PortHandle, name| {
        port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
            .unwrap()
            .reason
    };
    // What changed before the write, which the port's boot flush could post.
    posts.call_param_callbacks_blocking(0).unwrap();
    let (fired, firing) = mpsc::channel();
    let (go, wait) = mpsc::channel::<()>();
    let wait = Mutex::new(wait);
    let _binding = posts
        .interrupts()
        .register_sync_callback(
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason(posts, posted)),
                addr: Some(0),
                ..Default::default()
            },
            move |_| {
                let _ = fired.send(());
                let _ = wait.lock().recv();
            },
        )
        .unwrap();
    // Goes before the binding, which waits for a running callback.
    let go = go;
    let ended = std::sync::Arc::new(AtomicBool::new(false));
    let (tx, answer) = mpsc::channel();
    let (writer, reason, seen) = (port.clone(), reason(port, param), ended.clone());
    std::thread::spawn(move || {
        let written = writer.write_int32_blocking(reason, 0, 1);
        tx.send((written, seen.load(Ordering::SeqCst)))
    });
    firing.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    ended.store(true, Ordering::SeqCst);
    drop(go);
    let (written, after) = answer.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    written.unwrap();
    after
}

/// A running `processor` with `xml` loaded as its `NDAttributesFile`: the
/// handle, what its address-0 output delivers, and its data thread.
pub(crate) fn with_attributes_file<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
    xml: &str,
) -> (
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    ad_core_rs::plugin::channel::NDArrayReceiver,
    impl Sized + use<P>,
) {
    let (handle, rx, jh) = running(port, processor);
    let port = handle.port_runtime().port_handle();
    port.submit_blocking(
        asyn_rs::request::RequestOp::OctetWrite {
            data: xml.as_bytes().to_vec(),
        },
        asyn_rs::user::AsynUser::new(handle.ndarray_params.attributes_file),
    )
    .unwrap();
    assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
    (handle, rx, jh)
}

/// Publish `array` to `handle` as a driver would.
pub(crate) fn publish(
    handle: &ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    array: &ad_core_rs::ndarray::NDArray,
) {
    let array = ad_core_rs::ndarray_pool::DriverPool::standalone(0)
        .alloc_copy(array)
        .unwrap()
        .share();
    let sender = handle.array_sender().clone();
    std::thread::spawn(move || {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap()
            .block_on(sender.publish(array));
    })
    .join()
    .unwrap();
}

/// Point a file plugin's `FilePath`/`FileName`/`FileTemplate` at `file` and
/// set `AutoSave`, so every published frame is written there.
pub(crate) fn auto_save_to(
    handle: &ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    file: &std::path::Path,
) {
    let port = handle.port_runtime().port_handle();
    let params = &handle.ndarray_params;
    let dir = [file.parent().unwrap().as_os_str().as_encoded_bytes(), b"/"].concat();
    let name = file.file_name().unwrap().as_encoded_bytes();
    for (reason, value) in [
        (params.file_path, &dir[..]),
        (params.file_name, name),
        (params.file_template, b"%s%s"),
    ] {
        port.submit_blocking(
            asyn_rs::request::RequestOp::OctetWrite {
                data: value.to_vec(),
            },
            asyn_rs::user::AsynUser::new(reason),
        )
        .unwrap();
    }
    port.write_int32_blocking(params.auto_save, 0, 1).unwrap();
    assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
}

/// Wait until a file plugin has taken `n` frames. ArrayCounter is posted with
/// WriteFile 1, before the write, as C's is (NDPluginFile.cpp:239-240).
pub(crate) fn wait_taken(handle: &ad_core_rs::plugin::runtime::PluginRuntimeHandle, n: i32) {
    let port = handle.port_runtime().port_handle();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while port
        .read_int32_blocking(handle.ndarray_params.array_counter, 0)
        .unwrap()
        < n
    {
        assert!(std::time::Instant::now() < deadline, "frame {n} not taken");
        std::thread::yield_now();
    }
}

/// [`wait_taken`], and the writes ended: the drained queue says so.
pub(crate) fn wait_saved(handle: &ad_core_rs::plugin::runtime::PluginRuntimeHandle, n: i32) {
    wait_taken(handle, n);
    assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
}

/// Capture=1 while a Stream capture of a `processor` runs closes the running
/// file under its own name and opens the next, LazyOpen or not, with a
/// TempSuffix or without; `frames` counts the frames in a closed file.
pub(crate) fn capture_again_while_streaming<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    name: &str,
    processor: impl Fn() -> P,
    frames: impl Fn(&std::path::Path) -> usize,
) {
    for (lazy, suffix) in [(0, ""), (0, ".tmp"), (1, ""), (1, ".tmp")] {
        let what = format!("{name} lazy {lazy} suffix {suffix:?}");
        let dir = std::env::temp_dir().join(format!(
            "again-{}-{name}-{lazy}{suffix}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let (handle, _rx, _jh) = running(&format!("{name}_{lazy}{suffix}"), processor());
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        let octet = |reason, value: &str| {
            port.submit_blocking(
                asyn_rs::request::RequestOp::OctetWrite {
                    data: value.as_bytes().to_vec(),
                },
                asyn_rs::user::AsynUser::new(reason),
            )
            .unwrap();
        };
        let put = |reason, value| port.write_int32_blocking(reason, 0, value).unwrap();
        let read = |reason| {
            assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
            port.read_int32_blocking(reason, 0).unwrap()
        };

        // A Single save leaves the frame a Stream capture opens on.
        let single = dir.join("single");
        auto_save_to(&handle, &single);
        publish(&handle, &frame(0));
        wait_saved(&handle, 1);
        std::fs::remove_file(&single).unwrap();
        octet(p.file_name, "old");
        octet(p.file_template, "%s%s_%d");
        octet(p.temp_suffix, suffix);
        for (reason, value) in [
            (p.auto_increment, 1),
            (p.file_number, 0),
            (p.num_capture, 0),
            (p.lazy_open, lazy),
            (
                p.file_write_mode,
                ad_core_rs::plugin::file_base::NDFileMode::Stream as i32,
            ),
        ] {
            put(reason, value);
        }
        put(p.capture, 1);
        for id in 1..=2 {
            publish(&handle, &frame(id));
            wait_saved(&handle, id + 1);
        }
        assert_eq!(read(p.num_captured), 2, "{what}");

        octet(p.file_name, "new");
        put(p.capture, 1);
        assert_eq!(read(p.capture), 1, "{what}");
        assert_eq!(read(p.num_captured), 0, "{what}");
        for id in 3..=5 {
            publish(&handle, &frame(id));
            wait_saved(&handle, id + 1);
        }
        assert_eq!(read(p.num_captured), 3, "{what}");
        put(p.capture, 0);
        assert_eq!(read(p.capture), 0, "{what}");
        assert_eq!(read(p.file_write_status), 0, "{what}");

        let mut files: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap())
            .map(|e| (e.file_name().into_string().unwrap(), frames(&e.path())))
            .collect();
        files.sort();
        assert_eq!(
            files,
            [("new_1".to_string(), 3), ("old_0".to_string(), 2)],
            "{what}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

/// A running `processor` with callbacks on: the handle, what its address-0
/// output delivers, and its data thread.
pub(crate) fn running<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
) -> (
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    ad_core_rs::plugin::channel::NDArrayReceiver,
    impl Sized + use<P>,
) {
    running_threads(port, processor, 1)
}

/// [`running`] on a port of `max_threads` callback threads.
pub(crate) fn running_threads<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
    max_threads: i32,
) -> (
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    ad_core_rs::plugin::channel::NDArrayReceiver,
    impl Sized + use<P>,
) {
    start(
        &asyn_rs::asyn_record::claim_port(port).unwrap(),
        processor,
        ad_core_rs::plugin::runtime::DEFAULT_PLUGIN_THREADS.with_max_threads(max_threads),
    )
}

/// A NumThreads write over MaxThreads, which NDPluginDriver refuses, through
/// `processor`'s port: it must fail and leave the clamp as the readback.
/// Returns the error message, the param written and the value.
pub(crate) fn refused_base_write<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
) -> (String, usize, i32) {
    let (handle, _rx, _jh) = running(port, processor);
    let p = &handle.plugin_params;
    let port = handle.port_runtime().port_handle();
    let max = port.read_int32_blocking(p.max_threads, 0).unwrap();
    let refused = port.write_int32_blocking(p.num_threads, 0, max + 1);
    assert_eq!(port.read_int32_blocking(p.num_threads, 0).unwrap(), max);
    match refused {
        Err(asyn_rs::error::AsynError::Status { message, .. }) => (message, p.num_threads, max + 1),
        other => panic!("NumThreads {} over MaxThreads {max}: {other:?}", max + 1),
    }
}

/// A FilePath write that CreateDir 0 leaves missing, which NDPluginDriver
/// refuses, through `processor`'s port: it must fail with FilePathExists 0.
/// Returns the error message, the param written and the value.
pub(crate) fn refused_file_path_write<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
) -> (String, usize, String) {
    let (handle, _rx, _jh) = running(port, processor);
    let nd = &handle.ndarray_params;
    let path = std::env::temp_dir()
        .join(format!("{port}-{}", std::process::id()))
        .join("a")
        .to_str()
        .unwrap()
        .to_string();
    let port = handle.port_runtime().port_handle();
    let refused = port.submit_blocking(
        asyn_rs::request::RequestOp::OctetWrite {
            data: path.clone().into_bytes(),
        },
        asyn_rs::user::AsynUser::new(nd.file_path),
    );
    assert_eq!(port.read_int32_blocking(nd.file_path_exists, 0).unwrap(), 0);
    match refused {
        Err(asyn_rs::error::AsynError::Status { message, .. }) => (message, nd.file_path, path),
        other => panic!("FilePath {path}: {other:?}"),
    }
}

/// [`running`], registered with an open `interruptAccept` as after iocInit,
/// so its posts reach interrupt subscribers.
pub(crate) fn registered<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
) -> (
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    ad_core_rs::plugin::channel::NDArrayReceiver,
    impl Sized + use<P>,
) {
    let claim = asyn_rs::asyn_record::claim_port(port).unwrap();
    let started = start(
        &claim,
        processor,
        ad_core_rs::plugin::runtime::DEFAULT_PLUGIN_THREADS,
    );
    let handle = started.0.port_runtime().port_handle().clone();
    claim
        .publish(handle, &asyn_rs::registry::open_owner())
        .unwrap();
    started
}

fn start<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    claim: &asyn_rs::registry::PortClaim,
    processor: P,
    threads: ad_core_rs::plugin::runtime::PluginThreads,
) -> (
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    ad_core_rs::plugin::channel::NDArrayReceiver,
    impl Sized + use<P>,
) {
    use ad_core_rs::plugin::channel::{NDArrayOutput, ndarray_channel};
    let (sender, rx) = ndarray_channel("DOWNSTREAM", 10);
    let mut output = NDArrayOutput::new();
    output.add(sender);
    let (handle, jh) = ad_core_rs::plugin::runtime::create_plugin_runtime_with_output(
        claim,
        processor,
        10_000_000,
        10,
        0,
        output,
        "",
        std::sync::Arc::new(ad_core_rs::plugin::wiring::WiringRegistry::new()),
        threads,
    );
    let port = handle.port_runtime().port_handle();
    port.write_int32_blocking(handle.plugin_params.enable_callbacks, 0, 1)
        .unwrap();
    assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
    (handle, rx, jh)
}

/// Stream three 4x4 frames through `processor` to `file` with `int32`, params
/// by drvInfo name, set, and run the exit callbacks with the capture still on.
/// For a test in a process of its own, which reads the file with the plugin
/// returned still there: a dropped one closes its file too.
pub(crate) fn exit_while_streaming<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
    file: &std::path::Path,
    int32: &[(&str, i32)],
) -> impl Sized + use<P> {
    use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
    const STREAM: i32 = 2;
    let (handle, rx, jh) = running(port, processor);
    let mut frame = NDArray::new(
        vec![NDDimension::new(4), NDDimension::new(4)],
        NDDataType::UInt8,
    );
    // A capture takes its dimensions from an earlier array.
    publish(&handle, &frame);
    auto_save_to(&handle, file);
    let port = handle.port_runtime().port_handle();
    for &(name, value) in int32 {
        let param = port
            .drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
            .unwrap();
        port.write_int32_blocking(param.reason, 0, value).unwrap();
    }
    let params = &handle.ndarray_params;
    for (reason, value) in [
        (params.file_write_mode, STREAM),
        (params.num_capture, 0),
        (params.capture, 1),
    ] {
        port.write_int32_blocking(reason, 0, value).unwrap();
    }
    assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
    for id in 1..=3 {
        frame.unique_id = id;
        publish(&handle, &frame);
    }
    epics_libcom_rs::runtime::exit::call_at_exits();
    (handle, rx, jh)
}

/// The `beginProcessCallbacks` params a plugin posted for one frame.
#[derive(Debug)]
pub(crate) struct BeginParams {
    pub n_dimensions: i32,
    pub data_type: i32,
    pub color_mode: i32,
    pub unique_id: i32,
    pub compressed_size: i32,
    pub codec: Vec<u8>,
}

/// Run `processor` with callbacks on, publish `input` to it, and read back
/// what its frame posted.
pub(crate) fn begin_params<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
    input: &ad_core_rs::ndarray::NDArray,
) -> BeginParams {
    let (handle, _rx, _jh) = running(port, processor);
    let port = handle.port_runtime().port_handle();
    publish(&handle, input);
    // One batch carries ArrayCounter and the rest.
    let p = &handle.ndarray_params;
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while port.read_int32_blocking(p.array_counter, 0).ok() != Some(1) {
        assert!(std::time::Instant::now() < deadline, "frame not posted");
        std::thread::yield_now();
    }
    let int = |reason| port.read_int32_blocking(reason, 0).unwrap();
    let codec = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .unwrap()
        .block_on(port.read_octet(p.codec, 0, 64))
        .into_parts();
    codec.1.unwrap();
    let codec = codec.0;
    BeginParams {
        n_dimensions: int(p.n_dimensions),
        data_type: int(p.data_type),
        color_mode: int(p.color_mode),
        unique_id: int(p.unique_id),
        compressed_size: int(p.compressed_size),
        codec,
    }
}

/// Run `processor` with callbacks on, publish each of `inputs`, and read
/// `[ArraySizeX, ArraySizeY, ArraySizeZ, ArraySize]` after each frame.
pub(crate) fn array_sizes<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
    inputs: &[ad_core_rs::ndarray::NDArray],
) -> Vec<[i32; 4]> {
    let (handle, _rx, _jh) = running(port, processor);
    let port = handle.port_runtime().port_handle();
    let p = &handle.ndarray_params;
    let mut sizes = Vec::new();
    for (n, input) in (1..).zip(inputs) {
        publish(&handle, input);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while port.read_int32_blocking(p.array_counter, 0).ok() != Some(n) {
            assert!(std::time::Instant::now() < deadline, "frame {n} not posted");
            std::thread::yield_now();
        }
        sizes.push(
            [p.array_size_x, p.array_size_y, p.array_size_z, p.array_size]
                .map(|reason| port.read_int32_blocking(reason, 0).unwrap()),
        );
    }
    sizes
}

/// A downstream plugin that reports each frame, then waits for `gate`.
pub(crate) struct Gated {
    gate: std::sync::Arc<Mutex<()>>,
    entered: mpsc::Sender<i32>,
}

impl ad_core_rs::plugin::runtime::NDPluginProcess for Gated {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    const INTERFACE_MASK: asyn_rs::port::InterfaceMask = asyn_rs::port::InterfaceMask::NONE;
    const INTERRUPT_MASK: asyn_rs::port::InterfaceMask = asyn_rs::port::InterfaceMask::NONE;
    fn process_array(
        &self,
        array: &std::sync::Arc<ad_core_rs::ndarray::NDArray>,
        _pool: &ad_core_rs::ndarray_pool::NDArrayPool,
    ) -> ad_core_rs::plugin::runtime::ProcessResult {
        let _ = self.entered.send(array.unique_id);
        drop(self.gate.lock());
        ad_core_rs::plugin::runtime::ProcessResult::sink(vec![])
    }
    fn plugin_type(&self) -> &str {
        "Gated"
    }
}

/// A file plugin saving to `path`, handing on to a BlockingCallbacks
/// downstream that waits on the returned gate, reporting each frame it is
/// handed on the returned receiver. The plugin has an attributes file, so
/// handing a frame on waits on its port's actor.
pub(crate) fn gated<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    port: &str,
    processor: P,
    path: &std::path::Path,
) -> (
    Vec<Box<dyn std::any::Any>>,
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    std::sync::Arc<Mutex<()>>,
    mpsc::Receiver<i32>,
) {
    let gate = std::sync::Arc::new(Mutex::new(()));
    let (entered, rx) = mpsc::channel();
    let (down, down_rx, down_jh) = running(
        &format!("{port}_DS"),
        Gated {
            gate: gate.clone(),
            entered,
        },
    );
    down.port_runtime()
        .port_handle()
        .write_int32_blocking(down.plugin_params.blocking_callbacks, 0, 1)
        .unwrap();
    assert!(down.wait_params_applied(fact_budget::FACT_BUDGET));
    let xml = r#"<Attributes>
        <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
    </Attributes>"#;
    let (handle, up_rx, up_jh) = with_attributes_file(port, processor, xml);
    ad_core_rs::plugin::runtime::wire_downstream(&handle, down.array_sender().clone());
    handle
        .port_runtime()
        .port_handle()
        .write_int32_blocking(handle.ndarray_params.array_callbacks, 0, 1)
        .unwrap();
    auto_save_to(&handle, path);
    let keep: Vec<Box<dyn std::any::Any>> = vec![
        Box::new(down),
        Box::new(down_rx),
        Box::new(down_jh),
        Box::new(up_rx),
        Box::new(up_jh),
    ];
    (keep, handle, gate, rx)
}

/// Write WriteFile 1 on its own thread and run `while_running`; true if the
/// write returned within the fact budget.
pub(crate) fn write_file_returns(
    handle: &ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    while_running: impl FnOnce(),
) -> bool {
    let port = handle.port_runtime().port_handle().clone();
    let reason = handle.ndarray_params.write_file;
    let (done, returned) = mpsc::channel();
    std::thread::spawn(move || {
        port.write_int32_blocking(reason, 0, 1).unwrap();
        let _ = done.send(());
    });
    while_running();
    returned.recv_timeout(fact_budget::FACT_BUDGET).is_ok()
}

/// A four-byte UInt8 frame with `id` as its uniqueId.
pub(crate) fn frame(id: i32) -> ad_core_rs::ndarray::NDArray {
    let mut arr = ad_core_rs::ndarray::NDArray::new(
        vec![ad_core_rs::ndarray::NDDimension::new(4)],
        ad_core_rs::ndarray::NDDataType::UInt8,
    );
    arr.unique_id = id;
    arr
}

/// One accepted write, as the port runs a plugin's `writeInt32` override.
pub(crate) fn write_int32<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    plugin: &P,
    reason: usize,
    value: i32,
) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
    use ad_core_rs::plugin::runtime::{WritePort, WriteVerdict};
    let mut base = scratch_port();
    let mut port = WritePort::new(&mut base);
    plugin.validate_int32(reason, 0, value, WriteVerdict::Accept(value), &mut port)
}

/// [`write_int32`] for a `writeFloat64` override.
pub(crate) fn write_float64<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    plugin: &P,
    reason: usize,
    value: f64,
) -> ad_core_rs::plugin::runtime::WriteOutcome<f64> {
    use ad_core_rs::plugin::runtime::WriteVerdict;
    let base = scratch_port();
    plugin.validate_float64(reason, 0, value, WriteVerdict::Accept(value), &base)
}

fn scratch_port() -> asyn_rs::port::PortDriverBase {
    asyn_rs::port::PortDriverBase::new(
        "SCRATCH",
        1,
        asyn_rs::port::PortFlags::default(),
        asyn_rs::port::InterfaceMask::NONE,
        asyn_rs::port::InterfaceMask::NONE,
    )
}

/// Write ReadFile 1 to `processor` with FilePath, FileName and FileTemplate
/// naming `path`, as the port runs C `writeInt32`'s `readFileBase`.
pub(crate) fn read_file<P: ad_core_rs::plugin::runtime::NDPluginProcess>(
    processor: &mut P,
    path: &std::path::Path,
) -> (
    ad_core_rs::plugin::runtime::WriteOutcome<i32>,
    asyn_rs::port::PortDriverBase,
) {
    use ad_core_rs::plugin::runtime::{WritePort, WriteVerdict};
    let mut base = asyn_rs::port::PortDriverBase::new(
        "FILEREAD",
        1,
        asyn_rs::port::PortFlags::default(),
        asyn_rs::port::InterfaceMask::NONE,
        asyn_rs::port::InterfaceMask::NONE,
    );
    ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
    processor.register_params(&mut base).unwrap();
    let dir = format!("{}/", path.parent().unwrap().display());
    let name = path.file_name().unwrap().to_str().unwrap().to_owned();
    for (param, value) in [
        ("FILE_PATH", dir),
        ("FILE_NAME", name),
        ("FILE_TEMPLATE", "%s%s".into()),
    ] {
        let reason = base.find_param(param).unwrap();
        processor.validate_octet(
            reason,
            0,
            value.as_bytes(),
            WriteVerdict::Accept(value.clone().into_bytes()),
            &base,
        );
    }
    let reason = base.find_param("READ_FILE").unwrap();
    let out = processor.validate_int32(
        reason,
        0,
        1,
        WriteVerdict::Accept(1),
        &mut WritePort::new(&mut base),
    );
    (out, base)
}

/// C readFileBase's line for a writer whose `openFile` refuses
/// NDFileModeRead (NDPluginFile.cpp:158-166), then writeInt32's for the
/// status it leaves (:867).
pub(crate) fn read_refused_lines(
    path: &std::path::Path,
    base: &asyn_rs::port::PortDriverBase,
) -> Vec<(asyn_rs::trace::TraceMask, String)> {
    let reason = base.find_param("READ_FILE").unwrap();
    [
        format!(
            "NDPluginFile::readFileBase Error opening file {}, status=3\n",
            path.display()
        ),
        format!("NDPluginFile::writeInt32 error, status=3 function={reason}, value=1\n"),
    ]
    .map(|line| (asyn_rs::trace::TraceMask::ERROR, line))
    .into()
}

/// The bits NDPluginFile opens a writer that supports multiple arrays with
/// in this write mode (NDPluginFile.cpp:245, :281, :335).
pub(crate) fn opened(
    mode: ad_core_rs::plugin::file_base::NDFileMode,
) -> ad_core_rs::plugin::file_base::NDFileOpenMode {
    use ad_core_rs::plugin::file_base::{NDFileMode, NDFileOpenMode};
    match mode {
        NDFileMode::Single => NDFileOpenMode::WRITE,
        NDFileMode::Capture | NDFileMode::Stream => {
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE
        }
    }
}

/// A dataset read as the NDArray type whose native HDF5 type it stores, or
/// with `frames`, only that many records of its leading axis.
pub(crate) fn read_native(
    ds: &rust_hdf5::H5Dataset,
    frames: Option<usize>,
) -> ad_core_rs::ndarray::NDDataBuffer {
    use ad_core_rs::ndarray::NDDataBuffer;
    use rust_hdf5::types::H5Type;
    let shape = ds.shape().unwrap();
    let stored = ds.datatype().unwrap();
    macro_rules! read_as {
        ($($t:ty),*) => {
            $(if stored == <$t>::hdf5_type() {
                return NDDataBuffer::from_vec::<$t>(match frames {
                    Some(n) => {
                        let mut counts = shape.clone();
                        counts[0] = n as u64;
                        ds.read_slice::<$t>(&vec![0; shape.len()], &counts).unwrap()
                    }
                    None => ds.read_raw::<$t>().unwrap(),
                });
            })*
        };
    }
    read_as!(i8, u8, i16, u16, i32, u32, i64, u64, f32, f64);
    panic!("no NDArray type is stored as {stored:?}")
}
