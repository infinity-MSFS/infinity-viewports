// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Bridge lifecycle and the service loop.
//!
//! `Bridge::start` creates the shared block and spawns a dedicated service
//! thread (our own thread inside the sim process — never a sim thread). The loop
//! publishes the header, then each tick drains the command ring, reads the
//! latest config, and publishes a status snapshot plus a heartbeat the host
//! watches for liveness. The picture leaves through the video mapping
//! (`stream:*` commands); the thermal develop happens host-side.

use std::panic::AssertUnwindSafe;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use infinity_viewports_diag::{self as diag, event, log::LogFile};
use infinity_viewports_gpu::Capturer;
use infinity_viewports_protocol::{
    BridgeState, CommandCode, LogLevel, LogRecord, SharedBlock, StatusCode, StatusSnapshot,
};

use crate::shared;

/// Why the bridge could not start.
#[derive(Clone, Copy, Debug)]
pub enum StartError {
    SharedBlock = 1,
    Thread = 2,
}

pub struct Bridge {
    shutdown: Arc<AtomicBool>,
}

impl Bridge {
    /// Create the shared block and spin up the service thread. Returns once the
    /// thread is running; the thread publishes the header when ready.
    pub fn start(_shared_name: &str) -> Result<Bridge, StartError> {
        let shared = shared::create().ok_or(StartError::SharedBlock)?;
        let shutdown = Arc::new(AtomicBool::new(false));
        let sd = shutdown.clone();
        // The service thread owns the block from here: it is the one that
        // knows when the block can be closed.
        std::thread::Builder::new()
            .name("viewports-bridge".into())
            .spawn(move || serve(shared, sd))
            .map_err(|_| StartError::Thread)?;
        Ok(Bridge { shutdown })
    }

    pub fn request_shutdown(&self) {
        self.shutdown.store(true, Ordering::Release);
    }
}

fn level_name(level: LogLevel) -> &'static str {
    match level as u8 {
        0 => "TRACE",
        1 => "DEBUG",
        2 => "INFO",
        3 => "WARN",
        _ => "ERROR",
    }
}

/// Writes each record to the bridge's own log file, beside the DLL, and to
/// the bridge→host log ring with a monotonic seq.
///
/// The file is written unbuffered from the service thread (never a sim
/// thread), so every line is with the OS the moment it is logged and
/// survives the sim dying on the next instruction — DXGI_ERROR_DEVICE_HUNG
/// being the case this exists for. The ring only reaches a manager that is
/// still reading it.
struct Logger {
    block: *const SharedBlock,
    seq: u64,
    file: Option<LogFile>,
}

impl Logger {
    fn log(&mut self, level: LogLevel, tag: &str, msg: &str) {
        // What went wrong also goes to the breadcrumbs, which a crash
        // report always has. The routine lines would push the rare ones
        // out of that small file.
        if level as u8 >= LogLevel::Warn as u8 {
            event!("{} {tag}: {msg}", level_name(level));
        }
        if let Some(f) = self.file.as_mut() {
            f.line(level_name(level), tag, msg);
        }
        let mut rec = LogRecord::EMPTY;
        rec.seq = self.seq;
        self.seq = self.seq.wrapping_add(1);
        rec.level = level as u8;
        let tb = tag.as_bytes();
        let n = tb.len().min(rec.tag.len());
        rec.tag[..n].copy_from_slice(&tb[..n]);
        let mb = msg.as_bytes();
        let n = mb.len().min(rec.msg.len() - 1); // leave a NUL
        rec.msg[..n].copy_from_slice(&mb[..n]);
        // SAFETY: the mapping is valid for the process lifetime; LogRing::push is
        // the single-producer side (only this thread writes logs).
        unsafe { (*self.block).logs.push(rec) };
    }

    /// A step in the bridge's life (a command acted on, the hooks going in
    /// or out): logged, and left as a breadcrumb.
    fn milestone(&mut self, tag: &str, msg: &str) {
        event!("{tag}: {msg}");
        self.log(LogLevel::Info, tag, msg);
    }
}

/// How long the teardown waits for resource-creation calls still inside a
/// hook before it gives up on unloading.
const CREATION_DRAIN: Duration = Duration::from_secs(5);
/// After the hooks are out and no creation call is inside: the wait for the
/// calls that are not counted. A command-list hook forwards and returns in
/// microseconds; this covers a thread descheduled inside one.
const HOOK_SETTLE: Duration = Duration::from_millis(500);
/// Between taking the fault recorder out and unloading: a call into it that
/// was already running on another thread finishes within this.
const RECORDER_SETTLE: Duration = Duration::from_millis(100);

/// The service thread: runs the loop, and unloads the DLL when the loop
/// says it can go.
fn serve(shared: shared::Shared, shutdown: Arc<AtomicBool>) {
    let (ptr, pid) = (shared.ptr(), shared.pid);
    // The video mapping, made by the first `stream:start` and kept for the
    // next ones.
    let mut video: Option<shared::Mapping> = None;
    // A panic anywhere in this DLL: on the service thread it ends the
    // thread (below), in a hook on a sim thread it ends the sim. Either
    // way the breadcrumbs say what it was.
    std::panic::set_hook(Box::new(|info| event!("{info}")));
    let module = crate::module();
    let crumbs = diag::start("bridge", module);
    let mut logger = Logger {
        block: ptr,
        seq: 0,
        file: diag::sibling(module, "bridge", "log")
            .and_then(|path| LogFile::open(&path, "bridge")),
    };
    match crumbs {
        Ok(path) => logger.log(
            LogLevel::Info,
            "bridge",
            &format!("breadcrumbs in {}", path.display()),
        ),
        Err(err) => logger.log(LogLevel::Warn, "bridge", &format!("no breadcrumbs: {err}")),
    }
    if shared.reused {
        logger.log(
            LogLevel::Warn,
            "bridge",
            "the shared block was already there (an earlier bridge's, still open in this sim or in the host); cleared and reused",
        );
    }
    let unload = std::panic::catch_unwind(AssertUnwindSafe(|| {
        service_loop(ptr, pid, shutdown, &mut video, &mut logger)
    }));
    match unload {
        Ok(true) => {
            logger.milestone("bridge", "unloading the bridge DLL");
            // Closed here: nothing is dropped when the DLL unloads, and an
            // open log would stay locked in the sim.
            drop(logger);
            diag::stop();
            std::thread::sleep(RECORDER_SETTLE);
            // The mappings too, now that nothing of the bridge is left to
            // touch them: left open, the next bridge in this sim would be
            // handed these blocks as they stand, not fresh ones.
            drop(video);
            drop(shared);
            // Unloads this DLL and exits the service thread; never returns.
            crate::self_unload();
        }
        Ok(false) => {}
        // The hooks stay in and only forward from here on; with no
        // service thread the heartbeat stops, which the manager reads as a
        // stalled bridge.
        Err(_) => {
            infinity_viewports_gpu::stream::stop_stream();
            logger.log(
                LogLevel::Error,
                "bridge",
                "the service thread panicked (the breadcrumbs say where); the bridge is idle until the sim exits",
            );
        }
    }
    // Still loaded, so still mapped: the host reads the last status there,
    // and a hook may yet run.
    std::mem::forget((shared, video));
}

/// Serves the host until told to stop. True when the DLL can be unloaded:
/// a teardown was asked for and nothing in the sim points into it any more.
fn service_loop(
    ptr: *mut SharedBlock,
    pid: u32,
    shutdown: Arc<AtomicBool>,
    video: &mut Option<shared::Mapping>,
    logger: &mut Logger,
) -> bool {
    // SAFETY: `ptr` is the mapping created in `start`, which `serve` keeps
    // until after this returns.
    let block = unsafe { &*ptr };

    // Initial status before publishing the header (no reader yet).
    let mut status = StatusSnapshot::ZERO;
    status.state_u8 = BridgeState::Starting as u8;
    status.last_error_u16 = StatusCode::NoCameraContract as u16;
    publish_status(ptr, status);

    // Publish the header LAST: this makes `ready` true and the block readable.
    block.header.publish(pid, SharedBlock::SIZE);
    logger.log(
        LogLevel::Info,
        "bridge",
        &format!("bridge live in pid {pid}; protocol handshake published"),
    );

    let mut capturer = Capturer::new();
    let installed = capturer
        .install(&mut |step| logger.log(LogLevel::Debug, "gpu", &format!("install: {step}")));
    match installed {
        Ok(desc) => logger.milestone("gpu", &desc),
        Err(e) => logger.log(LogLevel::Error, "gpu", &format!("hook install failed: {e}")),
    }
    let mut last_inv_len = 0usize;
    // Frame ticks at the last heartbeat, for the starved-stream report.
    let mut last_ticked = 0u64;
    let mut last_stream_log = 0u64;
    // The device's removal has been logged.
    let mut device_gone = false;
    // Set by a Teardown command: after the loop, uninstall the hooks and unload.
    let mut teardown = false;

    let mut heartbeat: u64 = 0;
    let mut last_fps = Instant::now();
    let mut fps_frames: u64 = 0;
    let mut fps: f32 = 0.0;

    while !shutdown.load(Ordering::Acquire) {
        // 1. Drain discrete commands (lossless).
        while let Some(cmd) = block.commands.pop() {
            match cmd.code {
                c if c == CommandCode::Shutdown as u32 => {
                    logger.milestone("bridge", "shutdown command received");
                    shutdown.store(true, Ordering::Release);
                }
                c if c == CommandCode::Teardown as u32 => {
                    logger.milestone("bridge", "teardown command received; will unhook + unload");
                    teardown = true;
                    shutdown.store(true, Ordering::Release);
                }
                c if c == CommandCode::DumpCapture as u32 => {
                    let path = cstr(&cmd.arg);
                    if path == "inventory" {
                        log_inventory(logger, &capturer);
                    } else if path == "stream:start" {
                        // A failure is not kept: the next start tries again.
                        if video.is_none() {
                            *video = shared::create_video(pid);
                        }
                        match video.as_ref().map(shared::Mapping::addr) {
                            None => logger.log(
                                LogLevel::Error,
                                "gpu",
                                "stream: failed to create video mapping",
                            ),
                            Some(_) if device_gone => logger.log(
                                LogLevel::Warn,
                                "gpu",
                                "stream: not started, the sim's D3D12 device was removed",
                            ),
                            Some(ptr) => {
                                capturer.start_stream(ptr, 1024, 576);
                                logger.log(LogLevel::Info, "gpu", "live stream started (nose 1024x576: depth f41 + colour); open the video mapping host-side");
                            }
                        }
                    } else if path == "stream:stop" {
                        capturer.stop_stream();
                        logger.log(LogLevel::Info, "gpu", "live stream stopped");
                    } else if let Some(rest) = path.strip_prefix("stream:src:") {
                        // "stream:src:<fmt>:<occ>" — pick which colour RT to stream.
                        let mut it = rest.split(':');
                        let fmt = it.next().and_then(|s| s.parse::<u32>().ok());
                        let occ = it.next().and_then(|s| s.parse::<u32>().ok()).unwrap_or(0);
                        if let Some(fmt) = fmt {
                            capturer.set_stream_color_source(fmt, occ);
                            logger.log(
                                LogLevel::Info,
                                "gpu",
                                &format!("stream colour source -> fmt {fmt} occ {occ}"),
                            );
                        }
                    } else if let Some(name) = path.strip_prefix("scan:nose:") {
                        logger.log(LogLevel::Info, "gpu", &format!("nose layer scan queued (every readable RT @1024x576, one frame) -> {name}"));
                        capturer.request_layer_scan(name.to_string(), 1024, 576);
                    } else {
                        logger.log(
                            LogLevel::Warn,
                            "bridge",
                            &format!("unknown capture command {path:?}"),
                        );
                    }
                }
                c if c == CommandCode::Rediscover as u32 => {
                    logger.log(LogLevel::Info, "engine", "rediscover requested");
                }
                _ => {}
            }
        }

        // 1b. Pace a layer scan when no stream is running to pace it (there
        //     is no Present hook: `infinity_viewports_gpu::hook`'s header),
        //     then a periodic heartbeat of the hook counters so the
        //     command-list hooks are visibly firing.
        capturer.idle_tick();
        if heartbeat % 300 == 0 && capturer.is_installed() {
            logger.log(
                LogLevel::Debug,
                "gpu",
                &format!(
                    "stream: {} frames ticked, {} ResourceBarrier calls",
                    capturer.frames_ticked(),
                    capturer.resource_barrier_calls()
                ),
            );
            let c = infinity_viewports_gpu::cloud::stats();
            logger.log(
                LogLevel::Debug,
                "gpu",
                &format!(
                    "clouds: tracked {} om {} scene {} shaped {} merges {} redirects {} refusals {} posted {} misses {}",
                    c.tracked, c.om_calls, c.scene_binds, c.shaped, c.merges, c.redirects, c.refusals, c.posted, c.misses
                ),
            );
            // A stream that is on and has ticked nothing since the last
            // heartbeat is STARVED: no layer of its size and formats went
            // readable. Say what did, so the log names the sizes the sim is
            // rendering instead (DLSS render scaling, 23 Nov 2026).
            let ticked = capturer.frames_ticked();
            let candidates = capturer.take_stream_candidates();
            if capturer.stream_active() && ticked == last_ticked {
                let seen: Vec<String> = candidates
                    .iter()
                    .take(48)
                    .map(|c| format!("{}x{} f{} x{}", c.width, c.height, c.format, c.count))
                    .collect();
                logger.log(
                    LogLevel::Warn,
                    "gpu",
                    &format!(
                        "stream STARVED (wants 1024x576 depth f41 + colour); made readable since the last heartbeat: {}",
                        if seen.is_empty() { "nothing".to_string() } else { seen.join(", ") }
                    ),
                );
            }
            last_ticked = ticked;
            // Re-log the RT inventory whenever it has grown (e.g. after the user
            // changes resolution, forcing MSFS to reallocate its targets).
            let inv = capturer.rt_inventory();
            if inv.len() != last_inv_len {
                last_inv_len = inv.len();
                log_inventory(logger, &capturer);
            }
        }

        // 1c. Surface a completed layer scan.
        if let Some(msg) = capturer.take_dump_result() {
            logger.log(LogLevel::Info, "gpu", &msg);
        }

        // 2. Latest config (bounded seqlock read).
        let cfg = read_config(ptr);
        let applied_gen = cfg.map(|c| c.generation).unwrap_or(0);
        let enabled = cfg.map(|c| c.enabled != 0).unwrap_or(false);

        // 3. Running = the stream is publishing frames to the video mapping.
        let frames = capturer.stream_published_frames();
        let streaming = video.is_some() && capturer.stream_active();

        // 4. Publish status + heartbeat.
        heartbeat = heartbeat.wrapping_add(1);
        if last_fps.elapsed() >= Duration::from_secs(1) {
            fps = frames.saturating_sub(fps_frames) as f32 / last_fps.elapsed().as_secs_f32();
            fps_frames = frames;
            last_fps = Instant::now();
            // A removed device takes the sim with it within moments. Said
            // once, at once: this line is what tells a GPU death from any
            // other crash.
            if !device_gone && let Some((reason, name)) = capturer.device_removed() {
                device_gone = true;
                capturer.stop_stream();
                logger.log(
                    LogLevel::Error,
                    "gpu",
                    &format!(
                        "the sim's D3D12 device was removed: {:#010x} {name}; the stream is stopped and nothing more is recorded into the sim's command lists (stream was {}, {frames} frames published)",
                        reason as u32,
                        if streaming { "on" } else { "off" }
                    ),
                );
            }
            // While streaming, report how many frames have reached the mapping so
            // the host side can tell the pipe is live (and the colour source hit).
            if video.is_some() && frames != last_stream_log {
                // Late and dropped stay at zero on a GPU that keeps up with
                // the sim: see `stream::Lag`.
                let lag = capturer.stream_lag();
                logger.log(
                    LogLevel::Info,
                    "gpu",
                    &format!(
                        "stream: {frames} frames published ({} with cloud layers, {} read late, {} dropped)",
                        lag.clouds, lag.late, lag.dropped
                    ),
                );
                last_stream_log = frames;
            }
        }
        let mut st = StatusSnapshot::ZERO;
        st.generation = heartbeat;
        st.applied_config_generation = applied_gen;
        st.state_u8 = state_for(enabled, streaming) as u8;
        st.last_error_u16 = StatusCode::Ok as u16;
        st.fps = fps;
        st.frames = frames;
        st.heartbeat = heartbeat;
        publish_status(ptr, st);

        std::thread::sleep(Duration::from_millis(16));
    }

    logger.milestone("bridge", "service loop exiting");
    // Stop the stream first so no capture tick touches the video mapping while
    // we restore vtable slots.
    capturer.stop_stream();

    let mut st = StatusSnapshot::ZERO;
    st.generation = heartbeat.wrapping_add(1);
    st.state_u8 = BridgeState::Failed as u8;
    st.heartbeat = heartbeat.wrapping_add(1);
    publish_status(ptr, st);

    if !teardown {
        return false;
    }
    let restored = capturer.uninstall();
    logger.log(
        LogLevel::Info,
        "gpu",
        &format!("hooks uninstalled: {restored}"),
    );
    if !restored.complete() {
        // A slot that does not hold the sim's function again still leads
        // here: someone chained a hook over ours, and theirs calls ours.
        // Unloading would leave it calling into unmapped memory.
        logger.log(
            LogLevel::Warn,
            "bridge",
            "a vtable slot still leads into the bridge (another hook is chained over ours); staying loaded and idle",
        );
        return false;
    }
    // A sim thread inside a hook returns through this module. Resource
    // creation can sit in the driver for a while, so those calls are
    // counted; the rest only forward and return.
    let deadline = Instant::now() + CREATION_DRAIN;
    while capturer.creations_in_flight() != 0 {
        if Instant::now() >= deadline {
            logger.log(
                LogLevel::Warn,
                "bridge",
                &format!(
                    "{} resource creation(s) still inside a hook after {CREATION_DRAIN:?}; staying loaded and idle",
                    capturer.creations_in_flight()
                ),
            );
            return false;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    std::thread::sleep(HOOK_SETTLE);
    // A creation that entered its hook just before the slot was restored.
    if capturer.creations_in_flight() != 0 {
        logger.log(
            LogLevel::Warn,
            "bridge",
            "a resource creation entered a hook during the drain; staying loaded and idle",
        );
        return false;
    }
    // Nothing is inside a hook and none will be entered: the sim's textures
    // and device the cloud redirect held are the sim's alone again.
    capturer.release_sim_objects();
    true
}

fn state_for(enabled: bool, streaming: bool) -> BridgeState {
    match (enabled, streaming) {
        (false, _) => BridgeState::Ready,
        (true, true) => BridgeState::Running,
        (true, false) => BridgeState::Degraded,
    }
}

fn publish_status(ptr: *mut SharedBlock, status: StatusSnapshot) {
    // SAFETY: single writer (this thread); payload guarded by its seqlock.
    unsafe {
        let payload = core::ptr::addr_of_mut!((*ptr).status.snapshot);
        (*ptr).status.lock.write(payload, status);
    }
}

fn read_config(ptr: *mut SharedBlock) -> Option<infinity_viewports_protocol::ConfigSnapshot> {
    // SAFETY: bounded seqlock read; the host is the single config writer.
    unsafe {
        let payload = core::ptr::addr_of!((*ptr).config.snapshot);
        (*ptr).config.lock.read(payload, 16)
    }
}

fn cstr(buf: &[u8]) -> String {
    let n = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

/// Log the render-target / depth-stencil inventory, largest targets first so
/// the full-resolution passes (G-buffer, HDR colour, depth, cloud merge) are at
/// the top. Use it with the layer scan to identify a new viewport's targets.
fn log_inventory(logger: &mut Logger, capturer: &Capturer) {
    let mut inv = capturer.rt_inventory();
    logger.log(
        LogLevel::Info,
        "gpu",
        &format!("RT/DS inventory: {} distinct signatures", inv.len()),
    );
    // Live (actively rendered) targets first, then by area.
    inv.sort_by_key(|e| {
        core::cmp::Reverse((e.live(), e.width as u64 * e.height as u64, e.count()))
    });
    for e in inv.iter().take(56) {
        let kind = if e.flags & 0x2 != 0 { "DS" } else { "RT" };
        let live = if e.live() { " LIVE" } else { "" };
        logger.log(
            LogLevel::Info,
            "gpu",
            &format!(
                "  {kind}{live} {}x{} fmt={}({}) samp={} made {} in use {}",
                e.width,
                e.height,
                e.format,
                dxgi_name(e.format),
                e.samples,
                e.created,
                e.sighted
            ),
        );
    }
}

/// Short names for the DXGI formats we care about (numbers are DXGI_FORMAT).
fn dxgi_name(f: u32) -> &'static str {
    match f {
        2 => "R32G32B32A32_FLOAT",
        10 => "R16G16B16A16_FLOAT",
        11 => "R16G16B16A16_UNORM",
        24 => "R10G10B10A2_UNORM",
        26 => "R11G11B10_FLOAT",
        28 => "R8G8B8A8_UNORM",
        29 => "R8G8B8A8_UNORM_SRGB",
        34 => "R16G16_FLOAT",
        35 => "R16G16_UNORM",
        40 => "D32_FLOAT",
        41 => "R32_FLOAT",
        44 => "R24G8_TYPELESS",
        45 => "D24_UNORM_S8_UINT",
        54 => "R16_FLOAT",
        55 => "D16_UNORM",
        56 => "R16_UNORM",
        61 => "R8_UNORM",
        63 => "R8_SNORM",
        _ => "?",
    }
}
