// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Continuous viewport streaming for the live FLIR tuner.
//!
//! Unlike the one-shot layer scan in [`crate::capture`], this copies a viewport's
//! layers (depth + a selected colour RT, and the sim's cloud opacity and
//! cloud range when it renders them: [`cloud_layer`]) **every frame** and
//! publishes them to the host through the [`VideoBlock`] shared mapping. The copies are injected
//! into the sim's own command lists at the barrier where each resource becomes
//! shader-readable (same mechanism as the scan), read back a few frames
//! later once the sim's GPU has executed them, then written into the mapping's
//! triple-buffered seqlock. The stream marks its own frames (`slot_complete`):
//! nothing here hooks `Present`.
//!
//! "Once the GPU has executed them" is checked, not assumed
//! ([`crate::capture::Readback::filled`]): a frame is published when both of
//! its copies have landed, which is [`LATENCY`] frames after it was recorded
//! on a GPU that keeps up and up to [`RING`]` - 1` on one that does not.
//! (Both, or all four when the frame has the cloud pair.)
//! One the GPU has still not run by then is dropped, never published as
//! whatever its buffers held before.
//!
//! Lock discipline matches [`crate::capture::record_scan_layer`]: the global
//! mutex is held only to claim a layer and to store its result, never across a
//! device call — holding it across `CreateCommittedResource` once convoyed every
//! render worker thread and froze presents.

use std::cell::Cell;
use std::ffi::c_void;
use std::mem::ManuallyDrop;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};

use infinity_viewports_diag::{event, hot};
use windows::Win32::Graphics::Direct3D12::{
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT, D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES,
    D3D12_RESOURCE_DESC, D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATES,
    D3D12_TEXTURE_COPY_LOCATION, D3D12_TEXTURE_COPY_LOCATION_0,
    D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT, D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
    ID3D12Device, ID3D12GraphicsCommandList, ID3D12Resource,
};
use windows::core::Interface;

use infinity_viewports_protocol::{
    VIDEO_LAYER_BYTES, VIDEO_MAGIC, VIDEO_SLOTS, VIDEO_VERSION, VideoBlock, VideoLayerDesc,
};

use crate::capture::{Readback, Rows, barrier};

/// Ring depth: frames whose copies are kept before their slot is recorded
/// into again. More than [`LATENCY`] + 1, so the slot being recorded is
/// never one being read, and by as many frames as a late GPU is waited for.
const RING: usize = 6;
/// Frame ticks after recording before a frame is looked at. Two is the
/// soonest its copies can have run: the tick that ends a frame comes while
/// its lists are still being recorded, so the first chance is the tick that
/// ends the next. A frame whose copies have not landed by then
/// ([`crate::capture::Readback::filled`]) is waited for as before and
/// counted late. It was 3, waited out whether the copies had landed or
/// not, and every tick of it is a frame the picture is behind the sim: the
/// stream was measured 105 ms behind a camera change at 38 fps (31 Dec
/// 2026).
const LATENCY: u64 = 2;
/// Layer indices within a slot.
const L_DEPTH: usize = 0;
const L_COLOR: usize = 1;
const L_CLOUD: usize = 2;
const L_CLOUD_NEAR: usize = 3;
const L_CLOUD_RANGE: usize = 4;
const L_CLOUD_NEAR_RANGE: usize = 5;
const NLAYERS: usize = 6;
/// The layers a frame cannot go without: depth and colour. The cloud
/// textures go with a frame that has them and are never waited for.
const REQUIRED: usize = 2;
/// Roles written into the container (match `crate::capture` roles).
const ROLE_DEPTH: u32 = 0;
const ROLE_COLOR: u32 = 2;
/// The sim's cloud opacity, 0 clear to 1 opaque, as R16_FLOAT.
const ROLE_CLOUD: u32 = 3;
/// Linear depth in metres with the cloud's range folded in, R16_FLOAT.
const ROLE_CLOUD_RANGE: u32 = 4;
/// By layer index. The far and the near cloud are recorded apart and
/// published as one opacity and one range ([`merge_cloud_row`]).
const ROLES: [u32; NLAYERS] = [
    ROLE_DEPTH,
    ROLE_COLOR,
    ROLE_CLOUD,
    ROLE_CLOUD,
    ROLE_CLOUD_RANGE,
    ROLE_CLOUD_RANGE,
];
/// The nose depth proxy is the R32_FLOAT linear-depth RT.
const DEPTH_FMT: u32 = 41;
/// The cloud texture is R16G16B16A16_FLOAT: rgb the cloud's light, alpha
/// its opacity.
const CLOUD_FMT: u32 = 10;
/// The depth-with-cloud texture is R16_FLOAT, which is also what the cloud
/// texture's alpha is published as.
const CLOUD_RANGE_FMT: u32 = 54;
/// Bytes of a [`CLOUD_FMT`] pixel, and where its alpha is in them.
const CLOUD_PIXEL_BYTES: usize = 8;
const CLOUD_ALPHA_AT: usize = 6;
const CLOUD_ALPHA_BYTES: usize = 2;

thread_local! {
    /// Where this thread is in a cloud group ([`cloud_layer`]): the command
    /// list it was on and how many of the group's textures have gone by.
    static CLOUD_GROUP: Cell<(usize, u8)> = const { Cell::new((0, 0)) };
}

/// Which cloud layer, if any, a texture of the stream's size that just
/// became readable on `cmdlist` is.
///
/// The sim makes its nose-view cloud textures readable four in a row on one
/// command list: the far cloud and the near cloud (both R16G16B16A16_FLOAT,
/// alpha the opacity), then for each, in the same order, the scene's depth
/// in metres with that cloud's range folded in (R16_FLOAT). Measured 30 Dec
/// 2026 on MSFS 2024 1.9.37 with layer scans under clear, scattered and
/// overcast skies: the four were contiguous and in that order in every
/// scan, while their place among the frame's other textures moved from scan
/// to scan (the sim records its lists on several threads). So the group is
/// known by its own shape and not by where it comes in the frame: two
/// R16G16B16A16_FLOAT and the two R16_FLOAT straight after them. Another
/// R16_FLOAT pair of this size (not depth) follows two R8 textures and is
/// left alone by that.
///
/// The near cloud is the one the aircraft is about to enter. With every
/// cloud kilometres off (the scans of 30 Dec, parked and at 15,000 ft) it
/// is empty and its range is the scene's depth, which is how it was first
/// taken for a spare. Flying among cumulus on 31 Dec it held a cloud the
/// far texture had none of, and a stream of the far one alone lost each
/// cloud as the aircraft closed on it.
///
/// Every texture of the stream's size has to be passed through here, taken
/// or not: anything else between the group's textures ends it. That is the
/// textures the sim makes readable and no others: our own copies' barriers
/// come through the same hook ([`crate::capture::own_barrier`]).
fn cloud_layer(cmdlist: usize, fmt: u32) -> Option<usize> {
    CLOUD_GROUP.with(|group| {
        let (list, seen) = group.get();
        let seen = if list == cmdlist { seen } else { 0 };
        let (seen, layer) = match (seen, fmt) {
            (1, CLOUD_FMT) => (2, Some(L_CLOUD_NEAR)),
            (_, CLOUD_FMT) => (1, Some(L_CLOUD)),
            (2, CLOUD_RANGE_FMT) => (3, Some(L_CLOUD_RANGE)),
            (3, CLOUD_RANGE_FMT) => (0, Some(L_CLOUD_NEAR_RANGE)),
            _ => (0, None),
        };
        group.set((cmdlist, seen));
        layer
    })
}

/// A half float's bits as an opacity to compare: the bits of a positive
/// number order as the number does, and what is not one (negative, not a
/// number, infinite) is no cloud.
fn opacity_bits(bits: u16) -> u16 {
    if bits < 0x7C00 { bits } else { 0 }
}

/// One row of the published cloud pair from the far and the near cloud's
/// (each its opacity row, then its range row): every pixel is the more
/// opaque of the two, with that one's range. All six are R16_FLOAT rows of
/// the same width.
///
/// The more opaque and not one over the other: the pair is one opacity and
/// one range a pixel, and where a thin near cloud lies over a thick far
/// one it is the thick one a thermal picture shows.
fn merge_cloud_row(
    far: (&[u8], &[u8]),
    near: (&[u8], &[u8]),
    opacity: &mut [u8],
    range: &mut [u8],
) {
    let fars = far.0.chunks_exact(2).zip(far.1.chunks_exact(2));
    let nears = near.0.chunks_exact(2).zip(near.1.chunks_exact(2));
    let outs = opacity.chunks_exact_mut(2).zip(range.chunks_exact_mut(2));
    for (((fa, fr), (na, nr)), (oa, or)) in fars.zip(nears).zip(outs) {
        let f = opacity_bits(u16::from_le_bytes([fa[0], fa[1]]));
        let n = opacity_bits(u16::from_le_bytes([na[0], na[1]]));
        let (a, r) = if n > f { (n, nr) } else { (f, fr) };
        oa.copy_from_slice(&a.to_le_bytes());
        or.copy_from_slice(r);
    }
}

/// Metadata of one recorded layer, pending read-back.
#[derive(Clone, Copy)]
struct RecMeta {
    role: u32,
    fmt: u32,
    w: u32,
    h: u32,
    row_pitch: u32,
    row_bytes: u32,
}

impl RecMeta {
    fn rows(&self) -> Rows {
        Rows {
            pitch: self.row_pitch,
            bytes: self.row_bytes,
            count: self.h,
        }
    }
}

/// A recorded layer with the buffer its copy fills.
type Layer = (Readback, RecMeta);

/// One cloud texture and the depth with its range.
struct Cloud {
    opacity: Layer,
    range: Layer,
}

/// One frame's recorded layers.
struct Recorded {
    depth: Layer,
    colour: Layer,
    /// The far cloud, and the near one when the sim made it readable too.
    /// `None` when the frame has no far cloud whole, or lacks a near one
    /// that earlier frames had: half of the clouds is not published.
    clouds: Option<(Cloud, Option<Cloud>)>,
}

impl Recorded {
    /// Every layer of the frame.
    fn layers(&self) -> impl Iterator<Item = &Layer> {
        let clouds = self.clouds.iter().flat_map(|(far, near)| {
            [far]
                .into_iter()
                .chain(near)
                .flat_map(|c| [&c.opacity, &c.range])
        });
        [&self.depth, &self.colour].into_iter().chain(clouds)
    }
}

struct StreamState {
    on: bool,
    /// `*mut VideoBlock` as usize (raw pointer isn't `Send`).
    video: usize,
    w: u32,
    h: u32,
    /// Which colour RT to stream: DXGI format + which occurrence this frame.
    color_fmt: u32,
    color_occ: u32,
    /// Which start of the stream this is: a tick that began under another
    /// one leaves its counters alone.
    run: u64,
    /// Persistent readback buffers, indexed `slot*NLAYERS + layer`.
    bufs: Vec<Option<Readback>>,
    /// Recorded metadata this round (None until recorded).
    rec: Vec<Option<RecMeta>>,
    /// A layer claimed (being recorded) but not yet stored.
    claimed: Vec<bool>,
    /// Which frame each ring slot is recording.
    frame_of: Vec<u64>,
    /// Ring slot barriers record into this frame.
    cur: usize,
    /// Colour-format resources seen so far this frame (for occurrence select).
    color_seen: u32,
    /// Frames published to the mapping (diagnostics).
    published: u64,
    /// Of those, the ones that went with the cloud pair.
    cloud_frames: u64,
    /// A frame of this stream had the near cloud: one without it since is
    /// a frame that lost it, and goes without clouds ([`Recorded`]).
    near_cloud: bool,
    /// The newest frame published: an older one is never published after.
    newest: Option<u64>,
    /// Times a frame's turn came and the GPU had not run its copies.
    late: u64,
    /// Frames the GPU had still not run when their slot was needed again.
    dropped: u64,
}

impl StreamState {
    const fn idle() -> StreamState {
        StreamState {
            on: false,
            video: 0,
            w: 0,
            h: 0,
            run: 0,
            color_fmt: 26,
            color_occ: 0,
            bufs: Vec::new(),
            rec: Vec::new(),
            claimed: Vec::new(),
            frame_of: Vec::new(),
            cur: 0,
            color_seen: 0,
            published: 0,
            cloud_frames: 0,
            near_cloud: false,
            newest: None,
            late: 0,
            dropped: 0,
        }
    }

    /// Frame `frame`'s layers, when its slot still holds them all.
    fn recorded(&self, frame: u64) -> Option<Recorded> {
        let slot = (frame % RING as u64) as usize;
        if self.frame_of.get(slot) != Some(&frame) {
            return None;
        }
        let layer = |li: usize| {
            let idx = slot * NLAYERS + li;
            Some((self.bufs.get(idx)?.clone()?, (*self.rec.get(idx)?)?))
        };
        // A cloud is one measurement: its opacity without its range says
        // nothing.
        let cloud = |opacity: usize, range: usize| {
            Some(Cloud {
                opacity: layer(opacity)?,
                range: layer(range)?,
            })
        };
        let near = cloud(L_CLOUD_NEAR, L_CLOUD_NEAR_RANGE);
        let clouds = cloud(L_CLOUD, L_CLOUD_RANGE)
            .filter(|_| near.is_some() || !self.near_cloud)
            .map(|far| (far, near));
        Some(Recorded {
            depth: layer(L_DEPTH)?,
            colour: layer(L_COLOR)?,
            clouds,
        })
    }
}

static STREAM: Mutex<StreamState> = Mutex::new(StreamState::idle());
/// `STREAM.on`, readable without the lock: the hooks test it on every call
/// (`crate::hook`'s idle gate), from every render thread.
static STREAM_ON: AtomicBool = AtomicBool::new(false);

/// Read-back rings retired by a size change. Never released: the sim's
/// command lists copy into them some frames after recording, with no fence
/// of ours to say when the GPU is done, and a buffer freed under a pending
/// copy hangs the device (`DXGI_ERROR_DEVICE_HUNG`). A few MB per size
/// change, and the bridge leaks its GPU objects at unload for the same
/// reason.
static RETIRED: Mutex<Vec<Readback>> = Mutex::new(Vec::new());

/// Start streaming `width`×`height` into the `VideoBlock` at `video_ptr`.
/// `video_ptr` must point to a mapped, zero-filled `VideoBlock` that outlives the
/// stream (owned by the bridge).
///
/// A restart at the same size reuses the read-back ring of the last stream.
pub fn start_stream(video_ptr: usize, width: u32, height: u32) {
    // What the hooks remember from before an idle spell is about command
    // lists that have since been reset without them watching: dropped
    // before they wake up.
    crate::hook::wake();
    let Ok(mut st) = STREAM.lock() else { return };
    let mut bufs = std::mem::take(&mut st.bufs);
    if width != st.w || height != st.h || bufs.len() != RING * NLAYERS {
        retire(&mut bufs);
        bufs = (0..RING * NLAYERS).map(|_| None).collect();
    }
    let (color_fmt, color_occ, run) = (st.color_fmt, st.color_occ, st.run);
    *st = StreamState::idle();
    st.run = run + 1;
    st.color_fmt = color_fmt;
    st.color_occ = color_occ;
    st.on = true;
    st.video = video_ptr;
    st.w = width;
    st.h = height;
    st.bufs = bufs;
    st.rec = (0..RING * NLAYERS).map(|_| None).collect();
    st.claimed = vec![false; RING * NLAYERS];
    st.frame_of = vec![u64::MAX; RING];
    // Stamp the mapping header (seq stays 0 until the first full frame).
    if video_ptr != 0 {
        unsafe {
            let vb = &*(video_ptr as *const VideoBlock);
            vb.header.magic.store(VIDEO_MAGIC, Ordering::Relaxed);
            vb.header.version.store(VIDEO_VERSION, Ordering::Relaxed);
            vb.header.width.store(width, Ordering::Relaxed);
            vb.header.height.store(height, Ordering::Relaxed);
            vb.header
                .layer_count
                .store(REQUIRED as u32, Ordering::Relaxed);
            vb.header.seq.store(0, Ordering::Release);
        }
    }
    event!("stream on: {width}x{height} into {video_ptr:#x}");
    // Last, with the state complete: this is what wakes the hooks.
    STREAM_ON.store(true, Ordering::Release);
}

/// Stop streaming. Nothing more is recorded or published; the read-back
/// ring stays allocated, because copies recorded in the last few frames may
/// still be in flight on the GPU (see [`RETIRED`]).
pub fn stop_stream() {
    if let Ok(mut st) = STREAM.lock() {
        if st.on {
            event!(
                "stream off after {} frames ({} with cloud layers, {} read late, {} dropped)",
                st.published,
                st.cloud_frames,
                st.late,
                st.dropped
            );
        }
        st.on = false;
        STREAM_ON.store(false, Ordering::Release);
        st.video = 0;
        st.rec.iter_mut().for_each(|r| *r = None);
        st.claimed.iter_mut().for_each(|c| *c = false);
    }
}

fn retire(bufs: &mut Vec<Option<Readback>>) {
    let old: Vec<Readback> = bufs.drain(..).flatten().collect();
    if old.is_empty() {
        return;
    }
    match RETIRED.lock() {
        Ok(mut r) => r.extend(old),
        Err(_) => old.into_iter().for_each(std::mem::forget),
    }
}

/// Select which colour RT to stream (format + occurrence index within a frame).
pub fn set_color_source(format: u32, occurrence: u32) {
    if let Ok(mut st) = STREAM.lock() {
        st.color_fmt = format;
        st.color_occ = occurrence;
    }
}

/// One kind of texture the sim made shader-readable while the stream ran:
/// what a starved stream had to choose from.
#[derive(Clone, Copy, Debug)]
pub struct Candidate {
    pub width: u32,
    pub height: u32,
    pub format: u32,
    /// Readable transitions since the last [`take_candidates`].
    pub count: u64,
}

/// Distinct candidate kinds kept between reports.
const MAX_CANDIDATES: usize = 128;
static CANDIDATES: Mutex<Vec<Candidate>> = Mutex::new(Vec::new());

/// Count one readable transition of a texture like `desc`. Called from the
/// barrier hook for every candidate while the stream is on, matched or not.
/// Never blocks a render thread: a contended lock drops the sample.
///
/// This exists because the stream only takes layers of exactly its own size
/// and formats, and says nothing when none arrive. With DLSS on, the sim
/// stopped making any 1024x576 depth readable (23 Nov 2026) and the picture
/// just went clear; this is what names the sizes it rendered instead.
pub fn note_candidate(desc: &D3D12_RESOURCE_DESC) {
    let (width, height, format) = (desc.Width as u32, desc.Height, desc.Format.0 as u32);
    let Ok(mut seen) = CANDIDATES.try_lock() else {
        return;
    };
    if let Some(c) = seen
        .iter_mut()
        .find(|c| c.width == width && c.height == height && c.format == format)
    {
        c.count += 1;
    } else if seen.len() < MAX_CANDIDATES {
        seen.push(Candidate {
            width,
            height,
            format,
            count: 1,
        });
    }
}

/// The candidates counted since the last call, busiest first, and reset.
pub fn take_candidates() -> Vec<Candidate> {
    let mut out = CANDIDATES
        .lock()
        .map(|mut seen| std::mem::take(&mut *seen))
        .unwrap_or_default();
    out.sort_by_key(|c| core::cmp::Reverse(c.count));
    out
}

/// Whether streaming is active (cheap gate for the barrier hook).
pub fn stream_active() -> bool {
    STREAM_ON.load(Ordering::Acquire)
}

/// Published frame count (diagnostics).
pub fn published_frames() -> u64 {
    STREAM.lock().map(|s| s.published).unwrap_or(0)
}

/// How the sim's GPU has kept up with this stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lag {
    /// Times a frame's turn to be published came and the GPU had not run
    /// its copies yet. Such a frame is published a tick or two later, so
    /// many of these mean a picture further behind the sim, not a broken
    /// one.
    pub late: u64,
    /// Frames the GPU had still not run when their buffers were needed
    /// again: never published.
    pub dropped: u64,
    /// Published frames that carried the cloud pair. None of them on a sim
    /// whose cloud textures were not recognised ([`cloud_layer`]): the host
    /// then has only the colour to find clouds in.
    pub clouds: u64,
}

/// [`Lag`] since the stream started.
pub fn lag() -> Lag {
    STREAM
        .lock()
        .map(|s| Lag {
            late: s.late,
            dropped: s.dropped,
            clouds: s.cloud_frames,
        })
        .unwrap_or_default()
}

/// If this readable resource is a layer we're streaming and not yet captured
/// this frame, record a copy into the sim's command list `cmdlist`.
///
/// # Safety
/// `cmdlist` must be a valid, recording `ID3D12GraphicsCommandList`.
pub unsafe fn record_stream_layer(
    cmdlist: *mut c_void,
    resource: &ID3D12Resource,
    desc: &D3D12_RESOURCE_DESC,
    state_after_raw: u32,
) {
    // A copy of ours putting its texture back, not the sim making one
    // readable: it is no layer, and no step of the cloud group either.
    if crate::capture::own_barrier() {
        return;
    }
    let fmt = desc.Format.0 as u32;
    let (w, h) = (desc.Width as u32, desc.Height);

    // Phase 1 — classify + claim under a brief lock. Clone the existing buffer
    // (if any) so phase 2 can record without the lock.
    let (slot, li, existing) = {
        let Ok(mut st) = STREAM.lock() else { return };
        if !st.on || w != st.w || h != st.h {
            return;
        }
        // Stepped for every texture of this size, wanted or not.
        let cloud = cloud_layer(cmdlist as usize, fmt);
        let li = if fmt == DEPTH_FMT {
            L_DEPTH
        } else if fmt == st.color_fmt {
            // Once the cloud merge is redirected, colour is copied at the end of
            // that pass. An earlier readable transition is still the pre-cloud scene.
            if crate::cloud::color_owned_by_merge() {
                return;
            }
            let occ = st.color_seen;
            st.color_seen += 1;
            if occ != st.color_occ {
                return;
            }
            L_COLOR
        } else if let Some(li) = cloud {
            li
        } else {
            return;
        };
        let slot = st.cur;
        let idx = slot * NLAYERS + li;
        if st.claimed[idx] || st.rec[idx].is_some() {
            return;
        }
        st.claimed[idx] = true;
        (slot, li, st.bufs[idx].clone())
    };

    // Phase 2 — ensure a buffer, then record the copy lock-free.
    let idx = slot * NLAYERS + li;
    let role = ROLES[li];
    let result = unsafe {
        record_into(
            cmdlist,
            resource,
            desc,
            D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES,
            D3D12_RESOURCE_STATES(state_after_raw as i32),
            existing,
            role,
        )
    };

    // Phase 3 — store the result (or release the claim).
    let complete = {
        let Ok(mut st) = STREAM.lock() else { return };
        // The round may have rotated while we recorded; only store if still current.
        if st.cur != slot {
            st.claimed[idx] = false;
            return;
        }
        match result {
            Ok((buf, meta)) => {
                st.bufs[idx] = Some(buf);
                st.rec[idx] = Some(meta);
                slot_complete(&st, slot)
            }
            Err(_) => {
                st.claimed[idx] = false;
                false
            }
        }
    };
    // Lock released: the tick takes it again.
    if complete {
        crate::capture::tick();
    }
}

/// Whether `slot` holds depth and colour: a finished nose frame. (The
/// cloud pair is made readable before the cloud merge the colour is copied
/// after, so a frame that has it has it by then.) This is the
/// stream's frame boundary, in place of the `Present` hook that used to mark
/// it (`crate::hook`'s header): the copy that fills a slot ticks, the tick
/// rotates the ring, and the next frame's layers land in a fresh slot.
///
/// Consequences worth knowing: a slot that never fills (a colour source that
/// matches nothing) never rotates, which publishes nothing, as before; a
/// layer that goes readable again later in the same frame is taken as the
/// next slot's, so that layer then runs one frame behind the other; and
/// `color_occ` counts occurrences since the last filled slot, not since the
/// last present, so only occurrence 0 is exact off the cloud-merge path.
fn slot_complete(st: &StreamState, slot: usize) -> bool {
    (0..REQUIRED).all(|li| {
        st.rec
            .get(slot * NLAYERS + li)
            .is_some_and(|rec| rec.is_some())
    })
}

/// Record a copy of `resource` into `cmdlist`, reusing `existing` readback buffer
/// if present (else creating one). Returns the buffer (to cache) and metadata.
///
/// `state_now` is the state `subresource` (subresource 0, or every one) is
/// in at this point of the list; the copy leaves it there.
unsafe fn record_into(
    cmdlist: *mut c_void,
    resource: &ID3D12Resource,
    desc: &D3D12_RESOURCE_DESC,
    subresource: u32,
    state_now: D3D12_RESOURCE_STATES,
    existing: Option<Readback>,
    role: u32,
) -> Result<(Readback, RecMeta), String> {
    unsafe {
        let mut dev: Option<ID3D12Device> = None;
        resource
            .GetDevice(&mut dev)
            .map_err(|e| format!("GetDevice: {e}"))?;
        let device = dev.ok_or("resource has no device")?;
        let mut fp = D3D12_PLACED_SUBRESOURCE_FOOTPRINT::default();
        let mut row_bytes = 0u64;
        let mut total = 0u64;
        device.GetCopyableFootprints(
            desc,
            0,
            1,
            0,
            Some(&mut fp),
            None,
            Some(&mut row_bytes),
            Some(&mut total),
        );
        // `total` is what the copy writes into the read-back buffer (padded
        // rows; all ones when the texture cannot be copied at all), and the
        // tight rows are what goes into the video mapping. Past either end
        // the copy is an invalid command or the publish an overrun.
        if total > VIDEO_LAYER_BYTES as u64
            || row_bytes.saturating_mul(u64::from(desc.Height)) > VIDEO_LAYER_BYTES as u64
        {
            return Err("layer exceeds stream slot".into());
        }
        if !crate::device::alive(&device) {
            return Err("the device was removed".into());
        }
        let readback = match existing {
            Some(b) => b,
            None => Readback::create(&device, VIDEO_LAYER_BYTES as u64)?,
        };
        let meta = RecMeta {
            role,
            fmt: desc.Format.0 as u32,
            w: desc.Width as u32,
            h: desc.Height,
            row_pitch: fp.Footprint.RowPitch,
            row_bytes: row_bytes as u32,
        };
        // Until the copy below has run, the buffer says so.
        readback.mark_pending(meta.rows());
        let list =
            ID3D12GraphicsCommandList::from_raw_borrowed(&cmdlist).ok_or("null command list")?;

        // The last of these before a device removal names the copy the GPU
        // was given.
        hot!(
            "stream: copy role {role} {:#x} (fmt {}) from state {:#x} on list {:#x}",
            resource.as_raw() as usize,
            desc.Format.0,
            state_now.0,
            cmdlist as usize
        );
        barrier(
            list,
            resource,
            subresource,
            state_now,
            D3D12_RESOURCE_STATE_COPY_SOURCE,
        );
        let src = D3D12_TEXTURE_COPY_LOCATION {
            pResource: ManuallyDrop::new(Some(resource.clone())),
            Type: D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
            Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 {
                SubresourceIndex: 0,
            },
        };
        let dst = D3D12_TEXTURE_COPY_LOCATION {
            pResource: ManuallyDrop::new(Some(readback.resource().clone())),
            Type: D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT,
            Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 {
                PlacedFootprint: fp,
            },
        };
        list.CopyTextureRegion(&dst, 0, 0, 0, &src, None);
        drop(ManuallyDrop::into_inner(src.pResource));
        drop(ManuallyDrop::into_inner(dst.pResource));
        barrier(
            list,
            resource,
            subresource,
            D3D12_RESOURCE_STATE_COPY_SOURCE,
            state_now,
        );
        Ok((readback, meta))
    }
}

/// Record the nose colour the cloud merge just wrote. Replaces an earlier colour
/// copy in this frame's slot. The resource is still in `state_now`.
///
/// # Safety
/// `cmdlist` must be a valid, recording `ID3D12GraphicsCommandList`. `resource`
/// must be a live `ID3D12Resource`.
pub unsafe fn record_merged_color(
    cmdlist: *mut c_void,
    resource: usize,
    width: u32,
    height: u32,
    state_now: u32,
) -> bool {
    if cmdlist.is_null() || resource == 0 {
        return false;
    }
    let raw = resource as *mut c_void;
    let Some(res) = (unsafe { ID3D12Resource::from_raw_borrowed(&raw) }) else {
        return false;
    };
    let desc = unsafe { res.GetDesc() };
    if desc.Width as u32 != width || desc.Height != height {
        return false;
    }
    // The pass drew into mip 0, and that is all `state_now` is known for.
    // On a texture with more subresources only that one is transitioned;
    // on one without, naming all of them is the same thing, written the way
    // every other copy here writes it.
    let subresource = if desc.MipLevels <= 1 && desc.DepthOrArraySize <= 1 {
        D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES
    } else {
        0
    };
    let (slot, existing) = {
        let Ok(mut st) = STREAM.lock() else {
            return false;
        };
        if !st.on || width != st.w || height != st.h {
            return false;
        }
        let idx = st.cur * NLAYERS + L_COLOR;
        if st.claimed.get(idx).copied().unwrap_or(true) {
            return false;
        }
        st.claimed[idx] = true;
        st.rec[idx] = None;
        let existing = st.bufs.get(idx).and_then(|b| b.clone());
        (st.cur, existing)
    };
    let result = unsafe {
        record_into(
            cmdlist,
            res,
            &desc,
            subresource,
            D3D12_RESOURCE_STATES(state_now as i32),
            existing,
            ROLE_COLOR,
        )
    };
    let (stored, complete) = {
        let Ok(mut st) = STREAM.lock() else {
            return false;
        };
        let idx = slot * NLAYERS + L_COLOR;
        if st.cur != slot {
            if idx < st.claimed.len() {
                st.claimed[idx] = false;
            }
            return false;
        }
        match result {
            Ok((buf, meta)) => {
                if idx < st.bufs.len() {
                    st.bufs[idx] = Some(buf);
                    st.rec[idx] = Some(meta);
                    st.claimed[idx] = false;
                    (true, slot_complete(&st, slot))
                } else {
                    (false, false)
                }
            }
            Err(_) => {
                if idx < st.claimed.len() {
                    st.claimed[idx] = false;
                }
                (false, false)
            }
        }
    };
    // Lock released: the tick takes it again. See `slot_complete`.
    if complete {
        crate::capture::tick();
    }
    stored
}

/// Called once per frame tick (from `capture::tick`). Publishes the newest
/// recorded frame the GPU has finished, of those old enough to look at, then
/// rotates the ring to a fresh slot for the next frame's barriers.
pub unsafe fn stream_tick(frame: u64) {
    // Under the lock, only what to look at: the frames from `LATENCY` ticks
    // old to the oldest whose slot is still theirs, newest first, and none
    // older than what is already out. Reading their buffers is done after
    // releasing it, so barrier-hook threads are never blocked on the copy.
    let (run, video, mut waiting) = {
        let Ok(mut st) = STREAM.lock() else { return };
        if !st.on {
            return;
        }
        let waiting: Vec<(u64, Recorded)> = (LATENCY..RING as u64)
            .map_while(|age| frame.checked_sub(age))
            .take_while(|rf| st.newest.is_none_or(|newest| *rf > newest))
            .filter_map(|rf| Some((rf, st.recorded(rf)?)))
            .collect();
        // Rotate: this frame's barriers record into a fresh slot.
        let cur = (frame % RING as u64) as usize;
        st.cur = cur;
        st.frame_of[cur] = frame;
        for li in 0..NLAYERS {
            st.rec[cur * NLAYERS + li] = None;
            st.claimed[cur * NLAYERS + li] = false;
        }
        st.color_seen = 0;
        (st.run, st.video, waiting)
    };

    // The newest of them whose copies have all landed.
    let ready = waiting.iter().position(|(_, recorded)| {
        recorded
            .layers()
            // SAFETY: each buffer holds the copy its metadata describes.
            .all(|(buf, meta)| unsafe { buf.filled(meta.rows()) })
    });
    // The oldest one's slot is the next to be recorded into: this was its
    // last tick.
    let oldest = frame.checked_sub(RING as u64 - 1);
    let dropped = ready.is_none() && waiting.last().is_some_and(|(rf, _)| Some(*rf) == oldest);
    let late = ready.unwrap_or(waiting.len()) as u64;
    let published = ready.map(|at| waiting.swap_remove(at));
    let clouds_out = published
        .as_ref()
        .is_some_and(|(_, recorded)| unsafe { write_frame(video, recorded) });
    if published.is_none() && late == 0 {
        return;
    }
    let Ok(mut st) = STREAM.lock() else { return };
    if st.run != run {
        return;
    }
    st.late += late;
    st.dropped += u64::from(dropped);
    if let Some((rf, recorded)) = published {
        st.published += 1;
        st.newest = Some(rf);
        if matches!(recorded.clouds, Some((_, Some(_)))) && !st.near_cloud {
            st.near_cloud = true;
            event!("stream: the near cloud is streamed with the far one");
        }
        if clouds_out {
            st.cloud_frames += 1;
            if st.cloud_frames == 1 {
                event!(
                    "stream: cloud layers found (opacity and range go with each frame that has them)"
                );
            }
        }
    }
}

/// Whether `cloud` is laid out as the sim's cloud textures are: an
/// R16G16B16A16_FLOAT picture and an R16_FLOAT one, both `w` by `h` with
/// nothing in a row but its pixels.
fn cloud_shaped(cloud: &Cloud, w: u32, h: u32) -> bool {
    let (opacity, range) = (&cloud.opacity.1, &cloud.range.1);
    let sized = |m: &RecMeta, fmt: u32, pixel: usize| {
        m.w == w && m.h == h && m.fmt == fmt && m.row_bytes as usize == w as usize * pixel
    };
    sized(opacity, CLOUD_FMT, CLOUD_PIXEL_BYTES) && sized(range, CLOUD_RANGE_FMT, CLOUD_ALPHA_BYTES)
}

/// Strip the read-back row padding of each recorded layer and write one frame
/// into the next slot of the `VideoBlock`, then release it via `seq`: depth,
/// colour, and the cloud pair when the frame has clouds of the shape the
/// pair is made from. True when the pair went out with it.
///
/// The cloud textures go out as an opacity and a range, R16_FLOAT both: a
/// quarter of a cloud texture's bytes, the cloud's light being no use to a
/// thermal picture, and the near cloud folded into the far one
/// ([`merge_cloud_row`]).
unsafe fn write_frame(video: usize, frame: &Recorded) -> bool {
    if video == 0 {
        return false;
    }
    let clouds = frame.clouds.as_ref().filter(|(far, near)| {
        let (w, h) = (far.opacity.1.w, far.opacity.1.h);
        cloud_shaped(far, w, h) && near.as_ref().is_none_or(|near| cloud_shaped(near, w, h))
    });
    unsafe {
        let base = video as *mut VideoBlock;
        let seq = (*base).header.seq.load(Ordering::Relaxed);
        let wslot = (seq % VIDEO_SLOTS as u64) as usize;
        let dst = core::ptr::addr_of_mut!((*base).slots[wslot]) as *mut u8;
        let describe = |i: usize, role: u32, format: u32, (w, h): (u32, u32), rowb: usize| {
            let desc = VideoLayerDesc {
                role,
                format,
                width: w,
                height: h,
                byte_len: (rowb * h as usize) as u32,
                offset: (i * VIDEO_LAYER_BYTES) as u32,
            };
            // `i` is below `VIDEO_MAX_LAYERS` at every call.
            core::ptr::write(
                core::ptr::addr_of_mut!((*base).header.descs[wslot][i]),
                desc,
            );
        };
        for (i, (buf, meta)) in [&frame.depth, &frame.colour].into_iter().enumerate() {
            let rowb = meta.row_bytes as usize;
            for y in 0..meta.h as usize {
                buf.copy_row(meta.rows(), y, dst.add(i * VIDEO_LAYER_BYTES + y * rowb));
            }
            describe(i, meta.role, meta.fmt, (meta.w, meta.h), rowb);
        }
        let mut count = REQUIRED;
        if let Some((far, near)) = clouds {
            const ALPHA: (usize, usize, usize) =
                (CLOUD_PIXEL_BYTES, CLOUD_ALPHA_AT, CLOUD_ALPHA_BYTES);
            let size = (far.opacity.1.w, far.opacity.1.h);
            let rowb = size.0 as usize * CLOUD_ALPHA_BYTES;
            let (opacity_at, range_at) =
                (count * VIDEO_LAYER_BYTES, (count + 1) * VIDEO_LAYER_BYTES);
            // One row of each cloud's opacity and range, far then near.
            let mut rows = vec![0u8; 4 * rowb];
            for y in 0..size.1 as usize {
                let (opacity, range) =
                    (dst.add(opacity_at + y * rowb), dst.add(range_at + y * rowb));
                let Some(near) = near else {
                    far.opacity
                        .0
                        .copy_row_channel(far.opacity.1.rows(), y, ALPHA, opacity);
                    far.range.0.copy_row(far.range.1.rows(), y, range);
                    continue;
                };
                // Copied out of the read-back buffers first: those are not
                // memory to borrow.
                let row = rows.as_mut_ptr();
                for (at, cloud) in [far, near].into_iter().enumerate() {
                    let (o, r) = (&cloud.opacity, &cloud.range);
                    o.0.copy_row_channel(o.1.rows(), y, ALPHA, row.add(2 * at * rowb));
                    r.0.copy_row(r.1.rows(), y, row.add((2 * at + 1) * rowb));
                }
                let (far_rows, near_rows) = rows.split_at(2 * rowb);
                merge_cloud_row(
                    far_rows.split_at(rowb),
                    near_rows.split_at(rowb),
                    // SAFETY: a row of each published layer, inside the
                    // slot: `rowb` is no more than the far cloud's own
                    // rows, which `record_into` held to a layer's bytes.
                    core::slice::from_raw_parts_mut(opacity, rowb),
                    core::slice::from_raw_parts_mut(range, rowb),
                );
            }
            describe(count, ROLE_CLOUD, CLOUD_RANGE_FMT, size, rowb);
            describe(count + 1, ROLE_CLOUD_RANGE, CLOUD_RANGE_FMT, size, rowb);
            count += 2;
        }
        // Zero any unused descriptor slots for this frame.
        for i in count..infinity_viewports_protocol::VIDEO_MAX_LAYERS {
            core::ptr::write(
                core::ptr::addr_of_mut!((*base).header.descs[wslot][i]),
                VideoLayerDesc::ZERO,
            );
        }
        (*base)
            .header
            .layer_count
            .store(count as u32, Ordering::Relaxed);
        (*base).header.seq.store(seq + 1, Ordering::Release);
    }
    clouds.is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    const R8: u32 = 61;

    /// The layers taken from one thread's run of `(command list, format)`.
    fn taken(run: &[(usize, u32)]) -> Vec<Option<usize>> {
        CLOUD_GROUP.with(|g| g.set((0, 0)));
        run.iter()
            .map(|&(list, fmt)| cloud_layer(list, fmt))
            .collect()
    }

    /// The group as the sim makes it readable, and twice over as it does
    /// under cloud: the far cloud, the near cloud, and their ranges in the
    /// same order.
    #[test]
    fn the_cloud_group_gives_both_clouds_and_both_ranges() {
        let group = [
            (7, CLOUD_FMT),
            (7, CLOUD_FMT),
            (7, CLOUD_RANGE_FMT),
            (7, CLOUD_RANGE_FMT),
        ];
        let want = [
            Some(L_CLOUD),
            Some(L_CLOUD_NEAR),
            Some(L_CLOUD_RANGE),
            Some(L_CLOUD_NEAR_RANGE),
        ];
        assert_eq!(taken(&group), want);
        let twice: Vec<_> = group.iter().chain(&group).copied().collect();
        assert_eq!(taken(&twice), [want, want].concat());
    }

    /// The other R16_FLOAT pair of the stream's size follows two R8
    /// textures, not the cloud pair, and is not depth. Nor is a third
    /// R16_FLOAT after the group one of its ranges.
    #[test]
    fn an_r16_float_that_does_not_follow_the_cloud_pair_is_left() {
        let run = [(7, R8), (7, R8), (7, CLOUD_RANGE_FMT), (7, CLOUD_RANGE_FMT)];
        assert_eq!(taken(&run), [None; 4]);
        // One cloud texture is not the pair.
        assert_eq!(
            taken(&[(7, CLOUD_FMT), (7, CLOUD_RANGE_FMT)]),
            [Some(L_CLOUD), None]
        );
        let after = [
            (7, CLOUD_FMT),
            (7, CLOUD_FMT),
            (7, CLOUD_RANGE_FMT),
            (7, CLOUD_RANGE_FMT),
            (7, CLOUD_RANGE_FMT),
        ];
        assert_eq!(taken(&after)[4], None);
    }

    /// Anything between the group's textures, or another command list,
    /// ends it.
    #[test]
    fn a_broken_group_gives_no_range() {
        let other = [
            (7, CLOUD_FMT),
            (7, CLOUD_FMT),
            (7, R8),
            (7, CLOUD_RANGE_FMT),
        ];
        assert_eq!(
            taken(&other),
            [Some(L_CLOUD), Some(L_CLOUD_NEAR), None, None]
        );
        let list = [(7, CLOUD_FMT), (7, CLOUD_FMT), (8, CLOUD_RANGE_FMT)];
        assert_eq!(taken(&list), [Some(L_CLOUD), Some(L_CLOUD_NEAR), None]);
    }

    /// R16_FLOAT rows from numbers: the half floats used are exact.
    fn halves(values: &[f32]) -> Vec<u8> {
        let bits = |v: f32| match v {
            0.0 => 0x0000u16,
            0.25 => 0x3400,
            0.5 => 0x3800,
            1.0 => 0x3C00,
            100.0 => 0x5640,
            2000.0 => 0x67D0,
            -1.0 => 0xBC00,
            v if v.is_nan() => 0x7E00,
            v => panic!("no half float written down for {v}"),
        };
        values.iter().flat_map(|v| bits(*v).to_le_bytes()).collect()
    }

    /// Each pixel of the published pair is the more opaque cloud's, range
    /// and all: a near cloud the far texture has nothing of comes through
    /// whole, and a thin near one does not hide a thick far one.
    #[test]
    fn the_merged_cloud_is_the_more_opaque_of_the_two_with_its_range() {
        let far = (halves(&[0.0, 1.0, 0.5, 0.5]), halves(&[2000.0; 4]));
        let near = (halves(&[1.0, 0.25, 0.5, 0.0]), halves(&[100.0; 4]));
        let (mut opacity, mut range) = (vec![0xAAu8; 8], vec![0xAAu8; 8]);
        merge_cloud_row(
            (&far.0, &far.1),
            (&near.0, &near.1),
            &mut opacity,
            &mut range,
        );
        assert_eq!(opacity, halves(&[1.0, 1.0, 0.5, 0.5]));
        assert_eq!(range, halves(&[100.0, 2000.0, 2000.0, 2000.0]));
    }

    /// An opacity that is no number, or below nothing, is no cloud: it
    /// neither wins the pixel nor goes out.
    #[test]
    fn an_opacity_that_is_not_one_is_no_cloud() {
        let far = (halves(&[0.25, f32::NAN]), halves(&[2000.0; 2]));
        let near = (halves(&[f32::NAN, -1.0]), halves(&[100.0; 2]));
        let (mut opacity, mut range) = (vec![0u8; 4], vec![0u8; 4]);
        merge_cloud_row(
            (&far.0, &far.1),
            (&near.0, &near.1),
            &mut opacity,
            &mut range,
        );
        assert_eq!(opacity, halves(&[0.25, 0.0]));
        assert_eq!(range, halves(&[2000.0, 2000.0]));
    }
}
