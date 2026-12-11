// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

pub mod capture;
pub mod cloud;
pub mod device;
pub mod hook;
pub mod stream;

/// The GPU capture subsystem. Holds the hook state.
pub struct Capturer {
    installed: bool,
}

impl Capturer {
    pub fn new() -> Capturer {
        Capturer { installed: false }
    }

    /// Install the D3D12 vtable-slot hooks, including the cloud-merge
    /// redirect (`CreateRenderTargetView`, `Reset`, `OMSetRenderTargets`).
    /// Only slot swaps, never byte patches, and no DXGI object is created
    /// (`hook`'s header). Returns a description of what was hooked, or a
    /// reason string on failure. `step` hears each call before it is made
    /// (see [`hook::install_hooks`]).
    pub fn install(&mut self, step: &mut dyn FnMut(&str)) -> Result<String, String> {
        let desc = hook::install_hooks(step)?;
        self.installed = hook::is_installed();
        Ok(desc)
    }

    pub fn is_installed(&self) -> bool {
        self.installed
    }

    /// Restore every hooked vtable slot to the sim's originals and mark the hooks
    /// uninstalled. Call `stop_stream` first. Before unloading the module,
    /// see [`hook::uninstall_hooks`] for what has to hold. Reinstallable
    /// afterwards via `install`.
    pub fn uninstall(&mut self) -> hook::Restored {
        let restored = hook::uninstall_hooks();
        self.installed = hook::is_installed();
        restored
    }

    /// Sim threads still inside a resource-creation hook
    /// ([`hook::creations_in_flight`]).
    pub fn creations_in_flight(&self) -> usize {
        hook::creations_in_flight()
    }

    /// Why the sim's D3D12 device was removed, once it has been: the
    /// `HRESULT` and its name. See [`device`].
    pub fn device_removed(&self) -> Option<(i32, &'static str)> {
        device::removed_reason().map(|reason| (reason, device::reason_name(reason)))
    }

    /// Frame ticks so far: nose frames the stream has completed, plus the
    /// service thread's ticks during a scan (diagnostics).
    pub fn frames_ticked(&self) -> u64 {
        capture::frames_ticked()
    }

    /// What the sim made shader-readable since the last call while the
    /// stream ran, busiest first: the diagnosis for a stream that ticks no
    /// frames. See [`stream::note_candidate`].
    pub fn take_stream_candidates(&self) -> Vec<stream::Candidate> {
        stream::take_candidates()
    }

    /// The service thread's turn to pace a layer scan when no stream is
    /// running. Call every service loop; see [`capture::idle_tick`].
    pub fn idle_tick(&self) {
        capture::idle_tick();
    }

    /// The distinct render-target / depth-stencil resources seen at creation or
    /// via live barriers — our in-process capture of the render-target signatures.
    pub fn rt_inventory(&self) -> Vec<hook::RtEntry> {
        hook::rt_inventory()
    }

    /// `ResourceBarrier` calls observed (0 ⇒ sim uses a path we don't hook yet).
    pub fn resource_barrier_calls(&self) -> u64 {
        hook::resource_barrier_calls()
    }

    /// Request a one-shot scan of every readable render target at `width`×
    /// `height` in one frame — a diagnostic for identifying which resources of a
    /// viewport (e.g. the nose's 1024×576 set) carry colour / normals / material.
    pub fn request_layer_scan(&self, path: String, width: u32, height: u32) {
        capture::request_layer_scan(path, width, height);
    }

    /// Start continuous streaming of a viewport (depth + a selected colour RT)
    /// into the `VideoBlock` at `video_ptr`, for the live tuner. The mapping must
    /// outlive the stream.
    pub fn start_stream(&self, video_ptr: usize, width: u32, height: u32) {
        stream::start_stream(video_ptr, width, height);
    }

    /// Stop the continuous stream.
    pub fn stop_stream(&self) {
        stream::stop_stream();
    }

    /// Select which colour RT the stream copies (DXGI format + occurrence).
    pub fn set_stream_color_source(&self, format: u32, occurrence: u32) {
        stream::set_color_source(format, occurrence);
    }

    /// Whether the continuous stream is running.
    pub fn stream_active(&self) -> bool {
        stream::stream_active()
    }

    /// Frames the stream has published (diagnostics).
    pub fn stream_published_frames(&self) -> u64 {
        stream::published_frames()
    }

    /// How the sim's GPU has kept up with the stream ([`stream::Lag`]).
    pub fn stream_lag(&self) -> stream::Lag {
        stream::lag()
    }

    /// Lets go of the references held on the sim's textures and devices
    /// ([`cloud::release`]). For an unload: only once the hooks are out
    /// ([`Self::uninstall`]) and no call is inside one.
    pub fn release_sim_objects(&mut self) {
        cloud::release();
    }

    /// Take the last layer scan's result message, if ready.
    pub fn take_dump_result(&self) -> Option<String> {
        capture::take_result()
    }
}

impl Default for Capturer {
    fn default() -> Self {
        Self::new()
    }
}
