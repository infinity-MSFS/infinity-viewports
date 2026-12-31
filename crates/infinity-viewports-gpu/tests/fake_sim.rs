// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! The GPU hooks against a stand-in for the sim's renderer.
//!
//! No sim runs on a build machine, and these hooks are the part of the
//! bridge that can take the sim's D3D12 device down with them. So this test
//! renders the few things the hooks look for (a nose-sized depth going
//! shader-readable, the scene colour bound, the three-target cloud merge
//! bound right after it) on the software adapter, with the hooks installed
//! in this process, and checks what a flight would otherwise have to:
//!
//! - every frame that reaches the video block is one frame's depth and that
//!   same frame's colour, whole, and the colour is what the cloud pass drew
//!   (the redirect put it on the scene colour);
//! - the D3D12 debug layer has no error to report about a command the hooks
//!   recorded on the renderer's lists, where it is installed (Windows'
//!   optional "Graphics Tools");
//! - the device is still there after the view was recreated, the stream
//!   stopped (in the middle of a cloud pass) and started, a layer scan run,
//!   and the hooks taken out and put back, all while a second thread renders
//!   and creates resources through the same vtables;
//! - a frame or a scan the GPU has not run yet is not published: the queue
//!   is made to wait while the renderer goes on recording, as a sim whose
//!   GPU is behind does;
//! - what the hooks keep of the renderer's (its freed textures, its device)
//!   is let go: when the texture is freed, and all of it for an unload.
//!
//! One test: the hooks are process-wide.

#![cfg(windows)]

use std::alloc::{Layout, alloc_zeroed, dealloc};
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use infinity_viewports_gpu::{Capturer, cloud, hook, stream};
use infinity_viewports_protocol::{VIDEO_LAYER_BYTES, VIDEO_SLOTS, VideoBlock};
use windows::Win32::Foundation::RECT;
use windows::Win32::Graphics::Direct3D::Fxc::D3DCompile;
use windows::Win32::Graphics::Direct3D::{
    D3D_FEATURE_LEVEL_11_0, D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST, ID3DBlob,
};
use windows::Win32::Graphics::Direct3D12::*;
use windows::Win32::Graphics::Dxgi::Common::{
    DXGI_FORMAT, DXGI_FORMAT_R8_SNORM, DXGI_FORMAT_R8_UNORM, DXGI_FORMAT_R11G11B10_FLOAT,
    DXGI_FORMAT_R32_FLOAT, DXGI_FORMAT_UNKNOWN, DXGI_SAMPLE_DESC,
};
use windows::Win32::Graphics::Dxgi::{CreateDXGIFactory1, IDXGIAdapter, IDXGIFactory4};
use windows::core::{Interface, PCSTR, s};

const NOSE_W: u32 = 1024;
const NOSE_H: u32 = 576;
const PIXELS: usize = (NOSE_W * NOSE_H) as usize;
const DEPTH: DXGI_FORMAT = DXGI_FORMAT_R32_FLOAT;
const COLOUR: DXGI_FORMAT = DXGI_FORMAT_R11G11B10_FLOAT;
const ALL: u32 = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
const TARGET: D3D12_RESOURCE_STATES = D3D12_RESOURCE_STATE_RENDER_TARGET;
const READABLE: D3D12_RESOURCE_STATES = D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE;

/// How many values a frame's number cycles through ([`value_of`]).
const VALUES: u64 = 16;

/// A full-screen triangle that writes one value to the colour target of a
/// three-target bind: the cloud merge's draw.
const SHADERS: &str = r"
cbuffer Frame : register(b0) { float value; };
float4 vs(uint id : SV_VertexID) : SV_Position {
    return float4(id == 1 ? 3.0 : -1.0, id == 2 ? 3.0 : -1.0, 0.0, 1.0);
}
struct Merge {
    float4 colour : SV_Target0;
    float4 a : SV_Target1;
    float4 b : SV_Target2;
};
Merge ps() {
    Merge m;
    m.colour = float4(value, value, value, 1.0);
    m.a = 0.5;
    m.b = 0.5;
    return m;
}
";

/// The exponent frame `frame` draws with: its depth is cleared to
/// `2^exponent` and its cloud pass draws that same value. A power of two is
/// exact in both layers' formats, so a published frame says which frame it
/// is, in both layers.
fn exponent_of(frame: u64) -> i32 {
    (frame % VALUES) as i32 - 8
}

fn value_of(frame: u64) -> f32 {
    2f32.powi(exponent_of(frame))
}

/// `2^exponent` in all three channels of an R11G11B10_FLOAT pixel: each
/// channel is a 5-bit exponent (biased by 15) above its mantissa bits.
fn packed(exponent: i32) -> u32 {
    let e = (exponent + 15) as u32;
    e << 6 | e << 17 | e << 27
}

/// The device and what every recorder shares.
struct Gpu {
    device: ID3D12Device,
    queue: ID3D12CommandQueue,
    root: ID3D12RootSignature,
    pso: ID3D12PipelineState,
    rtv_step: usize,
    /// What the queue is made to wait on ([`Gpu::hold`]), and how many
    /// times it has been.
    gate: ID3D12Fence,
    holds: AtomicU64,
    /// Whether the debug layer is watching.
    debug: bool,
    /// Whether a 4x multisampled depth-format texture can be made.
    msaa: bool,
}

impl Gpu {
    unsafe fn new() -> Gpu {
        unsafe {
            // Before any device: the layer wraps the devices made after it.
            let mut layer: Option<ID3D12Debug> = None;
            let debug = D3D12GetDebugInterface(&mut layer).is_ok() && layer.is_some();
            if let Some(layer) = &layer {
                layer.EnableDebugLayer();
            }
            let factory: IDXGIFactory4 = CreateDXGIFactory1().expect("CreateDXGIFactory1");
            let adapter: IDXGIAdapter = factory.EnumWarpAdapter().expect("the software adapter");
            let mut device: Option<ID3D12Device> = None;
            D3D12CreateDevice(&adapter, D3D_FEATURE_LEVEL_11_0, &mut device)
                .expect("D3D12CreateDevice");
            let device = device.expect("a device");
            if debug {
                // Only errors are kept: the queue is short, and warnings
                // about this renderer's own habits would push them out.
                let info: ID3D12InfoQueue = device.cast().expect("the debug layer's queue");
                let mut quiet = [
                    D3D12_MESSAGE_SEVERITY_WARNING,
                    D3D12_MESSAGE_SEVERITY_INFO,
                    D3D12_MESSAGE_SEVERITY_MESSAGE,
                ];
                let filter = D3D12_INFO_QUEUE_FILTER {
                    DenyList: D3D12_INFO_QUEUE_FILTER_DESC {
                        NumSeverities: quiet.len() as u32,
                        pSeverityList: quiet.as_mut_ptr(),
                        ..Default::default()
                    },
                    ..Default::default()
                };
                info.PushStorageFilter(&filter).expect("PushStorageFilter");
            }
            let queue: ID3D12CommandQueue = device
                .CreateCommandQueue(&D3D12_COMMAND_QUEUE_DESC {
                    Type: D3D12_COMMAND_LIST_TYPE_DIRECT,
                    ..Default::default()
                })
                .expect("CreateCommandQueue");

            let param = D3D12_ROOT_PARAMETER {
                ParameterType: D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS,
                Anonymous: D3D12_ROOT_PARAMETER_0 {
                    Constants: D3D12_ROOT_CONSTANTS {
                        ShaderRegister: 0,
                        RegisterSpace: 0,
                        Num32BitValues: 1,
                    },
                },
                ShaderVisibility: D3D12_SHADER_VISIBILITY_PIXEL,
            };
            let mut blob: Option<ID3DBlob> = None;
            D3D12SerializeRootSignature(
                &D3D12_ROOT_SIGNATURE_DESC {
                    NumParameters: 1,
                    pParameters: &param,
                    ..Default::default()
                },
                D3D_ROOT_SIGNATURE_VERSION_1,
                &mut blob,
                None,
            )
            .expect("D3D12SerializeRootSignature");
            let blob = blob.expect("a root signature");
            let root: ID3D12RootSignature = device
                .CreateRootSignature(0, bytes(&blob))
                .expect("CreateRootSignature");

            let vs = compile(s!("vs"), s!("vs_5_0"));
            let ps = compile(s!("ps"), s!("ps_5_0"));
            let mut blend = D3D12_BLEND_DESC {
                IndependentBlendEnable: true.into(),
                ..Default::default()
            };
            let mut formats = [DXGI_FORMAT_UNKNOWN; 8];
            for (i, format) in [COLOUR, DXGI_FORMAT_R8_SNORM, DXGI_FORMAT_R8_UNORM]
                .into_iter()
                .enumerate()
            {
                blend.RenderTarget[i].RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL.0 as u8;
                formats[i] = format;
            }
            let pso: ID3D12PipelineState = device
                .CreateGraphicsPipelineState(&D3D12_GRAPHICS_PIPELINE_STATE_DESC {
                    // Borrowed for the call: not a counted reference.
                    pRootSignature: std::mem::transmute_copy(&root),
                    VS: bytecode(&vs),
                    PS: bytecode(&ps),
                    BlendState: blend,
                    SampleMask: u32::MAX,
                    RasterizerState: D3D12_RASTERIZER_DESC {
                        FillMode: D3D12_FILL_MODE_SOLID,
                        CullMode: D3D12_CULL_MODE_NONE,
                        ..Default::default()
                    },
                    PrimitiveTopologyType: D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
                    NumRenderTargets: 3,
                    RTVFormats: formats,
                    SampleDesc: DXGI_SAMPLE_DESC {
                        Count: 1,
                        Quality: 0,
                    },
                    ..Default::default()
                })
                .expect("CreateGraphicsPipelineState");

            let mut levels = D3D12_FEATURE_DATA_MULTISAMPLE_QUALITY_LEVELS {
                Format: DEPTH,
                SampleCount: 4,
                ..Default::default()
            };
            let msaa = device
                .CheckFeatureSupport(
                    D3D12_FEATURE_MULTISAMPLE_QUALITY_LEVELS,
                    (&raw mut levels).cast(),
                    size_of_val(&levels) as u32,
                )
                .is_ok()
                && levels.NumQualityLevels > 0;
            let rtv_step =
                device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV) as usize;
            let gate: ID3D12Fence = device
                .CreateFence(0, D3D12_FENCE_FLAG_NONE)
                .expect("CreateFence");
            Gpu {
                device,
                queue,
                root,
                pso,
                rtv_step,
                gate,
                holds: AtomicU64::new(0),
                debug,
                msaa,
            }
        }
    }

    /// Makes the GPU fall behind: nothing submitted from here on runs until
    /// the returned value is dropped.
    unsafe fn hold(&self) -> Hold<'_> {
        let until = self.holds.fetch_add(1, Ordering::AcqRel) + 1;
        unsafe { self.queue.Wait(&self.gate, until).expect("Wait") };
        Hold {
            gate: &self.gate,
            until,
        }
    }

    /// A render target, in the render-target state.
    unsafe fn texture(
        &self,
        width: u32,
        height: u32,
        format: DXGI_FORMAT,
        mips: u16,
        samples: u32,
    ) -> ID3D12Resource {
        unsafe { target(&self.device, width, height, format, mips, samples) }
    }

    /// A heap of `count` render-target descriptors, and their handles.
    unsafe fn views(&self, count: u32) -> (ID3D12DescriptorHeap, Vec<D3D12_CPU_DESCRIPTOR_HANDLE>) {
        unsafe {
            let heap: ID3D12DescriptorHeap = self
                .device
                .CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                    Type: D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
                    NumDescriptors: count,
                    ..Default::default()
                })
                .expect("CreateDescriptorHeap");
            let base = heap.GetCPUDescriptorHandleForHeapStart();
            let handles = (0..count as usize)
                .map(|i| D3D12_CPU_DESCRIPTOR_HANDLE {
                    ptr: base.ptr + i * self.rtv_step,
                })
                .collect();
            (heap, handles)
        }
    }

    /// What the debug layer objected to since the last call.
    unsafe fn errors(&self) -> Vec<String> {
        let Ok(info) = self.device.cast::<ID3D12InfoQueue>() else {
            return Vec::new();
        };
        let mut errors = Vec::new();
        unsafe {
            for i in 0..info.GetNumStoredMessages() {
                let mut len = 0usize;
                let _ = info.GetMessage(i, None, &mut len);
                // The message is a header followed by its text.
                let mut buf = vec![0u64; len.div_ceil(8).max(1)];
                let message = buf.as_mut_ptr().cast::<D3D12_MESSAGE>();
                if info.GetMessage(i, Some(message), &mut len).is_err() {
                    continue;
                }
                let text = std::slice::from_raw_parts(
                    (*message).pDescription,
                    (*message).DescriptionByteLength.saturating_sub(1),
                );
                errors.push(String::from_utf8_lossy(text).into_owned());
            }
            info.ClearStoredMessages();
        }
        errors
    }
}

/// The GPU held back ([`Gpu::hold`]). Dropping it lets the GPU go on, also
/// when a failed check unwinds past it: a thread waiting on the queue would
/// otherwise wait for ever.
struct Hold<'a> {
    gate: &'a ID3D12Fence,
    until: u64,
}

impl Drop for Hold<'_> {
    fn drop(&mut self) {
        unsafe {
            let _ = self.gate.Signal(self.until);
        }
    }
}

/// A device that is not the renderer's, with a nose-sized cloud-format view
/// made on it: what an overlay with a device of its own could do, before
/// the sim's view exists. The hooks see every device in the process.
struct Stranger {
    _device: ID3D12Device,
    _heap: ID3D12DescriptorHeap,
    texture: Option<ID3D12Resource>,
}

impl Stranger {
    unsafe fn new() -> Stranger {
        unsafe {
            let factory: IDXGIFactory4 = CreateDXGIFactory1().expect("CreateDXGIFactory1");
            let adapter: IDXGIAdapter = factory.EnumWarpAdapter().expect("the software adapter");
            let mut device: Option<ID3D12Device> = None;
            D3D12CreateDevice(&adapter, D3D_FEATURE_LEVEL_11_0, &mut device)
                .expect("D3D12CreateDevice");
            let device = device.expect("a second device");
            let heap: ID3D12DescriptorHeap = device
                .CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                    Type: D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
                    NumDescriptors: 1,
                    ..Default::default()
                })
                .expect("CreateDescriptorHeap");
            let texture = nose_sized(&device, COLOUR, 1, 1);
            device.CreateRenderTargetView(
                &texture,
                None,
                heap.GetCPUDescriptorHandleForHeapStart(),
            );
            Stranger {
                _device: device,
                _heap: heap,
                texture: Some(texture),
            }
        }
    }
}

/// A render target on `device`, in the render-target state.
unsafe fn target(
    device: &ID3D12Device,
    width: u32,
    height: u32,
    format: DXGI_FORMAT,
    mips: u16,
    samples: u32,
) -> ID3D12Resource {
    let desc = D3D12_RESOURCE_DESC {
        Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
        Width: u64::from(width),
        Height: height,
        DepthOrArraySize: 1,
        MipLevels: mips,
        Format: format,
        SampleDesc: DXGI_SAMPLE_DESC {
            Count: samples,
            Quality: 0,
        },
        Flags: D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,
        ..Default::default()
    };
    let heap = D3D12_HEAP_PROPERTIES {
        Type: D3D12_HEAP_TYPE_DEFAULT,
        ..Default::default()
    };
    let mut texture: Option<ID3D12Resource> = None;
    unsafe {
        device
            .CreateCommittedResource(
                &heap,
                D3D12_HEAP_FLAG_NONE,
                &desc,
                TARGET,
                None,
                &mut texture,
            )
            .expect("CreateCommittedResource");
    }
    texture.expect("a texture")
}

unsafe fn nose_sized(
    device: &ID3D12Device,
    format: DXGI_FORMAT,
    mips: u16,
    samples: u32,
) -> ID3D12Resource {
    unsafe { target(device, NOSE_W, NOSE_H, format, mips, samples) }
}

unsafe fn bytes(blob: &ID3DBlob) -> &[u8] {
    unsafe { std::slice::from_raw_parts(blob.GetBufferPointer().cast(), blob.GetBufferSize()) }
}

unsafe fn bytecode(blob: &ID3DBlob) -> D3D12_SHADER_BYTECODE {
    unsafe {
        D3D12_SHADER_BYTECODE {
            pShaderBytecode: blob.GetBufferPointer(),
            BytecodeLength: blob.GetBufferSize(),
        }
    }
}

unsafe fn compile(entry: PCSTR, target: PCSTR) -> ID3DBlob {
    let mut code: Option<ID3DBlob> = None;
    let mut errors: Option<ID3DBlob> = None;
    let compiled = unsafe {
        D3DCompile(
            SHADERS.as_ptr().cast(),
            SHADERS.len(),
            PCSTR::null(),
            None,
            None,
            entry,
            target,
            0,
            0,
            &mut code,
            Some(&mut errors),
        )
    };
    if let Err(err) = compiled {
        let why = errors
            .map(|blob| String::from_utf8_lossy(unsafe { bytes(&blob) }).into_owned())
            .unwrap_or_default();
        panic!("D3DCompile: {err} {why}");
    }
    code.expect("shader code")
}

/// Frames a recorder can have waiting on a held GPU at once.
const HELD_FRAMES: usize = 8;

/// One thread's command list, and the fence it waits on.
struct Recorder {
    alloc: ID3D12CommandAllocator,
    /// An allocator each for the frames recorded while the GPU is held:
    /// one cannot be reset before the GPU has run what was recorded in it.
    spare: Vec<ID3D12CommandAllocator>,
    /// Recording for a held GPU ([`Gpu::hold`]): how many frames so far.
    /// Their submits do not wait.
    held: Option<usize>,
    list: ID3D12GraphicsCommandList,
    fence: ID3D12Fence,
    submitted: u64,
}

impl Recorder {
    unsafe fn new(gpu: &Gpu) -> Recorder {
        unsafe {
            let alloc: ID3D12CommandAllocator = gpu
                .device
                .CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT)
                .expect("CreateCommandAllocator");
            let list: ID3D12GraphicsCommandList = gpu
                .device
                .CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, &alloc, None)
                .expect("CreateCommandList");
            list.Close().expect("Close");
            let fence: ID3D12Fence = gpu
                .device
                .CreateFence(0, D3D12_FENCE_FLAG_NONE)
                .expect("CreateFence");
            let spare = (0..HELD_FRAMES)
                .map(|_| {
                    gpu.device
                        .CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT)
                        .expect("CreateCommandAllocator")
                })
                .collect();
            Recorder {
                alloc,
                spare,
                held: None,
                list,
                fence,
                submitted: 0,
            }
        }
    }

    unsafe fn begin(&self) {
        let alloc = match self.held {
            Some(frames) => &self.spare[frames],
            None => &self.alloc,
        };
        unsafe {
            alloc.Reset().expect("allocator Reset");
            self.list.Reset(alloc, None).expect("list Reset");
        }
    }

    /// Closes the list, runs it, and waits until the GPU is done with it.
    /// A removed device completes every fence, so this returns then too.
    /// For a held GPU it only queues the list.
    unsafe fn submit(&mut self, gpu: &Gpu) {
        unsafe {
            self.list.Close().expect("Close");
            let list: ID3D12CommandList = self.list.cast().expect("a command list");
            gpu.queue.ExecuteCommandLists(&[Some(list)]);
            match &mut self.held {
                Some(frames) => *frames += 1,
                None => self.wait(gpu),
            }
        }
    }

    /// Waits until the GPU has run everything submitted so far.
    unsafe fn wait(&mut self, gpu: &Gpu) {
        unsafe {
            self.submitted += 1;
            gpu.queue
                .Signal(&self.fence, self.submitted)
                .expect("Signal");
            while self.fence.GetCompletedValue() < self.submitted {
                std::thread::yield_now();
            }
        }
    }
}

unsafe fn transition(
    list: &ID3D12GraphicsCommandList,
    texture: &ID3D12Resource,
    subresource: u32,
    before: D3D12_RESOURCE_STATES,
    after: D3D12_RESOURCE_STATES,
) {
    let barrier = D3D12_RESOURCE_BARRIER {
        Type: D3D12_RESOURCE_BARRIER_TYPE_TRANSITION,
        Flags: D3D12_RESOURCE_BARRIER_FLAG_NONE,
        Anonymous: D3D12_RESOURCE_BARRIER_0 {
            Transition: std::mem::ManuallyDrop::new(D3D12_RESOURCE_TRANSITION_BARRIER {
                // Borrowed for the call: not a counted reference.
                pResource: unsafe { std::mem::transmute_copy(texture) },
                Subresource: subresource,
                StateBefore: before,
                StateAfter: after,
            }),
        },
    };
    unsafe { list.ResourceBarrier(&[barrier]) };
}

/// The cloud merge's draw: `value` over the whole of whatever is bound.
unsafe fn draw(gpu: &Gpu, list: &ID3D12GraphicsCommandList, value: f32) {
    unsafe {
        list.SetGraphicsRootSignature(&gpu.root);
        list.SetPipelineState(&gpu.pso);
        list.SetGraphicsRoot32BitConstants(0, 1, (&raw const value).cast::<c_void>(), 0);
        list.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        list.RSSetViewports(&[D3D12_VIEWPORT {
            Width: NOSE_W as f32,
            Height: NOSE_H as f32,
            MaxDepth: 1.0,
            ..Default::default()
        }]);
        list.RSSetScissorRects(&[RECT {
            left: 0,
            top: 0,
            right: NOSE_W as i32,
            bottom: NOSE_H as i32,
        }]);
        list.DrawInstanced(3, 1, 0, 0);
    }
}

/// Where the nose view's render-target views live. The sim reuses a
/// descriptor for the next view it makes, so these stay put while the
/// textures behind them come and go.
struct NoseViews {
    _heap: ID3D12DescriptorHeap,
    depth: D3D12_CPU_DESCRIPTOR_HANDLE,
    scene: D3D12_CPU_DESCRIPTOR_HANDLE,
    /// Cloud colour, R8_SNORM, R8_UNORM: next to each other in the heap.
    merge: [D3D12_CPU_DESCRIPTOR_HANDLE; 3],
}

impl NoseViews {
    unsafe fn new(gpu: &Gpu) -> NoseViews {
        let (heap, at) = unsafe { gpu.views(5) };
        NoseViews {
            _heap: heap,
            depth: at[0],
            scene: at[1],
            merge: [at[2], at[3], at[4]],
        }
    }
}

/// The textures of one nose view.
struct Nose {
    depth: ID3D12Resource,
    scene: ID3D12Resource,
    /// The merge's own colour target, which nothing reads, and its two
    /// companions.
    _merge: [ID3D12Resource; 3],
    /// Nose-sized and in the depth's format, but nothing the stream may
    /// copy: one multisampled, one with a second mip.
    multisampled: Option<ID3D12Resource>,
    mipped: ID3D12Resource,
}

impl Nose {
    unsafe fn new(gpu: &Gpu, views: &NoseViews) -> Nose {
        unsafe {
            let nose = |format| gpu.texture(NOSE_W, NOSE_H, format, 1, 1);
            let depth = nose(DEPTH);
            let scene = nose(COLOUR);
            let merge = [
                nose(COLOUR),
                nose(DXGI_FORMAT_R8_SNORM),
                nose(DXGI_FORMAT_R8_UNORM),
            ];
            gpu.device.CreateRenderTargetView(&depth, None, views.depth);
            gpu.device.CreateRenderTargetView(&scene, None, views.scene);
            for (texture, view) in merge.iter().zip(views.merge) {
                gpu.device.CreateRenderTargetView(texture, None, view);
            }
            Nose {
                depth,
                scene,
                _merge: merge,
                multisampled: gpu.msaa.then(|| gpu.texture(NOSE_W, NOSE_H, DEPTH, 1, 4)),
                mipped: gpu.texture(NOSE_W, NOSE_H, DEPTH, 2, 1),
            }
        }
    }
}

/// Where in a frame the bridge's thread may cut in. It starts and stops
/// streams and scans when the host says so, not between the renderer's
/// frames, and the hooks wake or go idle under a list that is part-way
/// through its recording.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Point {
    /// The frame's list has been reset and nothing is recorded on it yet.
    Reset,
    /// The cloud pass has drawn and not yet ended.
    MidPass,
}

/// One frame of the nose view, as the sim's renderer orders it. `cut_in`
/// is the bridge's thread, called at each [`Point`].
unsafe fn nose_frame(
    gpu: &Gpu,
    rec: &mut Recorder,
    nose: &Nose,
    views: &NoseViews,
    frame: u64,
    cut_in: &dyn Fn(Point),
) {
    let value = value_of(frame);
    unsafe {
        rec.begin();
        let list = &rec.list;
        cut_in(Point::Reset);

        // Depth-format textures going readable that are not the depth.
        if let Some(multisampled) = &nose.multisampled {
            transition(list, multisampled, ALL, TARGET, READABLE);
            transition(list, multisampled, ALL, READABLE, TARGET);
        }
        transition(list, &nose.mipped, 0, TARGET, READABLE);
        transition(list, &nose.mipped, 0, READABLE, TARGET);

        // The depth, readable once the scene has drawn.
        list.ClearRenderTargetView(views.depth, &[value, 0.0, 0.0, 0.0], None);
        transition(list, &nose.depth, ALL, TARGET, READABLE);

        // The scene colour, then the cloud merge straight after it: by one
        // handle to the three descriptors, or by three handles.
        list.OMSetRenderTargets(1, Some(&views.scene), false, None);
        list.ClearRenderTargetView(views.scene, &[0.0; 4], None);
        if frame.is_multiple_of(2) {
            list.OMSetRenderTargets(3, Some(&views.merge[0]), true, None);
        } else {
            list.OMSetRenderTargets(3, Some(views.merge.as_ptr()), false, None);
        }
        draw(gpu, list, value);
        cut_in(Point::MidPass);

        // The three ways the pass ends: the next bind, the colour leaving
        // the render-target state, or the list closing.
        match frame % 3 {
            0 => list.OMSetRenderTargets(1, Some(&views.merge[2]), false, None),
            1 => {
                transition(list, &nose.scene, ALL, TARGET, READABLE);
                transition(list, &nose.scene, ALL, READABLE, TARGET);
            }
            _ => {}
        }
        transition(list, &nose.depth, ALL, READABLE, TARGET);
        rec.submit(gpu);
    }
}

/// The sim's other render threads: a second view whose merge draws on its
/// own scene colour (as the main view's does), a depth of another size
/// going readable, and a resource and a view made and dropped every frame.
unsafe fn other_view(gpu: &Gpu, stop: &AtomicBool) {
    unsafe {
        let mut rec = Recorder::new(gpu);
        let (_heap, at) = gpu.views(4);
        let scene = gpu.texture(NOSE_W, NOSE_H, COLOUR, 1, 1);
        let snorm = gpu.texture(NOSE_W, NOSE_H, DXGI_FORMAT_R8_SNORM, 1, 1);
        let unorm = gpu.texture(NOSE_W, NOSE_H, DXGI_FORMAT_R8_UNORM, 1, 1);
        let depth = gpu.texture(1920, 1080, DEPTH, 1, 1);
        for (texture, view) in [&scene, &snorm, &unorm].into_iter().zip(&at) {
            gpu.device.CreateRenderTargetView(texture, None, *view);
        }
        let mut frame = 0u64;
        while !stop.load(Ordering::Acquire) {
            let scratch = gpu.texture(256, 256, COLOUR, 1, 1);
            gpu.device.CreateRenderTargetView(&scratch, None, at[3]);
            rec.begin();
            let list = &rec.list;
            transition(list, &depth, ALL, TARGET, READABLE);
            transition(list, &depth, ALL, READABLE, TARGET);
            list.OMSetRenderTargets(1, Some(&at[0]), false, None);
            list.OMSetRenderTargets(3, Some(&at[0]), true, None);
            draw(gpu, list, value_of(frame));
            rec.submit(gpu);
            frame += 1;
        }
    }
}

/// The video block the stream publishes into, as the bridge maps it.
struct Video(*mut VideoBlock);

impl Video {
    fn new() -> Video {
        let block = unsafe { alloc_zeroed(Layout::new::<VideoBlock>()) };
        assert!(!block.is_null(), "no memory for the video block");
        Video(block.cast())
    }

    fn seq(&self) -> u64 {
        unsafe { (*self.0).header.seq.load(Ordering::Acquire) }
    }

    /// The exponent the newest published frame was drawn with
    /// ([`exponent_of`]), having checked that both of its layers are that
    /// one frame's, corner to corner.
    fn newest(&self) -> i32 {
        let slot = ((self.seq() - 1) % VIDEO_SLOTS as u64) as usize;
        unsafe {
            let header = &(*self.0).header;
            assert_eq!(header.layer_count.load(Ordering::Acquire), 2);
            let [depth, colour, ..] = header.descs[slot];
            assert_eq!(
                (depth.role, depth.format, depth.width, depth.height),
                (0, DEPTH.0 as u32, NOSE_W, NOSE_H)
            );
            assert_eq!(
                (colour.role, colour.format, colour.width, colour.height),
                (2, COLOUR.0 as u32, NOSE_W, NOSE_H)
            );
            assert_eq!(depth.byte_len as usize, PIXELS * 4);
            assert_eq!(colour.byte_len as usize, PIXELS * 4);
            assert_eq!(
                (depth.offset, colour.offset as usize),
                (0, VIDEO_LAYER_BYTES)
            );

            let base = (&raw const (*self.0).slots[slot]).cast::<u8>();
            let layer = |offset: u32| {
                std::slice::from_raw_parts(base.add(offset as usize).cast::<u32>(), PIXELS)
            };
            let depths = layer(depth.offset);
            let value = f32::from_bits(depths[0]);
            let exponent = value.log2() as i32;
            assert_eq!(value, 2f32.powi(exponent), "the depth is not a frame's");
            assert!(
                depths.iter().all(|&d| d == depths[0]),
                "the depth layer is not one frame's throughout"
            );
            let colours = layer(colour.offset);
            assert!(
                colours.iter().all(|&c| c == packed(exponent)),
                "the colour layer is not what the cloud pass of the depth's frame drew: \
                 depth 2^{exponent}, colour {:#010x} (the scene clears to 0), expected {:#010x}",
                colours[0],
                packed(exponent)
            );
            exponent
        }
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        unsafe { dealloc(self.0.cast(), Layout::new::<VideoBlock>()) };
    }
}

/// The nose view's renderer, and what it has seen published.
struct Sim<'a> {
    gpu: &'a Gpu,
    rec: Recorder,
    views: NoseViews,
    nose: Nose,
    video: &'a Video,
    frame: u64,
}

impl Sim<'_> {
    /// Renders `frames` frames and returns how many were published, having
    /// checked each ([`Video::newest`]) and that it is a recent one.
    unsafe fn render(&mut self, frames: u64) -> u64 {
        unsafe { self.render_with(frames, &|_| {}) }
    }

    /// [`Self::render`], with the bridge's thread cutting into each frame.
    unsafe fn render_with(&mut self, frames: u64, cut_in: &dyn Fn(Point)) -> u64 {
        let mut published = 0;
        for _ in 0..frames {
            let before = self.video.seq();
            unsafe {
                nose_frame(
                    self.gpu,
                    &mut self.rec,
                    &self.nose,
                    &self.views,
                    self.frame,
                    cut_in,
                )
            };
            // A stream started inside the frame counts from nothing again.
            let after = self.video.seq();
            let new = after.checked_sub(before).unwrap_or(after);
            assert!(new <= 1, "one frame rendered, {new} published");
            if new == 1 {
                published += 1;
                let behind =
                    (exponent_of(self.frame) - self.video.newest()).rem_euclid(VALUES as i32);
                // Copies are read back a few frames after they were
                // recorded, so that the GPU has run them.
                assert!(
                    (1..=4).contains(&behind),
                    "frame {} published a frame {behind} frames old",
                    self.frame
                );
            }
            self.frame += 1;
        }
        published
    }

    /// Erases the view and makes it again, on the same descriptors.
    unsafe fn recreate_view(&mut self) {
        self.nose = unsafe { Nose::new(self.gpu, &self.views) };
    }
}

impl<'a> Sim<'a> {
    /// Holds the GPU back: frames rendered from here on are recorded and
    /// queued, and not run until [`Self::catch_up`] is given what this
    /// returns.
    unsafe fn fall_behind(&mut self) -> Hold<'a> {
        self.rec.held = Some(0);
        let gpu: &'a Gpu = self.gpu;
        unsafe { gpu.hold() }
    }

    /// Lets the GPU go on and waits until it has run the frames it owed.
    unsafe fn catch_up(&mut self, held: Hold<'a>) {
        drop(held);
        self.rec.held = None;
        unsafe { self.rec.wait(self.gpu) };
    }
}

/// How many resources like the nose depth the hooks have seen in use since
/// they last woke: the depth and the two-mip decoy share a description.
fn depths_in_use(capturer: &Capturer) -> u64 {
    capturer
        .rt_inventory()
        .iter()
        .filter(|e| (e.format, e.width, e.height, e.samples) == (DEPTH.0 as u32, NOSE_W, NOSE_H, 1))
        .map(|e: &hook::RtEntry| e.sighted)
        .sum()
}

/// Late reads and dropped frames since `before`.
fn lag_since(before: &stream::Lag) -> (u64, u64) {
    let now = stream::lag();
    (now.late - before.late, now.dropped - before.dropped)
}

/// Stops the other view's thread when the nose view's is done, however it
/// ends: a failed check would otherwise wait on that thread for ever.
struct StopOnDrop<'a>(&'a AtomicBool);

impl Drop for StopOnDrop<'_> {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Release);
    }
}

/// The layers of a scan file, in the order they were copied: each one's
/// format and pixels.
fn scan_layers(file: &[u8]) -> Vec<(u32, &[u8])> {
    let word = |at: usize| u32::from_le_bytes(file[at..at + 4].try_into().expect("four bytes"));
    assert_eq!(&file[..4], b"RTGB");
    let mut layers = Vec::new();
    let mut at = 12;
    for _ in 0..word(8) {
        let (format, width, height, len) =
            (word(at + 4), word(at + 8), word(at + 12), word(at + 16));
        assert_eq!((width, height), (NOSE_W, NOSE_H));
        layers.push((format, &file[at + 20..at + 20 + len as usize]));
        at += 20 + len as usize;
    }
    assert_eq!(at, file.len());
    layers
}

/// Whether every pixel of a layer is `2^e`, as `encode` writes it, for one
/// of the exponents a frame draws with.
fn one_frames(pixels: &[u8], encode: impl Fn(i32) -> u32) -> bool {
    let first = u32::from_le_bytes(pixels[..4].try_into().expect("four bytes"));
    (0..VALUES).any(|frame| encode(exponent_of(frame)) == first)
        && pixels.len() == PIXELS * 4
        && pixels
            .chunks_exact(4)
            .all(|pixel| pixel == first.to_le_bytes())
}

fn redirects_since(before: &cloud::CloudStats) -> (u64, u64, u64, u64) {
    let now = cloud::stats();
    (
        now.redirects - before.redirects,
        now.posted - before.posted,
        now.refusals - before.refusals,
        now.misses - before.misses,
    )
}

#[test]
fn the_hooks_follow_a_view_through_its_life_and_leave_the_device_alone() {
    unsafe {
        let gpu = Gpu::new();
        let video = Video::new();
        let mut capturer = Capturer::new();
        let how = capturer.install(&mut |_| {}).expect("the hooks go in");
        println!("{how}");
        println!(
            "debug layer: {}; multisampled decoy: {}",
            if gpu.debug { "on" } else { "not installed" },
            gpu.msaa
        );

        // Another device's nose-sized view comes first. A redirect goes
        // through the device of the views it binds, whichever the hooks saw
        // first.
        let mut stranger = Stranger::new();
        assert_eq!(cloud::stats().tracked, 1);

        // The view is made with the hooks in, as the sim's nose view is.
        let views = NoseViews::new(&gpu);
        let nose = Nose::new(&gpu, &views);
        let mut sim = Sim {
            gpu: &gpu,
            rec: Recorder::new(&gpu),
            views,
            nose,
            video: &video,
            frame: 0,
        };
        let stream = video.0 as usize;

        // No stream: the hooks pass everything on and look at nothing.
        assert_eq!(sim.render(5), 0);
        assert_eq!(cloud::stats().om_calls, 0);

        let stop = AtomicBool::new(false);
        std::thread::scope(|scope| {
            scope.spawn(|| other_view(&gpu, &stop));
            let _stop = StopOnDrop(&stop);

            // A stream: every frame redirected, copied and published.
            let before = cloud::stats();
            capturer.start_stream(stream, NOSE_W, NOSE_H);
            let published = sim.render(40);
            assert!(published >= 36, "{published} of 40 frames published");
            assert_eq!(redirects_since(&before), (40, 40, 0, 0));

            // The view erased and made again, as a stowed HUD does.
            for _ in 0..4 {
                sim.recreate_view();
                let published = sim.render(8);
                assert_eq!(published, 8, "a recreated view interrupts nothing");
            }
            assert_eq!(redirects_since(&before), (72, 72, 0, 0));

            // Stopped, with a cloud pass redirected and its copy still owed:
            // nothing more is looked at or published.
            let stop_mid_pass = |point| {
                if point == Point::MidPass {
                    capturer.stop_stream();
                }
            };
            assert_eq!(sim.render_with(1, &stop_mid_pass), 0);
            let idle = cloud::stats();
            let seq = video.seq();
            assert_eq!(sim.render(5), 0);
            sim.recreate_view();
            assert_eq!(sim.render(5), 0);
            assert_eq!(video.seq(), seq);
            assert_eq!(cloud::stats().om_calls, idle.om_calls);

            // Started again under a list that is already recording, on a
            // view made while nothing was watching. The copy owed to the
            // old view (a texture the sim has freed by now) is not made:
            // one per frame, no more.
            let before = cloud::stats();
            let start = |point| {
                if point == Point::Reset {
                    capturer.start_stream(stream, NOSE_W, NOSE_H);
                }
            };
            let published = sim.render_with(1, &start) + sim.render(19);
            assert!(published >= 16, "{published} of 20 frames published");
            assert_eq!(redirects_since(&before), (20, 20, 0, 0));
            // What is counted as in use is what this stream has seen: the
            // depth and its decoy, not every view there has been.
            assert_eq!(depths_in_use(&capturer), 2);

            // The GPU falls behind: the renderer records five frames it
            // has not run. The one before them goes out as it comes due;
            // then nothing does, rather than whatever the buffers held, and
            // the oldest of the five is given up when its buffers are
            // needed again. Caught up, the newest it has run goes out.
            let lag = capturer.stream_lag();
            let held = sim.fall_behind();
            assert_eq!(sim.render(1), 1, "a frame the GPU has run still goes out");
            assert_eq!(sim.render(4), 0, "a frame the GPU has not run went out");
            assert_eq!(lag_since(&lag), (10, 1));
            sim.catch_up(held);
            assert_eq!(sim.render(3), 3, "nothing went out after the GPU caught up");
            assert_eq!(lag_since(&lag), (10, 1));
            assert_eq!(redirects_since(&before), (28, 28, 0, 0));

            // A layer scan with no stream, woken the same way: every
            // readable nose-sized target once, paced by the service
            // thread's tick. The decoys are not among them.
            assert_eq!(sim.render_with(1, &stop_mid_pass), 0);
            let file = std::env::temp_dir().join(format!(
                "infinity-viewports-fake-sim-{}.gbuf",
                std::process::id()
            ));
            let before = cloud::stats();
            let scan = |point| {
                if point == Point::Reset {
                    let file = file.to_string_lossy().into_owned();
                    capturer.request_layer_scan(file, NOSE_W, NOSE_H);
                }
            };
            // One frame of each way the pass ends, before the first tick.
            assert_eq!(sim.render_with(1, &scan) + sim.render(2), 0);
            let deadline = Instant::now() + Duration::from_secs(20);
            let result = loop {
                capturer.idle_tick();
                if let Some(result) = capturer.take_dump_result() {
                    break result;
                }
                assert!(Instant::now() < deadline, "the scan never finished");
                assert_eq!(sim.render(1), 0);
                std::thread::sleep(Duration::from_millis(5));
            };
            assert!(result.starts_with("scanned 2 layer(s)"), "{result}");
            let scan = std::fs::read(&file).expect("the scan's file");
            let _ = std::fs::remove_file(&file);
            let layers = scan_layers(&scan);
            assert_eq!(
                layers.iter().map(|(format, _)| *format).collect::<Vec<_>>(),
                [DEPTH.0 as u32, COLOUR.0 as u32]
            );
            assert!(one_frames(layers[0].1, |e| 2f32.powi(e).to_bits()));
            assert!(one_frames(layers[1].1, packed));
            // The passes redirected while it ran had no stream to copy to,
            // and that is all that was missed: nothing owed from before.
            let (redirects, posted, refusals, misses) = redirects_since(&before);
            assert!(redirects >= 3);
            assert_eq!((posted, refusals, misses), (0, 0, redirects));

            // A scan whose copies the GPU has not run is not written yet:
            // long past when it would have been, there is no file. It is
            // written, whole, once they have run.
            let held = sim.fall_behind();
            capturer.request_layer_scan(file.to_string_lossy().into_owned(), NOSE_W, NOSE_H);
            assert_eq!(sim.render(3), 0);
            let until = Instant::now() + Duration::from_millis(700);
            while Instant::now() < until {
                capturer.idle_tick();
                let early = capturer.take_dump_result();
                assert!(early.is_none(), "written before the GPU ran it: {early:?}");
                std::thread::sleep(Duration::from_millis(5));
            }
            sim.catch_up(held);
            let deadline = Instant::now() + Duration::from_secs(20);
            let result = loop {
                capturer.idle_tick();
                if let Some(result) = capturer.take_dump_result() {
                    break result;
                }
                assert!(Instant::now() < deadline, "the scan never finished");
                std::thread::sleep(Duration::from_millis(5));
            };
            assert!(result.starts_with("scanned 2 layer(s)"), "{result}");
            let scan = std::fs::read(&file).expect("the scan's file");
            let _ = std::fs::remove_file(&file);
            let layers = scan_layers(&scan);
            assert!(one_frames(layers[0].1, |e| 2f32.powi(e).to_bits()));
            assert!(one_frames(layers[1].1, packed));

            // The hooks out and in again under a thread that is rendering
            // and creating through them.
            let restored = capturer.uninstall();
            assert!(restored.complete(), "{restored}");
            assert_eq!(sim.render(5), 0);
            capturer
                .install(&mut |_| {})
                .expect("the hooks go in again");
            let before = cloud::stats();
            capturer.start_stream(stream, NOSE_W, NOSE_H);
            sim.recreate_view();
            let published = sim.render(12);
            assert!(published >= 8, "{published} of 12 frames published");
            assert_eq!(redirects_since(&before), (12, 12, 0, 0));
            capturer.stop_stream();

            // A view's texture freed with nothing made over its descriptor
            // is not kept: the hooks' reference on it was the last.
            let tracked = cloud::stats().tracked;
            stranger.texture = None;
            assert_eq!(cloud::stats().tracked, tracked - 1);

            let restored = capturer.uninstall();
            assert!(restored.complete(), "{restored}");
            assert_eq!(sim.render(5), 0);
        });

        // For an unload, everything of the renderer's is let go.
        assert!(cloud::stats().tracked > 0);
        capturer.release_sim_objects();
        assert_eq!(cloud::stats().tracked, 0);

        assert_eq!(capturer.creations_in_flight(), 0);
        assert_eq!(capturer.device_removed(), None);
        gpu.device
            .GetDeviceRemovedReason()
            .expect("the device is still there");
        let errors = gpu.errors();
        assert!(errors.is_empty(), "the debug layer objects: {errors:#?}");

        if gpu.debug {
            // And the layer would have said so: a transition from a state
            // the texture is not in is an error to it.
            sim.rec.begin();
            transition(&sim.rec.list, &sim.nose.depth, ALL, READABLE, TARGET);
            sim.rec.submit(&gpu);
            assert!(
                !gpu.errors().is_empty(),
                "the debug layer saw nothing wrong"
            );
        }
    }
}
