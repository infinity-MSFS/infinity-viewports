# Infinity Viewports

Infinity Viewports renders an extra camera view in Microsoft Flight Simulator
2024 and streams it to another process. You choose where the camera sits, where
it points and its field of view, and read back color and depth for each frame.

MSFS has no native way to do this. People have asked for one for years, and we
needed it now for the DC-10. If native support arrives, this library will be
obsolete.

[Infinity Manager](https://github.com/infinity-MSFS/manager) uses it for the
MD-10 HUD's FLIR camera.

> [!WARNING]
> **Antivirus software may flag this.** The library injects DLLs into the
> simulator, hooks its functions and writes to its memory, which are techniques
> game hacks also use. That is why it is open source: you can read what it does
> and build it yourself.

## How it works

Two DLLs run inside the simulator, and a host library controls them from your
own process:

- **Core** (`infinity_viewports_core.dll`) hooks the sim's view manager, creates
  the extra view and positions its camera.
- **Bridge** (`infinity_viewports_bridge.dll`) hooks D3D12, copies the view's
  color and depth targets, and publishes them to shared memory.
- **Host** (`infinity-viewports-host`) finds the sim, injects the DLLs, sends
  camera settings and reads frames.

Both DLLs can be unloaded while the sim keeps running.

## Limitations

- **A sim update that changes function bodies still needs a contract update.**
  When the core loads it checks the build recorded in
  [`contract.rs`](crates/infinity-viewports-core/src/contract.rs). A match uses
  those addresses and saves the function bytes beside the DLL
  (`infinity_viewports_core.sig`). A later build that only moves those
  functions is found on inject. A build that changes the instruction bytes or
  the camera object layout is refused, and the log names the symbol that
  failed. So is any address, recorded or found, that the sim's own unwind
  table does not show to be the first instruction of a function: nothing is
  called in the middle of one.
- **One view, fixed at 1024x576.** If DLSS or another setting changes the size
  the sim renders, frames stop and the bridge logs the sizes it saw instead.
- **MSFS 2024 on Windows only.** MSFS 2020 is not supported.

## Building

You need 64-bit Windows, [Rust](https://rustup.rs) 1.96 or newer with the MSVC
toolchain, and the Visual Studio C++ build tools.

```sh
git clone https://github.com/infinity-MSFS/infinity-viewports.git
cd infinity-viewports
cargo build --workspace --release
cargo test --workspace
```

The DLLs end up in `target/release`. Windows locks them while the sim has them
loaded, so unload them or close the sim before rebuilding.

Keep `panic = "unwind"` (the default, written out in the workspace
`Cargo.toml`). Both DLLs catch their own panics to stop and leave the sim
running; built with `panic = "abort"` a panic would end the sim, so they
refuse to compile that way.

The tests need no sim. Two of them stand in for it: the core's driver runs
against a fake view manager
([`fake_sim.rs`](crates/infinity-viewports-core/src/fake_sim.rs)), and the GPU
hooks against a small renderer on the software adapter
([`tests/fake_sim.rs`](crates/infinity-viewports-gpu/tests/fake_sim.rs)). The
second also asks the D3D12 debug layer whether the hooks recorded an invalid
command, when Windows' optional "Graphics Tools" feature is installed; without
it that check is skipped and the rest still runs.

## Using the host library

```toml
[dependencies]
infinity-viewports-host = { git = "https://github.com/infinity-MSFS/infinity-viewports.git" }
infinity-viewports-protocol = { git = "https://github.com/infinity-MSFS/infinity-viewports.git" }
```

Pin both to the commit your DLLs were built from. With the sim running:

```rust
use std::{path::Path, thread::sleep, time::Duration};

use infinity_viewports_host::{Host, HostConfig, SimTarget, inject, simvars::AircraftFeed};
use infinity_viewports_protocol::{CameraControl, MOUNT_AIRCRAFT};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let host = Host::new(HostConfig {
        bridge_path: "infinity_viewports_bridge.dll".into(),
        bridge_sha256: None,
        sim_path: None,
    })?;

    // attach() injects the bridge. The core is injected separately.
    let sim = host.attach(SimTarget::Auto)?;
    inject::inject(sim.pid(), Path::new("infinity_viewports_core.dll"))?;
    sim.enable(true)?;

    // Fix the camera to the aircraft. Offsets are in meters.
    let camera = sim.camera()?;
    camera.write_control(CameraControl {
        mount: MOUNT_AIRCRAFT,
        forward_m: 20.0,
        up_m: 1.5,
        fov_deg: 30.0,
        ..CameraControl::stock()
    })?;

    sim.start_stream()?;
    let mut feed = AircraftFeed::new();
    let mut video = None;

    loop {
        // An aircraft mount needs the aircraft's position, read over SimConnect.
        feed.poll();
        camera.write_pose(feed.pose())?;

        // The video mapping appears shortly after the stream starts.
        if video.is_none() {
            video = sim.open_video().ok();
        }
        if let Some(frame) = video.as_mut().and_then(|v| v.read_new()) {
            println!("frame {}: {} layers", frame.seq, frame.layers.len());
        }
        sleep(Duration::from_millis(10));
    }
}
```

With `MOUNT_FOLLOW`, the default, the camera follows the main view and does not
need the aircraft's position.

Each frame carries two layers:

| `role` | Layer | Default format    |
| ------ | ----- | ----------------- |
| `0`    | Depth | `R32_FLOAT`       |
| `2`    | Color | `R11G11B10_FLOAT` |

`AircraftFeed` needs `SimConnect.dll`. It checks the SDK set by `MSFS_SDK`, then
the default SDK folders, then the normal DLL search path.

To shut down, call `stop_stream`, then `teardown_nose` (unloads the core), then
`teardown_bridge`. To reconnect to a bridge that is already loaded, use
`Host::connect` instead of `attach`.

## Test host

`infinity-viewports-testhost` is a small command-line tool for checking the
bridge against a running sim:

```sh
cargo run -p infinity-viewports-testhost -- --bridge target/release/infinity_viewports_bridge.dll --once
```

`--bridge` is always required. Add one of these options:

| Option                      | What it does                                                            |
| --------------------------- | ----------------------------------------------------------------------- |
| `--once`                    | Prints the status and log once, then exits                              |
| `--inventory`               | Logs the sim's render and depth targets                                 |
| `--scan-nose-layers <name>` | Saves every readable 1024x576 target from one frame to your temp folder |
| `--watch-stream <file>`     | Starts the stream and saves the latest frame every second               |
| `--grab <dir>`              | Saves color frames from a stream that is already running as BMPs        |
| `--peek`                    | Prints the log of a bridge that is already loaded                       |
| `--teardown`                | Unhooks and unloads both DLLs                                           |

The test host only injects the bridge. Options that read the extra view need the
core to be loaded too.

## Logs

Each DLL writes two files next to itself, so `core` and `bridge` each have:

- `infinity_viewports_<name>.log`: the log. Every run adds a header with the
  build, the sim's process id and the date; every line has the UTC time and
  the thread that wrote it. The file is kept across runs and moved to
  `.prev.log` when it reaches 4 MiB. If no view appears, check the core log
  first. It says when the sim version is not supported.
- `infinity_viewports_<name>.crumbs`: the breadcrumbs, for when the sim
  crashes. It is a small text file mapped into memory, so what was written to
  it survives the sim dying on the next instruction. It has three sections:
  `faults` (any fault the DLL saw in the sim process, with its address as
  `exe+0x...`), `events` (views created and erased, hooks installed, streams
  started) and `hot` (the last engine calls and frame copies, written just
  before each is made). Lines within a section are not in order once it has
  wrapped; sort them by the number they start with. A file left by an
  earlier sim run is kept as `.prev.crumbs`.

After a sim crash, read the `faults` section and the last lines of `hot`:
they say whether the fault was in a call one of the DLLs was making, and
which. The bridge log also says when the sim's D3D12 device was removed, and
why (`DXGI_ERROR_DEVICE_HUNG` and the like).

When it loads, the core logs where it found each function it calls, as
`engine functions: update_view 0x..., ...` (offsets into the sim exe, like
the `exe+0x...` of a fault). On a sim build other than the recorded one the
line before them starts with `discovered`: those addresses came from a
search, and are the first thing to check when that build misbehaves.

While a stream runs, the bridge log counts its frames as
`stream: N frames published (L read late, D dropped)`. A frame is published
once the GPU has run its copies. `read late` counts the times that took
longer than usual (the picture is then a frame or two further behind the
sim), and `dropped` the frames the GPU had still not run when their buffers
were needed again. Both stay near zero on a GPU that keeps up.

### When the core turns itself off

The core stops making views, and tells the host through the camera status
note, when carrying on could harm the sim:

- `engine fault: ...`: a call into the sim faulted. Nothing more is called.
- `disabled: ...`: this sim build's layout is not the one the core knows, a
  view could not be given back to the sim, or the core hit an internal error.

A host should not inject the core again into that sim session after either.

## Code layout

| Path                                 | Contents                                                   |
| ------------------------------------ | ---------------------------------------------------------- |
| `crates/infinity-viewports-host`     | Injection, camera control, video and SimConnect            |
| `crates/infinity-viewports-core`     | Injected DLL that creates and positions the view           |
| `crates/infinity-viewports-bridge`   | Injected DLL that runs the GPU hooks and talks to the host |
| `crates/infinity-viewports-gpu`      | D3D12 hooks, frame capture and streaming                   |
| `crates/infinity-viewports-protocol` | Shared memory layout used by the host and both DLLs        |
| `crates/infinity-viewports-shim`     | C shim that catches faults in calls into the engine        |
| `crates/infinity-viewports-diag`     | Logs, breadcrumbs and the fault record both DLLs leave     |
| `crates/infinity-viewports-testhost` | Command-line test tool                                     |

## License

Released under the [MIT License](LICENSE).

Infinity Viewports is not affiliated with or endorsed by Microsoft.
