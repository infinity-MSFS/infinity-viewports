# Handoff: hardening infinity-viewports for the MD-10 FLIR

You're picking this up for a second, independent pass. Read the code rather
than trusting the summaries here: they say where to look, not what's true.

## The goal

The MD-10 HUD's FLIR camera comes from these DLLs, injected into MSFS 2024.
Sim crashes, when they happen, are almost always close to the HUD being
**lowered or stowed**. The aim:

1. **Stability first.** Find and fix anything that can crash the sim or
   remove the GPU device, especially across view create, erase, and recreate,
   stream start and stop, and inject or unload.
2. **Diagnosability.** When the sim does crash, the logs should say what we
   were doing at that moment, not just roughly when.
3. **Fail safe.** When something looks wrong (layout drift, a fault, a stuck
   caller), stop making the FLIR work and leave the sim alone. Don't push on.
4. Correctness and performance after that. Clarity counts, style nits don't.

## How the system behaves (the manager's side)

The manager lives in `../infinity-manager-v4/crates/flir/src/lib.rs` and
`demand.rs`.

- **HUD lowered:** the gauge reports `active: true`. The manager attaches,
  injects the bridge if it isn't loaded, injects the core if it isn't loaded,
  and starts the stream. It writes the camera control and pose every ~8 ms.
- **HUD stowed:** the stream stops right away. After **60 s** unused, the
  manager signals core teardown: the core erases its view, unhooks, and
  unloads.
- **Lowered again:** the core is injected fresh.
- **The bridge is never unloaded** while the sim runs, except when the DLL
  build changes. A second install of its hooks once hung the sim.
- **Flight restart:** the core recreates a lost view by itself. If it hasn't
  come back after 30 s or more, the manager re-injects it.

So the hot paths are:
- core inject, view create, and its first frames;
- view erase and core unload;
- the bridge's hooks seeing targets appear and disappear underneath them.

## Already done (uncommitted in this repo; read the diff)

- **`gpu/cloud.rs`:** the view map drops entries whose descriptor handle gets
  reused, holds a reference on each tracked resource, and keeps replaced
  references alive for 3 s. `COLOR_OWNED` resets on wake.
- **`core/lib.rs`:**
  - The thunk counts callers in flight. Teardown waits for that count to
    reach zero before it unloads.
  - The core stays loaded and idle when the vtable slot wasn't restored
    (something chained over it) or when callers don't drain.
  - The thunk now has SEH unwind info. This was checked with
    `llvm-readobj --unwind`.
- **`shim`:**
  - A fault inside an engine *call* poisons all further calls for the
    process.
  - The exception code and addresses are recorded.
  - The driver stops with an `engine fault:` note, and the manager
    quarantines that sim.
- **`discover.rs` / `drive.rs`:**
  - On a discovered build, the near and far clip planes are written only when
    `update_view` proves their offsets and the values currently there look
    plausible.
  - The view size is written only when the existing three size pairs look
    plausible; otherwise the driver stops.
- **Manager side** (`../infinity-manager-v4`): crash detection now exists.
  - Tracking: a timeline of risky actions, a watch on the sim process, and a
    lookup of Windows Event Log records 1000 and 1002.
  - Output: a report under `<app data>/flir/crashes/`, and a crash notice in
    the nav bar.

None of this has run in the sim yet.

## Leads not yet acted on

These come from an earlier review and are unverified. Confirm each one, or
throw it out.

**Bridge / GPU**
- **Teardown slot restore:** teardown can still unload after
  `uninstall_hooks` couldn't restore every slot (ReShade or Streamline
  chained over us). Today only the testhost sends teardown, but it's latent.
- **Stale device:** the cached `DEVICE`, the per-thread RTV heap, and the
  readback buffers are never checked against the current device. They will
  go stale after the device is recreated or removed.
- **Unfenced readback:** `LATENCY` counts stream ticks, not GPU completion.
  This risks torn frames when frames are generated or queues are deep.
- **Readback bounds check:** it uses `row_bytes*H` instead of the footprint
  total. That's only safe while pitch equals row bytes (as at 1024x576).
- **Errors swallowed on render threads:** `record_into` failures are dropped
  silently, and `GetDeviceRemovedReason` is never checked.
- **Copy on the render path:** the ~9 MB frame copy runs on a sim render
  thread, inside `ResourceBarrier`.
- **Host channel races:**
  - `Channel::send_command` has no lock, but the ring assumes one producer.
  - `LogRing::drain` can read a record while the bridge is overwriting it.

**Core**
- **Release timeout leaves the view:** if no update runs within 2 s of
  teardown, the core unhooks without erasing, and the view keeps rendering.
- **Engine calls on failing entries:** `lost()` calls
  `activate(close)`/`erase` on an entry that just failed its health check.
- **Owner heuristic:** the 1 s wall-clock `OWNER_GONE` rule can drop a live
  entry.
- **Unchecked matches:** `find_unique` doesn't require a hit to start a
  function in `.pdata`.
- **Small leaks and leftovers:**
  - The shared-memory mapping leaks on each inject cycle.
  - `projection_dump` runs on every new view.
  - Parenting is effectively dead code: `resolve` is always called with
    `aircraft=false`.

**Logging, both DLLs**
- **Breadcrumbs:** there are none. What's needed: the last hook or engine
  action, thread, pointers and timestamp, kept in shared memory. The host
  keeps the mapping open after a crash, so it could still read them.
- **Crash handler:** there's no vectored exception handler that writes the
  fault and breadcrumbs without allocating.
- **Lost notes:** the core's notes are written only after `step` returns, so
  a crash inside a step loses them.
- **Missing context:** log lines have no timestamps, pid, or tid. There's no
  build or version header, no record of which resolve path was used, and no
  list of all resolved RVAs. Deduplication hides how often a line repeats.

## Ground rules

- **Fail closed** inside the sim. If you can't prove something is safe, stay
  idle rather than guess.
- **Keep the house style:** explanatory doc comments that say *why*, no
  `unwrap` in DLL code, and `unsafe` kept tight and justified.
- **Don't run `cargo fmt` across the workspace.** Several files aren't
  fmt-clean at HEAD, and mass reformatting buries the real diff. Format only
  what you touch.
- **No sim to test against.** You can't run MSFS here, so lean on
  `cargo test --workspace`, `cargo build --workspace --release`, and reading
  the code. Flag anything that needs a flight test.
- **Protocol changes reach the manager.** `../infinity-manager-v4` pins this
  repo by git `rev`. If you change the protocol or a status note, update the
  manager side to match. Don't commit or push either repo; leave changes for
  review.

## What to hand back

A prioritized list:
- what you changed, and why;
- what you found but didn't change;
- what needs a flight test to confirm.

Include `file:line` and the concrete failure scenario for each.
