// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Resolve engine addresses for the sim image that is loaded now.
//!
//! The numbers in `contract` are the recorded build. When that build is the
//! one in memory, they are used as they stand. Any other build is searched:
//! each function has to match one instruction template, once, and the manager
//! vtable and renderer global have to agree with the functions that were
//! found. A body that no longer matches is left unresolved rather than guessed.
//!
//! Every address found by searching also has to be a function's entry point
//! by the image's own unwind table ([`check_entry`]). An instruction that
//! marks a function says only that the function is around it, and the unwind
//! table's entry for that spot need not begin where the function does
//! ([`Part`]).

use std::path::Path;

use crate::contract::{
    ACTIVATE_ENTRY, BUILD_TIMESTAMP, CREATE_ENTRY, CREATE_PROLOGUE, ERASE_ENTRY, INIT_DESCRIPTOR,
    MANAGER_UPDATE, MANAGER_UPDATE_PROLOGUE, MANAGER_UPDATE_SLOT, MANAGER_VTABLE, REFRESH_OUTPUT,
    RENDERER_GLOBAL, SET_FOV, SET_POSITION, SET_TARGET, SET_UP, UPDATE_VIEW,
};
use crate::patterns::{ACTIVATE_RENDERER_AT, ACTIVATE_RENDERER_END, SIGS};

/// Addresses the driver calls, and the two globals it reads.
#[derive(Clone)]
pub struct Resolved {
    pub init: u32,
    pub activate: u32,
    pub create: u32,
    pub erase: u32,
    pub set_position: u32,
    pub set_up: u32,
    pub set_target: u32,
    pub set_fov: u32,
    pub update_view: u32,
    pub refresh: u32,
    pub manager_update: u32,
    pub renderer_global: u32,
    pub manager_vtable: u32,
    /// The camera's near/far offsets (`CAMERA_NEAR`, `_FAR`, `_DEFAULT_FAR`)
    /// are proved for this image: the recorded build, or a discovered
    /// `update_view` that loads exactly those three fields. Unproved, the
    /// driver never writes them (structure offsets are not searched, and a
    /// write through a stale one corrupts whatever moved there).
    pub clip_offsets_proved: bool,
    pub how: String,
}

impl Resolved {
    fn recorded(how: String) -> Resolved {
        Resolved {
            init: INIT_DESCRIPTOR,
            activate: ACTIVATE_ENTRY,
            create: CREATE_ENTRY,
            erase: ERASE_ENTRY,
            set_position: SET_POSITION,
            set_up: SET_UP,
            set_target: SET_TARGET,
            set_fov: SET_FOV,
            update_view: UPDATE_VIEW,
            refresh: REFRESH_OUTPUT,
            manager_update: MANAGER_UPDATE,
            renderer_global: RENDERER_GLOBAL,
            manager_vtable: MANAGER_VTABLE,
            clip_offsets_proved: true,
            how,
        }
    }

    fn get(&self, name: &str) -> Option<u32> {
        Some(match name {
            "init_descriptor" => self.init,
            "activate_entry" => self.activate,
            "create_entry" => self.create,
            "erase_entry" => self.erase,
            "set_position" => self.set_position,
            "set_up" => self.set_up,
            "set_target" => self.set_target,
            "set_fov" => self.set_fov,
            "update_view" => self.update_view,
            "refresh_output" => self.refresh,
            "manager_update" => self.manager_update,
            _ => return None,
        })
    }

    /// Every function address by name, for the log: the first thing to look
    /// at when a sim build misbehaves. Each line fits a breadcrumb.
    pub fn addresses(&self) -> Vec<String> {
        REQUIRED
            .chunks(4)
            .map(|names| {
                let listed: Vec<String> = names
                    .iter()
                    .map(|name| format!("{name} {:#x}", self.get(name).unwrap_or(0)))
                    .collect();
                format!("engine functions: {}", listed.join(", "))
            })
            .collect()
    }

    fn set(&mut self, name: &str, rva: u32) -> bool {
        let slot = match name {
            "init_descriptor" => &mut self.init,
            "activate_entry" => &mut self.activate,
            "create_entry" => &mut self.create,
            "erase_entry" => &mut self.erase,
            "set_position" => &mut self.set_position,
            "set_up" => &mut self.set_up,
            "set_target" => &mut self.set_target,
            "set_fov" => &mut self.set_fov,
            "update_view" => &mut self.update_view,
            "refresh_output" => &mut self.refresh,
            "manager_update" => &mut self.manager_update,
            _ => return false,
        };
        *slot = rva;
        true
    }
}

const REQUIRED: &[&str] = &[
    "init_descriptor",
    "activate_entry",
    "create_entry",
    "erase_entry",
    "set_position",
    "set_up",
    "set_target",
    "set_fov",
    "update_view",
    "refresh_output",
    "manager_update",
];

/// `movss xmm0, [rdi+0x5F4]; movss xmm3, [rdi+0x5F8]; movss xmm2, [rdi+0x5F0]`.
/// `update_view` loads the far, default-far and near planes this way.
const UPDATE_VIEW_ANCHOR: &[u8] = &[
    0xF3, 0x0F, 0x10, 0x87, 0xF4, 0x05, 0x00, 0x00, 0xF3, 0x0F, 0x10, 0x9F, 0xF8, 0x05, 0x00, 0x00,
    0xF3, 0x0F, 0x10, 0x97, 0xF0, 0x05, 0x00, 0x00,
];

/// Straight store of three f64s at `node+0x70` (`NODE_POSITION`), rbx or rcx.
const SET_POSITION_RBX: &[u8] = &[
    0x0F, 0x10, 0x02, 0x0F, 0x11, 0x43, 0x70, 0xF2, 0x0F, 0x10, 0x4A, 0x10, 0xF2, 0x0F, 0x11, 0x8B,
    0x80, 0x00, 0x00, 0x00,
];
const SET_POSITION_RCX: &[u8] = &[
    0x0F, 0x10, 0x02, 0x0F, 0x11, 0x81, 0x70, 0x00, 0x00, 0x00, 0xF2, 0x0F, 0x10, 0x4A, 0x10, 0xF2,
    0x0F, 0x11, 0x89, 0x80, 0x00, 0x00, 0x00,
];

const CHUNK: usize = 1024 * 1024;

trait Image {
    fn base(&self) -> u64;
    fn size(&self) -> u32;
    fn timestamp(&self) -> Result<u32, String>;
    fn read(&self, rva: u32, dst: &mut [u8]) -> Result<(), String>;
    fn exec(&self) -> &[(u32, u32)];
    fn readonly(&self) -> &[(u32, u32)];
    fn writable(&self) -> &[(u32, u32)];
    fn pdata(&self) -> (u32, u32);
}

/// The recorded build, or a search of `base` (the sim exe). `signatures` is
/// the file written on a previous successful inject; it is missing the first
/// time, which is not an error.
pub fn resolve(base: usize, signatures: Option<&Path>) -> Result<Resolved, String> {
    let image = LiveImage::open(base)?;
    resolve_with(&image, signatures, CHUNK)
}

fn resolve_with(image: &impl Image, signatures: Option<&Path>, chunk: usize) -> Result<Resolved, String> {
    if recorded_fits(image)? {
        let resolved = Resolved::recorded(format!(
            "recorded build {BUILD_TIMESTAMP:#x} matches this image"
        ));
        // The recorded addresses are typed in by hand. One that is not a
        // function's entry point is a mistake in `contract`, and is found
        // here, not by the sim.
        check_entries(image, &resolved)?;
        let how = match signatures {
            Some(path) => match remember(image, &resolved, path) {
                Ok(()) => format!("{}; saved signatures to {}", resolved.how, path.display()),
                Err(err) => format!("{}; signatures not saved: {err}", resolved.how),
            },
            None => resolved.how.clone(),
        };
        return Ok(Resolved { how, ..resolved });
    }
    let saved = match signatures {
        Some(path) => load_signatures(path).unwrap_or_default(),
        None => Vec::new(),
    };
    let mut resolved = discover(image, &saved, chunk)?;
    if let Some(path) = signatures {
        match remember(image, &resolved, path) {
            Ok(()) => resolved.how = format!("{}; saved signatures to {}", resolved.how, path.display()),
            Err(err) => resolved.how = format!("{}; signatures not saved: {err}", resolved.how),
        }
    }
    Ok(resolved)
}

fn recorded_fits(image: &impl Image) -> Result<bool, String> {
    let ts = match image.timestamp() {
        Ok(ts) => ts,
        Err(_) => return Ok(false),
    };
    if ts != BUILD_TIMESTAMP {
        return Ok(false);
    }
    if !prefix_is(image, MANAGER_UPDATE, MANAGER_UPDATE_PROLOGUE)? {
        return Ok(false);
    }
    if !prefix_is(image, CREATE_ENTRY, CREATE_PROLOGUE)? {
        return Ok(false);
    }
    let slot = read_u64(image, MANAGER_VTABLE + (MANAGER_UPDATE_SLOT as u32) * 8)?;
    Ok(slot == image.base().wrapping_add(MANAGER_UPDATE as u64))
}

fn prefix_is(image: &impl Image, rva: u32, expect: &[u8]) -> Result<bool, String> {
    let mut got = vec![0u8; expect.len()];
    if image.read(rva, &mut got).is_err() {
        return Ok(false);
    }
    Ok(got == expect)
}

fn discover(image: &impl Image, saved: &[Learned], chunk: usize) -> Result<Resolved, String> {
    let mut resolved = Resolved::recorded(String::new());
    let mut missed = Vec::new();
    for sig in SIGS {
        match find_unique(image, sig.name, sig.bytes, sig.wild, chunk)? {
            Some(rva) => {
                resolved.set(sig.name, rva);
            }
            None if sig.required => {
                // Drop the baked RVA. A later saved signature may fill it;
                // otherwise resolution fails closed.
                resolved.set(sig.name, 0);
                missed.push(sig.name);
            }
            None => {
                resolved.set(sig.name, 0);
            }
        }
    }
    for name in missed.iter() {
        if let Some(rva) = saved_hit(image, saved, name, chunk) {
            resolved.set(name, rva);
        }
    }
    // These two have no template. Their baked RVAs belong to the recorded
    // build, which did not match, so a previous inject's signature or an
    // instruction anchor has to find them. A template hit is left alone.
    if !template_hit("set_position", &missed) {
        resolved.set_position = match saved_hit(image, saved, "set_position", chunk) {
            Some(rva) => rva,
            None => find_position(image, chunk)?.unwrap_or(0),
        };
    }
    if !template_hit("update_view", &missed) {
        resolved.update_view = match saved_hit(image, saved, "update_view", chunk) {
            Some(rva) => rva,
            None => find_update_view(image, chunk)?.unwrap_or(0),
        };
    }
    let mut missing = Vec::new();
    for name in REQUIRED {
        let rva = resolved.get(name).unwrap_or(0);
        if rva == 0 {
            missing.push(*name);
        }
    }
    if !missing.is_empty() {
        return Err(format!(
            "could not resolve {}; the function bodies changed, not only their addresses",
            missing.join(", ")
        ));
    }
    check_entries(image, &resolved)?;
    resolved.renderer_global = renderer_of(image, resolved.activate)?;
    resolved.manager_vtable = vtable_of(image, resolved.manager_update, chunk)?;
    resolved.clip_offsets_proved = loads_clip_planes(image, resolved.update_view)?;
    let clip = if resolved.clip_offsets_proved {
        ""
    } else {
        "; camera near/far offsets not proved, clip planes left alone"
    };
    resolved.how = format!(
        "discovered manager_update {:#x}, vtable {:#x}, renderer {:#x}{clip}",
        resolved.manager_update, resolved.manager_vtable, resolved.renderer_global
    );
    Ok(resolved)
}

fn template_hit(name: &str, missed: &[&str]) -> bool {
    SIGS.iter().any(|sig| sig.name == name) && !missed.contains(&name)
}

/// Where the signature an earlier inject saved for `name` matches now, when
/// it matches one place and that place is a function's entry point.
///
/// A saved signature is a second opinion read from a file. One that matches
/// several places in this image, or the middle of a function, is passed over
/// and the search goes on without it.
fn saved_hit(image: &impl Image, saved: &[Learned], name: &str, chunk: usize) -> Option<u32> {
    let learned = saved.iter().find(|sig| sig.name == name)?;
    let rva = find_unique(image, name, &learned.bytes, &learned.wild, chunk).ok()??;
    check_entry(image, name, rva).is_ok().then_some(rva)
}

fn renderer_of(image: &impl Image, activate: u32) -> Result<u32, String> {
    let mut disp = [0u8; 4];
    image.read(activate + ACTIVATE_RENDERER_AT, &mut disp)?;
    let target = (activate as i64)
        + (ACTIVATE_RENDERER_END as i64)
        + (i32::from_le_bytes(disp) as i64);
    if target < 0 || target > u32::MAX as i64 {
        return Err("activate_entry renderer displacement is out of range".into());
    }
    let target = target as u32;
    if !contains_range(&image.writable(), target, 8) {
        return Err(format!(
            "activate_entry renderer target {target:#x} is not in writable image data"
        ));
    }
    Ok(target)
}

fn vtable_of(image: &impl Image, manager_update: u32, chunk: usize) -> Result<u32, String> {
    let want = image.base().wrapping_add(manager_update as u64);
    let needle = want.to_le_bytes();
    let mut best: Option<(u32, u32)> = None;
    let mut tied = false;
    for &(rva, len) in image.readonly() {
        for hit in find_bytes(image, rva, len, &needle, chunk)? {
            if hit < (MANAGER_UPDATE_SLOT as u32) * 8 || !hit.is_multiple_of(8) {
                continue;
            }
            let vtable = hit - (MANAGER_UPDATE_SLOT as u32) * 8;
            let score = vtable_score(image, vtable)?;
            if score < 8 {
                continue;
            }
            match best {
                Some((_, prev_score)) if score > prev_score => {
                    best = Some((vtable, score));
                    tied = false;
                }
                Some((prev, prev_score)) if score == prev_score && prev != vtable => {
                    tied = true;
                }
                Some(_) => {}
                None => best = Some((vtable, score)),
            }
        }
    }
    match best {
        Some(_) if tied => Err("manager vtable is ambiguous".into()),
        Some((vtable, _)) => Ok(vtable),
        None => Err("manager vtable slot 15 was not found".into()),
    }
}

fn vtable_score(image: &impl Image, vtable: u32) -> Result<u32, String> {
    let mut raw = [0u8; 20 * 8];
    if image.read(vtable, &mut raw).is_err() {
        return Ok(0);
    }
    let base = image.base();
    let end = base.wrapping_add(image.size() as u64);
    let mut score = 0u32;
    for slot in raw.chunks_exact(8) {
        let ptr = u64::from_le_bytes(slot.try_into().unwrap());
        if (base..end).contains(&ptr) {
            score += 1;
        }
    }
    Ok(score)
}

fn find_position(image: &impl Image, chunk: usize) -> Result<Option<u32>, String> {
    let mut found = Vec::new();
    for anchor in [SET_POSITION_RBX, SET_POSITION_RCX] {
        for &(rva, len) in image.exec() {
            for hit in find_bytes(image, rva, len, anchor, chunk)? {
                if let Some(start) = entry_of(image, hit)? {
                    if !found.contains(&start) {
                        found.push(start);
                    }
                }
            }
        }
    }
    match found.len() {
        0 => Ok(None),
        1 => Ok(Some(found[0])),
        _ => Err(format!("set_position is ambiguous: {found:?}")),
    }
}

fn find_update_view(image: &impl Image, chunk: usize) -> Result<Option<u32>, String> {
    let mut found = Vec::new();
    for &(rva, len) in image.exec() {
        for hit in find_bytes(image, rva, len, UPDATE_VIEW_ANCHOR, chunk)? {
            if let Some(start) = entry_of(image, hit)? {
                if !found.contains(&start) {
                    found.push(start);
                }
            }
        }
    }
    if found.len() > 1 {
        return Err(format!("update_view is ambiguous: {found:?}"));
    }
    if found.len() == 1 {
        return Ok(Some(found[0]));
    }
    // Same three plane loads, whichever register holds the camera.
    let mut owners: Vec<(u32, u8)> = Vec::new();
    for &(rva, len) in image.exec() {
        let mut off = 0u32;
        while off + 8 <= len {
            let n = CHUNK.min((len - off) as usize);
            let mut buf = vec![0u8; n];
            if image.read(rva + off, &mut buf).is_err() {
                off += 4096;
                continue;
            }
            let mut i = 0;
            while i + 8 <= buf.len() {
                if buf[i] == 0xF3 && buf[i + 1] == 0x0F && buf[i + 2] == 0x10 {
                    let modrm = buf[i + 3];
                    if modrm & 0xC0 == 0x80 {
                        let disp = u32::from_le_bytes(buf[i + 4..i + 8].try_into().unwrap());
                        let bit = match disp {
                            0x5F0 => 1,
                            0x5F4 => 2,
                            0x5F8 => 4,
                            _ => 0,
                        };
                        if bit != 0 {
                            let at = rva + off + i as u32;
                            if let Some(start) = entry_of(image, at)? {
                                if let Some(entry) = owners.iter_mut().find(|e| e.0 == start) {
                                    entry.1 |= bit;
                                } else {
                                    owners.push((start, bit));
                                }
                            }
                        }
                    }
                }
                i += 1;
            }
            off += n as u32;
        }
    }
    let hits: Vec<u32> = owners
        .into_iter()
        .filter(|(_, bits)| *bits == 0b111)
        .map(|(start, _)| start)
        .collect();
    match hits.len() {
        0 => Ok(None),
        1 => Ok(Some(hits[0])),
        _ => Err(format!("update_view is ambiguous: {hits:?}")),
    }
}

/// Whether the function entered at `start` loads all three clip planes
/// (`movss xmm, [reg+0x5F0 / 0x5F4 / 0x5F8]`), which proves the offsets the
/// driver writes the near and far planes through. All of the function is
/// read ([`function_end`]): the loads may be in a later part of it.
fn loads_clip_planes(image: &impl Image, start: u32) -> Result<bool, String> {
    let Some(end) = function_end(image, start)? else {
        return Ok(false);
    };
    if end <= start || end - start > 0x10_0000 {
        return Ok(false);
    }
    let mut body = vec![0u8; (end - start) as usize];
    if image.read(start, &mut body).is_err() {
        return Ok(false);
    }
    Ok(clip_plane_bits(&body) == 0b111)
}

/// Bit 0/1/2 set for each of the 0x5F0/0x5F4/0x5F8 `movss` loads in `code`.
fn clip_plane_bits(code: &[u8]) -> u8 {
    let mut bits = 0u8;
    for w in code.windows(8) {
        // F3 0F 10 /r with mod=10 (disp32), no SIB (rm != 100).
        if w[0] == 0xF3 && w[1] == 0x0F && w[2] == 0x10 && w[3] & 0xC0 == 0x80 && w[3] & 7 != 4 {
            bits |= match u32::from_le_bytes([w[4], w[5], w[6], w[7]]) {
                0x5F0 => 1,
                0x5F4 => 2,
                0x5F8 => 4,
                _ => 0,
            };
        }
    }
    bits
}

/// One entry of the image's unwind table (a `RUNTIME_FUNCTION`): a stretch
/// of code and where its unwind data is.
///
/// A stretch is not a function. A function whose frame is set up in steps is
/// cut into several: the first begins at the entry point, and each later one
/// is chained to an earlier one (`UNW_FLAG_CHAININFO`). A later part begins
/// in the middle of the function, where the registers it works from are
/// already loaded and the frame is built. Called there, it runs on whatever
/// the caller left in those registers, and the fault that follows is not
/// caught by the guard around the call: the unwind data describes a frame
/// that was never built, so the stack cannot be walked back to the guard and
/// the sim ends. One sim build has `update_view` in five parts, with the
/// plane loads that mark it in the fourth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Part {
    begin: u32,
    end: u32,
    unwind: u32,
}

/// `UNWIND_INFO` flag: this part continues the function of the
/// `RUNTIME_FUNCTION` stored after its unwind codes.
const UNW_FLAG_CHAININFO: u8 = 4;

/// Parts a function may run to before the unwind table is taken for damaged.
/// Real functions have a handful.
const PART_LIMIT: u32 = 64;

fn part_from(raw: &[u8; 12]) -> Part {
    let word = |at: usize| u32::from_le_bytes([raw[at], raw[at + 1], raw[at + 2], raw[at + 3]]);
    Part {
        begin: word(0),
        end: word(4),
        unwind: word(8),
    }
}

/// Entry `index` of the unwind table.
fn part(image: &impl Image, index: u32) -> Result<Part, String> {
    let mut raw = [0u8; 12];
    image.read(image.pdata().0.saturating_add(index * 12), &mut raw)?;
    Ok(part_from(&raw))
}

/// The part that holds `rva`, and its index in the unwind table. Code in no
/// part is a leaf: it builds no frame.
fn part_at(image: &impl Image, rva: u32) -> Result<Option<(u32, Part)>, String> {
    // The table is sorted by `begin`: find the first part that begins after
    // `rva`. Only the one before it can hold `rva`.
    let (mut lo, mut hi) = (0u32, image.pdata().1 / 12);
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if part(image, mid)?.begin <= rva {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if lo == 0 {
        return Ok(None);
    }
    let found = part(image, lo - 1)?;
    Ok((rva < found.end).then_some((lo - 1, found)))
}

/// The part that `part` continues, when it is a later part of its function;
/// `None` for a function's first part.
fn chained_to(image: &impl Image, part: Part) -> Result<Option<Part>, String> {
    let unknown = |what: String| {
        Err(format!(
            "the unwind data of the code at {:#x} is not understood ({what})",
            part.begin
        ))
    };
    // An odd address means an indirect entry; none has been seen in the sim.
    if part.unwind & 1 != 0 {
        return unknown(format!("indirect, {:#x}", part.unwind));
    }
    // UNWIND_INFO: version (three bits) and flags, prologue size, count of
    // unwind codes, frame register; the codes, two bytes each and padded to
    // an even count; then, for a later part, the RUNTIME_FUNCTION it
    // continues. Versions 1 and 2 share this layout.
    let mut head = [0u8; 4];
    image.read(part.unwind, &mut head)?;
    let (version, flags, codes) = (head[0] & 7, head[0] >> 3, head[2] as u32);
    if !matches!(version, 1 | 2) {
        return unknown(format!("version {version} at {:#x}", part.unwind));
    }
    if flags & UNW_FLAG_CHAININFO == 0 {
        return Ok(None);
    }
    let mut raw = [0u8; 12];
    image.read(
        part.unwind.saturating_add(4 + codes.div_ceil(2) * 4),
        &mut raw,
    )?;
    Ok(Some(part_from(&raw)))
}

/// The first part of the function that `part` belongs to: the one that
/// begins at its entry point.
fn first_part(image: &impl Image, mut part: Part) -> Result<Part, String> {
    for _ in 0..PART_LIMIT {
        match chained_to(image, part)? {
            Some(earlier) => part = earlier,
            None => return Ok(part),
        }
    }
    Err(format!(
        "the unwind chain of the code at {:#x} does not end",
        part.begin
    ))
}

/// The entry point of the function that holds `rva`; `None` for leaf code.
fn entry_of(image: &impl Image, rva: u32) -> Result<Option<u32>, String> {
    match part_at(image, rva)? {
        Some((_, part)) => Ok(Some(first_part(image, part)?.begin)),
        None => Ok(None),
    }
}

/// Where the function entered at `entry` ends: past its last part, counting
/// the parts that follow the first one without a gap. `None` when the
/// unwind table has no function entered at `entry` (leaf code included).
fn function_end(image: &impl Image, entry: u32) -> Result<Option<u32>, String> {
    let Some((index, first)) = part_at(image, entry)? else {
        return Ok(None);
    };
    if first.begin != entry || chained_to(image, first)?.is_some() {
        return Ok(None);
    }
    let count = image.pdata().1 / 12;
    let mut end = first.end;
    for next in (index + 1..count).take(PART_LIMIT as usize) {
        let later = part(image, next)?;
        // A part that cannot be shown to belong to this function ends it.
        let Ok(owner) = first_part(image, later) else {
            break;
        };
        if later.begin != end || owner.begin != entry {
            break;
        }
        end = later.end;
    }
    Ok(Some(end))
}

/// Whether `rva` may be called (or hooked) as the function `name`: it has
/// to be a function's entry point. Leaf code passes: it has no frame to be
/// entered half-built, and no unwind data to check it against.
fn check_entry(image: &impl Image, name: &str, rva: u32) -> Result<(), String> {
    match entry_of(image, rva)? {
        Some(entry) if entry != rva => Err(format!(
            "{name} at {rva:#x} is not a function's entry point: it is inside the function at {entry:#x}"
        )),
        _ => Ok(()),
    }
}

/// Nothing is called, or hooked, that the image's unwind table does not
/// show to be a function's entry point ([`check_entry`]).
fn check_entries(image: &impl Image, resolved: &Resolved) -> Result<(), String> {
    for name in REQUIRED {
        check_entry(image, name, resolved.get(name).unwrap_or(0))?;
    }
    Ok(())
}

fn find_unique(
    image: &impl Image,
    name: &str,
    bytes: &[u8],
    wild: &[(u32, u32)],
    chunk: usize,
) -> Result<Option<u32>, String> {
    let mut hits = Vec::new();
    for &(rva, len) in image.exec() {
        hits.extend(find_masked(image, rva, len, bytes, wild, chunk)?);
        if hits.len() > 1 {
            break;
        }
    }
    match hits.len() {
        0 => Ok(None),
        1 => Ok(Some(hits[0])),
        _ => Err(format!("{name} matched {} places", hits.len())),
    }
}

fn find_bytes(
    image: &impl Image,
    rva: u32,
    len: u32,
    needle: &[u8],
    chunk: usize,
) -> Result<Vec<u32>, String> {
    find_masked(image, rva, len, needle, &[], chunk)
}

fn find_masked(
    image: &impl Image,
    range_rva: u32,
    range_len: u32,
    bytes: &[u8],
    wild: &[(u32, u32)],
    chunk: usize,
) -> Result<Vec<u32>, String> {
    let pat_len = bytes.len();
    if pat_len == 0 || (range_len as usize) < pat_len {
        return Ok(Vec::new());
    }
    let (seed_at, seed_len) = seed_span(bytes, wild);
    if seed_len < 8 {
        return Err("pattern has no 8-byte anchor".into());
    }
    let seed = &bytes[seed_at..seed_at + seed_len];
    let mut hits = Vec::new();
    let overlap = (pat_len - 1) as u32;
    let mut off = 0u32;
    while off < range_len {
        let n = chunk.min((range_len - off) as usize);
        if n == 0 {
            break;
        }
        let extra = overlap.min(range_len - off - n as u32) as usize;
        let mut buf = vec![0u8; n + extra];
        if image.read(range_rva + off, &mut buf).is_err() {
            off = off.saturating_add(4096).min(range_len);
            continue;
        }
        let mut from = 0usize;
        while let Some(rel) = find_slice(&buf[from..], seed) {
            let at = from + rel;
            from = at + 1;
            if at < seed_at {
                continue;
            }
            let start = at - seed_at;
            if start >= n {
                continue;
            }
            if start + pat_len > buf.len() || !masked_eq(bytes, wild, &buf[start..]) {
                continue;
            }
            hits.push(range_rva + off + start as u32);
            if hits.len() > 4 {
                return Ok(hits);
            }
        }
        off += n as u32;
    }
    Ok(hits)
}

fn find_slice(hay: &[u8], needle: &[u8]) -> Option<usize> {
    hay.windows(needle.len()).position(|w| w == needle)
}

fn masked_eq(expect: &[u8], wild: &[(u32, u32)], window: &[u8]) -> bool {
    if window.len() < expect.len() {
        return false;
    }
    let mut wi = 0;
    for (i, (got, want)) in window.iter().zip(expect.iter()).enumerate() {
        let i = i as u32;
        while wi < wild.len() && wild[wi].0 + wild[wi].1 <= i {
            wi += 1;
        }
        let masked = wi < wild.len() && wild[wi].0 <= i && i < wild[wi].0 + wild[wi].1;
        if !masked && got != want {
            return false;
        }
    }
    true
}

fn seed_span(bytes: &[u8], wild: &[(u32, u32)]) -> (usize, usize) {
    let mut best = (0usize, 0usize);
    let mut run = 0usize;
    let mut run_at = 0usize;
    let mut wi = 0usize;
    for i in 0..bytes.len() as u32 {
        while wi < wild.len() && wild[wi].0 + wild[wi].1 <= i {
            wi += 1;
        }
        let masked = wi < wild.len() && wild[wi].0 <= i && i < wild[wi].0 + wild[wi].1;
        if masked {
            if run > best.1 {
                best = (run_at, run);
            }
            run = 0;
        } else {
            if run == 0 {
                run_at = i as usize;
            }
            run += 1;
        }
    }
    if run > best.1 {
        best = (run_at, run);
    }
    best
}

fn contains_range(ranges: &[(u32, u32)], rva: u32, len: u32) -> bool {
    ranges.iter().any(|&(start, size)| {
        rva >= start && rva.saturating_add(len) <= start.saturating_add(size)
    })
}

fn read_u64(image: &impl Image, rva: u32) -> Result<u64, String> {
    let mut buf = [0u8; 8];
    image.read(rva, &mut buf)?;
    Ok(u64::from_le_bytes(buf))
}

/// Heads the signature file. `IVSIG1` files are not read: the build that
/// wrote them could save a later part of a function as the function.
const SIGNATURE_MAGIC: &[u8; 6] = b"IVSIG2";

struct Learned {
    name: String,
    bytes: Vec<u8>,
    wild: Vec<(u32, u32)>,
}

fn remember(image: &impl Image, resolved: &Resolved, path: &Path) -> Result<(), String> {
    let mut learned = Vec::new();
    for (name, rva) in learned_sites(resolved) {
        if rva == 0 {
            continue;
        }
        let len = learn_len(image, name, rva)?;
        if len < 8 || len > 8192 {
            continue;
        }
        let mut bytes = vec![0u8; len as usize];
        image.read(rva, &mut bytes)?;
        let wild = mask_relocs(&bytes, rva);
        let (_, seed) = seed_span(&bytes, &wild);
        if seed < 8 {
            continue;
        }
        learned.push(Learned {
            name: name.to_string(),
            bytes,
            wild,
        });
    }
    if learned.is_empty() {
        return Err("no function bytes to save".into());
    }
    save_signatures(path, &learned)
}

fn learned_sites(resolved: &Resolved) -> [(&'static str, u32); 11] {
    [
        ("init_descriptor", resolved.init),
        ("activate_entry", resolved.activate),
        ("create_entry", resolved.create),
        ("erase_entry", resolved.erase),
        ("set_position", resolved.set_position),
        ("set_up", resolved.set_up),
        ("set_target", resolved.set_target),
        ("set_fov", resolved.set_fov),
        ("update_view", resolved.update_view),
        ("refresh_output", resolved.refresh),
        ("manager_update", resolved.manager_update),
    ]
}

/// How many bytes of the function at `rva` to keep as its signature: all of
/// it, every part, when the unwind table has it; for a leaf, as many as its
/// template has.
fn learn_len(image: &impl Image, name: &str, rva: u32) -> Result<u32, String> {
    if let Some(end) = function_end(image, rva)?
        && end > rva
    {
        return Ok(end - rva);
    }
    Ok(SIGS
        .iter()
        .find(|s| s.name == name)
        .map(|s| s.bytes.len() as u32)
        .unwrap_or(0))
}

/// Mask displacements that point outside the function: calls and RIP-relative
/// data. A branch that stays inside the function keeps its displacement, which
/// does not change when the whole function moves.
fn mask_relocs(code: &[u8], rva: u32) -> Vec<(u32, u32)> {
    let mut wild = Vec::new();
    let mut i = 0usize;
    while i < code.len() {
        if let Some((disp_at, kind)) = reloc_at(code, i) {
            let disp = i32::from_le_bytes(code[disp_at..disp_at + 4].try_into().unwrap());
            let next = disp_at + 4;
            let target = (rva as i64) + (next as i64) + (disp as i64);
            let inside = target >= rva as i64 && target < rva as i64 + code.len() as i64;
            let mask = match kind {
                Reloc::Call | Reloc::Rip => true,
                Reloc::Branch => !inside,
            };
            if mask {
                wild.push((disp_at as u32, 4));
            }
            i = next;
            continue;
        }
        i += 1;
    }
    merge_wild(wild)
}

enum Reloc {
    Call,
    Branch,
    Rip,
}

fn reloc_at(code: &[u8], i: usize) -> Option<(usize, Reloc)> {
    let op = *code.get(i)?;
    if matches!(op, 0xE8 | 0xE9) && i + 5 <= code.len() {
        return Some((
            i + 1,
            if op == 0xE8 { Reloc::Call } else { Reloc::Branch },
        ));
    }
    if op == 0x0F && i + 6 <= code.len() && (0x80..0x90).contains(&code[i + 1]) {
        return Some((i + 2, Reloc::Branch));
    }
    if op == 0xFF && i + 6 <= code.len() && matches!(code[i + 1], 0x15 | 0x25) {
        return Some((i + 2, Reloc::Call));
    }
    // REX prefix, then opcode, then a RIP-relative ModRM (mod 0, rm 5).
    let rex = (0x40..0x50).contains(&op);
    let op_at = if rex { i + 1 } else { i };
    if op_at >= code.len() {
        return None;
    }
    let opcode = code[op_at];
    let modrm_at = if opcode == 0x0F { op_at + 2 } else { op_at + 1 };
    if modrm_at + 5 > code.len() {
        return None;
    }
    if code[modrm_at] & 0xC7 != 0x05 {
        return None;
    }
    let primary = if opcode == 0x0F { code[op_at + 1] } else { opcode };
    const RIP_OPS: &[u8] = &[
        0x03, 0x0B, 0x10, 0x11, 0x28, 0x29, 0x2B, 0x33, 0x39, 0x3B, 0x63, 0x69, 0x6B, 0x6F, 0x80,
        0x81, 0x83, 0x85, 0x87, 0x89, 0x8A, 0x8B, 0x8D, 0x8F, 0xC6, 0xC7, 0xD1, 0xF6, 0xF7, 0xFF,
    ];
    if RIP_OPS.contains(&primary) {
        return Some((modrm_at + 1, Reloc::Rip));
    }
    None
}

fn merge_wild(mut wild: Vec<(u32, u32)>) -> Vec<(u32, u32)> {
    wild.sort_by_key(|w| w.0);
    let mut out: Vec<(u32, u32)> = Vec::new();
    for (at, len) in wild {
        if let Some(prev) = out.last_mut() {
            if at <= prev.0 + prev.1 {
                let end = at + len;
                if end > prev.0 + prev.1 {
                    prev.1 = end - prev.0;
                }
                continue;
            }
        }
        out.push((at, len));
    }
    out
}

fn save_signatures(path: &Path, learned: &[Learned]) -> Result<(), String> {
    let mut buf = Vec::new();
    buf.extend_from_slice(SIGNATURE_MAGIC);
    buf.extend_from_slice(&(learned.len() as u32).to_le_bytes());
    for sig in learned {
        let name = sig.name.as_bytes();
        if name.len() > 64 {
            return Err(format!("signature name {} is too long", sig.name));
        }
        buf.push(name.len() as u8);
        buf.extend_from_slice(name);
        buf.extend_from_slice(&(sig.bytes.len() as u32).to_le_bytes());
        buf.extend_from_slice(&sig.bytes);
        buf.extend_from_slice(&(sig.wild.len() as u32).to_le_bytes());
        for (at, len) in &sig.wild {
            buf.extend_from_slice(&at.to_le_bytes());
            buf.extend_from_slice(&len.to_le_bytes());
        }
    }
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    std::fs::write(path, buf).map_err(|e| e.to_string())
}

fn load_signatures(path: &Path) -> Result<Vec<Learned>, String> {
    let buf = match std::fs::read(path) {
        Ok(buf) => buf,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(err) => return Err(err.to_string()),
    };
    if buf.len() < 10 || &buf[..6] != SIGNATURE_MAGIC {
        return Err("signature file is not IVSIG2".into());
    }
    let count = u32::from_le_bytes(buf[6..10].try_into().unwrap()) as usize;
    let mut out = Vec::with_capacity(count);
    let mut i = 10usize;
    for _ in 0..count {
        if i >= buf.len() {
            return Err("signature file is truncated".into());
        }
        let nlen = buf[i] as usize;
        i += 1;
        if i + nlen + 4 > buf.len() {
            return Err("signature file is truncated".into());
        }
        let name = String::from_utf8_lossy(&buf[i..i + nlen]).into_owned();
        i += nlen;
        let blen = u32::from_le_bytes(buf[i..i + 4].try_into().unwrap()) as usize;
        i += 4;
        if blen > 8192 || i + blen + 4 > buf.len() {
            return Err("signature file is truncated".into());
        }
        let bytes = buf[i..i + blen].to_vec();
        i += blen;
        let wlen = u32::from_le_bytes(buf[i..i + 4].try_into().unwrap()) as usize;
        i += 4;
        if wlen > 4096 || i + wlen * 8 > buf.len() {
            return Err("signature file is truncated".into());
        }
        let mut wild = Vec::with_capacity(wlen);
        for _ in 0..wlen {
            let at = u32::from_le_bytes(buf[i..i + 4].try_into().unwrap());
            let len = u32::from_le_bytes(buf[i + 4..i + 8].try_into().unwrap());
            wild.push((at, len));
            i += 8;
        }
        out.push(Learned { name, bytes, wild });
    }
    Ok(out)
}

struct LiveImage {
    base: usize,
    size: u32,
    timestamp: u32,
    exec: Vec<(u32, u32)>,
    readonly: Vec<(u32, u32)>,
    writable: Vec<(u32, u32)>,
    pdata: (u32, u32),
}

impl Image for LiveImage {
    fn base(&self) -> u64 {
        self.base as u64
    }
    fn size(&self) -> u32 {
        self.size
    }
    fn timestamp(&self) -> Result<u32, String> {
        Ok(self.timestamp)
    }
    fn read(&self, rva: u32, dst: &mut [u8]) -> Result<(), String> {
        let end = (rva as u64)
            .checked_add(dst.len() as u64)
            .ok_or_else(|| "read range overflows".to_string())?;
        if end > self.size as u64 {
            return Err(format!("read {rva:#x}+{} is outside the image", dst.len()));
        }
        unsafe {
            infinity_viewports_shim::guarded_read(dst, (self.base + rva as usize) as *const u8)
                .map_err(|_| format!("read at {rva:#x} faulted"))
        }
    }
    fn exec(&self) -> &[(u32, u32)] {
        &self.exec
    }
    fn readonly(&self) -> &[(u32, u32)] {
        &self.readonly
    }
    fn writable(&self) -> &[(u32, u32)] {
        &self.writable
    }
    fn pdata(&self) -> (u32, u32) {
        self.pdata
    }
}

impl LiveImage {
    fn open(base: usize) -> Result<LiveImage, String> {
        let mut dos = [0u8; 0x40];
        unsafe {
            infinity_viewports_shim::guarded_read(&mut dos, base as *const u8)
                .map_err(|_| "pe header faulted".to_string())?;
        }
        if &dos[..2] != b"MZ" {
            return Err("main image is not MZ".into());
        }
        let pe_off = u32::from_le_bytes(dos[0x3C..0x40].try_into().unwrap()) as usize;
        let mut pe = [0u8; 0x108];
        unsafe {
            infinity_viewports_shim::guarded_read(&mut pe, (base + pe_off) as *const u8)
                .map_err(|_| "pe header faulted".to_string())?;
        }
        if &pe[0..4] != b"PE\0\0" {
            return Err("main image has no PE signature".into());
        }
        let nsec = u16::from_le_bytes(pe[6..8].try_into().unwrap()) as usize;
        let optsize = u16::from_le_bytes(pe[20..22].try_into().unwrap()) as usize;
        let timestamp = u32::from_le_bytes(pe[8..12].try_into().unwrap());
        if optsize < 112 || pe.len() < 24 + 112 {
            return Err("optional header is too small".into());
        }
        let magic = u16::from_le_bytes(pe[24..26].try_into().unwrap());
        if magic != 0x20B {
            return Err("main image is not PE32+".into());
        }
        let size = u32::from_le_bytes(pe[24 + 56..24 + 60].try_into().unwrap());
        let pdata_rva = u32::from_le_bytes(pe[24 + 112 + 24..24 + 112 + 28].try_into().unwrap());
        let pdata_size = u32::from_le_bytes(pe[24 + 112 + 28..24 + 112 + 32].try_into().unwrap());
        let mut exec = Vec::new();
        let mut readonly = Vec::new();
        let mut writable = Vec::new();
        let sec_off = pe_off + 24 + optsize;
        for i in 0..nsec {
            let mut hdr = [0u8; 40];
            unsafe {
                infinity_viewports_shim::guarded_read(
                    &mut hdr,
                    (base + sec_off + i * 40) as *const u8,
                )
                .map_err(|_| "section header faulted".to_string())?;
            }
            let va = u32::from_le_bytes(hdr[12..16].try_into().unwrap());
            let vsize = u32::from_le_bytes(hdr[8..12].try_into().unwrap());
            let flags = u32::from_le_bytes(hdr[36..40].try_into().unwrap());
            if vsize == 0 {
                continue;
            }
            let exec_bit = flags & 0x2000_0000 != 0;
            let write_bit = flags & 0x8000_0000 != 0;
            if exec_bit && !write_bit {
                exec.push((va, vsize));
            } else if write_bit {
                writable.push((va, vsize));
            } else {
                readonly.push((va, vsize));
            }
        }
        if exec.is_empty() {
            return Err("image has no executable section".into());
        }
        Ok(LiveImage {
            base,
            size,
            timestamp,
            exec,
            readonly,
            writable,
            pdata: (pdata_rva, pdata_size),
        })
    }
}

#[cfg(test)]
struct MapImage {
    base: u64,
    size: u32,
    timestamp: u32,
    segments: Vec<(u32, Vec<u8>)>,
    exec: Vec<(u32, u32)>,
    readonly: Vec<(u32, u32)>,
    writable: Vec<(u32, u32)>,
    pdata: (u32, u32),
}

#[cfg(test)]
impl Image for MapImage {
    fn base(&self) -> u64 {
        self.base
    }
    fn size(&self) -> u32 {
        self.size
    }
    fn timestamp(&self) -> Result<u32, String> {
        Ok(self.timestamp)
    }
    fn read(&self, rva: u32, dst: &mut [u8]) -> Result<(), String> {
        let end = rva as usize + dst.len();
        for (start, bytes) in &self.segments {
            let start = *start as usize;
            if rva as usize >= start && end <= start + bytes.len() {
                let at = rva as usize - start;
                dst.copy_from_slice(&bytes[at..at + dst.len()]);
                return Ok(());
            }
        }
        Err(format!("test image has no bytes at {rva:#x}"))
    }
    fn exec(&self) -> &[(u32, u32)] {
        &self.exec
    }
    fn readonly(&self) -> &[(u32, u32)] {
        &self.readonly
    }
    fn writable(&self) -> &[(u32, u32)] {
        &self.writable
    }
    fn pdata(&self) -> (u32, u32) {
        self.pdata
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patterns::Sig;

    #[test]
    fn the_update_view_anchor_proves_the_clip_offsets() {
        assert_eq!(clip_plane_bits(UPDATE_VIEW_ANCHOR), 0b111);
        // Two of three, or a SIB form, prove nothing.
        assert_eq!(clip_plane_bits(&UPDATE_VIEW_ANCHOR[..16]), 0b110);
        let mut sib = UPDATE_VIEW_ANCHOR.to_vec();
        sib[3] = 0x84;
        assert_eq!(clip_plane_bits(&sib[..8]), 0);
    }

    #[test]
    fn templates_match_themselves_and_the_recorded_anchors() {
        let manager = SIGS.iter().find(|s| s.name == "manager_update").unwrap();
        let create = SIGS.iter().find(|s| s.name == "create_entry").unwrap();
        let fov = SIGS.iter().find(|s| s.name == "set_fov").unwrap();
        let activate = SIGS.iter().find(|s| s.name == "activate_entry").unwrap();
        assert!(manager.bytes.starts_with(MANAGER_UPDATE_PROLOGUE));
        assert!(create.bytes.starts_with(CREATE_PROLOGUE));
        assert_eq!(manager.baked, MANAGER_UPDATE);
        assert_eq!(fov.bytes, &[0xF3, 0x0F, 0x11, 0x89, 0x50, 0x06, 0x00, 0x00, 0xC3]);
        assert!(activate.wild.contains(&(ACTIVATE_RENDERER_AT, 4)));
        for sig in SIGS {
            assert!(sig.matches(sig.bytes), "{}", sig.name);
            assert!(sig.seed().1.len() >= 8, "{}", sig.name);
        }
    }

    /// What the driver takes from the engine's code rather than from a
    /// searched address. Regenerated templates that lose these have lost
    /// the facts `drive` is built on.
    #[test]
    fn the_templates_hold_what_the_driver_relies_on() {
        use crate::contract::{
            ENTRY_READY, ENTRY_VIEW_INDEX, MANAGER_ID_COUNTER, RENDERER_VIEW_ARRAY,
        };
        let has = |name: &str, code: &[u8]| {
            let sig = SIGS.iter().find(|s| s.name == name).unwrap();
            sig.bytes.windows(code.len()).any(|w| w == code)
        };
        // `lea r14, [rdi+0xA8]; inc qword [r14]`: ids come from a counter
        // in the manager (`MANAGER_ID_COUNTER`).
        assert_eq!(MANAGER_ID_COUNTER, 0xA8);
        assert!(has(
            "create_entry",
            &[0x4C, 0x8D, 0xB7, 0xA8, 0x00, 0x00, 0x00, 0x49, 0xFF, 0x06]
        ));
        // `movsxd rcx, [rbx+0x4C]; mov rax, [rax+0xAC0]; mov rcx, [rax+rcx*8]`:
        // `activate_entry` takes the view from the entry's slot index with
        // no look at the ready byte, so it is never called on an entry
        // that is not ready.
        assert_eq!((ENTRY_VIEW_INDEX, RENDERER_VIEW_ARRAY), (0x4C, 0xAC0));
        assert!(has(
            "activate_entry",
            &[
                0x48, 0x63, 0x4B, 0x4C, 0x48, 0x8B, 0x80, 0xC0, 0x0A, 0x00, 0x00, 0x48, 0x8B,
                0x0C, 0xC8
            ]
        ));
        // `cmp byte [r9], 0` with r9 = entry+8: `erase_entry` leaves the
        // view alone when the entry is not ready.
        assert_eq!(ENTRY_READY, 8);
        assert!(has(
            "erase_entry",
            &[0x4C, 0x8D, 0x4F, 0x08, 0x4C, 0x89, 0x4D, 0x58]
        ));
        assert!(has("erase_entry", &[0x41, 0x80, 0x39, 0x00, 0x0F, 0x84]));
    }

    #[test]
    fn a_moved_copy_is_found_and_two_copies_are_refused() {
        let fov = SIGS.iter().find(|s| s.name == "set_fov").unwrap();
        let mut image = empty_image(0);
        let mut code = vec![0xCCu8; 256];
        code[40..40 + fov.bytes.len()].copy_from_slice(fov.bytes);
        image.segments.push((0x1000, code));
        image.exec.push((0x1000, 256));
        let hit = find_unique(&image, fov.name, fov.bytes, fov.wild, 32).unwrap();
        assert_eq!(hit, Some(0x1000 + 40));

        let mut twice = image.segments[0].1.clone();
        twice[80..80 + fov.bytes.len()].copy_from_slice(fov.bytes);
        image.segments[0].1 = twice;
        let err = find_unique(&image, fov.name, fov.bytes, fov.wild, 32).unwrap_err();
        assert!(err.contains("matched"), "{err}");
    }

    #[test]
    fn masked_call_still_matches_after_its_target_moves() {
        let mut body = vec![
            0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x8B, 0x05, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x00,
            0x00, 0x00, 0x00, 0xC3,
        ];
        // 48 8B 05 disp32 is a RIP load; E8 disp32 is a call. Both leave the body.
        let wild = mask_relocs(&body, 0x2000);
        assert!(wild.contains(&(8, 4)), "{wild:?}");
        assert!(wild.contains(&(13, 4)), "{wild:?}");
        body[8] = 0x11;
        body[13] = 0x22;
        assert!(masked_eq(
            &[
                0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x8B, 0x05, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x00,
                0x00, 0x00, 0x00, 0xC3,
            ],
            &wild,
            &body
        ));
        body[3] = 0x00;
        assert!(!masked_eq(
            &[
                0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x8B, 0x05, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x00,
                0x00, 0x00, 0x00, 0xC3,
            ],
            &wild,
            &body
        ));
    }

    #[test]
    fn an_internal_jump_is_not_masked() {
        // jmp +0 lands on the ret, still inside the function.
        let body = [0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0xE9, 0x00, 0x00, 0x00, 0x00, 0xC3];
        let wild = mask_relocs(&body, 0x1000);
        assert!(wild.is_empty(), "{wild:?}");
    }

    #[test]
    fn recorded_build_is_used_without_searching() {
        let mut image = recorded_image();
        // `update_view` where it is recorded, as a function in two parts.
        let mut xdata = Vec::new();
        let first = Part {
            begin: UPDATE_VIEW,
            end: UPDATE_VIEW + 0x40,
            unwind: unwind_info(&mut xdata, 5, None),
        };
        let later = Part {
            begin: UPDATE_VIEW + 0x40,
            end: UPDATE_VIEW + 0x90,
            unwind: unwind_info(&mut xdata, 3, Some(first)),
        };
        set_unwind_table(&mut image, &[first, later], xdata);
        let resolved = resolve_with(&image, None, 64).unwrap();
        assert_eq!(resolved.manager_update, MANAGER_UPDATE);
        assert_eq!(resolved.set_position, SET_POSITION);
        assert_eq!(resolved.renderer_global, RENDERER_GLOBAL);
        assert!(resolved.how.contains("recorded build"), "{}", resolved.how);
    }

    /// A slip in `contract`: the address of the instructions that mark
    /// `update_view`, typed in for the address of the function.
    #[test]
    fn a_recorded_address_inside_a_function_is_refused() {
        let mut image = recorded_image();
        let mut xdata = Vec::new();
        let first = Part {
            begin: UPDATE_VIEW - 0x40,
            end: UPDATE_VIEW,
            unwind: unwind_info(&mut xdata, 5, None),
        };
        let later = Part {
            begin: UPDATE_VIEW,
            end: UPDATE_VIEW + 0x90,
            unwind: unwind_info(&mut xdata, 3, Some(first)),
        };
        set_unwind_table(&mut image, &[first, later], xdata);
        let err = resolve_with(&image, None, 64).err();
        let want = format!(
            "update_view at {UPDATE_VIEW:#x} is not a function's entry point: it is inside the function at {:#x}",
            UPDATE_VIEW - 0x40
        );
        assert_eq!(err, Some(want));
    }

    /// An image that passes for the recorded build.
    fn recorded_image() -> MapImage {
        let mut image = empty_image(BUILD_TIMESTAMP);
        let mut code = vec![0u8; 32];
        code[..MANAGER_UPDATE_PROLOGUE.len()].copy_from_slice(MANAGER_UPDATE_PROLOGUE);
        image.segments.push((MANAGER_UPDATE, code));
        let mut create = vec![0u8; 16];
        create[..CREATE_PROLOGUE.len()].copy_from_slice(CREATE_PROLOGUE);
        image.segments.push((CREATE_ENTRY, create));
        let slot = image.base.wrapping_add(MANAGER_UPDATE as u64).to_le_bytes();
        image
            .segments
            .push((MANAGER_VTABLE + (MANAGER_UPDATE_SLOT as u32) * 8, slot.to_vec()));
        image
    }

    #[test]
    fn a_moved_image_is_discovered() {
        let moved = moved_image();
        // The position anchor is not in this body, so discovery uses the saved
        // signature. update_view comes from the plane-load anchor, which is
        // in a later part of it: what is resolved is its entry point.
        let resolved = discover(&moved.image, &moved.saved_position(), 64).unwrap();
        for (name, rva) in &moved.placed {
            assert_eq!(resolved.get(name), Some(*rva), "{name}");
        }
        assert_eq!(resolved.set_position, moved.position);
        assert_eq!(resolved.update_view, moved.update_view[0]);
        assert!(resolved.clip_offsets_proved, "{}", resolved.how);
        assert_eq!(resolved.renderer_global, moved.global);
        assert_eq!(resolved.manager_vtable, 0x30000);

        let listed = resolved.addresses();
        assert!(listed.iter().all(|line| line.len() <= 120), "{listed:?}");
        let listed = listed.join("\n");
        for name in REQUIRED {
            let entry = format!("{name} {:#x}", resolved.get(name).unwrap());
            assert!(listed.contains(&entry), "{entry} in {listed}");
        }
    }

    /// What the build before the entry check did with that sim build: it
    /// took the part holding the plane loads for `update_view` itself,
    /// called it, and saved its bytes as the function's signature.
    #[test]
    fn a_saved_signature_for_a_later_part_is_passed_over() {
        let moved = moved_image();
        let later = moved.update_view[ANCHOR_PART];
        let mut bytes = vec![0u8; UPDATE_VIEW_PARTS[ANCHOR_PART].0 as usize];
        moved.image.read(later, &mut bytes).unwrap();
        let mut saved = moved.saved_position();
        saved.push(Learned {
            name: "update_view".into(),
            bytes,
            wild: vec![],
        });
        // It still matches, once, where it was learned.
        let found = find_unique(&moved.image, "update_view", &saved[1].bytes, &[], 64);
        assert_eq!(found, Ok(Some(later)));
        assert_eq!(saved_hit(&moved.image, &saved, "update_view", 64), None);
        assert_eq!(
            saved_hit(&moved.image, &saved, "set_position", 64),
            Some(moved.position)
        );
        let resolved = discover(&moved.image, &saved, 64).unwrap();
        assert_eq!(resolved.update_view, moved.update_view[0]);
    }

    #[test]
    fn only_the_entry_point_of_a_function_passes() {
        let moved = moved_image();
        let image = &moved.image;
        let entry = moved.update_view[0];
        let later = moved.update_view[ANCHOR_PART];
        assert_eq!(check_entry(image, "update_view", entry), Ok(()));
        // Inside the first part, the start of a later part, inside one.
        for rva in [entry + 1, later, later + ANCHOR_AT] {
            assert_eq!(entry_of(image, rva), Ok(Some(entry)));
            let err = check_entry(image, "update_view", rva).unwrap_err();
            let want = format!(
                "update_view at {rva:#x} is not a function's entry point: it is inside the function at {entry:#x}"
            );
            assert_eq!(err, want);
        }
        // The function runs to the end of its last part and not into the
        // function that follows it without a gap. Its signature is all of it.
        let end = entry + UPDATE_VIEW_LEN;
        assert_eq!(function_end(image, entry), Ok(Some(end)));
        assert_eq!(entry_of(image, end), Ok(Some(end)));
        assert_eq!(learn_len(image, "update_view", entry), Ok(UPDATE_VIEW_LEN));
        assert_eq!(function_end(image, later), Ok(None));
        assert_eq!(learn_len(image, "update_view", later), Ok(0));
        // Leaf code is in no part: there is nothing to check it against.
        let leaf = moved.placed.iter().find(|p| p.0 == "set_fov").unwrap().1;
        assert_eq!(part_at(image, leaf), Ok(None));
        assert_eq!(check_entry(image, "set_fov", leaf), Ok(()));
        assert_eq!(function_end(image, leaf), Ok(None));
    }

    #[test]
    fn a_template_match_inside_a_function_is_refused() {
        let moved = moved_image_with(Some("set_fov"));
        let err = discover(&moved.image, &moved.saved_position(), 64).err();
        let fov = moved.placed.iter().find(|p| p.0 == "set_fov").unwrap().1;
        let want = format!(
            "set_fov at {fov:#x} is not a function's entry point: it is inside the function at {:#x}",
            fov - 4
        );
        assert_eq!(err, Some(want));
    }

    #[test]
    fn a_chain_of_parts_leads_to_the_first_and_odd_unwind_data_is_refused() {
        let mut image = empty_image(0);
        let mut xdata = Vec::new();
        // Four parts in a row, each chained to the one before it.
        let mut parts: Vec<Part> = Vec::new();
        for index in 0..4u32 {
            let earlier = parts.last().copied();
            parts.push(Part {
                begin: 0x2000 + index * 0x40,
                end: 0x2040 + index * 0x40,
                unwind: unwind_info(&mut xdata, index as u8 + 1, earlier),
            });
        }
        // Unwind data of a version with another layout.
        parts.push(Part {
            begin: 0x3000,
            end: 0x3040,
            unwind: XDATA + xdata.len() as u32,
        });
        xdata.extend_from_slice(&[3, 0, 0, 0]);
        // A part chained to itself.
        let looped = Part {
            begin: 0x4000,
            end: 0x4040,
            unwind: XDATA + xdata.len() as u32,
        };
        unwind_info(&mut xdata, 0, Some(looped));
        parts.push(looped);
        // An indirect entry.
        parts.push(Part {
            begin: 0x5000,
            end: 0x5040,
            unwind: XDATA + 1,
        });
        set_unwind_table(&mut image, &parts, xdata);

        assert_eq!(entry_of(&image, 0x20C0 + 7), Ok(Some(0x2000)));
        assert_eq!(function_end(&image, 0x2000), Ok(Some(0x2100)));
        // Before the first part, between two, past the last.
        for rva in [0x1FFF, 0x2100, 0x5040] {
            assert_eq!(entry_of(&image, rva), Ok(None), "{rva:#x}");
        }
        for (rva, why) in [
            (0x3010, "version 3"),
            (0x4010, "does not end"),
            (0x5010, "indirect"),
        ] {
            let err = check_entry(&image, "f", rva).unwrap_err();
            assert!(err.contains(why), "{err}");
        }
    }

    #[test]
    fn a_signature_file_from_before_the_entry_check_is_not_read() {
        let dir = std::env::temp_dir().join(format!("iv-sig1-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("core.sig");
        std::fs::write(&path, b"IVSIG1\0\0\0\0").unwrap();
        assert!(load_signatures(&path).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn signature_roundtrip_finds_the_moved_function() {
        let dir = std::env::temp_dir().join(format!("iv-sig-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("core.sig");
        let body = vec![0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x8B, 0x05, 0x10, 0x00, 0x00, 0x00, 0xC3];
        let learned = [Learned {
            name: "set_position".into(),
            bytes: body.clone(),
            wild: mask_relocs(&body, 0x2000),
        }];
        save_signatures(&path, &learned).unwrap();
        let loaded = load_signatures(&path).unwrap();
        assert_eq!(loaded.len(), 1);
        let mut image = empty_image(0);
        let mut code = vec![0xCCu8; 128];
        let mut moved = body.clone();
        moved[8] = 0x99;
        code[16..16 + moved.len()].copy_from_slice(&moved);
        image.segments.push((0x1000, code));
        image.exec.push((0x1000, 128));
        let hit = find_unique(&image, &loaded[0].name, &loaded[0].bytes, &loaded[0].wild, 32).unwrap();
        assert_eq!(hit, Some(0x1000 + 16));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// `update_view` as one sim build has it (December 2026): five parts of
    /// the unwind table, every later one chained to the first, and the
    /// plane loads 97 bytes into the fourth. Each pair is a part's length
    /// and its count of unwind codes, as in that build.
    const UPDATE_VIEW_PARTS: [(u32, u8); 5] = [(105, 5), (332, 14), (110, 10), (145, 4), (17, 0)];
    const UPDATE_VIEW_LEN: u32 = 105 + 332 + 110 + 145 + 17;
    const ANCHOR_PART: usize = 3;
    const ANCHOR_AT: u32 = 97;

    const CODE: u32 = 0x1000;
    const PDATA: u32 = 0x50000;
    const XDATA: u32 = 0x60000;

    /// An image no recorded address fits: every template function has
    /// moved, `set_position` is without its anchor, and `update_view` is in
    /// parts.
    struct Moved {
        image: MapImage,
        /// The template functions and where each is.
        placed: Vec<(&'static str, u32)>,
        position: u32,
        position_body: Vec<u8>,
        /// Where each part of `update_view` begins; the first is its entry.
        update_view: Vec<u32>,
        global: u32,
    }

    impl Moved {
        /// What an earlier inject would have saved for `set_position`.
        fn saved_position(&self) -> Vec<Learned> {
            vec![Learned {
                name: "set_position".into(),
                bytes: self.position_body.clone(),
                wild: vec![],
            }]
        }
    }

    fn moved_image() -> Moved {
        moved_image_with(None)
    }

    /// `buried` names a template function to put inside a part of the unwind
    /// table that begins four bytes before it: a match in the middle of
    /// some other function.
    fn moved_image_with(buried: Option<&str>) -> Moved {
        let mut image = empty_image(0x1111);
        let mut code = vec![0xCCu8; 0x9000];
        let mut cursor = 0x100u32;
        let mut placed = Vec::new();
        for sig in SIGS {
            place(&mut code, cursor, sig);
            placed.push((sig.name, CODE + cursor));
            cursor += sig.bytes.len() as u32 + 16;
        }
        let position = CODE + cursor;
        let position_body = vec![
            0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48, 0x83, 0xEC, 0x20, 0xC3, 0x90, 0x90, 0x90,
            0x90, 0x90,
        ];
        code[cursor as usize..cursor as usize + position_body.len()]
            .copy_from_slice(&position_body);
        cursor += position_body.len() as u32 + 32;

        // The unwind table, in address order: the buried template if any,
        // `set_position`, the parts of `update_view`, and a function that
        // follows the last of them without a gap. The templates themselves
        // have no part, like leaf code.
        let mut xdata = Vec::new();
        let mut parts = Vec::new();
        if let Some(name) = buried {
            let at = placed.iter().find(|p| p.0 == name).unwrap().1;
            parts.push(Part {
                begin: at - 4,
                end: at + 8,
                unwind: unwind_info(&mut xdata, 3, None),
            });
        }
        parts.push(Part {
            begin: position,
            end: position + position_body.len() as u32,
            unwind: unwind_info(&mut xdata, 2, None),
        });
        let mut update_view = Vec::new();
        let mut first = None;
        let mut begin = CODE + cursor;
        for (len, codes) in UPDATE_VIEW_PARTS {
            let part = Part {
                begin,
                end: begin + len,
                unwind: unwind_info(&mut xdata, codes, first),
            };
            first = first.or(Some(part));
            parts.push(part);
            update_view.push(begin);
            begin += len;
        }
        parts.push(Part {
            begin,
            end: begin + 16,
            unwind: unwind_info(&mut xdata, 1, None),
        });
        let anchor = (update_view[ANCHOR_PART] + ANCHOR_AT - CODE) as usize;
        code[anchor..anchor + UPDATE_VIEW_ANCHOR.len()].copy_from_slice(UPDATE_VIEW_ANCHOR);

        let activate = placed.iter().find(|p| p.0 == "activate_entry").unwrap().1;
        let global = 0x40000u32;
        let disp = (global as i32) - (activate as i32 + ACTIVATE_RENDERER_END as i32);
        let at = (activate - CODE + ACTIVATE_RENDERER_AT) as usize;
        code[at..at + 4].copy_from_slice(&disp.to_le_bytes());
        image.segments.push((CODE, code));
        image.exec.push((CODE, 0x9000));

        let manager = placed.iter().find(|p| p.0 == "manager_update").unwrap().1;
        let mut rdata = vec![0u8; 20 * 8];
        for slot in rdata.chunks_exact_mut(8) {
            slot.copy_from_slice(&image.base.wrapping_add(CODE as u64).to_le_bytes());
        }
        rdata[15 * 8..16 * 8]
            .copy_from_slice(&image.base.wrapping_add(manager as u64).to_le_bytes());
        image.segments.push((0x30000, rdata));
        image.readonly.push((0x30000, 20 * 8));
        image.segments.push((global, vec![0u8; 8]));
        image.writable.push((global, 8));
        set_unwind_table(&mut image, &parts, xdata);

        Moved {
            image,
            placed,
            position,
            position_body,
            update_view,
            global,
        }
    }

    /// Adds one `UNWIND_INFO` to `xdata` (which goes at [`XDATA`]) with
    /// `codes` unwind codes and, for a later part, the part it continues.
    /// Gives its address.
    fn unwind_info(xdata: &mut Vec<u8>, codes: u8, chained_to: Option<Part>) -> u32 {
        let rva = XDATA + xdata.len() as u32;
        let flags = if chained_to.is_some() {
            UNW_FLAG_CHAININFO
        } else {
            0
        };
        xdata.extend_from_slice(&[1 | flags << 3, 0, codes, 0]);
        // The codes: two bytes each, padded to an even count. Filled with
        // what would not pass for the part that follows them.
        xdata.resize(xdata.len() + (codes as usize).div_ceil(2) * 4, 0xEE);
        if let Some(part) = chained_to {
            for word in [part.begin, part.end, part.unwind] {
                xdata.extend_from_slice(&word.to_le_bytes());
            }
        }
        rva
    }

    fn set_unwind_table(image: &mut MapImage, parts: &[Part], xdata: Vec<u8>) {
        let mut pdata = Vec::new();
        for part in parts {
            for word in [part.begin, part.end, part.unwind] {
                pdata.extend_from_slice(&word.to_le_bytes());
            }
        }
        image.pdata = (PDATA, pdata.len() as u32);
        image.segments.push((PDATA, pdata));
        image.segments.push((XDATA, xdata));
    }

    fn empty_image(timestamp: u32) -> MapImage {
        MapImage {
            base: 0x140000000,
            size: 0x0E4BE800,
            timestamp,
            segments: Vec::new(),
            exec: Vec::new(),
            readonly: Vec::new(),
            writable: Vec::new(),
            pdata: (0, 0),
        }
    }

    fn place(code: &mut [u8], at: u32, sig: &Sig) {
        let at = at as usize;
        code[at..at + sig.bytes.len()].copy_from_slice(sig.bytes);
        for &(off, len) in sig.wild {
            for b in &mut code[at + off as usize..at + (off + len) as usize] {
                *b = 0xAB;
            }
        }
    }
}
