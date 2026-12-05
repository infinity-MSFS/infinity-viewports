// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

use std::ffi::c_void;

use infinity_viewports_protocol::{
    APPLIED_FOLLOW, APPLIED_MISSING, APPLIED_PARENTED, APPLIED_PLACED,
};
use infinity_viewports_shim::{guarded_attach, guarded_detach, guarded_read};

use crate::contract::{
    NODE_FIRST_CHILD, NODE_NEXT_SIBLING, NODE_PARENT, NODE_POSITION, NODE_WORLD_MATRIX,
    VIEW_NODE_HANDLE,
};
use crate::pose::{self, Basis};

type Attach = extern "C" fn(*mut c_void, *const c_void, i32);
type Detach = extern "C" fn(*mut c_void, i32, i32);

#[repr(C)]
struct NodeHandle {
    control: u64,
    generation: u32,
    reserved: u32,
}

pub struct Mount {
    base: usize,
    attach_rva: u32,
    detach_rva: u32,
    scanned: bool,
    attach: usize,
    detach: usize,
    matrix_ok: Option<bool>,
    root: u64,
    aircraft: u64,
    /// Airframe node found beside the pilot camera, and how far its origin
    /// sat from the eye when it was confirmed against the sim datum.
    body: u64,
    body_away: f64,
    body_confirmed: bool,
    parented: bool,
    refused: bool,
}

pub struct Mounted {
    pub applied: u32,
    pub parented: u32,
    pub note: &'static str,
}

impl Mount {
    /// `attach` and `detach` are RVAs from inject-time resolution. Zero means
    /// that function was not found; the camera then stays on its original parent.
    pub fn new(base: usize, attach: u32, detach: u32) -> Mount {
        Mount {
            base,
            attach_rva: attach,
            detach_rva: detach,
            scanned: false,
            attach: 0,
            detach: 0,
            matrix_ok: None,
            root: 0,
            aircraft: 0,
            body: 0,
            body_away: 0.0,
            body_confirmed: false,
            parented: false,
            refused: false,
        }
    }

    pub fn resolve(
        &mut self,
        aircraft: bool,
        pilot_node: u64,
        our_view: u64,
        our_node: u64,
    ) -> Mounted {
        if !aircraft {
            if self.parented {
                self.give_back(our_view, our_node);
            }
            return Mounted {
                applied: if self.parented {
                    APPLIED_PARENTED
                } else {
                    APPLIED_FOLLOW
                },
                parented: u32::from(self.parented),
                note: if self.parented {
                    "still parented; release failed, pose left where it is"
                } else {
                    "following the pilot view"
                },
            };
        }
        let Some(found) = self.airframe(pilot_node, None) else {
            if self.parented {
                self.give_back(our_view, our_node);
            }
            return Mounted {
                applied: if self.parented {
                    APPLIED_PARENTED
                } else {
                    APPLIED_MISSING
                },
                parented: u32::from(self.parented),
                note: if self.parented {
                    "still parented; release failed, pose left where it is"
                } else if self.matrix_ok == Some(false) {
                    "aircraft matrix rejected; camera held"
                } else {
                    "no aircraft body on the pilot node; camera held"
                },
            };
        };
        let parented = self.ensure_parent(our_view, our_node, found.node);
        Mounted {
            applied: if parented {
                APPLIED_PARENTED
            } else {
                APPLIED_PLACED
            },
            parented: u32::from(parented),
            note: if parented {
                "on the aircraft node"
            } else if self.refused {
                "on the aircraft axes; node was left on its original parent"
            } else {
                "on the aircraft axes"
            },
        }
    }
    /// The aircraft model's axes as the scene holds them now, without
    /// touching the scene graph. `hint` is the sim pose in engine space,
    /// used to tell the airframe from whatever else is standing next to it.
    pub fn frame_basis(&mut self, pilot_node: u64, hint: Option<Basis>) -> Option<Basis> {
        self.airframe(pilot_node, hint).map(|f| f.basis)
    }

    pub fn diagnose(&self, pilot_node: u64) -> String {
        if pilot_node == 0 {
            return "mount-diag: pilot_node=0".into();
        }
        let eye = match read_f64x3(pilot_node + NODE_POSITION) {
            Ok(e) => e,
            Err(_) => return format!("mount-diag pilot {pilot_node:#x}: NODE_POSITION unreadable"),
        };
        let pr = (eye[0] * eye[0] + eye[1] * eye[1] + eye[2] * eye[2]).sqrt();
        let mut s = format!(
            "mount-diag pilot {pilot_node:#x} |pos|={:.0}km wmat_ok={} walk:",
            pr / 1000.0,
            read_basis(pilot_node).is_some()
        );
        let mut node = pilot_node;
        for i in 0..8 {
            match read_basis(node) {
                Some(b) => {
                    s.push_str(&format!(
                        " [{i}]a={:.0}e={}",
                        distance(b.origin, eye),
                        ecef(b.origin) as u8
                    ));
                }
                None => s.push_str(&format!(" [{i}]nomat")),
            }
            let parent = read_u64(node + NODE_PARENT).unwrap_or(0);
            if parent < 0x10000 || parent == node {
                s.push_str(" END");
                break;
            }
            node = parent;
        }
        let mut near = 0u32;
        let mut closest = f64::MAX;
        let mut budget = 256u32;
        self.count_bodies(node, pilot_node, &eye, 2, &mut budget, &mut near, &mut closest);
        if near == 0 {
            s.push_str(" kids=0");
        } else {
            s.push_str(&format!(" kids={near} closest={closest:.0}m"));
        }
        s
    }

    fn airframe(&mut self, pilot_node: u64, hint: Option<Basis>) -> Option<Found> {
        if pilot_node == 0 {
            return None;
        }
        let eye = read_f64x3(pilot_node + NODE_POSITION).ok()?;
        let own = read_basis(pilot_node)?;
        // One frame where the matrix has not caught the position is not a
        // reason to give up for the rest of the flight.
        if distance(own.origin, eye) > 2.0 {
            self.matrix_ok = Some(false);
            return None;
        }
        self.matrix_ok = Some(true);
        let hint = hint.filter(|h| distance(h.origin, eye) <= HINT_NEAR_EYE_M);
        // The pilot camera is parented to the scene root, whose matrix sits
        // at the world origin, so the airframe is not an ancestor. It is
        // another object under that root. A parent that does carry the body
        // (an older scene graph) still wins.
        let mut best: Option<Found> = None;
        let mut node = pilot_node;
        let mut root = pilot_node;
        for _ in 0..8 {
            if node != pilot_node
                && let Some(basis) = read_basis(node)
                && let Some(away) = body_span(basis.origin, eye)
                && best.as_ref().map(|f| away > f.away).unwrap_or(true)
            {
                best = Some(Found { basis, node, away });
            }
            let parent = read_u64(node + NODE_PARENT).unwrap_or(0);
            if parent < 0x10000 || parent == node {
                root = node;
                break;
            }
            if read_basis(parent).is_none() && parent != pilot_node {
                root = node;
                break;
            }
            node = parent;
        }
        if let Some(found) = best {
            // An ancestor is the airframe only when it points the same way as
            // the aircraft. Without a pose yet, keep the old parent-walk hit.
            let confirmed = match hint {
                Some(h) => same_aircraft(&found.basis, &h),
                None => true,
            };
            if confirmed {
                self.body = found.node;
                self.body_away = found.away;
                self.body_confirmed = true;
                return Some(found);
            }
        }
        // Keep the airframe through a SimConnect gap. The lock is the node
        // whose origin stays a fixed distance from the eye, which a stale
        // datum is not.
        if let Some(found) = self.confirmed_body(&eye) {
            return Some(found);
        }
        let Some(hint) = hint else {
            return None;
        };
        let found = self.scan_body(root, pilot_node, &eye, hint)?;
        if !same_aircraft(&found.basis, &hint) {
            return None;
        }
        self.body = found.node;
        self.body_away = found.away;
        self.body_confirmed = true;
        Some(found)
    }

    fn confirmed_body(&mut self, eye: &[f64; 3]) -> Option<Found> {
        if !self.body_confirmed || self.body == 0 {
            return None;
        }
        let Some(basis) = read_basis(self.body) else {
            self.body_confirmed = false;
            return None;
        };
        let Some(away) = body_span(basis.origin, *eye) else {
            self.body_confirmed = false;
            return None;
        };
        if (away - self.body_away).abs() > BODY_RIGID_M {
            self.body_confirmed = false;
            return None;
        }
        Some(Found {
            basis,
            node: self.body,
            away,
        })
    }

    /// Breadth-first, so a top-level airframe is seen before the contents of
    /// whatever object is listed first under the root.
    fn scan_body(
        &self,
        root: u64,
        pilot: u64,
        eye: &[f64; 3],
        hint: Basis,
    ) -> Option<Found> {
        let mut best: Option<Found> = None;
        let mut queue = Vec::<(u64, u32)>::new();
        let mut child = read_u64(root + NODE_FIRST_CHILD).unwrap_or(0);
        let mut guard = 0u32;
        while child >= 0x10000 && guard < 1024 {
            if child != pilot {
                queue.push((child, 1));
            }
            child = read_u64(child + NODE_NEXT_SIBLING).unwrap_or(0);
            guard += 1;
        }
        let mut i = 0usize;
        while i < queue.len() && i < SCAN_BUDGET as usize {
            let (node, depth) = queue[i];
            i += 1;
            if let Some(basis) = read_basis(node)
                && let Some(away) = body_span(basis.origin, *eye)
            {
                if same_aircraft(&basis, &hint) {
                    let score = body_score(basis.origin, hint.origin);
                    let better = best
                        .as_ref()
                        .map(|have| score < body_score(have.basis.origin, hint.origin))
                        .unwrap_or(true);
                    if better {
                        best = Some(Found { basis, node, away });
                    }
                }
            }
            if depth < 3 && queue.len() < SCAN_BUDGET as usize {
                let mut nested = read_u64(node + NODE_FIRST_CHILD).unwrap_or(0);
                let mut nested_n = 0u32;
                while nested >= 0x10000 && nested_n < 64 && queue.len() < SCAN_BUDGET as usize {
                    if nested != pilot {
                        queue.push((nested, depth + 1));
                    }
                    nested = read_u64(nested + NODE_NEXT_SIBLING).unwrap_or(0);
                    nested_n += 1;
                }
            }
        }
        best
    }

    fn count_bodies(
        &self,
        node: u64,
        pilot: u64,
        eye: &[f64; 3],
        depth: u32,
        budget: &mut u32,
        near: &mut u32,
        closest: &mut f64,
    ) {
        if node < 0x10000 || *budget == 0 {
            return;
        }
        *budget -= 1;
        if node != pilot
            && let Some(basis) = read_basis(node)
            && let Some(away) = body_span(basis.origin, *eye)
        {
            *near += 1;
            if away < *closest {
                *closest = away;
            }
        }
        if depth == 0 {
            return;
        }
        let mut child = read_u64(node + NODE_FIRST_CHILD).unwrap_or(0);
        let mut guard = 0u32;
        while child >= 0x10000 && guard < 512 && *budget > 0 {
            self.count_bodies(child, pilot, eye, depth - 1, budget, near, closest);
            child = read_u64(child + NODE_NEXT_SIBLING).unwrap_or(0);
            guard += 1;
        }
    }

    fn ensure_parent(&mut self, our_view: u64, our_node: u64, aircraft: u64) -> bool {
        if self.refused || our_node == 0 || aircraft == 0 {
            return false;
        }
        if self.parented && self.aircraft == aircraft {
            let parent = read_u64(our_node + NODE_PARENT).unwrap_or(0);
            if parent == aircraft {
                return true;
            }
            self.refused = true;
            if parent == 0 || parent == self.root {
                self.parented = false;
                self.aircraft = 0;
            }
            return false;
        }
        self.scan();
        if self.attach == 0 || self.detach == 0 {
            self.refused = true;
            return false;
        }
        let current = read_u64(our_node + NODE_PARENT).unwrap_or(0);
        if current == aircraft {
            self.aircraft = aircraft;
            self.parented = true;
            return true;
        }
        if current < 0x10000
            || read_u64(our_node + NODE_FIRST_CHILD).unwrap_or(1) != 0
            || !listed(current, our_node)
        {
            self.refused = true;
            return false;
        }
        let Some(handle) = read_handle(our_view + VIEW_NODE_HANDLE, our_node) else {
            self.refused = true;
            return false;
        };
        let detach: Detach = fn_at(self.detach);
        let attach: Attach = fn_at(self.attach);
        let node = our_node as *mut c_void;
        let ok = unsafe {
            guarded_detach(detach, node, true, false).is_ok()
                && guarded_attach(
                    attach,
                    aircraft as *mut c_void,
                    &handle as *const NodeHandle as *const c_void,
                    false,
                )
                .is_ok()
        };
        if !ok || read_u64(our_node + NODE_PARENT).unwrap_or(0) != aircraft {
            if self.root == 0 {
                self.root = current;
            }
            let _ = unsafe {
                guarded_attach(
                    attach,
                    self.root as *mut c_void,
                    &handle as *const NodeHandle as *const c_void,
                    false,
                )
            };
            self.refused = true;
            self.parented = false;
            return false;
        }
        self.root = current;
        self.aircraft = aircraft;
        self.parented = true;
        true
    }

    fn give_back(&mut self, our_view: u64, our_node: u64) {
        if !self.parented {
            return;
        }
        if self.root == 0 || self.detach == 0 || self.attach == 0 {
            self.refused = true;
            return;
        }
        let Some(handle) = read_handle(our_view + VIEW_NODE_HANDLE, our_node) else {
            self.refused = true;
            return;
        };
        let detach: Detach = fn_at(self.detach);
        let attach: Attach = fn_at(self.attach);
        let node = our_node as *mut c_void;
        let ok = unsafe {
            guarded_detach(detach, node, true, false).is_ok()
                && guarded_attach(
                    attach,
                    self.root as *mut c_void,
                    &handle as *const NodeHandle as *const c_void,
                    false,
                )
                .is_ok()
        };
        if ok && read_u64(our_node + NODE_PARENT).unwrap_or(0) == self.root {
            self.parented = false;
            self.aircraft = 0;
        } else {
            self.refused = true;
        }
    }

    fn scan(&mut self) {
        if self.scanned {
            return;
        }
        self.scanned = true;
        self.attach = bind_fn(self.base, self.attach_rva);
        self.detach = bind_fn(self.base, self.detach_rva);
    }
}

fn bind_fn(base: usize, rva: u32) -> usize {
    if rva == 0 {
        return 0;
    }
    let addr = base + rva as usize;
    let mut bytes = [0u8; 8];
    if unsafe { guarded_read(&mut bytes, addr as *const u8) }.is_err() {
        return 0;
    }
    if looks_callable(&bytes) { addr } else { 0 }
}

fn looks_callable(bytes: &[u8; 8]) -> bool {
    if bytes.iter().all(|&b| b == 0 || b == 0xCC) {
        return false;
    }
    matches!(
        bytes[0],
        0x40 | 0x41 | 0x48 | 0x4C | 0x4D | 0x53 | 0x55 | 0x56 | 0x57 | 0x0F
    )
}

struct Found {
    basis: Basis,
    node: u64,
    away: f64,
}

fn read_basis(node: u64) -> Option<Basis> {
    let matrix = read_u64(node + NODE_WORLD_MATRIX).ok()?;
    if matrix < 0x10000 {
        return None;
    }
    let mut rows = [[0f64; 3]; 4];
    for row in 0..4 {
        let mut buf = [0u8; 24];
        unsafe { guarded_read(&mut buf, (matrix + row as u64 * 32) as *const u8) }.ok()?;
        for k in 0..3 {
            rows[row][k] = f64::from_le_bytes(buf[k * 8..k * 8 + 8].try_into().ok()?);
        }
    }
    pose::basis_from_rows(rows)
}

fn read_handle(addr: u64, expect_node: u64) -> Option<NodeHandle> {
    let mut buf = [0u8; 12];
    unsafe { guarded_read(&mut buf, addr as *const u8) }.ok()?;
    let control = u64::from_le_bytes(buf[0..8].try_into().ok()?);
    let generation = u32::from_le_bytes(buf[8..12].try_into().ok()?);
    if control < 0x10000 {
        return None;
    }
    let control_generation = read_u32(control + 28).ok()?;
    let payload = read_u64(control).ok()?;
    if control_generation != generation || payload != expect_node {
        return None;
    }
    Some(NodeHandle {
        control,
        generation,
        reserved: 0,
    })
}

fn listed(parent: u64, node: u64) -> bool {
    let mut child = match read_u64(parent + NODE_FIRST_CHILD) {
        Ok(c) => c,
        Err(_) => return false,
    };
    for _ in 0..256 {
        if child == 0 {
            return false;
        }
        if child == node {
            return true;
        }
        child = match read_u64(child + NODE_NEXT_SIBLING) {
            Ok(c) => c,
            Err(_) => return false,
        };
    }
    false
}

/// A sim datum this far from the eye can still name the airframe. Farther
/// than that, the sample is lag or a different place and must not pick a node.
const HINT_NEAR_EYE_M: f64 = 80.0;
/// Model origin against the sim datum. The package's reference point sits
/// about a foot from the model origin; a jetway does not.
const DATUM_MATCH_M: f64 = 15.0;
/// How far the eye may move relative to a locked airframe before the view
/// has left that aircraft.
const BODY_RIGID_M: f64 = 4.0;
const SCAN_BUDGET: u32 = 2048;

fn ecef(p: [f64; 3]) -> bool {
    let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
    (6_300_000.0..6_500_000.0).contains(&r)
}

/// An airframe origin: on the earth, and not the eye itself.
fn body_span(origin: [f64; 3], eye: [f64; 3]) -> Option<f64> {
    if !ecef(origin) {
        return None;
    }
    let away = distance(origin, eye);
    (0.3..200.0).contains(&away).then_some(away)
}

fn body_score(origin: [f64; 3], hint: [f64; 3]) -> f64 {
    distance(origin, hint)
}

/// Same object as the sim pose: the origin is the datum, and the axes point
/// with the aircraft. A jetway or a container can sit on the datum and still
/// face another way.
fn same_aircraft(body: &Basis, hint: &Basis) -> bool {
    distance(body.origin, hint.origin) <= DATUM_MATCH_M && pose::bases_agree(body, hint)
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

fn read_f64x3(addr: u64) -> Result<[f64; 3], ()> {
    Ok([read_f64(addr)?, read_f64(addr + 8)?, read_f64(addr + 16)?])
}

fn read_f64(addr: u64) -> Result<f64, ()> {
    Ok(f64::from_le_bytes(read_bytes(addr)?))
}

fn read_u32(addr: u64) -> Result<u32, ()> {
    let mut buf = [0u8; 4];
    unsafe { guarded_read(&mut buf, addr as *const u8) }.map_err(|_| ())?;
    Ok(u32::from_le_bytes(buf))
}

fn read_u64(addr: u64) -> Result<u64, ()> {
    let mut buf = [0u8; 8];
    unsafe { guarded_read(&mut buf, addr as *const u8) }.map_err(|_| ())?;
    Ok(u64::from_le_bytes(buf))
}

fn read_bytes(addr: u64) -> Result<[u8; 8], ()> {
    let mut buf = [0u8; 8];
    unsafe { guarded_read(&mut buf, addr as *const u8) }.map_err(|_| ())?;
    Ok(buf)
}

fn fn_at<T: Copy>(addr: usize) -> T {
    assert_eq!(size_of::<T>(), size_of::<usize>());
    unsafe { std::mem::transmute_copy(&addr) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn callable_prologue_rejects_padding() {
        assert!(looks_callable(&[
            0x48, 0x89, 0x5c, 0x24, 0x08, 0x57, 0x48, 0x83
        ]));
        assert!(looks_callable(&[
            0x0f, 0xb6, 0x00, 0xc3, 0x90, 0x90, 0x90, 0x90
        ]));
        assert!(!looks_callable(&[0x00; 8]));
        assert!(!looks_callable(&[0xcc; 8]));
        assert!(!looks_callable(&[
            0xc3, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90
        ]));
    }

    fn earth() -> [f64; 3] {
        [4_092_523.65, 1_195_484.35, 4_728_180.74]
    }

    #[test]
    fn the_eye_and_the_world_origin_are_not_an_airframe() {
        let eye = earth();
        assert!(body_span(eye, eye).is_none(), "the pilot node is the eye");
        assert!(body_span([0.0, 0.0, 0.0], eye).is_none(), "scene root");
        assert!(body_span([eye[0] + 300.0, eye[1], eye[2]], eye).is_none());
        let away = body_span([eye[0] + 30.0, eye[1], eye[2]], eye).unwrap();
        assert!((away - 30.0).abs() < 0.01);
    }

    #[test]
    fn the_datum_picks_the_airframe_over_a_closer_object() {
        let eye = earth();
        let jetway = [eye[0] + 10.0, eye[1], eye[2]];
        let airframe = [eye[0] + 30.0, eye[1], eye[2]];
        let datum = [eye[0] + 31.0, eye[1], eye[2]];
        assert!(body_score(jetway, eye) < body_score(airframe, eye));
        assert!(body_score(airframe, datum) < body_score(jetway, datum));
        assert!(body_score(airframe, datum) <= DATUM_MATCH_M);
        assert!(body_score(jetway, datum) > DATUM_MATCH_M);
    }

    fn level(origin: [f64; 3]) -> Basis {
        Basis {
            origin,
            right: [1.0, 0.0, 0.0],
            up: [0.0, 0.0, 1.0],
            forward: [0.0, 1.0, 0.0],
        }
    }

    #[test]
    fn a_node_facing_the_other_way_is_not_the_airframe() {
        let eye = earth();
        let body = level([eye[0] + 30.0, eye[1], eye[2]]);
        let datum = level([eye[0] + 31.0, eye[1], eye[2]]);
        assert!(same_aircraft(&body, &datum));
        let turned = Basis {
            forward: [1.0, 0.0, 0.0],
            right: [0.0, -1.0, 0.0],
            ..datum
        };
        assert!(!same_aircraft(&body, &turned));
    }
}
