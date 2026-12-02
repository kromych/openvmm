// Copyright (c) Microsoft Corporation.
// Licensed under the MIT License.

//! A very incomplete implementation of ARM GICv3.

#![expect(missing_docs)]
#![forbid(unsafe_code)]

pub use gicd::Distributor;
pub use gicr::Redistributor;

const IDLE_PRIORITY: u8 = 0xff;
const SPURIOUS_INTID: u32 = 1023;

fn read_priority_byte(priority: &[u32], intid: usize) -> Option<u8> {
    let word = *priority.get(intid / 4)?;
    Some(word.to_le_bytes()[intid % 4])
}

fn write_priority_byte(priority: &mut [u32], intid: usize, val: u8) -> bool {
    let Some(slot) = priority.get_mut(intid / 4) else {
        return false;
    };
    let mut bytes = slot.to_le_bytes();
    bytes[intid % 4] = val;
    *slot = u32::from_le_bytes(bytes);
    true
}

fn min_opt(a: Option<u8>, b: Option<u8>) -> Option<u8> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (Some(x), None) | (None, Some(x)) => Some(x),
        (None, None) => None,
    }
}

fn can_signal(cand_prio: u8, pmr: u8, bpr: u8, running_prio: Option<u8>) -> bool {
    if cand_prio >= pmr {
        return false;
    }
    if let Some(rpr) = running_prio {
        let group_mask = if bpr >= 7 { 0 } else { !0u8 << (bpr + 1) };
        if (cand_prio & group_mask) >= (rpr & group_mask) {
            return false;
        }
    }
    true
}

mod gicd {
    use super::IDLE_PRIORITY;
    use super::Redistributor;
    use super::SPURIOUS_INTID;
    use super::can_signal;
    use super::gicr::SharedState;
    use super::min_opt;
    use super::read_priority_byte;
    use super::write_priority_byte;
    use aarch64defs::MpidrEl1;
    use aarch64defs::SystemReg;
    use aarch64defs::gic::GicdCtlr;
    use aarch64defs::gic::GicdRegister;
    use aarch64defs::gic::GicdTyper;
    use aarch64defs::gic::GicdTyper2;
    use aarch64defs::gic::GicrSgi;
    use inspect::Inspect;
    use memory_range::MemoryRange;
    use parking_lot::Mutex;
    use std::sync::Arc;
    use vm_topology::processor::VpIndex;

    #[derive(Debug, Inspect)]
    pub struct Distributor {
        state: Mutex<DistributorState>,
        max_spi_intid: u32,
        #[inspect(skip)]
        gicr: Vec<Arc<SharedState>>,
        gicd_range: MemoryRange,
        gicr_range: MemoryRange,
    }

    #[derive(Debug, Inspect)]
    struct DistributorState {
        #[inspect(iter_by_index)]
        pending: Vec<u32>,
        #[inspect(iter_by_index)]
        active: Vec<u32>,
        #[inspect(iter_by_index)]
        prio_active: Vec<u32>,
        #[inspect(iter_by_index)]
        group: Vec<u32>,
        #[inspect(iter_by_index)]
        enable: Vec<u32>,
        #[inspect(iter_by_index)]
        cfg: Vec<u32>,
        #[inspect(iter_by_index)]
        priority: Vec<u32>,
        #[inspect(iter_by_index)]
        route: Vec<u64>,
        enable_grp0: bool,
        enable_grp1: bool,
    }

    impl DistributorState {
        fn running_priority(&self) -> Option<u8> {
            let mut rpr = None;
            for (i, &pa) in self.prio_active.iter().enumerate().skip(1) {
                let mut mask = pa;
                while mask != 0 {
                    let bit = mask.trailing_zeros();
                    mask &= mask - 1;
                    let intid = i * 32 + bit as usize;
                    let prio = read_priority_byte(&self.priority, intid).unwrap_or(0);
                    rpr = min_opt(rpr, Some(prio));
                }
            }
            rpr
        }

        fn best_pending(&self, group1: bool) -> Option<(u32, u8)> {
            let mut best: Option<(u32, u8)> = None;
            for i in (1..self.pending.len()).rev() {
                let grp = if group1 {
                    self.group[i]
                } else {
                    !self.group[i]
                };
                let mut mask = self.pending[i] & !self.active[i] & self.enable[i] & grp;
                while mask != 0 {
                    let bit = 31 - mask.leading_zeros();
                    mask &= !(1 << bit);
                    let intid = i as u32 * 32 + bit;
                    let prio = read_priority_byte(&self.priority, intid as usize).unwrap_or(0);
                    if best.is_none_or(|(_, best_prio)| prio < best_prio) {
                        best = Some((intid, prio));
                    }
                }
            }
            best
        }
    }

    impl Distributor {
        pub fn new(gicd_base: u64, gicr_range: MemoryRange, max_spis: u32) -> Self {
            let n = (max_spis as usize + 1) / 32;
            Self {
                state: Mutex::new(DistributorState {
                    pending: vec![0; n],
                    active: vec![0; n],
                    prio_active: vec![0; n],
                    group: vec![!0; n],
                    enable: vec![0; n],
                    cfg: vec![0; n * 2],
                    priority: vec![0; n * 8],
                    route: vec![0; n * 64],
                    enable_grp0: false,
                    enable_grp1: false,
                }),
                max_spi_intid: 32 + max_spis - 1,
                gicr: Default::default(),
                gicd_range: MemoryRange::new(
                    gicd_base..gicd_base + aarch64defs::GIC_DISTRIBUTOR_SIZE,
                ),
                gicr_range,
            }
        }

        pub fn add_redistributor(&mut self, mpidr: u64, last: bool) -> Redistributor {
            let mpidr = mpidr & u64::from(MpidrEl1::AFFINITY_MASK);
            let (gicr, state) = Redistributor::new(self.gicr.len(), mpidr, last);
            self.gicr.push(state);
            assert!(
                (self.gicr.len() as u64)
                    <= self.gicr_range.len() / aarch64defs::GIC_REDISTRIBUTOR_SIZE
            );
            gicr
        }

        pub fn raise_ppi(&self, vp: VpIndex, intid: u32) -> bool {
            if let Some(gicr) = self.gicr.get(vp.index() as usize) {
                gicr.raise(intid)
            } else {
                false
            }
        }

        pub fn set_pending(&self, intid: u32, pending: bool) -> Option<u32> {
            let mut state = self.state.lock();
            let edge_triggered = state.cfg[intid as usize / 16] & (2 << ((intid & 15) * 2)) != 0;
            if !pending && edge_triggered {
                return None;
            }
            let v = &mut state.pending[intid as usize / 32];
            let mask = 1 << (intid & 31);
            if (*v & mask != 0) != pending {
                tracing::debug!(intid, pending, "set pending");
            }
            if pending {
                *v |= mask;
                Some(0)
            } else {
                *v &= !mask;
                None
            }
        }

        fn running_priority(&self, gicr: &Redistributor) -> Option<u8> {
            let gicr_rpr = gicr.running_priority();
            if gicr.index != 0 {
                return gicr_rpr;
            }
            min_opt(gicr_rpr, self.state.lock().running_priority())
        }

        pub fn irq_pending(&self, gicr: &Redistributor) -> bool {
            let snap = gicr.cpu_if_snapshot();
            if gicr.index != 0 {
                return snap
                    .g1
                    .is_some_and(|(_, p)| can_signal(p, snap.pmr, snap.bpr1, snap.rpr))
                    || snap
                        .g0
                        .is_some_and(|(_, p)| can_signal(p, snap.pmr, snap.bpr0, snap.rpr));
            }
            let state = self.state.lock();
            let rpr = min_opt(snap.rpr, state.running_priority());
            let gicd_g1 = snap
                .igrpen1
                .then(|| state.best_pending(true))
                .flatten()
                .map(|(_, p)| p);
            let gicd_g0 = snap
                .igrpen0
                .then(|| state.best_pending(false))
                .flatten()
                .map(|(_, p)| p);
            let g1 = min_opt(snap.g1.map(|(_, p)| p), gicd_g1);
            let g0 = min_opt(snap.g0.map(|(_, p)| p), gicd_g0);
            g1.is_some_and(|p| can_signal(p, snap.pmr, snap.bpr1, rpr))
                || g0.is_some_and(|p| can_signal(p, snap.pmr, snap.bpr0, rpr))
        }

        fn hppir(&self, gicr: &Redistributor, group1: bool) -> u32 {
            let snap = gicr.cpu_if_snapshot();
            let bpr = if group1 { snap.bpr1 } else { snap.bpr0 };
            let grp_en = if group1 { snap.igrpen1 } else { snap.igrpen0 };
            let gicr_cand = if group1 { snap.g1 } else { snap.g0 };
            if gicr.index != 0 {
                return match gicr_cand {
                    Some((intid, p)) if can_signal(p, snap.pmr, bpr, snap.rpr) => intid,
                    _ => SPURIOUS_INTID,
                };
            }
            let state = self.state.lock();
            let rpr = min_opt(snap.rpr, state.running_priority());
            let gicd_cand = grp_en.then(|| state.best_pending(group1)).flatten();
            let best = match (gicr_cand, gicd_cand) {
                (Some((i1, p1)), Some((i2, p2))) => {
                    if p2 < p1 {
                        Some((i2, p2))
                    } else {
                        Some((i1, p1))
                    }
                }
                (Some(c), None) | (None, Some(c)) => Some(c),
                (None, None) => None,
            };
            match best {
                Some((intid, p)) if can_signal(p, snap.pmr, bpr, rpr) => intid,
                _ => SPURIOUS_INTID,
            }
        }

        pub fn ack(&self, gicr: &mut Redistributor, group1: bool) -> u32 {
            if gicr.index != 0 {
                return gicr.ack_group(group1, None).unwrap_or(SPURIOUS_INTID);
            }
            let mut state = self.state.lock();
            let state = &mut *state;
            let gicd_rpr = state.running_priority();
            let snap = gicr.cpu_if_snapshot();
            let grp_en = if group1 { snap.igrpen1 } else { snap.igrpen0 };
            let gicd_cand = grp_en.then(|| state.best_pending(group1)).flatten();

            if let Some((spi_intid, spi_prio)) = gicd_cand {
                let bpr = if group1 { snap.bpr1 } else { snap.bpr0 };
                let gicr_cand = if group1 { snap.g1 } else { snap.g0 };
                let rpr = min_opt(snap.rpr, gicd_rpr);
                if gicr_cand.is_none_or(|(_, gicr_prio)| spi_prio < gicr_prio) {
                    if can_signal(spi_prio, snap.pmr, bpr, rpr) {
                        let word = spi_intid as usize / 32;
                        let bit = spi_intid & 31;
                        state.pending[word] &= !(1 << bit);
                        state.active[word] |= 1 << bit;
                        state.prio_active[word] |= 1 << bit;
                        tracing::debug!(intid = spi_intid, "gicd ack");
                        return spi_intid;
                    }
                    return SPURIOUS_INTID;
                }
            }

            gicr.ack_group(group1, gicd_rpr).unwrap_or(SPURIOUS_INTID)
        }

        pub fn write_sysreg(
            &self,
            gicr: &mut Redistributor,
            reg: SystemReg,
            value: u64,
            wake: impl FnMut(usize),
        ) -> bool {
            match reg {
                SystemReg::ICC_EOIR0_EL1 => self.eoi(gicr, false, value as u32),
                SystemReg::ICC_EOIR1_EL1 => self.eoi(gicr, true, value as u32),
                SystemReg::ICC_DIR_EL1 => self.deactivate(gicr, value as u32),
                SystemReg::ICC_SGI0R_EL1 => self.sgi(gicr, false, value, wake),
                SystemReg::ICC_SGI1R_EL1 => self.sgi(gicr, true, value, wake),
                SystemReg::ICC_PMR_EL1 => gicr.set_pmr(value as u8),
                SystemReg::ICC_BPR0_EL1 => gicr.set_bpr(false, value as u8),
                SystemReg::ICC_BPR1_EL1 => gicr.set_bpr(true, value as u8),
                SystemReg::ICC_CTLR_EL1 => gicr.set_ctlr(value),
                SystemReg::ICC_IGRPEN0_EL1 => gicr.set_igrpen(false, value & 1 != 0),
                SystemReg::ICC_IGRPEN1_EL1 => gicr.set_igrpen(true, value & 1 != 0),
                SystemReg::ICC_AP0R0_EL1 | SystemReg::ICC_AP1R0_EL1 => {
                    if value == 0 {
                        gicr.clear_ap();
                    }
                }
                SystemReg::ICC_SRE_EL1 => {}
                _ => return false,
            }
            true
        }

        fn sgi(
            &self,
            this: &mut Redistributor,
            _group1: bool,
            value: u64,
            mut wake: impl FnMut(usize),
        ) {
            let value = GicrSgi::from(value);
            for (index, gicr) in self.gicr.iter().enumerate() {
                if (value.irm() && !Arc::ptr_eq(&this.shared, gicr))
                    || (!value.irm()
                        && gicr.mpidr.aff3() == value.aff3()
                        && gicr.mpidr.aff2() == value.aff2()
                        && gicr.mpidr.aff1() == value.aff1()
                        && (1 << gicr.mpidr.aff0()) & value.target_list() != 0)
                {
                    if gicr.raise(value.intid()) {
                        wake(index);
                    }
                }
            }
        }

        pub fn read_sysreg(&self, gicr: &mut Redistributor, reg: SystemReg) -> Option<u64> {
            let v = match reg {
                SystemReg::ICC_IAR0_EL1 => self.ack(gicr, false).into(),
                SystemReg::ICC_IAR1_EL1 => self.ack(gicr, true).into(),
                SystemReg::ICC_HPPIR0_EL1 => self.hppir(gicr, false).into(),
                SystemReg::ICC_HPPIR1_EL1 => self.hppir(gicr, true).into(),
                SystemReg::ICC_RPR_EL1 => {
                    self.running_priority(gicr).unwrap_or(IDLE_PRIORITY).into()
                }
                SystemReg::ICC_PMR_EL1 => gicr.pmr().into(),
                SystemReg::ICC_BPR0_EL1 => gicr.bpr(false).into(),
                SystemReg::ICC_BPR1_EL1 => gicr.bpr(true).into(),
                SystemReg::ICC_CTLR_EL1 => gicr.ctlr(),
                SystemReg::ICC_IGRPEN0_EL1 => gicr.igrpen(false).into(),
                SystemReg::ICC_IGRPEN1_EL1 => gicr.igrpen(true).into(),
                SystemReg::ICC_AP0R0_EL1 | SystemReg::ICC_AP1R0_EL1 => 0,
                SystemReg::ICC_SRE_EL1 => 0x7,
                _ => return None,
            };
            Some(v)
        }

        fn eoi(&self, gicr: &mut Redistributor, group1: bool, intid: u32) {
            if intid == SPURIOUS_INTID {
                return;
            }
            if intid < 32 {
                gicr.eoi(group1, intid);
                return;
            }
            if gicr.index != 0 {
                return;
            }
            tracing::debug!(intid, "gicd eoi");
            let eoi_mode = gicr.eoi_mode();
            let mut state = self.state.lock();
            let word = intid as usize / 32;
            let mask = !(1 << (intid & 31));
            if let Some(pa) = state.prio_active.get_mut(word) {
                *pa &= mask;
            }
            if !eoi_mode {
                if let Some(a) = state.active.get_mut(word) {
                    *a &= mask;
                }
            }
        }

        fn deactivate(&self, gicr: &mut Redistributor, intid: u32) {
            if intid == SPURIOUS_INTID || !gicr.eoi_mode() {
                return;
            }
            if intid < 32 {
                gicr.deactivate(intid);
                return;
            }
            if gicr.index != 0 {
                return;
            }
            let mut state = self.state.lock();
            let word = intid as usize / 32;
            let mask = !(1 << (intid & 31));
            if let Some(pa) = state.prio_active.get_mut(word) {
                *pa &= mask;
            }
            if let Some(a) = state.active.get_mut(word) {
                *a &= mask;
            }
        }

        fn write32(&self, address: GicdRegister, value: u32) -> bool {
            assert!(address.0 & 3 == 0);
            match address {
                GicdRegister::CTLR => {
                    let ctlr = GicdCtlr::from(value);
                    let mut state = self.state.lock();
                    let state = &mut *state;
                    state.enable_grp0 = ctlr.enable_grp0();
                    state.enable_grp1 = ctlr.enable_grp1();
                }
                r if GicdRegister::IGROUPR.contains(&r.0) => {
                    let n = (r.0 & 0x7f) / 4;
                    if n != 0 {
                        if let Some(group) = self.state.lock().group.get_mut(n as usize) {
                            *group = value;
                        }
                    }
                }
                r if GicdRegister::ISENABLER.contains(&r.0) => {
                    let n = (r.0 & 0x7f) / 4;
                    if n != 0 {
                        if let Some(enable) = self.state.lock().enable.get_mut(n as usize) {
                            *enable |= value;
                        }
                    }
                }
                r if GicdRegister::ICENABLER.contains(&r.0) => {
                    let n = (r.0 & 0x7f) / 4;
                    if n != 0 {
                        if let Some(enable) = self.state.lock().enable.get_mut(n as usize) {
                            *enable &= !value;
                        }
                    }
                }
                r if GicdRegister::ICFGR.contains(&r.0) => {
                    let n = (r.0 & 0xff) / 4;
                    if n >= 2 {
                        if let Some(cfg) = self.state.lock().cfg.get_mut(n as usize) {
                            // The low bit of each bit pair is res0.
                            *cfg = value & 0xaaaaaaaa;
                        }
                    }
                }
                r if GicdRegister::IPRIORITYR.contains(&r.0) => {
                    let n = (r.0 & 0x3ff) / 4;
                    if n >= 8 {
                        if let Some(priority) = self.state.lock().priority.get_mut(n as usize) {
                            *priority = value;
                        }
                    }
                }
                r if GicdRegister::ISACTIVER.contains(&r.0) => {
                    let n = (r.0 & 0x7f) / 4;
                    if n != 0 {
                        let mut state = self.state.lock();
                        if let Some(active) = state.active.get_mut(n as usize) {
                            *active |= value;
                        }
                        if let Some(pa) = state.prio_active.get_mut(n as usize) {
                            *pa |= value;
                        }
                    }
                }
                r if GicdRegister::ICACTIVER.contains(&r.0) => {
                    let n = (r.0 & 0x7f) / 4;
                    if n != 0 {
                        let mut state = self.state.lock();
                        if let Some(active) = state.active.get_mut(n as usize) {
                            *active &= !value;
                        }
                        if let Some(pa) = state.prio_active.get_mut(n as usize) {
                            *pa &= !value;
                        }
                    }
                }
                _ => return false,
            }
            true
        }

        fn read32(&self, address: GicdRegister) -> Option<u32> {
            assert!(address.0 & 3 == 0);
            let v = match address {
                GicdRegister::PIDR2 => {
                    // GICv3
                    3 << 4
                }
                GicdRegister::TYPER => GicdTyper::new()
                    .with_it_lines_number(31)
                    .with_security_extn(true)
                    .with_id_bits(5)
                    .into(),
                GicdRegister::IIDR => 0,
                GicdRegister::TYPER2 => GicdTyper2::new().into(),
                GicdRegister::CTLR => {
                    let state = self.state.lock();
                    GicdCtlr::new()
                        .with_enable_grp0(state.enable_grp0)
                        .with_enable_grp1(state.enable_grp1)
                        .with_ds(true)
                        .with_are(true)
                        .into()
                }
                r if GicdRegister::IGROUPR.contains(&r.0) => {
                    let n = (r.0 & 0x7f) / 4;
                    self.state
                        .lock()
                        .group
                        .get(n as usize)
                        .copied()
                        .unwrap_or(0)
                }
                r if GicdRegister::ICENABLER.contains(&r.0)
                    || GicdRegister::ISENABLER.contains(&r.0) =>
                {
                    let n = (r.0 & 0x7f) / 4;
                    self.state
                        .lock()
                        .enable
                        .get(n as usize)
                        .copied()
                        .unwrap_or(0)
                }
                r if GicdRegister::ICFGR.contains(&r.0) => {
                    let n = (r.0 & 0xff) / 4;
                    self.state.lock().cfg.get(n as usize).copied().unwrap_or(0)
                }
                r if GicdRegister::IPRIORITYR.contains(&r.0) => {
                    let n = (r.0 & 0x3ff) / 4;
                    self.state
                        .lock()
                        .priority
                        .get(n as usize)
                        .copied()
                        .unwrap_or(0)
                }
                r if GicdRegister::ICACTIVER.contains(&r.0)
                    || GicdRegister::ISACTIVER.contains(&r.0) =>
                {
                    let n = (r.0 & 0x7f) / 4;
                    self.state
                        .lock()
                        .active
                        .get(n as usize)
                        .copied()
                        .unwrap_or(0)
                }
                r if GicdRegister::ICPENDR.contains(&r.0)
                    || GicdRegister::ISPENDR.contains(&r.0) =>
                {
                    let n = (r.0 & 0x7f) / 4;
                    self.state
                        .lock()
                        .pending
                        .get(n as usize)
                        .copied()
                        .unwrap_or(0)
                }
                _ => return None,
            };
            Some(v)
        }

        fn write64(&self, address: GicdRegister, value: u64) -> bool {
            assert!(address.0 & 7 == 0);
            match address {
                r if GicdRegister::IROUTER.contains(&r.0) => {
                    let n = (r.0 & 0x1fff) / 8;
                    if n >= 32 {
                        if let Some(route) = self.state.lock().route.get_mut(n as usize) {
                            *route = value;
                        }
                    }
                }
                _ => return false,
            }
            true
        }

        fn read64(&self, address: GicdRegister) -> Option<u64> {
            assert!(address.0 & 7 == 0);
            let v = match address {
                r if GicdRegister::IROUTER.contains(&r.0) => {
                    let n = (r.0 & 0x1fff) / 8;
                    self.state
                        .lock()
                        .route
                        .get(n as usize)
                        .copied()
                        .unwrap_or(0)
                }
                _ => return None,
            };
            Some(v)
        }

        pub fn read(&self, address: u64, data: &mut [u8]) -> bool {
            if self.gicd_range.contains_addr(address) {
                self.read_gicd(address - self.gicd_range.start(), data);
            } else if self.gicr_range.contains_addr(address) {
                let vp = (address - self.gicr_range.start()) / aarch64defs::GIC_REDISTRIBUTOR_SIZE;
                if let Some(gicr) = self.gicr.get(vp as usize) {
                    gicr.read(address - self.gicr_range.start(), data);
                } else {
                    tracelimit::warn_ratelimited!(
                        address,
                        ?data,
                        "gicr read unallocated redistributor"
                    );
                    data.fill(0);
                }
            } else {
                return false;
            }
            true
        }

        fn read_gicd(&self, address: u64, data: &mut [u8]) {
            if address & (data.len() as u64 - 1) != 0 {
                data.fill(!0);
                tracing::warn!(address, ?data, "gicd read unaligned access");
                return;
            }
            let address = GicdRegister(address as u16);
            let handled = match data.len() {
                1 if GicdRegister::IPRIORITYR.contains(&address.0) => {
                    let intid = (address.0 - GicdRegister::IPRIORITYR.start) as usize;
                    data[0] = read_priority_byte(&self.state.lock().priority, intid).unwrap_or(0);
                    true
                }
                4 => {
                    if let Some(v) = self.read32(address) {
                        data.copy_from_slice(&v.to_ne_bytes());
                        true
                    } else {
                        false
                    }
                }
                8 => {
                    if let Some(v) = self.read64(address) {
                        data.copy_from_slice(&v.to_ne_bytes());
                        true
                    } else {
                        false
                    }
                }
                _ => false,
            };
            if !handled {
                data.fill(0);
                tracelimit::warn_ratelimited!(?address, ?data, "unsupported gicd register read");
            }
        }

        pub fn write(&self, address: u64, data: &[u8]) -> bool {
            if self.gicd_range.contains_addr(address) {
                self.write_gicd(address - self.gicd_range.start(), data);
            } else if self.gicr_range.contains_addr(address) {
                let vp = (address - self.gicr_range.start()) / aarch64defs::GIC_REDISTRIBUTOR_SIZE;
                if let Some(gicr) = self.gicr.get(vp as usize) {
                    gicr.write(address - self.gicr_range.start(), data);
                } else {
                    tracelimit::warn_ratelimited!(
                        address,
                        ?data,
                        "gicr write unallocated redistributor"
                    );
                }
            } else {
                return false;
            }
            true
        }

        fn write_gicd(&self, address: u64, data: &[u8]) {
            if address & (data.len() as u64 - 1) != 0 {
                tracing::warn!(address, ?data, "gicd write unaligned access");
                return;
            }
            let address = GicdRegister(address as u16);
            let handled = match data.len() {
                1 if GicdRegister::IPRIORITYR.contains(&address.0) => {
                    let intid = (address.0 - GicdRegister::IPRIORITYR.start) as usize;
                    if intid >= 32 {
                        write_priority_byte(&mut self.state.lock().priority, intid, data[0]);
                    }
                    true
                }
                4 => self.write32(address, u32::from_ne_bytes(data.try_into().unwrap())),
                8 => self.write64(address, u64::from_ne_bytes(data.try_into().unwrap())),
                _ => false,
            };
            if !handled {
                tracelimit::warn_ratelimited!(?address, ?data, "unsupported gicd register write");
            }
        }
    }
}

mod gicr {
    use super::IDLE_PRIORITY;
    use super::can_signal;
    use super::min_opt;
    use super::read_priority_byte;
    use super::write_priority_byte;
    use aarch64defs::MpidrEl1;
    use aarch64defs::gic::GicrCtlr;
    use aarch64defs::gic::GicrRdRegister;
    use aarch64defs::gic::GicrSgiRegister;
    use aarch64defs::gic::GicrTyper;
    use aarch64defs::gic::GicrWaker;
    use inspect::Inspect;
    use parking_lot::Mutex;
    use std::sync::Arc;
    use std::sync::atomic::AtomicU32;
    use std::sync::atomic::Ordering;

    #[derive(Debug, Inspect)]
    pub struct Redistributor {
        #[inspect(flatten)]
        pub(super) shared: Arc<SharedState>,
        pub(super) index: usize,
    }

    #[derive(Debug, Inspect)]
    pub(crate) struct SharedState {
        pub(super) pending: AtomicU32,
        #[inspect(with = "|&x| u64::from(x)")]
        pub(super) mpidr: MpidrEl1,
        last: bool,
        mutable: Mutex<SharedMutState>,
    }

    #[derive(Debug, Inspect)]
    struct SharedMutState {
        #[inspect(hex)]
        active: u32,
        #[inspect(hex)]
        prio_active: u32,
        #[inspect(hex)]
        group: u32,
        #[inspect(hex)]
        enable: u32,
        #[inspect(hex)]
        ppi_cfg: u32,
        #[inspect(iter_by_index)]
        priority: [u32; 8],
        #[inspect(hex)]
        pmr: u8,
        bpr0: u8,
        bpr1: u8,
        cbpr: bool,
        eoi_mode: bool,
        igrpen0: bool,
        igrpen1: bool,
        sleep: bool,
    }

    impl SharedMutState {
        fn effective_bpr(&self, group1: bool) -> u8 {
            if group1 && !self.cbpr {
                self.bpr1
            } else {
                self.bpr0
            }
        }

        fn running_priority(&self) -> Option<u8> {
            let mut mask = self.prio_active;
            let mut rpr = None;
            while mask != 0 {
                let intid = mask.trailing_zeros();
                mask &= mask - 1;
                let prio = read_priority_byte(&self.priority, intid as usize).unwrap_or(0);
                rpr = min_opt(rpr, Some(prio));
            }
            rpr
        }

        fn best_pending(&self, pending: u32, group1: bool) -> Option<(u32, u8)> {
            if (group1 && !self.igrpen1) || (!group1 && !self.igrpen0) {
                return None;
            }
            let grp = if group1 { self.group } else { !self.group };
            let mut mask = pending & !self.active & self.enable & grp;
            let mut best: Option<(u32, u8)> = None;
            while mask != 0 {
                let intid = 31 - mask.leading_zeros();
                mask &= !(1 << intid);
                let prio = read_priority_byte(&self.priority, intid as usize).unwrap_or(0);
                if best.is_none_or(|(_, best_prio)| prio < best_prio) {
                    best = Some((intid, prio));
                }
            }
            best
        }
    }

    impl SharedState {
        pub fn raise(&self, intid: u32) -> bool {
            let mask = 1 << intid;
            self.pending.fetch_or(mask, Ordering::Relaxed) & mask == 0
        }

        pub fn read(&self, address: u64, data: &mut [u8]) {
            if address & (data.len() as u64 - 1) != 0 {
                data.fill(!0);
                tracing::warn!(address, ?data, "gicr read unaligned access");
                return;
            }

            if address & 0x10000 == 0 {
                let address = GicrRdRegister(address as u16);
                let handled = match data.len() {
                    4 => {
                        if let Some(v) = self.rd_read32(address) {
                            data.copy_from_slice(&v.to_ne_bytes());
                            true
                        } else {
                            false
                        }
                    }
                    8 => {
                        if let Some(v) = self.rd_read64(address) {
                            data.copy_from_slice(&v.to_ne_bytes());
                            true
                        } else {
                            false
                        }
                    }
                    _ => false,
                };
                if !handled {
                    data.fill(0);
                    tracelimit::warn_ratelimited!(?address, "unsupported gicr rd register read");
                }
            } else {
                let address = GicrSgiRegister(address as u16);
                let handled = match data.len() {
                    1 if GicrSgiRegister::IPRIORITYR.contains(&address.0) => {
                        let intid = (address.0 - GicrSgiRegister::IPRIORITYR.start) as usize;
                        data[0] = read_priority_byte(&self.mutable.lock().priority, intid).unwrap();
                        true
                    }
                    4 => {
                        if let Some(v) = self.sgi_read32(address) {
                            data.copy_from_slice(&v.to_ne_bytes());
                            true
                        } else {
                            false
                        }
                    }
                    _ => false,
                };
                if !handled {
                    data.fill(0);
                    tracelimit::warn_ratelimited!(
                        ?address,
                        ?data,
                        "unsupported gicr sgi register read"
                    );
                }
            }
        }

        pub fn write(&self, address: u64, data: &[u8]) {
            if address & (data.len() as u64 - 1) != 0 {
                tracing::warn!(address, ?data, "gicr write unaligned access");
                return;
            }

            if address & 0x10000 == 0 {
                let address = GicrRdRegister(address as u16);
                let handled = match data.len() {
                    4 => {
                        let data = u32::from_ne_bytes(data.try_into().unwrap());
                        self.rd_write32(address, data)
                    }
                    8 => {
                        let data = u64::from_ne_bytes(data.try_into().unwrap());
                        self.rd_write64(address, data)
                    }
                    _ => false,
                };
                if !handled {
                    tracelimit::warn_ratelimited!(
                        ?address,
                        ?data,
                        "unsupported gicr rd register write"
                    );
                }
            } else {
                let address = GicrSgiRegister(address as u16);
                let handled = match data.len() {
                    1 if GicrSgiRegister::IPRIORITYR.contains(&address.0) => {
                        let intid = (address.0 - GicrSgiRegister::IPRIORITYR.start) as usize;
                        assert!(write_priority_byte(
                            &mut self.mutable.lock().priority,
                            intid,
                            data[0],
                        ));
                        true
                    }
                    4 => {
                        let data = u32::from_ne_bytes(data.try_into().unwrap());
                        self.sgi_write32(address, data)
                    }
                    _ => false,
                };
                if !handled {
                    tracelimit::warn_ratelimited!(
                        ?address,
                        ?data,
                        "unsupported gicr sgi register write"
                    );
                }
            }
        }

        fn rd_read32(&self, address: GicrRdRegister) -> Option<u32> {
            let v = match address {
                GicrRdRegister::PIDR2 => {
                    // GICv3
                    3 << 4
                }
                GicrRdRegister::CTLR => GicrCtlr::new().into(),
                GicrRdRegister::WAKER => {
                    let sleep = self.mutable.lock().sleep;
                    GicrWaker::new()
                        .with_processor_sleep(sleep)
                        .with_children_asleep(sleep)
                        .into()
                }
                _ => return None,
            };
            tracing::debug!(?address, v, "gicr rd read32");
            Some(v)
        }

        fn rd_write32(&self, address: GicrRdRegister, data: u32) -> bool {
            match address {
                GicrRdRegister::CTLR => {}
                GicrRdRegister::WAKER => {
                    let v = GicrWaker::from(data);
                    self.mutable.lock().sleep = v.processor_sleep();
                }
                _ => return false,
            }
            tracing::debug!(?address, data, "gicr rd write32");
            true
        }

        fn rd_read64(&self, address: GicrRdRegister) -> Option<u64> {
            let v = match address {
                GicrRdRegister::TYPER => GicrTyper::new()
                    .with_aff0(self.mpidr.aff0())
                    .with_aff1(self.mpidr.aff1())
                    .with_aff2(self.mpidr.aff2())
                    .with_aff3(self.mpidr.aff3())
                    .with_last(self.last)
                    .into(),
                _ => return None,
            };
            Some(v)
        }

        fn rd_write64(&self, _address: GicrRdRegister, _data: u64) -> bool {
            false
        }

        fn sgi_read32(&self, address: GicrSgiRegister) -> Option<u32> {
            let v = match address {
                GicrSgiRegister::IGROUPR0 => self.mutable.lock().group,
                GicrSgiRegister::ICACTIVER0 | GicrSgiRegister::ISACTIVER0 => {
                    self.mutable.lock().active
                }
                GicrSgiRegister::ICENABLER0 | GicrSgiRegister::ISENABLER0 => {
                    self.mutable.lock().enable
                }
                GicrSgiRegister::ICPENDR0 | GicrSgiRegister::ISPENDR0 => {
                    self.pending.load(Ordering::Relaxed)
                }
                GicrSgiRegister::ICFGR0 => {
                    // SGIs are always edge triggered.
                    0xaaaaaaaa
                }
                GicrSgiRegister::ICFGR1 => self.mutable.lock().ppi_cfg,
                r if GicrSgiRegister::IPRIORITYR.contains(&r.0) => {
                    let n = (r.0 & 0x1f) / 4;
                    self.mutable.lock().priority[n as usize]
                }
                _ => return None,
            };
            tracing::debug!(?address, v, "gicr sgi read32");
            Some(v)
        }

        fn sgi_write32(&self, address: GicrSgiRegister, data: u32) -> bool {
            match address {
                GicrSgiRegister::IGROUPR0 => self.mutable.lock().group = data,
                GicrSgiRegister::ISACTIVER0 => {
                    let mut state = self.mutable.lock();
                    state.active |= data;
                    state.prio_active |= data;
                }
                GicrSgiRegister::ICACTIVER0 => {
                    let mut state = self.mutable.lock();
                    state.active &= !data;
                    state.prio_active &= !data;
                }
                GicrSgiRegister::ISENABLER0 => self.mutable.lock().enable |= data,
                GicrSgiRegister::ICENABLER0 => self.mutable.lock().enable &= !data,
                GicrSgiRegister::ISPENDR0 => {
                    self.pending.fetch_or(data, Ordering::Relaxed);
                }
                GicrSgiRegister::ICPENDR0 => {
                    self.pending.fetch_and(!data, Ordering::Relaxed);
                }
                GicrSgiRegister::ICFGR0 => {
                    // Cannot change trigger mode for SGIs.
                }
                GicrSgiRegister::ICFGR1 => self.mutable.lock().ppi_cfg = data,
                r if GicrSgiRegister::IPRIORITYR.contains(&r.0) => {
                    let n = (r.0 & 0x1f) / 4;
                    self.mutable.lock().priority[n as usize] = data;
                }
                _ => return false,
            }
            tracing::debug!(?address, data, "gicr sgi write32");
            true
        }
    }

    pub(super) struct CpuIfSnapshot {
        pub pmr: u8,
        pub bpr0: u8,
        pub bpr1: u8,
        pub igrpen0: bool,
        pub igrpen1: bool,
        pub rpr: Option<u8>,
        pub g0: Option<(u32, u8)>,
        pub g1: Option<(u32, u8)>,
    }

    impl Redistributor {
        pub(crate) fn new(index: usize, mpidr: u64, last: bool) -> (Self, Arc<SharedState>) {
            let shared = Arc::new(SharedState {
                pending: AtomicU32::new(0),
                mpidr: mpidr.into(),
                last,
                mutable: Mutex::new(SharedMutState {
                    active: 0,
                    prio_active: 0,
                    // Without EL3 firmware, default non-secure interrupts to Group 1NS.
                    group: !0,
                    enable: 0,
                    ppi_cfg: 0,
                    priority: [0; 8],
                    pmr: IDLE_PRIORITY,
                    bpr0: 0,
                    bpr1: 0,
                    cbpr: false,
                    eoi_mode: false,
                    igrpen0: true,
                    igrpen1: true,
                    sleep: false,
                }),
            });
            (
                Self {
                    index,
                    shared: shared.clone(),
                },
                shared,
            )
        }

        pub fn raise(&mut self, intid: u32) {
            self.shared.pending.fetch_or(1 << intid, Ordering::Relaxed);
        }

        pub(super) fn running_priority(&self) -> Option<u8> {
            self.shared.mutable.lock().running_priority()
        }

        pub(super) fn cpu_if_snapshot(&self) -> CpuIfSnapshot {
            let pending = self.shared.pending.load(Ordering::Relaxed);
            let state = self.shared.mutable.lock();
            CpuIfSnapshot {
                pmr: state.pmr,
                bpr0: state.effective_bpr(false),
                bpr1: state.effective_bpr(true),
                igrpen0: state.igrpen0,
                igrpen1: state.igrpen1,
                rpr: state.running_priority(),
                g0: state.best_pending(pending, false),
                g1: state.best_pending(pending, true),
            }
        }

        pub(super) fn pmr(&self) -> u8 {
            self.shared.mutable.lock().pmr
        }

        pub(super) fn set_pmr(&mut self, pmr: u8) {
            self.shared.mutable.lock().pmr = pmr;
        }

        pub(super) fn bpr(&self, group1: bool) -> u8 {
            let state = self.shared.mutable.lock();
            if group1 { state.bpr1 } else { state.bpr0 }
        }

        pub(super) fn set_bpr(&mut self, group1: bool, bpr: u8) {
            let mut state = self.shared.mutable.lock();
            if group1 {
                state.bpr1 = bpr & 7;
            } else {
                state.bpr0 = bpr & 7;
            }
        }

        pub(super) fn ctlr(&self) -> u64 {
            let state = self.shared.mutable.lock();
            // PRIbits = 4 (5 priority bits, matching Apple Silicon / standard GICv3
            // so guests only access ICC_AP0R0_EL1 / ICC_AP1R0_EL1), A3V = 1.
            (4 << 8) | (1 << 15) | (u64::from(state.eoi_mode) << 1) | u64::from(state.cbpr)
        }

        pub(super) fn clear_ap(&mut self) {
            self.shared.mutable.lock().prio_active = 0;
        }

        pub(super) fn set_ctlr(&mut self, ctlr: u64) {
            let mut state = self.shared.mutable.lock();
            state.cbpr = (ctlr & 1) != 0;
            state.eoi_mode = (ctlr & (1 << 1)) != 0;
        }

        pub(super) fn eoi_mode(&self) -> bool {
            self.shared.mutable.lock().eoi_mode
        }

        pub(super) fn igrpen(&self, group1: bool) -> bool {
            let state = self.shared.mutable.lock();
            if group1 { state.igrpen1 } else { state.igrpen0 }
        }

        pub(super) fn set_igrpen(&mut self, group1: bool, en: bool) {
            let mut state = self.shared.mutable.lock();
            if group1 {
                state.igrpen1 = en;
            } else {
                state.igrpen0 = en;
            }
        }

        pub fn is_pending_or_active(&self, intid: u32) -> bool {
            let state = self.shared.mutable.lock();
            (self.shared.pending.load(Ordering::Relaxed) | state.active) & (1 << intid) != 0
        }

        #[cfg(test)]
        pub(crate) fn ack(&mut self, group1: bool) -> Option<u32> {
            self.ack_group(group1, None)
        }

        pub(super) fn ack_group(&mut self, group1: bool, extra_rpr: Option<u8>) -> Option<u32> {
            let pending = self.shared.pending.load(Ordering::Relaxed);
            if pending == 0 {
                return None;
            }
            let mut state = self.shared.mutable.lock();
            let (intid, prio) = state.best_pending(pending, group1)?;
            let rpr = min_opt(state.running_priority(), extra_rpr);
            let bpr = state.effective_bpr(group1);
            if !can_signal(prio, state.pmr, bpr, rpr) {
                return None;
            }
            tracing::trace!(intid, prio, "ack");
            self.shared
                .pending
                .fetch_and(!(1 << intid), Ordering::Relaxed);
            state.active |= 1 << intid;
            state.prio_active |= 1 << intid;
            Some(intid)
        }

        pub(crate) fn eoi(&mut self, _group1: bool, intid: u32) {
            assert!(intid < 32);
            tracing::trace!(intid, "eoi");
            let mut state = self.shared.mutable.lock();
            state.prio_active &= !(1 << intid);
            if !state.eoi_mode {
                state.active &= !(1 << intid);
            }
        }

        pub(super) fn deactivate(&mut self, intid: u32) {
            assert!(intid < 32);
            tracing::trace!(intid, "dir");
            let mut state = self.shared.mutable.lock();
            state.prio_active &= !(1 << intid);
            state.active &= !(1 << intid);
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use test_with_tracing::test;

        #[test]
        fn distributor_ack_skips_active_and_empty_bits() {
            let mut distributor = crate::Distributor::new(
                0,
                memory_range::MemoryRange::new(
                    0x100000..0x100000 + aarch64defs::GIC_REDISTRIBUTOR_SIZE,
                ),
                64,
            );
            let mut gicr = distributor.add_redistributor(0, true);
            assert_eq!(distributor.ack(&mut gicr, true), 1023);

            distributor.set_pending(32, true);
            distributor.set_pending(63, true);
            assert_eq!(distributor.ack(&mut gicr, true), 1023);

            assert!(distributor.write(
                u64::from(aarch64defs::gic::GicdRegister::ISENABLER.start) + 4,
                &((1u32 << 0) | (1u32 << 31)).to_le_bytes(),
            ));
            assert_eq!(distributor.ack(&mut gicr, true), 63);
            // Equal-priority SPI 32 cannot preempt active SPI 63 until EOI.
            assert_eq!(distributor.ack(&mut gicr, true), 1023);
            assert!(distributor.write_sysreg(
                &mut gicr,
                aarch64defs::SystemReg::ICC_EOIR1_EL1,
                63,
                |_| {},
            ));
            assert_eq!(distributor.ack(&mut gicr, true), 32);
            assert_eq!(distributor.ack(&mut gicr, true), 1023);

            distributor.set_pending(32, true);
            assert_eq!(distributor.ack(&mut gicr, true), 1023);
        }

        #[test]
        fn ack_selects_highest_pending_inactive_bit() {
            let (mut gicr, shared) = Redistributor::new(0, 0, true);
            assert_eq!(gicr.ack(true), None);

            for intid in [0, 7, 27, 31] {
                gicr.raise(intid);
            }
            assert_eq!(gicr.ack(true), None);

            assert!(
                shared.sgi_write32(GicrSgiRegister::ISENABLER0, (1 << 0) | (1 << 7) | (1 << 31),)
            );
            assert_eq!(gicr.ack(true), Some(31));
            // Equal-priority interrupts wait until the active interrupt EOIs.
            assert_eq!(gicr.ack(true), None);
            gicr.raise(31);
            assert_eq!(gicr.ack(true), None);
            gicr.eoi(true, 31);
            assert_eq!(gicr.ack(true), Some(31));
            gicr.eoi(true, 31);
            assert_eq!(gicr.ack(true), Some(7));
            gicr.eoi(true, 7);
            assert_eq!(gicr.ack(true), Some(0));
            gicr.eoi(true, 0);
            assert_eq!(gicr.ack(true), None);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use aarch64defs::SystemReg;
    use aarch64defs::gic::GicdRegister;
    use memory_range::MemoryRange;
    use test_with_tracing::test;

    fn spi(intid: u32, edge: bool) -> (Distributor, Redistributor) {
        let mut distributor = Distributor::new(
            0,
            MemoryRange::new(0x20000..0x20000 + aarch64defs::GIC_REDISTRIBUTOR_SIZE),
            160,
        );
        let redistributor = distributor.add_redistributor(0, true);
        assert!(distributor.write(
            u64::from(GicdRegister::ICFGR.start) + u64::from(intid / 16 * 4),
            &(u32::from(edge) << ((intid & 15) * 2 + 1)).to_le_bytes(),
        ));
        assert!(distributor.write(
            u64::from(GicdRegister::ISENABLER.start) + u64::from(intid / 32 * 4),
            &(1u32 << (intid & 31)).to_le_bytes(),
        ));
        (distributor, redistributor)
    }

    #[test]
    fn edge_triggered_spi_pulse_stays_pending_until_acknowledged() {
        for intid in [32, 39, 47, 48, 63] {
            let (distributor, mut redistributor) = spi(intid, true);
            for _ in 0..2 {
                assert_eq!(distributor.set_pending(intid, true), Some(0));
                assert_eq!(distributor.set_pending(intid, false), None);
                assert!(distributor.irq_pending(&redistributor));
                assert_eq!(distributor.ack(&mut redistributor, true), intid);
                assert!(!distributor.irq_pending(&redistributor));
                assert!(distributor.write_sysreg(
                    &mut redistributor,
                    SystemReg::ICC_EOIR1_EL1,
                    u64::from(intid),
                    |_| {},
                ));
                assert_eq!(distributor.ack(&mut redistributor, true), 1023);
            }
        }
    }

    #[test]
    fn level_triggered_spi_deassertion_clears_pending() {
        let (distributor, mut redistributor) = spi(39, false);
        distributor.set_pending(39, true);
        assert!(distributor.irq_pending(&redistributor));
        distributor.set_pending(39, false);
        assert!(!distributor.irq_pending(&redistributor));
        assert_eq!(distributor.ack(&mut redistributor, true), 1023);
    }

    #[test]
    fn priority_write_preserves_level_triggered_spi_configuration() {
        let (distributor, mut redistributor) = spi(130, false);
        let address = u64::from(GicdRegister::IPRIORITYR.start) + 8 * 4;
        assert!(distributor.write(address, &0xa0a0a0a0u32.to_le_bytes()));
        let mut priority = [0; 4];
        assert!(distributor.read(address, &mut priority));
        assert_eq!(u32::from_le_bytes(priority), 0xa0a0a0a0);

        distributor.set_pending(130, true);
        assert!(distributor.irq_pending(&redistributor));
        distributor.set_pending(130, false);
        assert!(!distributor.irq_pending(&redistributor));
        assert_eq!(distributor.ack(&mut redistributor, true), 1023);
    }

    #[test]
    fn byte_priority_access_updates_single_interrupt_lane() {
        let (distributor, _redistributor) = spi(39, false);

        // Byte writes and reads on GICD_IPRIORITYR (SPIs 35 and 39).
        let gicd_word = u64::from(GicdRegister::IPRIORITYR.start) + 32;
        assert!(distributor.write(gicd_word, &0x11223344u32.to_le_bytes()));
        assert!(distributor.write(gicd_word + 3, &[0x40]));
        assert!(distributor.write(gicd_word + 7, &[0x50]));

        let mut word = [0u8; 4];
        assert!(distributor.read(gicd_word, &mut word));
        assert_eq!(u32::from_le_bytes(word), 0x40223344);

        let mut byte = [0u8; 1];
        assert!(distributor.read(gicd_word + 3, &mut byte));
        assert_eq!(byte, [0x40]);
        assert!(distributor.read(gicd_word + 7, &mut byte));
        assert_eq!(byte, [0x50]);

        // Byte writes and reads on GICR_IPRIORITYR (SGI 8 and PPI 27).
        let gicr_sgi_prio =
            0x20000 + 0x10000 + u64::from(aarch64defs::gic::GicrSgiRegister::IPRIORITYR.start);
        assert!(distributor.write(gicr_sgi_prio + 8, &0xaabbccddu32.to_le_bytes()));
        assert!(distributor.write(gicr_sgi_prio + 8, &[0x30]));
        assert!(distributor.write(gicr_sgi_prio + 27, &[0x60]));

        assert!(distributor.read(gicr_sgi_prio + 8, &mut word));
        assert_eq!(u32::from_le_bytes(word), 0xaabbcc30);
        assert!(distributor.read(gicr_sgi_prio + 8, &mut byte));
        assert_eq!(byte, [0x30]);
        assert!(distributor.read(gicr_sgi_prio + 27, &mut byte));
        assert_eq!(byte, [0x60]);
    }

    #[test]
    fn running_priority_and_pmr_prevent_lower_priority_preemption() {
        let (distributor, mut gicr) = spi(39, true);
        let sgi_base = 0x20000 + 0x10000;
        let prio_base = sgi_base + u64::from(aarch64defs::gic::GicrSgiRegister::IPRIORITYR.start);
        let enable_addr = sgi_base + u64::from(aarch64defs::gic::GicrSgiRegister::ISENABLER0.0);

        // Configure SGI 0 (prio 0x10), SGI 4 (prio 0x20), and SGI 8 (prio 0xb0).
        assert!(distributor.write(prio_base, &[0x10]));
        assert!(distributor.write(prio_base + 4, &[0x20]));
        assert!(distributor.write(prio_base + 8, &[0xb0]));
        assert!(distributor.write(
            enable_addr,
            &((1u32 << 0) | (1 << 4) | (1 << 8)).to_le_bytes()
        ));

        // PMR = 0x80 masks SGI 8 (0xb0) while allowing SGI 4 (0x20).
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_PMR_EL1, 0x80, |_| {}));
        gicr.raise(8);
        assert!(!distributor.irq_pending(&gicr));
        assert_eq!(distributor.ack(&mut gicr, true), 1023);

        // Unmask PMR = 0xff, raise SGI 4 (0x20) alongside pending SGI 8 (0xb0):
        // SGI 4 must be acknowledged first, and while SGI 4 is active, SGI 8
        // must NOT preempt it.
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_PMR_EL1, 0xff, |_| {}));
        gicr.raise(4);
        assert_eq!(distributor.ack(&mut gicr, true), 4);
        assert_eq!(
            distributor.read_sysreg(&mut gicr, SystemReg::ICC_RPR_EL1),
            Some(0x20)
        );
        assert!(!distributor.irq_pending(&gicr));
        assert_eq!(distributor.ack(&mut gicr, true), 1023);

        // Higher-priority SGI 0 (0x10 < 0x20) CAN preempt SGI 4 when BPR1 = 0,
        // unless BPR1 = 7 disables preemption.
        gicr.raise(0);
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_BPR1_EL1, 7, |_| {}));
        assert!(!distributor.irq_pending(&gicr));
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_BPR1_EL1, 0, |_| {}));
        assert!(distributor.irq_pending(&gicr));
        assert_eq!(distributor.ack(&mut gicr, true), 0);

        // EOI SGI 0 then SGI 4; deferred SGI 8 now becomes signalable.
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_EOIR1_EL1, 0, |_| {}));
        assert!(!distributor.irq_pending(&gicr));
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_EOIR1_EL1, 4, |_| {}));
        assert!(distributor.irq_pending(&gicr));
        assert_eq!(distributor.ack(&mut gicr, true), 8);
        assert!(distributor.write_sysreg(&mut gicr, SystemReg::ICC_EOIR1_EL1, 8, |_| {}));
        assert_eq!(
            distributor.read_sysreg(&mut gicr, SystemReg::ICC_RPR_EL1),
            Some(0xff)
        );
    }
}
