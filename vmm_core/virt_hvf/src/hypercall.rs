// Copyright (c) Microsoft Corporation.
// Licensed under the MIT License.

//! Hypercall exit handling.

use crate::HvfProcessor;
use hv1_hypercall::Arm64RegisterState;
use hv1_hypercall::GetVpRegisters;
use hv1_hypercall::HvRepResult;
use hv1_hypercall::NotifyLongSpinWait;
use hv1_hypercall::PostMessage;
use hv1_hypercall::SetVpRegisters;
use hv1_hypercall::SignalEvent;
use hvdef::HvArm64RegisterName;
use hvdef::HvError;
use hvdef::Vtl;
use hvdef::hypercall::HvRegisterAssoc;
use std::sync::atomic::Ordering;

pub(crate) struct HvfHypercallHandler<'a, 'b> {
    vp: &'a mut HvfProcessor<'b>,
}

impl<'a, 'b> HvfHypercallHandler<'a, 'b> {
    pub const DISPATCHER: hv1_hypercall::Dispatcher<Self> = hv1_hypercall::dispatcher!(
        Self,
        [
            hv1_hypercall::HvGetVpRegisters,
            hv1_hypercall::HvSetVpRegisters,
            hv1_hypercall::HvNotifyLongSpinWait,
            hv1_hypercall::HvPostMessage,
            hv1_hypercall::HvSignalEvent,
        ]
    );

    pub fn new(vp: &'a mut HvfProcessor<'b>) -> Self {
        Self { vp }
    }
}

impl Arm64RegisterState for HvfHypercallHandler<'_, '_> {
    fn pc(&mut self) -> u64 {
        self.vp.vcpu.pc()
    }

    fn set_pc(&mut self, pc: u64) {
        tracing::trace!(pc, "set pc");
        self.vp.vcpu.set_pc(pc)
    }

    fn x(&mut self, n: u8) -> u64 {
        self.vp.vcpu.gp(n)
    }

    fn set_x(&mut self, n: u8, v: u64) {
        tracing::trace!(n, v, "set x");
        self.vp.vcpu.set_gp(n, v)
    }
}

fn validate_target(
    partition_id: u64,
    vp_index: u32,
    vtl: Option<Vtl>,
    self_vp: u32,
) -> Result<(), HvError> {
    if partition_id != hvdef::HV_PARTITION_ID_SELF
        || (vp_index != hvdef::HV_VP_INDEX_SELF && vp_index != self_vp)
    {
        return Err(HvError::InvalidParameter);
    }
    if vtl.is_some_and(|vtl| vtl != Vtl::Vtl0) {
        return Err(HvError::AccessDenied);
    }
    Ok(())
}

fn validate_overlay_page(guest_memory: &guestmem::GuestMemory, raw: u64) -> Result<u64, HvError> {
    let reg = hvdef::HvRegisterVpAssistPage::from(raw);
    let canonical = u64::from(
        hvdef::HvRegisterVpAssistPage::new()
            .with_enabled(reg.enabled())
            .with_gpa_page_number(reg.gpa_page_number()),
    );
    if raw != canonical {
        return Err(HvError::InvalidParameter);
    }
    if reg.enabled() {
        let gpa = reg
            .gpa_page_number()
            .checked_mul(hvdef::HV_PAGE_SIZE)
            .ok_or(HvError::InvalidParameter)?;
        guest_memory
            .fill_at(gpa, 0, hvdef::HV_PAGE_SIZE as usize)
            .map_err(|_| HvError::InvalidParameter)?;
    }
    Ok(raw)
}

impl GetVpRegisters for HvfHypercallHandler<'_, '_> {
    fn get_vp_registers(
        &mut self,
        partition_id: u64,
        vp_index: u32,
        vtl: Option<Vtl>,
        registers: &[hvdef::HvRegisterName],
        output: &mut [hvdef::HvRegisterValue],
    ) -> HvRepResult {
        validate_target(
            partition_id,
            vp_index,
            vtl,
            self.vp.inner.vp_info.base.vp_index.index(),
        )
        .map_err(|e| (e, 0))?;

        for (i, (&name, output)) in registers.iter().zip(output).enumerate() {
            *output = match name.into() {
                r if (HvArm64RegisterName::Sint0..=HvArm64RegisterName::Eom).contains(&r)
                    || (HvArm64RegisterName::Stimer0Config..=HvArm64RegisterName::Stimer3Count)
                        .contains(&r) =>
                {
                    self.vp.hv1.read_reg(name).map_err(|e| (e, i))?
                }
                HvArm64RegisterName::VpRuntime => 0u64.into(),
                HvArm64RegisterName::TimeRefCount => {
                    self.vp.partition.vmtime.now().as_100ns().into()
                }
                HvArm64RegisterName::VpIndex => self.vp.inner.vp_info.base.vp_index.index().into(),
                HvArm64RegisterName::GuestOsId => self
                    .vp
                    .partition
                    .hv1
                    .guest_os_id
                    .load(Ordering::Relaxed)
                    .into(),
                HvArm64RegisterName::VpAssistPage => self.vp.vp_assist_page.into(),
                HvArm64RegisterName::PartitionInfoPage => self
                    .vp
                    .partition
                    .hv1
                    .partition_info_page
                    .load(Ordering::Relaxed)
                    .into(),
                HvArm64RegisterName::SyncContext => self.vp.sync_context.into(),
                HvArm64RegisterName::SyntheticException => {
                    self.vp.synthetic_exception_vector.into()
                }
                HvArm64RegisterName::HypervisorVersion => 0u128.into(),
                HvArm64RegisterName::PrivilegesAndFeaturesInfo => {
                    let privs = hvdef::HvPartitionPrivilege::new()
                        .with_access_vp_runtime_msr(true)
                        .with_access_partition_reference_counter(true)
                        .with_access_synic_msrs(true)
                        .with_access_synthetic_timer_msrs(true)
                        .with_access_apic_msrs(true)
                        .with_access_hypercall_msrs(true)
                        .with_access_vp_index(true)
                        .with_post_messages(true)
                        .with_signal_events(true)
                        .with_access_vp_registers(true);
                    u128::from(
                        hvdef::HvFeatures::new()
                            .with_privileges(privs)
                            .with_direct_synthetic_timers(true)
                            .with_guest_crash_regs_available(true),
                    )
                    .into()
                }
                HvArm64RegisterName::FeaturesInfo => u128::from(
                    hvdef::HvEnlightenmentInformation::new()
                        .with_deprecate_auto_eoi(true)
                        .with_use_relaxed_timing(true)
                        .with_long_spin_wait_count(0x40),
                )
                .into(),
                HvArm64RegisterName::ImplementationLimitsInfo
                | HvArm64RegisterName::HardwareFeaturesInfo
                | HvArm64RegisterName::CpuManagementFeaturesInfo
                | HvArm64RegisterName::PasidFeaturesInfo
                | HvArm64RegisterName::SkipLevelFeaturesInfo
                | HvArm64RegisterName::NestedVirtFeaturesInfo
                | HvArm64RegisterName::IptFeaturesInfo
                | HvArm64RegisterName::IsolationConfiguration => 0u128.into(),
                HvArm64RegisterName::GuestCrashCtl => {
                    u64::from(hvdef::GuestCrashCtl::new().with_crash_notify(true)).into()
                }
                r if (HvArm64RegisterName::GuestCrashP0..=HvArm64RegisterName::GuestCrashP4)
                    .contains(&r) =>
                {
                    let idx = (r.0 - HvArm64RegisterName::GuestCrashP0.0) as usize;
                    self.vp.partition.hv1.guest_crash_p[idx]
                        .load(Ordering::Relaxed)
                        .into()
                }
                register => {
                    tracing::warn!(?register, "unsupported register get");
                    return Err((HvError::InvalidParameter, i));
                }
            };
        }
        Ok(())
    }
}

impl SetVpRegisters for HvfHypercallHandler<'_, '_> {
    fn set_vp_registers(
        &mut self,
        partition_id: u64,
        vp_index: u32,
        vtl: Option<Vtl>,
        registers: &[HvRegisterAssoc],
    ) -> HvRepResult {
        validate_target(
            partition_id,
            vp_index,
            vtl,
            self.vp.inner.vp_info.base.vp_index.index(),
        )
        .map_err(|e| (e, 0))?;

        for (i, &HvRegisterAssoc { name, value, .. }) in registers.iter().enumerate() {
            match name.into() {
                r if (HvArm64RegisterName::Sint0..=HvArm64RegisterName::Eom).contains(&r)
                    || (HvArm64RegisterName::Stimer0Config..=HvArm64RegisterName::Stimer3Count)
                        .contains(&r) =>
                {
                    self.vp
                        .hv1
                        .write_reg(
                            name,
                            value,
                            &mut HvfNoVtlProtections(&self.vp.partition.guest_memory),
                        )
                        .map_err(|e| (e, i))?;
                }
                HvArm64RegisterName::GuestOsId => self
                    .vp
                    .partition
                    .hv1
                    .guest_os_id
                    .store(value.as_u64(), Ordering::Relaxed),
                HvArm64RegisterName::VpAssistPage => {
                    self.vp.vp_assist_page =
                        validate_overlay_page(&self.vp.partition.guest_memory, value.as_u64())
                            .map_err(|e| (e, i))?;
                }
                HvArm64RegisterName::PartitionInfoPage => {
                    let val =
                        validate_overlay_page(&self.vp.partition.guest_memory, value.as_u64())
                            .map_err(|e| (e, i))?;
                    self.vp
                        .partition
                        .hv1
                        .partition_info_page
                        .store(val, Ordering::Relaxed);
                }
                HvArm64RegisterName::SyncContext => {
                    self.vp.sync_context = value.as_u64();
                }
                HvArm64RegisterName::SyntheticException => {
                    self.vp.synthetic_exception_vector = value.as_u64();
                }
                r if (HvArm64RegisterName::GuestCrashP0..=HvArm64RegisterName::GuestCrashP4)
                    .contains(&r) =>
                {
                    let idx = (r.0 - HvArm64RegisterName::GuestCrashP0.0) as usize;
                    self.vp.partition.hv1.guest_crash_p[idx]
                        .store(value.as_u64(), Ordering::Relaxed);
                }
                HvArm64RegisterName::GuestCrashCtl => {
                    let [p0, p1, p2, p3, p4] = self
                        .vp
                        .partition
                        .hv1
                        .guest_crash_p
                        .each_ref()
                        .map(|p| p.load(Ordering::Relaxed));
                    tracing::error!(
                        p0 = format_args!("{p0:#x}"),
                        p1 = format_args!("{p1:#x}"),
                        p2 = format_args!("{p2:#x}"),
                        p3 = format_args!("{p3:#x}"),
                        p4 = format_args!("{p4:#x}"),
                        ctl = format_args!("{:#x}", value.as_u64()),
                        "guest reported crash"
                    );
                }
                register => {
                    tracing::warn!(?register, "unsupported register set");
                    return Err((HvError::InvalidParameter, i));
                }
            }
        }
        Ok(())
    }
}

struct HvfNoVtlProtections<'a>(&'a guestmem::GuestMemory);
impl<'a> hv1_emulator::VtlProtectAccess for HvfNoVtlProtections<'a> {
    fn check_modify_and_lock_overlay_page(
        &mut self,
        gpn: u64,
        _check_perms: hvdef::HvMapGpaFlags,
        _new_perms: Option<hvdef::HvMapGpaFlags>,
    ) -> Result<guestmem::UserLockedPages, HvError> {
        // Overlay pages are written through the returned locked pages, so lock
        // them for write.
        self.0
            .lock_user_gpns(guestmem::AccessType::Write, &[gpn])
            .map_err(|_| HvError::OperationDenied)
    }

    fn unlock_overlay_page(&mut self, _gpn: u64) -> Result<(), HvError> {
        Ok(())
    }
}

impl NotifyLongSpinWait for HvfHypercallHandler<'_, '_> {
    fn notify_long_spin_wait(&mut self, _spinwait_count: u64) -> hvdef::HvResult<()> {
        self.vp.inner.needs_yield.request_yield();
        std::thread::yield_now();
        Ok(())
    }
}

impl PostMessage for HvfHypercallHandler<'_, '_> {
    fn post_message(&mut self, connection_id: u32, message: &[u8]) -> hvdef::HvResult<()> {
        self.vp
            .partition
            .synic_ports
            .handle_post_message(Vtl::Vtl0, connection_id, false, message)
    }
}

impl SignalEvent for HvfHypercallHandler<'_, '_> {
    fn signal_event(&mut self, connection_id: u32, flag: u16) -> hvdef::HvResult<()> {
        self.vp
            .partition
            .synic_ports
            .handle_signal_event(Vtl::Vtl0, connection_id, flag)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use guestmem::GuestMemory;

    #[test]
    fn validate_target_accepts_self_and_rejects_foreign_vp_or_higher_vtl() {
        assert_eq!(
            validate_target(
                hvdef::HV_PARTITION_ID_SELF,
                hvdef::HV_VP_INDEX_SELF,
                None,
                2
            ),
            Ok(())
        );
        assert_eq!(
            validate_target(hvdef::HV_PARTITION_ID_SELF, 2, Some(Vtl::Vtl0), 2),
            Ok(())
        );
        assert_eq!(
            validate_target(hvdef::HV_PARTITION_ID_SELF, 3, None, 2),
            Err(HvError::InvalidParameter)
        );
        assert_eq!(
            validate_target(1, hvdef::HV_VP_INDEX_SELF, None, 0),
            Err(HvError::InvalidParameter)
        );
        assert_eq!(
            validate_target(
                hvdef::HV_PARTITION_ID_SELF,
                hvdef::HV_VP_INDEX_SELF,
                Some(Vtl::Vtl2),
                0
            ),
            Err(HvError::AccessDenied)
        );
    }

    #[test]
    fn validate_overlay_page_checks_reserved_bits_and_zeroes_mapped_page() {
        let gm = GuestMemory::allocate(0x2000);
        gm.write_at(0x1000, &[0xaa; 64]).unwrap();

        // Reserved bits 1..=11 must be rejected.
        assert_eq!(
            validate_overlay_page(&gm, 0x1003),
            Err(HvError::InvalidParameter)
        );

        // Unmapped GPA must be rejected when enabled.
        assert_eq!(
            validate_overlay_page(&gm, 0x5001),
            Err(HvError::InvalidParameter)
        );

        // Disabled value does not touch guest memory even if GPN is unmapped.
        assert_eq!(validate_overlay_page(&gm, 0x5000), Ok(0x5000));

        // Enabled mapped page is zeroed and returned.
        assert_eq!(validate_overlay_page(&gm, 0x1001), Ok(0x1001));
        let mut buf = [0xffu8; 64];
        gm.read_at(0x1000, &mut buf).unwrap();
        assert_eq!(buf, [0u8; 64]);
    }
}
