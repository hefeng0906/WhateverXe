//
//  kern_xe.hpp
//  WhateverGreen
//
//  Copyright © 2018 vit9696. All rights reserved.
//

#ifndef kern_xe_hpp
#define kern_xe_hpp

#include "kern_dsi_sleep_image.hpp"
#include "kern_tgl_tc_boot.hpp"
#include "kern_dsi_boot.hpp"
#include "kern_dsi_gate.hpp"
#include "kern_dsi_native_cache.hpp"
#include "kern_dsi_apple_timing.hpp"
#include "kern_dsi_ggtt.hpp"
#include "kern_dsi_surface.hpp"
#include "kern_dsi_quiesce.hpp"
#include "kern_dsi_clock.hpp"
#include "kern_dsi_commands.hpp"
#include "kern_dsi_panel.hpp"
#include "kern_dsi_backlight.hpp"
#include "kern_dsi_restart.hpp"
#include "kern_tgl_tc_native.hpp"
#include "kern_tgl_native_fia.hpp"
#include "kern_tgl_hdmi_wiring.hpp"
#include "kern_tgl_combo_dp.hpp"
#include "kern_display13_hdmi_wiring.hpp"
#include "kern_xelp_platform.hpp"
#include "kern_xelp_sst_program.hpp"
#include "kern_vbt.hpp"
#include "kern_alderlake_s.hpp"
#include "kern_xelp_panel_pwm.hpp"
#include "kern_xelp_donor.hpp"
#include "kern_xelp_display_contract.hpp"
#include "kern_xelp_link_requirements.hpp"

#include "kern_dvmt.hpp"
#include <Headers/kern_patcher.hpp>
#include <Headers/kern_devinfo.hpp>
#include <Headers/kern_cpu.hpp>
#include <Headers/kern_disasm.hpp>
#include <IOKit/IOService.h>
#include <IOKit/IOLocks.h>

class IOPCIDevice;
class IOInterruptEventSource;
namespace Display13Clock { struct Readout; }
namespace Display13WM { struct Latch; struct Plan; }
namespace XELP { namespace DSI { struct Profile; } }
namespace EDPTrainingRate { struct WriteOutcome; }

class XE {
public:
	void init();
    void captureFirmware(IOPCIDevice *,const XELP::Profile &);
    void selectProfile(const XELP::Profile &profile);
	void deinit();

	/**
	 *  Property patching routine
	 *
	 *  @param patcher  KernelPatcher instance
	 *  @param info     device info
	 */
	void processKernel(KernelPatcher &patcher, DeviceInfo *info);

	/**
	 *  Patch kext if needed and prepare other patches
	 *
	 *  @param patcher KernelPatcher instance
	 *  @param index   kinfo handle
	 *  @param address kinfo load address
	 *  @param size    kinfo memory size
	 *
	 *  @return true if patched anything
	 */
	bool processKext(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
    bool ownedDisplay13Framebuffer(IOService *fb) const;
    bool failedDSIWakeFor(IOService *fb) const;
    bool isIntelDonor(size_t index) const;
    bool isGraphicsStack(size_t index) const;
    bool isIntelFramebuffer(size_t index) const;
    bool requiresIntelProvider() const;
    bool isIntelProvider(size_t index) const;
    void setHostSurfaceABI(unsigned framebuffer,unsigned accelerator);
    void setHostSleepReady(bool ready) { hostSleepReady=ready; }
    void setHostWakeRecoveryReady(bool ready) { hostWakeRecoveryReady=ready; }
    void setHostFramebufferEvent(mach_vm_address_t event) { hostFramebufferEvent=event; }

private:
    bool adlpLoadOnly {};
    bool processADLPLoadOnly(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    static IOService *rejectADLPFramebufferProbe(IOService *,IOService *,SInt32 *);
    static IOService *rejectADLPAcceleratorProbe(IOService *,IOService *,SInt32 *);
    static bool rejectADLPStart(IOService *,IOService *);
 XELP::DisplayContract::Mask display12Available() const;
 XELP::DisplayContract::Mask display13Available() const;
 bool display13PortReady(unsigned ddi,bool boot=false) const;
 bool display13HPDAllowed(void *controller,unsigned ddi) const;
 static void wrapDisplay13Hotplug(void *controller,unsigned ddi,unsigned mode);
 static void wrapDisplay13ShortPulse(void *controller,unsigned ddi,unsigned mode);
	// Do not inline either helper into the small kext-load dispatcher.
	__attribute__((noinline)) bool processAlderLakeNLoadOnly(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processAlderLakeNRejectedAccelerator(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	static IOService *wrapAlderLakeNRejectedAcceleratorProbe(IOService *that,IOService *provider,SInt32 *score);
	__attribute__((noinline)) bool processAlderLakeNParentBoundary(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processXELPMemoryStage(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processAlderLakeNConfigStage(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processAlderLakeNEventStage(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processDisplay13Stage(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processAlderLakeNTaskBoundary(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processDisplay13Framebuffer(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	__attribute__((noinline)) bool processTGLAccelerator(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
    struct TGLAcceleratorPreparation;
    __attribute__((noinline)) void prepareTGLAccelerator(KernelPatcher &, size_t, mach_vm_address_t, size_t, TGLAcceleratorPreparation &);
    __attribute__((noinline)) bool finishTGLAccelerator(KernelPatcher &, size_t, mach_vm_address_t, size_t, const TGLAcceleratorPreparation &);
	__attribute__((noinline)) bool processKextFull(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	// Separate from generation-selected SKL/ICL patch modules.
	bool tglRequested {false};
	bool tglActive {false};
	bool adlnRequested {false};
	bool adlnDetected {false};
    // Render and Display selections are independent; shared PHY/port code
    // must not depend on which GT implementation the product uses.
    bool display12SmallGTDetected {},display12SmallGTReady {};
    bool tglGT2Detected {},tglGT2Ready {};
    XELP::GTResources tglGT2Resources;
    bool mobilePrimaryVCS2 {};
    bool adlsDisplaySelected {},adlsDisplayHooksReady {};
    bool adlsPortInitReady {},tglHPDHookReady {};
    bool adlsPLLTableReady {},adlsClockReady {},adlsPowerReady {},adlsPanelPWMReady {};
 XELP::PanelPWM adlsPanelPWM;
 mach_vm_address_t orgADLSLightUpEDP {},orgADLSPanelBacklight {};
 static bool adlsPanelPWMTarget(void *controller,void *&access,void *&power);
 static bool adlsCapturePanelPWM(void *controller);
 static uint32_t wrapADLSLightUpEDP(void *controller,void *fb,void *path,const void *timing);
 static uint32_t wrapADLSPanelBacklight(void *controller,uint32_t brightness);
 static void wrapADLSPanelPWMEnable(void *access);
    mach_vm_address_t orgADLSPowerPG {};
    static uint8_t *adlsPowerTarget(void *power);
    static void wrapADLSPowerPG(void *power,bool enable,uint32_t requested);
    __attribute__((noinline)) void routeTGLDisplayRetention(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
    struct TGLDisplayRetention {
        void *controller {};
        uint64_t nativeHz {};
        uint32_t pll {}, control {}, reference {}, requestedSlices {};
    } tglDisplayRetention;
    mach_vm_address_t orgTGLEnableHWDC6 {}, orgTGLDisableHWDC6 {};
    IOLock *tglDC6Lock {};
    bool tglDC6Ready {};
    mach_vm_address_t tglDisplayVoltageLevel {}, tglCDClockTable {};
    static void wrapTGLEnableHWDC6(void *controller);
    static void wrapTGLDisableHWDC6(void *controller);
    void *tglDisplayRetentionAccess(void *controller);
    void saveTGLDisplayPower(void *controller);
    void restoreTGLDisplayPower(void *controller);
    mach_vm_address_t orgComboEnableClocks {};
    static bool adlsClockTarget(void *controller,void *port,void *otherPort);
    mach_vm_address_t framebufferClockImage {};
    static bool comboClockTarget(void *,void *,void *);
    static bool comboClockPower(void *,bool);
    static uint32_t comboClockRead(void *,unsigned long);
    static void comboClockWrite(void *,unsigned long,uint32_t);
    static void comboClockTranslateWrite(void *,unsigned long &,uint32_t &,uintptr_t);
    static void wrapTGLComboEnableClocks(void *,void *,void *,uint32_t *);
    static bool comboBeginClock(void *controller,void *port,bool enable,bool &keepPLL,void *other=nullptr);
    static void comboEndClock();
    static void wrapADLSEnableClocks(void *controller,void *port,void *otherPort,uint32_t *params);
    mach_vm_address_t orgADLSPortInit {};
    static bool wrapADLSPortInit(void *port,uint32_t *config);
    XELP::SmallGTResources display12SmallGT;
    XELP::Profile xeProfile;
    XELP::VBT::Ports firmwarePorts;
    uint64_t firmwareOwnerID {};
    XELP::Family firmwareFamily {};
    void xelpReadFirmware(IOPCIDevice *pci);
    void xelpLoadDisplayPool(IOService *provider);
    bool xelpInstallHostRPS(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    uint32_t adlnNativeSubslices {}, adlnL3Banks {}, adlnNativeEUs {};
	bool adlnKernelReady {false};
	bool adlnNativeRequested {false};
    // Display handoff needs GOP/GGTT, mapper and aperture qualification,
    // independently of GT fuses or an accelerator being allowed to start.
    bool display13BootReady {false};
    OSData *dsiFirmware {}; // Private immutable copy backing profile/sequence spans.
    XELP::DSI::Profile dsiProfile;
    uint32_t dsi60HzClockKHz {};
    XELP::DSI::Boot dsiBoot;
    // G3 live-gate receipt (WEXDSILiveGate, 24x uint64, root property).
    // Diagnostic only: recording a gate never changes its decision.
    // Field map lives in diag-g3 decode notes; keep indices stable.
    uint64_t dsiLiveGate[24] {};
    // G4 prefix-proof receipt; member storage keeps the bootstrap frame
    // inside its stack budget (published as WEXDSIPrefixReceipt/Handoff).
    XELP::DSI::PrefixReceipt dsiPrefixReceipt;
    void publishDSILiveGate();
    // G8 bind receipt (WEXDSIBindReceipt, 48x uint64, root property).
    // Diagnostic only: recording a bind gate never changes its decision.
    // Field map lives in kern_dsi_adapter_boot.inc; keep indices stable.
    uint64_t dsiBindReceipt[48] {};
    void publishDSIBindReceipt();
    // G13 graded gate (kern_dsi_gate.hpp): configured level from
    // -wex-dsi-gate0..gate7, default 2, effective only when
    // dsiProfile.transport==1. G14 hard-caps the effective level at
    // L2. Receipts are member storage (16 + 80 words, no stack
    // growth) published as WEXDSIGateReceipt/WEXDSIGateReceipt2.
    // G14 publication is deferred: enter/complete/fail/noop only
    // update member state under a trylock and mark dirty; they never
    // call setProperty, so they are safe under any caller lock.
    // flushDSIGateReceipt() runs only at known lock-free points,
    // copies into member staging under trylocks and publishes after
    // releasing the receipt lock. A contended flush keeps dirty.
    uint32_t dsiGateLevel {2};
    bool dsiGateBlocked {};
    uint64_t dsiGateReceipt[16] {};
    uint64_t dsiGateReceiptExt[80] {};
    uint64_t dsiGateStaging[16] {},dsiGateStagingExt[80] {};
    volatile uint32_t dsiGateLock {},dsiGatePublishLock {};
    volatile uint32_t dsiGateDirty {};
    // Evidence overlay for ext[8..79] (counters overlay ext[50..71]) (heartbeat, read-only register
    // snapshot, WM dual-canonical shadow plans, veto IRQ snapshot).
    // Written only at their one-shot capture points, assembled into
    // staging at flush; never read back for a decision.
    uint64_t dsiGateEvidence[72] {};
    volatile uint32_t dsiGateEvidenceValid {};
    // Atomic hot-path counters for ext[50..71] plus the receipt
    // totals they overlay ([13] noop total, [5] block count,
    // ext[2] sharedBlocked count). Saturating; see kern_dsi_gate.hpp.
    uint64_t dsiGateCounters[22] {};
    uint64_t dsiGateNoopTotal {},dsiGateBlockTotal {},
        dsiGateSharedBlockTotal {};
    volatile uint32_t dsiGateHeartbeatDone {},dsiGateHeartbeatStopped {};
    // G15r stage trace (WEXDSIG15Trace, 80 words; layout in
    // kern_dsi_gate.hpp). Member storage only; mark never publishes,
    // flushDSIGateReceipt publishes it at the same lock-free points.
    uint64_t dsiG15Trace[80] {},dsiG15TraceStaging[80] {};
    // G16 pre-veto WM observation (WEXDSIG16WMReceipt, 64 words;
    // layout in kern_dsi_gate.hpp). One-shot, member storage only:
    // the helper fills the receipt under FB mutex + owner lock,
    // release-stores dsiG16Valid, and flushDSIGateReceipt copies
    // to staging and publishes at its lock-free points. Valid is
    // never cleared, so a concurrent flush cannot tear the copy.
    uint64_t dsiG16Receipt[64] {},dsiG16Staging[64] {};
    volatile uint32_t dsiG16Done {},dsiG16Valid {};
    // G17 read-only hardware WM/latch verification
    // (WEXDSIG17WMHardwareReceipt, 80 words; layout in
    // kern_dsi_gate.hpp). Filled by the same one-shot pre-veto
    // helper as G16, published the same way; never read back
    // for a decision and never fills program/latch state.
    uint64_t dsiG17Receipt[80] {},dsiG17Staging[80] {};
    volatile uint32_t dsiG17Valid {};
    // G19 read-only latch dry run
    // (WEXDSIG18LatchDryRunReceipt v2, 96 words; layout in
    // kern_dsi_gate.hpp). Same one-shot pre-veto helper and
    // publication path as G16/G17; zero register writes.
    uint64_t dsiG18Receipt[96] {},dsiG18Staging[96] {};
    uint64_t dsiG18Context[48] {};
    volatile uint32_t dsiG18Valid {};
    // G20/stage60 first true write (WEXDSIG20WritebackReceipt,
    // 352 words; layout in kern_dsi_gate.hpp). One-shot
    // pre-veto identity writeback rounds after the G16-G19
    // capture and before the veto poisons state; member
    // storage only, published by flushDSIGateReceipt.
    uint64_t dsiG20Receipt[352] {},dsiG20Staging[352] {};
    uint64_t dsiG20Context[72] {};
    volatile uint32_t dsiG20Done {},dsiG20Valid {};
    // G21/stage61b WM program + donor latch + restore
    // (WEXDSIG21WMProgramReceipt, 352 words; layout in
    // kern_dsi_gate.hpp). One-shot pre-veto after the G16-G19
    // capture, replacing the G20 rounds this round; member
    // storage only, published by flushDSIGateReceipt.
    uint64_t dsiG21Receipt[352] {},dsiG21Staging[352] {};
    uint64_t dsiG21Context[640] {};
    volatile uint32_t dsiG21Done {},dsiG21Valid {};
    // G22/stage62 DBUF layout true write + WM reprogram +
    // latch + restore (WEXDSIG22DBUFReceipt, 432 words; layout
    // in kern_dsi_gate.hpp). One-shot pre-veto after the
    // G16-G19 capture, replacing the G21 program this round;
    // member storage only, published by flushDSIGateReceipt.
    uint64_t dsiG22Receipt[432] {},dsiG22Staging[432] {};
    uint64_t dsiG22Context[640] {};
    volatile uint32_t dsiG22Done {},dsiG22Valid {};
    // G23/stage63a2 fork-owned backing allocate/pattern/
    // discard (WEXDSIG23BackingReceipt v2, 512 words; layout
    // in kern_dsi_gate.hpp). One-shot pre-veto after the
    // G16-G19 capture, replacing the G22 program this round;
    // member storage only, published by flushDSIGateReceipt.
    uint64_t dsiG23Receipt[512] {},dsiG23Staging[512] {};
    uint64_t dsiG23Context[640] {};
    volatile uint32_t dsiG23Done {},dsiG23Valid {};
    // Read-only WM dual-plan/CDCLK evaluation before the accepted
    // veto poisons state. Result cannot change the veto.
    void dsiGateCapturePreVetoWM(IOService *that);
    void dsiGateG18DryRun(const void *context);
    // G20 identity writeback; own lock acquisition (FB mutex ->
    // owner, released around trigger/arm exactly as
    // adlnWMEnable). Result cannot change the veto.
    void dsiGateG20Writeback(IOService *that);
    // G21 WM program/latch/restore; own lock acquisition,
    // permit windows around adlnWMEnable and the restore arm.
    // Result cannot change the veto.
    void dsiGateG21WMProgram(IOService *that);
    // G22 DBUF relayout/WM reprogram/latch/restore; own lock
    // acquisition, permit windows around the DBUF wraps,
    // adlnWMEnable and the restore arm. Result cannot change
    // the veto.
    void dsiGateG22DBUF(IOService *that);
    // G23b fork-owned backing alloc/pattern/discard; own
    // lock acquisition, empty-list windows around the PTE
    // install and scratch discard. Result cannot change
    // the veto.
    void dsiGateG23Backing(IOService *that);
    void flushDSIGateReceipt();
    void flushDSIG64Receipts(IORegistryEntry *root);
    void flushDSI124Census(uint64_t *pr);
    void dsiG15Mark(XELP::DSI::Gate::Stage stage,uint32_t result=0,
                    uint32_t ownershipAdd=0);
    void dsiG15Own(uint32_t ownershipAdd);
    void dsiG15Word(unsigned index,uint64_t value);
    // Read-only CDCLK snapshot into trace slot 0 (allocate) or 1
    // (heartbeat). Pure MMIO read + decode: deliberately not
    // adlnClockReadout, whose failure path latches clockFaulted and
    // overwrites c.clock -- a diagnostic must not fault the chain
    // it observes. Caller holds no c.lock/native mutex.
    void dsiG15CaptureClock(unsigned slot,
                            XELP::DSI::Gate::Stage sampleStage);
    bool dsiGateDual() const {return dsiProfile.transport==1;}
    uint32_t dsiGateEffectiveLevel() const {
        return XELP::DSI::Gate::effectiveLevel(dsiGateLevel);
    }
    // Stage64a: configured L4 releases Accepted+ModeNoop only.
    bool dsiGateAcceptedReleased() const {
        return XELP::DSI::Gate::acceptedReleased(dsiGateLevel);
    }
    bool dsiGateBackingReleased() const {
        return XELP::DSI::Gate::backingReleased(dsiGateLevel);
    }
    bool dsiGateFlipReleased() const {
        return XELP::DSI::Gate::flipReleased(dsiGateLevel);
    }
    // Stage67: direct ConfigureVBL calls also sync the native
    // controller VBL state word (see kern_dsi_gate.hpp).
    bool dsiGateCursorReleased() const {
        return XELP::DSI::Gate::cursorReleased(dsiGateLevel);
    }
    bool dsiGateVblSyncReleased() const {
        return XELP::DSI::Gate::vblSyncReleased(dsiGateLevel);
    }
    // G64 receipt (WEXDSIG64Receipt, 128 words; v9, stage64l
    // control: layout identical to 64k, publishFB disabled):
    // [0]=5 [1]=configured|effective<<8|released<<16|noaccel<<24
    // [2]=accepted conditions [3]=pre|vetoed<<8|final<<16
    // [4]=pcode cmd8 groups attempted [5]=pcode data count
    // [6..9]=first 8 pcode DATA packed [10]=pcode deviant writes
    // [11]=window pcode passed writes (64c: must stay 0)
    // [12]=pcode cmd8 mailbox writes blocked (64c interception)
    // [13]=heartbeat seconds [14]=last action kind|code<<8|ms<<16
    // [15]=blocked gate total [16]=noop total
    // [17]=mode noop [18]=flip noop [19]=cursor noop (img+state)
    // [20]=gamma-family noop [21..24]=first ms: accepted release,
    // mode noop, flip noop, pcode cmd8 blocked
    // [25]=publisher ticks [26]=accel field 0xC0 nonzero now
    // [27]=accel field ever nonzero [28]=accel first ms
    // [29]=shared owner nonzero [30]=last entry kind|id<<8|ms<<16
    // [31]=entry enter total [32..47]=entry enter[16]
    // [48..63]=entry exit[16] [64..79]=entry first ms[16]
    // [80..91]=IRQ delta since accepted: interrupts vblanks0
    // flips0 underruns0 dsbErrors0 collectFailures foreign rawOr0
    // processIRQ processDE configureVBLReq configureVBLSuppressed
    // [92]=irq enabled|faulted<<8|active<<16|configured<<24
    // [93]=heartbeat-publisher lag [94]=newUserClient calls
    // [95]=last client type|bound<<8|started<<16|reg<<24|result<<32
    // [96]=client first ms [97]=client last ms
    // [98]=startedController first-seen ms (publisher sample)
    // [99]=registered 0x1BF8 first-seen ms [100]=started now
    // [101]=registered now.
    // Stage64g overlay (record-only service publication):
    // [102]=controller children: total|fb<<8|fbActive<<16|
    // agdc<<24|agdcActive<<32|other<<40|ctlInactive<<48|
    // ctlHasProvider<<56 (service plane, publisher sample)
    // [103]=provider children: total|fb<<8|agdc<<16|boot<<24|
    // bootActive<<32|fb0Inactive<<40|fb0InPlane<<48|
    // agdcInPlane<<56
    // [104]=last setAttribute attr|value32<<32
    // [105]=last setAttribute result|src<<32 (0=DSI 1=TGL)
    // [106]=last setAttribute ms
    // [107]=first setAttribute attr|value32<<32
    // [108]=AGDC callback calls (incl. refused)
    // [109]=AGDC callback last event|result<<32
    // [110]=RegisterAGDCCallback calls|last result<<32
    // [111]=service sample count.
    // Stage64h overlay (record-only phase pinning; 64g photo
    // was the s=9 first pair, fb/agdc=0 could be not-yet):
    // [112..117]=first-seen ms (publisher 1s sample, 0=never):
    // fb, fbActive, agdc, agdcActive, boot, bootActive
    // [118]=first setAttribute ms [119]=phase pair printed.
    // Stage64i overlay (guarded FB publication fix): native
    // controller start succeeded (started in conditions) yet
    // no FB/AGDC service-plane child ever appeared (64h first
    // all zero past setAttribute 40.2s); WEX never called
    // attach/registerService. One-shot, >=15s after started
    // first-seen, gate4 only: for each controller FB slot
    // (0xD60+i) validated by class size + owner field 0x1D0,
    // if not in service plane and provider is null attach to
    // controller, then registerService. Never detach, never
    // re-parent a FB that already has another provider.
    // Stage67 overlay (VBL state sync; reuses the dead 64j/64k
    // publishFB words [122..127], publishFB has been off since
    // 64l and intent stayed 0): [122]=sync applied count
    // [123]=last ConfigureVBL packed (enabled|getLock<<1|
    // pipe<<2|valid<<4|sync<<5|stateBefore<<8|stateAfter<<16|
    // status<<24|ms32<<32) [124..127]=last 4 packed, oldest
    // first. State = controller+0xE14+4*pipe low byte.
    // Stage64k overlay (capture only; 64j photos had no WEX
    // line because attach/register run inside the publisher
    // tick and a hang there stops the alive group while
    // userspace flood buries the phase lines): heartbeat
    // 64m: mark print removed, count only (hb/pub/ph/
    // intent/stage/cli/fb/irq, atomics only, reschedule
    // before print). [126]=intent|publisherStage<<8|
    // markerPrints<<16 (intent 0 idle 1 slot-scan 2 attach
    // 3 pre-register scan 4 register, latched before the
    // action and cleared after it returns; stage 0 idle
    // 1 sample-head 2 sampleServices 3 publishFB 4 flush
    // 5 print) [127]=intent start ms (0 when idle).
    // [120]=attach word: per-FB byte (present|provCode<<1|
    // attachOk<<4|registerCalled<<5|inPlaneAfter<<6;
    // provCode 0 null 1 controller 2 PCI provider 3 other)
    // |attempted<<24 [121]=attach attempt ms [122..127]=0.
    // Entry ids: 0 newUserClient 1 getApertureRange
    // 2 getPixelInformation 3 getAttributeForConnection
    // 4 setAttribute 5 setAttributeForConnection 6 getAttribute
    // 7 configureVBL 8 getDisplayModes 9 getDisplayModeCount
    // 10 getInformationForDisplayMode 11 getCurrentDisplayMode
    // 12 getOnlineInfo 13 setDisplayMode 14 flipTransaction
    // 15 enableController. Enter without exit = stuck inside.
    // Member storage; flushDSIGateReceipt publishes, SYSLOG
    // lines at parse/release carry the same facts to the
    // OpenCore file log (receipt persistence before 64).
    uint64_t dsiG64Receipt[128] {},dsiG64Staging[128] {};
    volatile uint32_t dsiG64Valid {};
    volatile uint32_t dsiG64PcodeStage {};
    volatile uint64_t dsiG64PcodeGroups {},dsiG64PcodeDataCount {},
        dsiG64PcodeDeviant {},dsiG64PcodeWindowPassed {},
        dsiG64PcodeCmd8Blocked {},dsiG64Heartbeat {},
        dsiG64LastAction {},dsiG64FirstMs[4] {},
        dsiG64EntryEnter[16] {},dsiG64EntryExit[16] {},
        dsiG64EntryFirstMs[16] {},dsiG64IrqBase[12] {},
        dsiG64Publisher {},dsiG64AccelEver {},dsiG64AccelFirstMs {},
        dsiG64LastEntry {},dsiG64ClientCalls {},dsiG64ClientLast {},
        dsiG64ClientFirstMs {},dsiG64ClientLastMs {},
        dsiG64StartedFirstMs {},dsiG64RegisteredFirstMs {},
        dsiG64SvcCtl {},dsiG64SvcProvider {},dsiG64SvcSamples {},
        dsiG64SetAttrFirst {},dsiG64SetAttrLast {},
        dsiG64SetAttrLastResult {},dsiG64SetAttrLastMs {},
        dsiG64AgdcCbCalls {},dsiG64AgdcCbLast {},
        dsiG64AgdcRegCalls {},dsiG64AgdcRegLast {},
        dsiG64SvcFirstMs[6] {},dsiG64SetAttrFirstMs {},
        dsiG64PhasePrinted {},dsiG64AttachWord {},
        dsiG64AttachMs {},dsiG64AttachDone {},
        dsiG64PubPhase {},dsiG64PubPhaseMs {},
        dsiG64SlotWord {},dsiG64RegWord {},
        dsiG64PubIntent {},dsiG64PubIntentMs {},
        dsiG64PubStage {},dsiG64MarkerPrints {},
        dsiG67VblSyncCount {},dsiG67VblLast {},
        dsiG67VblHist[4] {},
        // Stage68 invoke/register/setState record-only evidence
        // (WEX68InvokeReceipt, assembled at flush; see boot.inc).
        dsiG68FlipInvoke {},dsiG68VblInvoke {},
        dsiG68FlipLastPipe {},dsiG68FlipLastMs {},
        dsiG68VblLastPipe {},dsiG68VblLastMs {},
        dsiG68RegVbl {},dsiG68RegFlip {},dsiG68RegOther {},
        dsiG68RegVblResult {},dsiG68RegFlipResult {},
        dsiG68RegLastType {},dsiG68SetState {},
        dsiG68SetStateLast {},dsiG68SetStateLastMs {},
        dsiG68HookWord {},
        // Stage69 record expansion (WEX124InvokeReceipt in stage70):
        // register ring 24x4 words, setState ring 8x3, mode ring 8x3.
        dsiG69RegSeq {},dsiG69RegHist[96] {},
        dsiG69SetStateSeq {},dsiG69SetStateHist[24] {},
        dsiG69ModeSeq {},dsiG69ModeHist[24] {},
        dsiG69ModeBranch {},
        // Stage70 publish sub-branch ring 7x2 words, published in
        // the invoke receipt's formerly idle words [176..191];
        // dsiG70BootCacheLast packs firstFail|class<<8|call<<16
        // at updateDSIBootCache commit (see boot.inc).
        dsiG70PubSeq {},dsiG70PubHist[14] {},
        dsiG70BootCacheLast {},
        dsiG75FlipSeq {};
    // Stage69 invoke receipt staging (192 words): member storage
    // so flushDSIGateReceipt stays inside its stack budget (a
    // 192-word local alone is 1536 bytes). Written and published
    // only under dsiGatePublishLock, like the other stagings.
    uint64_t dsiG69InvokeStaging[192] {};
    // Stage75 plane snapshot (record-only): slot0 first admitted
    // flip, slot1 latest power-of-two seq; layout in lifecycle.
    uint64_t dsiG75Plane[64] {},dsiG75PlaneStaging[64] {};
    // Stage79 true-PPS snapshot (record-only, zero writes):
    // layout in lifecycle dsiG79Capture.
    uint64_t dsiG79Dsc[128] {},dsiG79DscStaging[128] {};
    // Stage80 BTA read receipt 64 words; layout in lifecycle.
    uint64_t dsiG99Bta[64] {},dsiG99BtaStaging[64] {};
    // Stage84 dual-port HS frame-update receipt 32 words; layout in
    // lifecycle dsiG99FrameSample.
    uint64_t dsiG99Hs[32] {},dsiG99HsStaging[32] {};
    // Stage85 read-only scanout pixel-sample receipt 32 words;
    // layout in lifecycle dsiG99PixelCapture.
    uint64_t dsiG99Pixel[32] {},dsiG99PixelStaging[32] {};
    // Stage87 pipe gamma/CSC bypass receipt 32 words; layout in
    // lifecycle dsiG99ColorBypass.
    uint64_t dsiG99Phys[32] {},dsiG99PhysStaging[32] {};
    // Stage118 bklt/presentation/census receipt 64 words;
    // layout in boot.inc flush (WEX124BkltReceipt).
    uint64_t dsiG121Bklt[80] {},dsiG121BkltStaging[80] {};
    // Stage124 read-only census state (publisher thread
    // only writer, flush-only publish in WEX124BkltReceipt
    // [57..79]; layout in boot.inc flush). Tracked regs:
    // [0]=GAMMA_MODE 0x4A480 [1]=PIPE_CSC_MODE 0x49028
    // [2]=PLANE_COLOR_CTL 0x701CC; aux [0]=CSC coeff0
    // 0x49010 [1]=CSC offset0 0x49050 [2]=bottom colour
    // 0x70034; palette latest postIdx/postData/preIdx/
    // preData (0x4A400/404/484/488, index never written).
    uint64_t dsiCensusSamples {},dsiCensusGuardFails {},
        dsiCensusFirstMs {},dsiCensusLastMs {},
        dsiCensusVblanksFirst {},dsiCensusVblanksLast {};
    uint32_t dsiCensusFrmFirst {},dsiCensusFrmLast {},
        dsiCensusFirst[3] {},dsiCensusLast[3] {},
        dsiCensusMin[3] {},dsiCensusMax[3] {},
        dsiCensusChanged[3] {},
        dsiCensusAuxFirst[3] {},dsiCensusAuxLast[3] {},
        dsiCensusAuxChanged[3] {},
        dsiCensusPal[4] {},dsiCensusPalChanged[2] {},
        dsiCensusFrmctlA {},dsiCensusFrmctlC {},
        dsiCensusAsym0 {},dsiCensusAsym31 {},
        dsiCensusDslMin {},dsiCensusDslMax {};
    // Stage87 cursor org receipt 32 words; layout in lifecycle
    // wrapDSICursorImage/State + dsiG99CursorSample.
    uint64_t dsiG99Cursor[32] {},dsiG99CursorStaging[32] {};
    uint32_t dsiG64PcodeData[8] {};
    // Record + admit/intercept one gated action. target is the
    // caller's strict DSI identity verdict for Target actions; a
    // non-target Target action is admitted and records nothing.
    // Intercepted callers return benignly and latch no fault
    // (accepted veto excepted).
    bool dsiGateEnter(XELP::DSI::Gate::Action action,bool target=true);
    void dsiGateComplete(XELP::DSI::Gate::Action action,bool target=true);
    void dsiGateFail(XELP::DSI::Gate::Action action,uint64_t code,
                     bool target=true);
    void dsiGateNoop(uint32_t kind=0);
    // Transaction evidence (dual-link only): flip/mode entry+exit,
    // org call counts, last result and entry time, FB0 vs peer.
    // kind: 0=flip transaction family, 1=setDisplayMode.
    void dsiGateTxnEntry(uint32_t kind,IOService *fb);
    void dsiGateTxnExit(uint32_t kind,uint32_t result);
    void dsiGateTxnOrg(uint32_t kind);
    void dsiG75Capture(unsigned slot,bool post);
    void dsiG76FrmctlGuard();
    void dsiG79Capture(unsigned slot,uint64_t seq);
    void dsiG79TeSample();
    void dsiG99FrameSample();
    void dsiG99PixelCapture(unsigned slot,uint64_t seq);
    void dsiG99ColorBypass();
    void dsiG99CursorSample(bool post);
    // G14 vblank heartbeat window: first IRQ enable -> adopt, no
    // locks held, 1100ms (G19). Returns false when the level
    // must stop
    // (no delivered vblank): IRQ is disabled and adopt is skipped.
    bool dsiGateHeartbeat(IOService *controller);
    // Read-only evidence capture (0x45270/0x4438C/DDB) from a caller
    // that already proved pipe0 powered; first capture wins.
    void dsiGateCaptureRegs(uintptr_t base);
    // WM dual-canonical shadow plans (4060 adopted vs 2880 shadow):
    // levels/minimum/allocation margin recorded only, never used.
    void dsiGateWMShadow(const Display13WM::Plan &canonical,
                         const Display13WM::Plan &shadow);
    // Out-of-line so the parse/veto locals never grow the
    // display13BoardWiring / framebufferStart stack frames.
    void parseDSIGate();
    // Strict gate target identity; static member (not a free helper)
    // because it reads callbackXE/adlnOutputWiring. Defined in
    // kern_dsi_adapter_lifecycle.inc (state.inc is anonymous-namespace).
    static bool dsiGateStrictTarget(IOService *fb,OSObject *path);
    // 62/G22 DBUFWrite permit consumption; static member (not a
    // free helper) because it reads callbackXE private fields.
    static bool g22DbufPermitConsume(bool cursor,OSObject *plane,
        IOService *fb,uint32_t start,uint32_t end,bool wait,
        bool gateTarget);
    // 64a PCODE command 8 narrow pass/observe; static members
    // (not free helpers) because they read callbackXE privates.
    static bool g64PcodeCallerOk(uintptr_t caller);
    // Stage64c trace: kind 1=gate admitted 2=gate blocked
    // 3=noop(code=NoopKind) 4=pcode cmd8 blocked
    // 5=accepted release. Gate4 only; updates last action +
    // first-times, throttled SYSLOG. Never writes hardware.
    void dsiG64Trace(uint32_t kind,uint32_t code);
    // Stage64d record-only entry evidence: enter/exit counts +
    // first ms + last entry. Atomic stores only; never prints,
    // never publishes, never writes hardware (gate4 only).
    void dsiG64Entry(uint32_t id,bool enter);
    // Stage64e record-only: newUserClient admission evidence.
    void dsiG64ClientRecord(uint32_t type,bool bound,bool started,
        bool registered,uint32_t result);
    // Stage64g record-only: which setAttribute calls arrived
    // (64f: id4 x3 was the only entry ever entered), and
    // whether AGDC ever registered/called back. Atomic stores
    // only; never publishes, never writes hardware.
    void dsiG64SetAttrRecord(uint32_t src,uint32_t attribute,
        uint64_t value,uint32_t result);
    void dsiG64AgdcRecord(bool isRegister,uint32_t event,
        uint32_t result);
    void dsiG64SampleServices();
    void dsiG64PublishFB();
    struct G64EntryGuard {
        XE *xe;uint32_t id;
        G64EntryGuard(XE *x,uint32_t i):xe(x),id(i) {
            if(xe)xe->dsiG64Entry(id,true);
        }
        ~G64EntryGuard() {if(xe)xe->dsiG64Entry(id,false);}
    };
    void dsiG64CaptureIrqBase();
    void dsiG64StartHeartbeat();
    static void dsiG64HeartbeatTick(void *,void *);
    static void dsiG64PublisherTick(void *,void *);
    static void g64PcodeObserve(uint64_t reg,uint32_t value,
        uintptr_t caller);
    static bool dsiGateNoopTarget(IOService *fb);
    static bool dsiGateFlipOrg(IOService *fb);
    void applyDSIGateAccepted(IOService *that,bool started,
                              bool irqEnabled,bool &accepted,
                              uint64_t *acceptedReceipt);
    // G11 updateCache receipt (WEXDSIUpdateCacheReceipt + FirstFailure +
    // HardFailure, 112x uint64 each, root properties). Last call plus
    // frozen first/hard failures: after a latch every later call fails
    // on !memoryFaulted, so the root cause must be frozen. Field map in
    // kern_dsi_adapter_boot.inc; keep indices stable.
    uint64_t dsiUpdateCacheReceipt[112] {},dsiUpdateCacheFirstFail[112] {},
        dsiUpdateCacheHardFail[112] {};
    uint64_t dsiUpdateCacheCalls {},dsiUpdateCacheFailures {},
        dsiUpdateCacheSuccesses {},dsiUpdateCacheSoft {},dsiUpdateCacheHard {},
        dsiUpdateCacheFirstFailCall {},dsiUpdateCacheFirstHardCall {},
        dsiUpdateCacheFirstSuccessCall {};
    bool dsiUpdateCacheEverSucceeded {};
    uint32_t dsiUpdateCacheClass {}; // 0 ok 1 soft 2 hard 3 already-faulted
    volatile uint32_t dsiUpdateCacheReceiptLock {};
    // Publish staging and capture scratch live in members, not on the
    // stack: three 112-word copies alone exceed the 2048-byte kernel
    // frame budget checked by tools/check_boot_stack.py. Staging is
    // serialized by its own lock; scratch is only touched under c.lock.
    uint64_t dsiUpdateCachePublish[3][112] {};
    volatile uint32_t dsiUpdateCachePublishLock {};
    // Receipt being filled; only touched under c.lock (entry paths
    // that cannot take c.lock never touch it).
    uint64_t dsiUpdateCacheScratch[112] {};
    XELP::DSI::NativeCache::Detail dsiUpdateCacheDetail;
    XELP::DSI::NativeCache::View dsiUpdateCacheView;
    void publishDSIUpdateCacheReceipt(unsigned mask);
    XELP::DSI::GGTTMode dsiGGTT;
    bool prepareDSIFirmware(IOService *);
    bool dsiResourcesReady {};
    bool bindDSIResources(IOService *);
    XELP::DSI::Quiesce::Result dsiStop;
    XELP::DSI::Clock::Result dsiClockStop;
    bool dsiStopAttempted {},dsiIRQParked {},dsiDDIReleased {},dsiMemoryReleased {};
    bool quiesceDSIPath(IOService *,IOService *,OSObject *,bool retain=false);
    bool resumeDSIPath(IOService *,IOService *,OSObject *);
    XELP::DSI::Backlight dsiBacklight;
    uint32_t setDSIBrightness(IOService *,uintptr_t);
    void sendDSIDCSBrightness();
    void dsiBkltTick(uint64_t pub);
    void dsiCensusTick();
    uint32_t sendDSIBkltLevel(uint16_t level);
    void sendDSIPanelReassert();
    void sendDSIBtaRead();
    uint32_t saveDSIBrightness(IOService *,uintptr_t);
    void publishDSIBacklight();
    static void recordDSIBrightness(IOService *,unsigned,uintptr_t,uint32_t);
    static void recordDSIAttribute(IOService *,unsigned,uint32_t,uintptr_t,uint32_t);
    bool processDSIPathDisposal(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    bool disposeDSIPath(IOService *,OSObject *);
    mach_vm_address_t dsiFreePlane {},dsiFreeScaler {},dsiDetachPath {},dsiRemovePath {},dsiPipeMap {};
    bool dsiPGReleased {};
    static uint32_t wrapDisplay13ProbeMode(OSObject *);
    bool dsiCacheHooksReady {};
    mach_vm_address_t orgDSICache[2] {};
    bool processDisplay13DSICache(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    bool updateDSIBootCache(IOService *,IOService *,OSObject *);
    bool adoptDSIBootPath(IOService *,OSObject *);
    static void wrapDSIUpdateCache(IOService *,IOService *,OSObject *);
    static void wrapDSIGetCRTC(IOService *,IOService *,OSObject *);
    bool dsiBootProbeReady {};
    mach_vm_address_t orgDSIBootProbe {};
    bool processDisplay13DSIBoot(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    static uint32_t wrapDSIBootProbe(IOService *,bool *,uint32_t *);
    // Render additionally requires the native GT resource certificate.
    bool adlnNativeReady {false};
	bool display13FramebufferRequested {false};
	bool display13FBPowerReferencesReady {false};
	bool display13FBClockReadoutHooksReady {false};
	bool display13FBClockSetHookReady {false};
	bool display13FBEngineEnableHookReady {false};
	bool display13FBLifecycleHooksReady {false};
	bool display13FBDBUFHooksReady {false};
	bool display13FBWatermarkLayoutReady {false};
	bool display13FBWatermarkHooksReady {false};
	bool display13FBOutputHooksReady {false};
 bool display13FBSSTHooksReady {};
 bool display13FBAUXHooksReady {};
 mach_vm_address_t display13AUXControllerSlot {};
 mach_vm_address_t display13CurrentRateCallers[2] {};
 mach_vm_address_t orgDisplay13ReadAUX {},orgDisplay13WriteAUX {},orgDisplay13I2CAUX {},orgDisplay13RunAUX {};
 bool processDisplay13FramebufferAUX(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 static bool display13AUXReady(void *port,bool command,bool retained=false);
 static uint32_t readDisplay13AUX(void *port,uint32_t address,void *data,uint32_t length);
 static uint32_t wrapDisplay13ReadAUX(void *port,uint32_t address,void *data,uint32_t length);
 static uint32_t wrapDisplay13WriteAUX(void *port,uint32_t address,void *data,uint32_t length);
 static uint32_t wrapDisplay13I2CAUX(void *port,uint32_t command,uint32_t *packet,uint32_t length,uint8_t flag);
 static uint32_t wrapDisplay13RunAUX(void *port,uint32_t command,uint32_t *packet,uint32_t length,bool flag);
 mach_vm_address_t orgDisplay13TrainingPattern {},orgDisplay13SignalLevels {};
 mach_vm_address_t orgDisplay13EnablePort {},orgDisplay13DisablePort {};
 static bool display13MainLinkAUX(void *port,bool acquire,bool stopping=false);
 static bool display13BootPanelDSCOff(void *port,unsigned ddi);
 static uint32_t wrapDisplay13EnablePort(void *port);
 static uint32_t wrapDisplay13DisablePort(void *port);
 bool processDisplay13FramebufferSST(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 bool display13TrainingReady {},display13FramingReady {},display13ClockOrderReady {};
 mach_vm_address_t orgDisplay13PortTraining {};
 bool processDisplay13Training(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 static bool display13LeaseValidate(void *controller,void *port,uint32_t pipe);
 static bool display13LeasePower(void *power,uint32_t pg,bool acquire);
 static bool display13LeaseStop(void *controller,void *port);
 static bool display13TrainingPath(void *path,uint32_t &ddi,uint32_t &pipe);
 static uint32_t wrapDisplay13PortTraining(void *port,void *request);
 static bool display13StopTranscoder(void *port);
 static bool display13DeferClock(void *access,uint64_t reg,uint32_t value,uintptr_t caller);

 static uint8_t *display13SSTPort(void *port);
 static bool display13HDMIPort(void *port);
 static uint32_t wrapDisplay13TrainingPattern(void *path,uint32_t pattern);
 static uint32_t wrapDisplay13SignalLevels(void *port,uint32_t swing,uint32_t emphasis,void *overrideConfig);
	mach_vm_address_t xelpProviderProbe {},xelpProviderConfigureProbe {};
 bool display13DPAltProbeReady {},display13DPProbeReady {},display13TCProbeReady {},display13TCDPProbeReady {};
 bool adlpDisplaySelected {};
 bool adlpRenderRequested {};
 Display13OutputWiring display13BoardWiring(IOService *);
 unsigned display13PreparedDDI {UINT32_MAX};
 bool prepareDisplay13BootScanout(IOPCIDevice *);
 mach_vm_address_t orgBootModeCompare {}, bootModeCaller {}, orgBootResourceInit {};
 unsigned display13AltDDI {UINT32_MAX};
 bool display13AltBootReady {};
 mach_vm_address_t orgAltSetupBoot {},orgAltSetDisplay {},orgAltLogicalBuffer {};
 bool processDisplay13AltBoot(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 static uint32_t wrapAltSetupBoot(void *);
 static uint32_t wrapAltSetDisplay(void *,int,int);
 static uint32_t wrapAltLogicalBuffer(void *);
 static bool altModeRejected(void *,bool allowStop=false);
 static uint32_t wrapBootModeCompare(void *,void *,void *,void *,const void *,void *);
 static bool prepareDisplay13RGBMode(void *,void *,void *,uint32_t *,const void *,bool retained);
 static uint32_t selectBootMode(void *,void *,void *,void *,const void *,void *);
 static void *wrapBootResourceInit(void *,uint32_t,void *);
    bool xelpBindProbe(void *controller);
	bool display13FBTopologyHooksReady {false};
    bool display13DSIModeHooksReady {};
    mach_vm_address_t orgDSIMode[9] {},orgDSIScalerSupport {},orgDSIDetailedValidation {},orgDSISourceValidation {},orgDSIPixelInfo {};
    bool processDisplay13DSIModes(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    static void recordDSIClient(IOService *,unsigned,uint64_t,uint32_t);
    bool releaseDSIFixedMode(IOService *);
    bool bindDSIFixedMode(IOService *,const XELP::DSI::Profile &);
    static uint32_t setDSIPortMode(OSObject *,uint32_t);
    static uint32_t wrapDSIDDC(IOService *,uint32_t,uint8_t *,uint64_t *,uint32_t,OSObject *);
    static uint32_t wrapDSIGetCurrentMode(IOService *,int32_t *,int32_t *);
    static uint32_t wrapDSIGetOnlineInfo(IOService *,OSObject *,uint8_t *,uint8_t *);
    static uint32_t wrapDSISetDetailedTimings(IOService *,OSArray *);
    static uint32_t wrapDSISetDisplayMode(IOService *,int32_t,int32_t);
    static bool dsiNativeUpdateAllowed(IOService *);
    static bool dsiSharedWriterStopped(IOService *,unsigned);
    bool processDSINativeWriters(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    bool processDSINativeTransactions(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    bool processDisplay13NativeAttributes(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    mach_vm_address_t orgDSIAttributes[4] {};
    mach_vm_address_t display13FramebufferEvent {},hostFramebufferEvent {};
    uint32_t dsiWakeDegraded {},dsiWakeIncomplete {},dsiWakeRejections {};
    bool hostSleepReady {},hostWakeRecoveryReady {};
    bool dsiSystemWakeNotify {},display13PagingLayoutKnown {},dsiFirstWakeLatch {};
    bool dsiPowerOffNotified {};
    uint32_t dsiPowerCallbackBusy {},dsiPowerOffEvents {},dsiPowerOnEvents {};
    uint32_t dsiRestoredEpoch {}; // Last shared reset consumed by this transport.
    bool finishDisplay13SystemWake(IOService *,bool nativePowerOn=false);
    uint32_t displayWakeEventEpoch {},displayWakeEventBusy {},displayWakeEventErrors {};
    uint8_t displayWakeEventPhase[3] {};
    static uint32_t wrapDSISetStream(IOService *,IOService *,OSObject *,const void *);
    static uint32_t wrapDSISetAttribute(IOService *,uint32_t,uintptr_t);
    static uint32_t wrapDSISetConnectionAttribute(IOService *,int32_t,uint32_t,uintptr_t);
    static uint32_t wrapDisplay13SetPowerState(IOService *,uint32_t);
    mach_vm_address_t orgDSITransaction[5] {};
    static int beginDSIFramebufferWriter(IOService *);
    static uint32_t wrapDSIFlipTransaction(IOService *,void *,uint64_t,void *);
    static uint32_t wrapDSIGammaTransaction(IOService *,void *,void *);
    static uint32_t wrapDSICscTransaction(IOService *,void *,void *,uint64_t,bool);
    static uint32_t wrapDSIPlaneGammaTransaction(IOService *,void *,bool);
    static uint32_t wrapDSISetGammaTable(IOService *,uint32_t,uint32_t,uint32_t,void *,bool);
    bool dsiNativeWriterHooksReady {};
    bool dsiBackingHooksReady {};
    bool dsiPanelOnly {};
    bool dsiCommandTest {};
    bool dsiPanelTest {};
    bool dsiHostTest {};
    bool dsiStopTest {};
    bool dsiPowerTest {};
    XELP::DSI::SystemSleepImage dsiSleepImage;
    struct {
        bool sleeping {},failed {};uint32_t cycles {};
        XELP::DSI::Surface::Plane plane;
        uint32_t cursorControl {},cursorPosition {},cursorBase {};
        XELP::DSI::Restart::State host;
        XELP::DSI::Panel::Result panel;
    } dsiRuntimePower;
    XELP::DSI::Panel::Shutdown dsiPanelStop;
    XELP::DSI::Restart::State dsiHostRestart;
    XELP::DSI::Panel::Result dsiPanelTrial;
    bool probeDSIPanel(IOService *,bool prepareExternalClock=false);
    XELP::DSI::Host dsiCommandHost;
    bool probeDSICommands(IOService *);
    mach_vm_address_t orgDSIBacking[2] {};
    bool processDSIBackingHooks(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    mach_vm_address_t dsiComputeGeometry {},dsiModeCPU[4] {};
    bool publishDSINativeBacking();
    bool publishDSINativeMode(IOService *);
    // Stage70 record-only: append one publish sub-branch entry
    // (code/bitmap/aux) to dsiG70PubHist. Atomic stores only, no
    // lock, no setProperty; flush publishes. See backing.inc.
    void dsiG70RecordPublish(IOService *fb,uint64_t code,
                             uint64_t bitmap,uint64_t aux);
    uint32_t setDSIPresentation(IOService *,uint32_t,const XELP::DSI::AppleAdapter::Timing &,uint32_t depth=0);
    bool releaseDSILogical(IOService *);
    bool probeDSIModeGeometry(IOService *);
    bool prepareDSINativeBacking(IOService *);
    bool validateDSINativeBacking();
    bool initializeDSINativeBacking();
    bool switchDSINativeSurface();
    bool dsiArmedBackingOwned(IOService *,OSObject *);
    bool retireDSINativeBacking(IOService *,OSObject *);
    XELP::DSI::Session dsiSession;
    XELP::DSI::Session::Cleanup dsiCleanup;
    bool discardDSINativeBacking(IOService *);
    void probeDSINativeBacking(IOService *);
    bool dsiBackingAttempted {};
    uint32_t dsiBackingStage {},dsiBackingAttempts {};
    static uint32_t wrapDSIBackingAllocate(OSObject *,void *,uint32_t);
    static uint32_t wrapDSIBackingFree(OSObject *,void *,uint32_t);

    mach_vm_address_t orgDSICursor[2] {};
    static int beginDSINativeWriter(IOService *,IOService *);
    static int beginDSINativeWriterKind(IOService *,IOService *,uint32_t,uintptr_t);
    static void endDSINativeWriter(int);
    static uint32_t wrapDSICursorImage(IOService *,IOService *,void *);
    static uint32_t wrapDSICursorState(IOService *,IOService *,int32_t,int32_t,bool,bool);
    static uint32_t wrapDSIValidateMode(IOService *,int32_t,const void **,const void **);
    static uint32_t wrapDSIGetModes(IOService *,int32_t *);
    static uint32_t wrapDSIGetModeCount(IOService *);
    static uint32_t wrapDSIGetModeInformation(IOService *,int32_t,void *);
    static uint32_t wrapDSIPixelInfo(IOService *,int32_t,int32_t,int32_t,void *);
    static uint32_t wrapDSIValidateDetailed(IOService *,void *,uint64_t);
    static bool wrapDSIValidateSource(IOService *,void *);
    static bool wrapDSIScalerSupport(void *,uint32_t,uint32_t,uint32_t,uint32_t,uint64_t,uint32_t,bool);
    Display13BootSelection display13Selection;
	Display13OutputWiring adlnOutputWiring;
 mach_vm_address_t adlnComboPLLFractionCaller {};
	uint64_t adlnPlatform[0x1C0/8] {};
	IOService *adlnTopologyController {};
	mach_vm_address_t orgAlderLakeNGetOSInformation {},orgAlderLakeNPortState {};
 mach_vm_address_t orgDisplay13Hotplug {},orgDisplay13ShortPulse {};
	bool display13FBMemoryHooksReady {false};
	bool display13FBGTTHooksReady {false};
	mach_vm_address_t orgDisplay13FBMemoryInit {};
	__attribute__((noinline)) bool processDisplay13FramebufferGTT(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	static void wrapDisplay13FBMemoryInit(IOService *controller);
	static uint64_t wrapAlderLakeNGTTRead(IOService *controller,volatile void *base,unsigned long offset);
	static IOReturn wrapDisplay13CursorSetup(IOService *controller);
	static IOReturn wrapAlderLakeNDSBSetup(IOService *controller);
	static IOReturn adlnSetupAuxiliaryMemory(IOService *controller,bool dsb);
	mach_vm_address_t orgDisplay13FramebufferPlatformCall {};
	__attribute__((noinline)) bool processAlderLakeNSharedReservation(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	static IOReturn wrapDisplay13FramebufferPlatformCall(IOService *controller,const OSSymbol *name,bool wait,
		void *arg1,void *arg2,void *arg3,void *arg4);
	static uint32_t adlnRequestedSharedReservation(IOService *controller);
	mach_vm_address_t orgAlderLakeNSysMemAllocate {},orgAlderLakeNSysMemFree {};
	__attribute__((noinline)) bool processAlderLakeNSysMem(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	static void wrapAlderLakeNSysMemAllocate(IOService *controller,uint32_t slot);
	static void wrapAlderLakeNSysMemFree(IOService *controller,uint32_t slot);
	static void adlnSysMemOperation(IOService *controller,uint32_t slot,bool release);
	bool display13FBBootHandoffHookReady {false};
	// Native start requires all generation-specific backend routes. These
	// describe installed routes, not successful runtime ownership or scanout.
	bool display13FBPowerBackendReady {false};
	bool display13FBClockReady {false}, display13FBIRQReady {false}, display13FBMemoryReady {false}, display13FBABIReady {false};
	mach_vm_address_t orgAlderLakeNPowerReferences[7] {};
	mach_vm_address_t orgAlderLakeNClockInit {}, orgAlderLakeNClockProbe {};
	mach_vm_address_t orgAlderLakeNClockSet {};
	mach_vm_address_t orgAlderLakeNScanoutAllocate {}, orgAlderLakeNScanoutSetup {}, orgAlderLakeNAperture {};
	mach_vm_address_t adlnScanoutDisableFB {};
	mach_vm_address_t orgAlderLakeNSetupWorkLoop {};
	__attribute__((noinline)) bool processDisplay13FramebufferOutput(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
    bool display13FBTCHooksReady {},display13SharedModePatchFaulted {};
    mach_vm_address_t orgDisplay13TCMode {},display13TCBaseMode {},orgDisplay13TCEnableClocks {},orgDisplay13TCDisableClocks {};
    mach_vm_address_t orgDisplay13TCLightUp {},orgDisplay13TCSetMode {},display13TCNotify {};
    mach_vm_address_t display13TCFullClocks {},display13TCPlane {},display13TCScaler {},display13TCPipe {},display13TCPackets {};
    static uint32_t wrapDisplay13DPLightUp(void *,void *,void *,const void *);
 static void wrapDisplay13DPPhyGating(void *,bool);
 static uint32_t wrapDisplay13DPLaneMask(void *);
 static void wrapDisplay13DPPortWrite(void *,uint32_t,uint32_t);
 mach_vm_address_t orgDisplay13DPLightUp {},display13DPTraining {},display13DPSDPs {};
 mach_vm_address_t orgDisplay13DPPhyGating {},orgDisplay13DPLaneMask {},orgDisplay13DPPortWrite {},display13DPImage {};
 static uint32_t wrapDisplay13TCLightUp(void *,void *,void *,const void *);
    static uint32_t wrapDisplay13TCSetMode(void *,void *,const void *);
    bool processDisplay13FramebufferTC(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    static unsigned display13TCTarget(OSObject *,bool cleanup=false);
    static uint32_t wrapDisplay13TCMode(OSObject *,uint32_t);
    static void drainDisplay13TCMode(unsigned);
    static void wrapDisplay13TCEnableClocks(void *,void *,void *,uint32_t *);
    static void wrapDisplay13TCDisableClocks(void *,void *,void *);
    static uint32_t wrapDisplay13TCSignal(void *,uint32_t,uint32_t,void *);
	__attribute__((noinline)) bool processDisplay13FramebufferTopology(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	static bool wrapAlderLakeNGetOSInformation(IOService *controller);
	static uint32_t wrapAlderLakeNPortState(OSObject *port);
    mach_vm_address_t orgDisplay13GMBus {},orgDisplay13GMBusRead {},orgDisplay13GMBusWrite {},adlnGMBusFunction {};
    mach_vm_address_t orgDisplay13FBEnable {},orgAlderLakeNConnectionAttr {},orgAlderLakeNPortDDC {},orgDisplay13FBDDC {};
    static uint32_t wrapDisplay13FBEnable(IOService *fb);
    mach_vm_address_t orgDisplay13LidProbe {};
    void *display13OpeningThread {};
    static uint32_t wrapDisplay13LidProbe(IOService *fb);
    static void *display13OptionalPanelFB(unsigned &ddi);
    bool processDisplay13PanelPaths(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    static bool display13CanReusePipeA();
    static uint32_t display13HasSinglePath();
    bool processFramebufferAGDC(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    bool processDisplay13TrialAGDC(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    static uint32_t wrapDisplay13TrialCommit(void *,void *,void *);
    mach_vm_address_t orgDisplay13TrialCommit {};
    mach_vm_address_t orgFramebufferUserClient {},orgFramebufferAGDCCallback {};
    static uint32_t wrapFramebufferUserClient(IOService *,void *,void *,uint32_t,void **);
    static uint32_t wrapFramebufferAGDCCallback(IOService *,uint32_t,unsigned long,uint32_t);
    static uint32_t wrapAlderLakeNConnectionAttr(IOService *fb,int connection,uint32_t attribute,unsigned long *value);
    static uint32_t wrapDisplay13FBDDC(IOService *fb,int connection,uint32_t block,uint32_t segment,uint32_t type,uint8_t *data,uint64_t *length);
    static uint32_t wrapAlderLakeNPortDDC(OSObject *port,uint32_t block,uint8_t *data,bool force);
    static uint32_t wrapDisplay13GMBusRead(void *access,uint64_t reg);
    static void wrapDisplay13GMBusWrite(void *access,uint64_t reg,uint32_t value);
    mach_vm_address_t orgAlderLakeNGamma10 {},adlnGammaTableUpdate {},orgAlderLakeNPreGamma {};
    bool processDisplay13FramebufferColor(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
    static void wrapAlderLakeNGamma10(void *path,void *transaction,uint32_t control);
    static void wrapAlderLakeNPreGamma(void *path,void *transaction,uint32_t control);
    static void wrapAlderLakeNGammaTable(void *path,uint16_t *table);
    static uint32_t wrapDisplay13GMBus(IOService *controller,uint32_t bus,uint32_t speed,void *request);
	static bool wrapDisplay13FramebufferStart(IOService *that, IOService *provider);
	static void wrapAlderLakeNPowerInit(void *power, void *controller);
	static void wrapAlderLakeNEngineEnable(void *power);
	static void wrapAlderLakeNEngineDisable(void *power);
    static void stopDisplay13Engine(void *power,bool systemSuspend);
    static bool enableDisplay13EngineLocked(void *power);
    static bool restoreDisplay13ResourcesLocked(void *power,bool waking);
    static bool restoreDisplay13Ports(IOService *controller,unsigned onlyDDI=UINT32_MAX);
    static bool prepareDisplay13Wake(IOService *fb);
	static void wrapAlderLakeNPowerOverride(void *power,bool enable);
	static void wrapAlderLakeNPowerRestore(void *power,bool waking);
	__attribute__((noinline)) bool processDisplay13FramebufferLifecycle(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	mach_vm_address_t orgAlderLakeNEngineEnable {};
	mach_vm_address_t orgAlderLakeNDisableDisplay {};
	static void wrapAlderLakeNDisableDisplay(IOService *controller,IOService *fb,OSObject *path,uint8_t mode);
	__attribute__((noinline)) bool processDisplay13FramebufferDBUF(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	__attribute__((noinline)) bool processDisplay13FramebufferWatermarks(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	__attribute__((noinline)) bool processDisplay13FramebufferWMBackend(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	mach_vm_address_t orgAlderLakeNLatencyInit {},orgAlderLakeNPlaneWMSetup {},orgDisplay13CursorWMSetup {},adlnAdjustPixelClock {};
	static void wrapAlderLakeNLatencyInit(IOService *controller);
	static void wrapAlderLakeNPipeWMSetup(IOService *controller,IOService *framebuffer,OSObject *path,void *params);
	mach_vm_address_t orgAlderLakeNMailboxRead {},orgAlderLakeNMailboxReadData {},orgAlderLakeNMailboxWrite {};
	static uint32_t wrapAlderLakeNMailboxRead(IOService *controller,uint32_t command);
	static uint32_t wrapAlderLakeNMailboxReadData(IOService *controller,uint32_t command,uint32_t data);
	static void wrapAlderLakeNMailboxWrite(IOService *controller,uint32_t command,uint32_t data,bool sleep);
	static uint32_t adlnMailbox(IOService *controller,uint32_t command,uint32_t data,unsigned kind,bool sleep);
	static void wrapAlderLakeNPlaneWMSetup(OSObject *plane,OSObject *path);
	static void wrapDisplay13CursorWMSetup(OSObject *plane,OSObject *path);
	static void adlnWMSetup(OSObject *plane,OSObject *path,bool cursor);
	mach_vm_address_t orgAlderLakeNPlaneWMEnable {},orgDisplay13CursorWMEnable {},adlnWMPrepareTrigger {},adlnWMArmUpdate {},adlnWMWrite32 {};
	static void adlnWMEnable(OSObject *plane,bool arm,bool cursor);
	static void wrapAlderLakeNPlaneWMEnable(OSObject *plane,bool arm);
	static void wrapDisplay13CursorWMEnable(OSObject *plane,bool arm);
	static void wrapDisplay13WMArmUpdate(IOService *framebuffer);
    static void display13WMArmUpdate(IOService *framebuffer);
	static Display13WM::Latch adlnVerifyWMLatch(IOService *framebuffer,uint64_t nativeHz,uint64_t targetHz);
	mach_vm_address_t orgDisplay13WMArmUpdate {};
	static void wrapAlderLakeNPrimaryDBUF(OSObject *plane,uint32_t start,uint32_t end,bool wait);
	mach_vm_address_t orgAlderLakeNPrimaryDBUF {};
	static void wrapAlderLakeNPlanarDBUFWrite(void *access,uint64_t reg,uint32_t value);
	static void wrapDisplay13CursorDBUF(OSObject *plane);
	static void wrapAlderLakeNDefaultDBUF(IOService *controller);
	static void wrapAlderLakeNOptimizedDBUF(IOService *controller);
	static void adlnSetupDBUF(IOService *controller,bool optimized);
	static void adlnSetupDBUFPipe(IOService *controller,IOService *framebuffer,unsigned pipe,bool optimized);
	static void wrapAlderLakeNPowerGetPG(void *power, uint32_t pg);
	static void wrapAlderLakeNPowerPutPG(void *power, uint32_t pg);
	static void wrapAlderLakeNPowerGetDDI(void *power, uint32_t ddi);
	static void wrapAlderLakeNPowerPutDDI(void *power, uint32_t ddi);
	static void wrapAlderLakeNPowerGetAUX(void *power, uint32_t aux);
	static void wrapAlderLakeNPowerPutAUX(void *power, uint32_t aux);
	static bool adlnPowerReference(void *power, uint32_t operation, uint32_t domain);
	static Display13Clock::Readout adlnClockReadout(IOService *controller);
	static void wrapAlderLakeNClockInit(IOService *controller);
	static uint64_t wrapAlderLakeNClockProbe(IOService *controller);
	static void wrapAlderLakeNClockSet(IOService *controller,uint64_t nativeHz);
	static void adlnSetDualClock(IOService *controller,uint64_t nativeHz);
	static void wrapAlderLakeNClockDisable(IOService *controller);
	static uint64_t wrapAlderLakeNClockCalculate(IOService *controller,uint64_t minimumHz);
	mach_vm_address_t adlnHasExternalDisplay {};
	static bool wrapAlderLakeNScanoutAllocate(IOService *framebuffer);
	__attribute__((noinline)) bool processDisplay13Scanout(KernelPatcher &,size_t,mach_vm_address_t,size_t,
		KernelPatcher::RouteRequest (&)[3]);
	mach_vm_address_t adlnReturnSlot {};
	struct ScanoutExchange;
	struct ScanoutResult {uint32_t status; IOService *controller;};
	static ScanoutResult wrapAlderLakeNScanoutSetup(IOService *framebuffer);
	static bool adlnReplaceScanout(IOService *,ScanoutExchange *);
	static bool adlnAllocateScanout(IOService *,ScanoutExchange *);
	static void adlnDiscardScanout(IOService *,const ScanoutExchange &);
	static bool adlnFreeScanout(IOService *);
	static void wrapAlderLakeNScanoutFree(IOService *framebuffer);
	static bool adlnFreeStoppedPipe(IOService *framebuffer);
	static void wrapAlderLakeNFreePath(IOService *framebuffer,OSObject *path);
	mach_vm_address_t orgAlderLakeNFreePath {};
    bool processDisplay13Retirement(KernelPatcher &,size_t,mach_vm_address_t,size_t);
    mach_vm_address_t orgDisplay13FreeResources {},orgDisplay13AllocateResources {};
    static uint32_t releaseDisplay13Path(IOService *,OSObject *);
    static uint32_t retireDisplay13Paths(void *);
    static uint32_t wrapDisplay13FreeResources(void *);
    static bool wrapDisplay13AllocateResources(void *);
    static bool display13RetirementHealthy();
    static bool retireDisplay13Controller(void *);
	mach_vm_address_t orgAlderLakeNScanoutFree {};
	static IOMemoryDescriptor *wrapAlderLakeNAperture(IOService *framebuffer,int aperture);
	static void wrapAlderLakeNSetupWorkLoop(IOService *controller,IOWorkLoop *workLoop);
	mach_vm_address_t orgDisplay13FBIRQ[5] {};
	mach_vm_address_t orgDisplay13FBSWIRQ {};
	mach_vm_address_t orgDisplay13FBInvoke[4] {};
	mach_vm_address_t adlnWorkLoopInGate {},adlnWorkLoopOnThread {};
	mach_vm_address_t adlnWorkLoopTryClose {},adlnWorkLoopOpen {};
	__attribute__((noinline)) bool processDisplay13FramebufferIRQ(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	static IOReturn wrapDisplay13FBEnableIRQ(IOService *controller);
	static IOReturn wrapDisplay13FBDisableIRQ(IOService *controller);
	static void wrapDisplay13FBConfigureVBL(IOService *controller,IOService *framebuffer,OSObject *path,bool enable,bool getLock);
	static void wrapDisplay13FBProcessDE(IOService *controller,uint32_t *pipe,uint32_t *aux,uint32_t *hotplug);
	static bool wrapDisplay13FBProcessIRQ(IOService *controller);
	static void wrapDisplay13FBSWIRQ(IOService *controller,IOInterruptEventSource *source,int count);
	static void wrapDisplay13FBInvokeFlip(IOService *controller,uint32_t pipe);
	static void wrapDisplay13FBInvokeVBL(IOService *controller,uint32_t pipe);
	static IOReturn wrapDisplay13FBRegisterInterrupt(IOService *fb,uint32_t type,void (*handler)(OSObject *,void *),OSObject *target,void *refcon,void **handle);
	static IOReturn wrapDisplay13FBSetInterruptState(IOService *fb,void *handle,uint32_t state);
    void auditDSIBoot(IOPCIDevice *,volatile const uint8_t *,uint64_t,const AlderLakeN::DisplayReadout &,bool);
    void captureDSIBoot(volatile uint8_t *,uint64_t,const AlderLakeN::DisplayReadout &,bool,bool);
	void adlnBootstrap(IOPCIDevice *pci);
	uint16_t tglDeviceId {0}; // Physical PCI ID, not a DeviceProperties override.
	mach_vm_address_t orgTGLEnableCombo {}, orgTGLEngineEnable {}, orgTGLEngineDisable {};
	static void wrapTGLEnableCombo(void *port);
	static void wrapTGLEngineEnable(void *power);
	static void wrapTGLEngineDisable(void *power);
	static void tglObserveEngine(void *power, uint32_t event, bool done, void *caller);
	mach_vm_address_t orgTGLScanoutAllocate {}, orgTGLScanoutSetup {}, orgTGLPlaneUpdate {}, orgTGLAperture {};
	mach_vm_address_t orgTGLPlaneSetup {}, orgTGLColorMode {}, orgTGLPixelInfo {};
	mach_vm_address_t orgTGLModeTiming {};
	mach_vm_address_t orgTGLRetainedMode {}, tglRetainedModeCaller {};
	static bool keepTGLBootLink(void *controller, void *fb, void *path, void *params, const void *timing, void *scaler);
	static bool wrapTGLRetainedMode(void *, void *, void *, void *, const void *, void *);
	bool tglPanelDepthReady {false};
 bool display13PanelPWMReady {},display13PanelPowerReady {},display13PanelProbeReady {};
 mach_vm_address_t orgDisplay13PanelPower {};
 void processDisplay13Panel(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 static bool display13PanelTarget(void *controller);
 static bool display13PanelHealthy();
 static bool display13PanelPowerReference(bool acquire);
 static bool display13PanelCapture(void *controller);
 static void display13PanelTiming(void *controller,bool apply);
 static bool display13PanelAUX(void *controller,uint32_t brightness,unsigned action);
 static uint32_t display13PanelBrightness(void *controller,uint32_t brightness);
 static void display13PanelPWMEnable(void *access);
 static void display13PanelPWMPeriod(void *access);
 static uint32_t wrapDisplay13PanelPower(void *controller,uint32_t state);
 static void resetPanelDepth();
 static void cachePanelDepth(void *port,uint32_t block,const uint8_t *data,uint32_t result);
 void processNativePanel(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
 bool tglPanelTimingReady {};
 mach_vm_address_t orgTGLPanelTiming {},orgTGLPanelConfig {};
 uint32_t tglPanelTimingBIOS[3] {};
 bool tglPanelTimingBIOSValid {};
 static void tglApplyPanelTiming(void *controller,bool apply);
 static void wrapTGLPanelConfig(void *controller,uint32_t config);
 static uint32_t wrapTGLPanelTiming(void *controller);
	static bool prepareDisplay12RGBMode(void *controller,void *path,uint32_t *mode,bool retained);
	static uint32_t tglPanelDepthPort(void *port);
	static void wrapTGLModeTiming(void *controller,void *fb,void *timing);
	mach_vm_address_t orgTGLGamma10 {}, orgTGLRegisterWrite {}, orgTGLFastRegisterWrite {};
	static void wrapTGLGamma10(void *path, void *transaction, uint32_t control);
	static void wrapTGLRegisterWrite(void *access, unsigned long reg, uint32_t value);
	static void wrapTGLFastRegisterWrite(void *access, unsigned long reg, uint32_t value);
	bool tglInactivePorts {false};
	bool tglPG1Poll {false};
	bool tglClockOrderRequested {false};
	mach_vm_address_t tglClockOffCaller {}, orgTGLDisableClocks {};
	static volatile uint8_t *tglClockOrderTarget(void *controller, void *port, void *path, void *fb);
	static void wrapTGLDisableClocks(void *controller, void *port, void *otherPort);
	mach_vm_address_t tglPG1FuseReadCaller {};
	mach_vm_address_t tglPGFuseWaitFunction {};
	mach_vm_address_t tglComboPLLFractionCaller {};
	bool tglSinkFramingReady {};
	bool tglComboAUXGateReady {};
	mach_vm_address_t tglPortByIndex {};
	mach_vm_address_t orgTGLCheckLinkStatus {};
	static uint32_t wrapTGLCheckLinkStatus(void *port);
	mach_vm_address_t orgTGLOptimalLaneCount {};
	static uint32_t wrapTGLOptimalLaneCount(void *port, const void *timing, uint32_t bpp);
	static void tglObserveCursorMemory(void *fb);
	mach_vm_address_t orgTGLCursorSetup {}, orgTGLRestoreGTT {}, orgTGLCursorImage {};
	static uint32_t wrapTGLCursorSetup(void *controller);
	static void wrapTGLRestoreGTT(void *controller);
	static uint32_t wrapTGLCursorImage(void *controller, void *fb, void *info);
	static void tglObserveCursorLifetime(void *controller, void *fb, void *info, uint32_t event, uint32_t result);

	static void wrapTGLPlaneSetup(void *plane, void *path);
	static void wrapTGLColorMode(void *controller, void *fb, void *path, uint32_t mode, uint32_t depth, bool flag, const void *timing);
	static uint32_t wrapTGLPixelInfo(void *fb, int mode, int depth, int aperture, void *info);
	static bool wrapTGLScanoutAllocate(void *fb);
	static void wrapTGLScanoutSetup(void *fb);
	static void wrapTGLPlaneUpdate(void *plane, bool flag);
	static IOMemoryDescriptor *wrapTGLAperture(void *fb, int aperture);
	static void tglObserveScanout(void *fb, void *plane, uint32_t event, bool done, uint32_t result);
	bool tglPanelPowerPropertyReady {false};
	bool tglEDPTranscoderReady {false};
	static bool wrapTGLPanelPowerProperty(IORegistryEntry *framebuffer, const char *, OSObject *value);
	bool tglHDMIB {false};
 TGLHDMIWiring tglHDMIWiring;
 AlderLakeS::Wiring adlsWiring;
 bool tglHDMIWiringLoaded {},tglHDMIWiringExplicit {},tglHDMIWiringApplied {};
 uint32_t tglHDMIBackendMask {3}; // TGL-U combo PHY A/B; C is absent
 static bool tglLoadHDMIWiring(IOService *provider);
 static bool adlsPrepareBoot(IOService *provider);
 bool adlsBootConsumersFailed {false};
 bool tglHDMIEligible(const uint32_t *config) const {return tglHDMIWiringApplied && (adlsDisplaySelected?adlsWiring.matches(config,false):tglHDMIWiring.matches(config));}
 bool tglHDMIDDCEligible(uint32_t pin) const {return tglHDMIWiringApplied && (adlsDisplaySelected?adlsWiring.usesDDC(pin):tglHDMIWiring.usesDDC(pin));}

	bool tglGMBusReady {false};
	mach_vm_address_t orgTGLGMBus {};
	mach_vm_address_t orgTGLRegisterRead {}, tglGMBusFunction {};
	static uint32_t wrapTGLRegisterRead(void *access, unsigned long reg);
	static uint32_t wrapTGLGMBus(void *controller, uint32_t bus, uint32_t speed, void *request);
	bool tglTopologyReady {false};
	bool tglTrainingLeaseRequested {false}, tglTrainingLeaseReady {false};
	IORecursiveLock *tglPathPoolLock {};
	mach_vm_address_t orgTGLAllocatePathAny {}, orgTGLAllocatePathFixed {}, orgTGLControllerStop {};
	mach_vm_address_t tglDisablePort {}, tglDisableClocks {};
	// Shared donor protocol despite historical TGL names. Registration belongs
	// only to processFramebufferTraining; backends supply hardware adapters.
	// One reservation per physical port; the native pool limits simultaneous pipes.
	struct TGLTrainingLease {
		void *path {}, *port {}, *fb {}, *power {}, *adoptThread {};
		bool busy {}, powerOwned {}, adopted {}, clocksActive {}, prepared {};
        void *trainingThread {};
		// Native abort-End already ran; retry only our retained cleanup.
		bool endCleanupPending {};
		uint32_t generation {}, savedClock {}, savedFunc {}, savedTP {};
		uint32_t pipe {}, pg {1}, ddi {};
	};
	// Optional Display13 adapter. The native pool/adoption protocol is shared;
    // register domains, identity and power results remain backend-specific.
    uint32_t trainingLeaseDP13Mask {};
    bool (*trainingLeaseValidate)(void *,void *,uint32_t) {};
    bool (*trainingLeasePower)(void *,uint32_t,bool) {};
    bool (*trainingLeaseStop)(void *,void *) {};
    static constexpr uint32_t TGLPortCount = 9;
	TGLTrainingLease tglTrainingLeases[TGLPortCount] {};
	void *tglAllocatingFB[TGLPortCount] {};
	bool tglLeasesStopping {},tglStopRetained {},tglStopInProgress {},tglStopComplete {};
	static TGLTrainingLease *tglTrainingLeaseForDDI(uint32_t ddi);
	static TGLTrainingLease *tglAdoptingLease(); // caller holds the pool lock
	static bool tglLeaseFBReserved(void *fb, const TGLTrainingLease *except = nullptr);
	static void *tglAllocateFreePath(); // caller holds the pool lock
	static void *wrapTGLAllocatePathAny();
	static void *wrapTGLAllocatePathFixed(uint32_t pipe);
	static void wrapTGLControllerStop(void *controller, IOService *provider);
	static uint32_t tglPrepareTrainingLease(void *controller, TGLTrainingLease &lease);
	static bool tglReleaseTrainingLease(TGLTrainingLease &lease, bool disableLink);
	static void tglObserveTrainingLease(const TGLTrainingLease &lease, uint32_t event, uint32_t result, uint32_t argument = 0);
	uint64_t tglPlatformCopy[0x1C0 / sizeof(uint64_t)] {};
	mach_vm_address_t orgTGLGetOSInformation {};
	bool tglStolenMemoryReady {};
	static bool wrapTGLGetOSInformation(void *controller);
	mach_vm_address_t orgTGLLightUpTMDS {};
	static uint32_t wrapTGLLightUpTMDS(void *controller, void *fb, void *path, const void *timing);
	bool tglProbeReady {false};
	bool tglDekelReady {false};
	bool tglPhyClockPreserveReady {false};
	mach_vm_address_t orgTGLEnablePort {};
	mach_vm_address_t orgTGLDisablePort {};
	bool tglComboAUXLifetimeReady {};
	void *tglComboAUXOwners[9] {};
	static void tglComboAUXReference(void *port,bool acquire);
	static uint32_t wrapTGLDisablePort(void *port);
	mach_vm_address_t orgTGLSignalLevels {};
	bool tglComboSignalReady {};
	static bool tglProgramComboSignal(void *port,uint32_t swing,uint32_t emphasis,void *overrideConfig,uint32_t &result);
	static uint32_t wrapTGLSignalLevels(void *port, uint32_t swing, uint32_t emphasis, void *overrideConfig);
	mach_vm_address_t orgTGLPhyClockGating {};
	static void wrapTGLPhyClockGating(void *port, bool gate);
	mach_vm_address_t orgTGLSetDklDPMode {};
	static void wrapTGLSetDklDPMode(void *port);
	mach_vm_address_t orgTGLPortWriteReg {};
	static void wrapTGLPortWriteReg(void *port, uint32_t reg, uint32_t value);
	static uint32_t wrapTGLEnablePort(void *port);
	static void tglSnapshotTransmitter(void *port, bool done, uint32_t result);
	void *tglObservationController {};
	mach_vm_address_t orgTGLMEConnect {};
	static bool wrapTGLMEConnect(void *client, void *data);
	mach_vm_address_t orgTGLMEIInit {}, orgTGLMEIInterrupt {}, orgTGLMEIFilter {};
	mach_vm_address_t orgTGLMEIRead {}, orgTGLMEIWrite {}, orgTGLMEIHeader {};
	static void wrapTGLMEIInit(void *driver);
	static void wrapTGLMEIInterrupt(void *driver, void *source, int count);
	static bool wrapTGLMEIFilter(void *driver, void *source);
	static uint32_t wrapTGLMEIHeader(void *driver);
	static uint32_t wrapTGLMEIRead(void *driver, void *buffer, uint32_t *length, uint8_t *complete);
	static uint32_t wrapTGLMEIWrite(void *driver, void *buffer, uint32_t *length, uint8_t me, uint8_t host, bool secure);
	// Admission of new PCODE users requires every known native writer to be
	// routed, including accelerator eDRAM. Installed wrappers always arbitrate;
	// changing readiness must never create an unprotected in-flight call.
	bool tglPcodeFBReady {false}, tglPcodeAcceleratorReady {false};
 static void tglRecordStartOrder(unsigned stage,void *object,unsigned ddi=9,
  uint64_t argument=0,uint64_t actual=0,uint64_t result=0);
	bool tglPcodeNativeReady() const {
		return __atomic_load_n(&tglPcodeFBReady,__ATOMIC_ACQUIRE) &&
		       __atomic_load_n(&tglPcodeAcceleratorReady,__ATOMIC_ACQUIRE);
	}
	mach_vm_address_t orgTGLMailboxRead {}, orgTGLMailboxReadData {}, orgTGLMailboxWrite {};
	static void tglEDRAMPCODE(void *manager);
 static void tglBeginTCColdProtection(void *controller);
 bool tglBootReadoutReady {};mach_vm_address_t orgTGLPowerInit {};
 TGLTCNativeFunctions tglTCNativeFunctions;
 static void tglRecordNativeModeBinding(void *port,uint32_t ddi,uint32_t requested);
 static void wrapTGLPowerInit(void *power,void *controller);
	static uint32_t wrapTGLMailboxRead(void *controller, uint32_t command);
	static uint32_t wrapTGLMailboxReadData(void *controller, uint32_t command, uint32_t data);
	static void wrapTGLMailboxWrite(void *controller, uint32_t command, uint32_t data, bool microWait);
	mach_vm_address_t orgTGLRunAUX {};
	mach_vm_address_t tglEnablePG {}, tglDisablePG {}, tglPortByDDI {};
	mach_vm_address_t orgTGLEnableAUXPower {}, orgTGLDisableAUXPower {};
	bool tglAUXParentReady {false};
	void *tglAUXParentOwner {};
	// Qualified PHY backends only; immutable while AUX references are live.
	// Explicit fixed-DP wiring selects the common TC1..6 backend.
	uint32_t tglAUXParentMask {TGLTCWiring::Mask};
 TGLTCWiring tglTCWiring {TGLTCWiring::fromMasks(0,0,0)};
 bool tglTCWiringLoaded {}, tglTCWiringExplicit {};
 // Native mode setter owns FIA1 bits 0/1 correctly on modular TGL. Later
 // instances need the new mode backend, regardless of available PHY math.
 uint32_t tglTCAutoCandidates {},tglTCAutoRegistered {};
 uint32_t tglDPAltCandidates {},tglComboDPMask {};
 XELP::Display12SSTRoutes tglSSTRoutes() const {
  auto routes=tglTCWiring.sstRoutes(tglAUXParentMask,
   tglTCAutoCandidates&__atomic_load_n(&tglTCAutoRegistered,__ATOMIC_ACQUIRE),tglDPAltCandidates);
  routes.combo=adlsDisplaySelected ? (adlsWiring.valid?adlsWiring.dp:0) : tglComboDPMask;
  routes.panel=adlsDisplaySelected && adlsWiring.valid ? adlsWiring.panel : 0;
  return routes;
 }
 bool tglDPSSTEligible(uint32_t ddi) const {return tglSSTRoutes().eligible(ddi);}
 bool tglDPSSTMode(uint32_t ddi,uint32_t mode) const {
  const auto route=tglSSTRoutes().external(ddi,mode);
  return route.valid() && route.mode==mode;
 }
 uintptr_t tglNativeLegacyHPDCaller {};
 bool tglRegisterLegacyHPD(uint32_t ddi,uint32_t mode,uintptr_t caller) {
  // The qualified native HPD-high branch supplies its decoded transport.
  // This admits the same firmware/backend pair as the boot probe, without
  // reading FIA before the native mode setter acquires its power references.
  if(!tglNativeLegacyHPDCaller || caller!=tglNativeLegacyHPDCaller || mode!=4 ||
     ddi<3 || ddi>=9 || !(tglTCAutoCandidates&tglAUXParentMask&(1U<<ddi)))return false;
  __atomic_or_fetch(&tglTCAutoRegistered,1U<<ddi,__ATOMIC_RELEASE);
  return true;
 }
 uint32_t tglTCProbeMask() const {return tglTCWiring.valid ?
  (tglTCWiring.legacy|tglTCAutoCandidates)&tglAUXParentMask : 0;}
 bool tglTCModeAllowed(uint32_t ddi,uint32_t mode) const {
  if(ddi>=9 || !(tglTCAutoCandidates&(1U<<ddi)))return true;
  return mode==0 || (mode==3 && (tglDPAltCandidates&(1U<<ddi))) ||
   (mode==4 && (__atomic_load_n(&tglTCAutoRegistered,__ATOMIC_ACQUIRE)&(1U<<ddi)));
 }
 static bool tglLoadTCWiring(IOService *provider);
 bool tglLegacyTCEligible(uint32_t ddi) const {
  return tglSSTRoutes().external(ddi,4).valid();
 }
	uint32_t tglAUXParentRefs[9] {};
	bool tglAUXParentEligible(uint32_t ddi) const {
		return tglAUXParentReady && tglSSTRoutes().fixed(ddi).auxParentPG!=0;
	}
	uint32_t tglAUXParentPG(uint32_t ddi) const {return tglSSTRoutes().fixed(ddi).auxParentPG;}
	static void wrapTGLEnableAUXPower(void *power, uint32_t ddi);
	static void wrapTGLDisableAUXPower(void *power, uint32_t ddi);
	static uint32_t wrapTGLRunAUX(void *port, uint32_t command, uint32_t *packet, uint32_t length, bool flag);
	static void tglTimeEvent(uint32_t stage, uint32_t id, bool done, uint32_t arg, uint32_t result);

	mach_vm_address_t orgTGLTrainingPattern {}, orgTGLPowerDDIState {};
	static uint32_t wrapTGLTrainingPattern(void *path, uint32_t pattern);
	mach_vm_address_t orgTGLPortTraining {}, orgTGLPathLookup {}, orgTGLFreePath {};
	mach_vm_address_t orgTGLLightUpDP {}, orgTGLDisableDisplay {}, orgTGLEnablePipe {};
	mach_vm_address_t orgTGLReadAUX {}, orgTGLWriteAUX {}, orgTGLI2CAUX {};
	mach_vm_address_t orgTGLDPCDInfo {};
	uintptr_t tglTrainingCapsCallers[3] {}, tglTrainingRateWriters[2] {}, tglTrainingRateEnds[2] {};
	uintptr_t tglRefreshD0Write {}, tglRefreshD0Read {}, tglRefreshOptionalRead {};
	uintptr_t tglRefreshDscShort {}, tglRefreshDscLong {}, tglRefreshRateTable {};
	bool tglTrainingRateReady {};
	bool processTGLTrainingRate(KernelPatcher &,size_t,mach_vm_address_t,size_t);
	unsigned tglTrainingPanel(void *port) const;
	static uint32_t wrapTGLDPCDInfo(void *port);
	static const uint8_t *stagedTGLTrainingCaps(void *port,uint32_t address,uint32_t length,uintptr_t caller);
	static bool rejectTGLRefreshWrite(void *port,uint32_t address,const void *data,uint32_t length,uintptr_t caller);
	static void captureTGLTrainingCaps(void *port,uint32_t address,const void *data,uint32_t length,uintptr_t caller,uint32_t result);
	static EDPTrainingRate::WriteOutcome writeTGLTrainingRate(void *,void *,unsigned) asm("_wexTGLTrainingRateWrite");
	static uint32_t programTGLPanelRate(void *port,const uint8_t *bytes);
	static uint32_t sendTGLAUXWrite(void *port,uint32_t address,void *data,uint32_t length,void *caller);
	static uint32_t trainTGLPanel(void *port,void *request);

	bool tglBootstrapAUXReady {};
	static uint32_t wrapTGLPortTraining(void *port, void *request);
	static void *wrapTGLPathLookup(void *port);
	static void wrapTGLFreePath(void *path);
	static uint32_t wrapTGLLightUpDP(void *controller, void *fb, void *path, const void *timing);
	static uint32_t wrapTGLDisableDisplay(void *controller, void *fb, void *path, uint8_t flag);
	static void wrapTGLEnablePipe(void *controller, void *fb, void *path, const void *timing);
	static uint32_t wrapTGLReadAUX(void *port, uint32_t address, void *data, uint32_t length);
	static uint32_t wrapTGLWriteAUX(void *port, uint32_t address, void *data, uint32_t length);
	static uint32_t wrapTGLI2CAUX(void *port, uint32_t command, uint32_t *packet, uint32_t length, uint8_t flag);
	mach_vm_address_t orgTGLFreeResources {}, orgTGLFreePathResources {}, orgTGLAllocateResources {};
	mach_vm_address_t orgTGLFBDisable {}, orgTGLReleaseResources {}, orgTGLCommitResources {};
	mach_vm_address_t orgTGLAttachPath {}, orgTGLTestResources {};
	static void wrapTGLFreeResources(void *fb);
	static void wrapTGLFreePathResources(void *fb, void *path);
	static bool wrapTGLAllocateResources(void *fb);
	static void wrapTGLFBDisable(void *fb, bool flag);
	static uint32_t wrapTGLReleaseResources(void *controller, void *request);
	static uint32_t wrapTGLCommitResources(void *controller, void *request, void *output);
	static uint32_t wrapTGLTestResources(void *controller, void *request, void *output);
	static void wrapTGLAttachPath(void *fb, void *path);
	mach_vm_address_t orgTGLAllocatePathResources {}, orgTGLAddPath {};
	static bool wrapTGLAllocatePathResources(void *fb, uint32_t portIndex, uint32_t stream);
	static void *wrapTGLAddPath(void *fb, uint32_t pipe);
	static void tglObserveConfig(void *controller, void *request, void *output, bool test, bool done, uint32_t result);
	static void *tglResourceFB(void *controller, uint32_t index);
	static void tglObserveResource(void *fb, void *path, uint32_t event, bool done, uint32_t result, uint64_t arg0, uint64_t arg1, void *caller);
	static void tglObservePath(void *port, void *path, uint32_t event, bool done, uint32_t result, uint64_t arg, void *caller);
	static void wrapTGLPowerDDIState(void *power, bool enable, uint32_t requested);
	static void tglObserveActivation(void *controller, void *port, void *path, uint32_t phase, bool done, uint32_t result);

	IOSimpleLock *tglDekelLock {};
	mach_vm_address_t orgTGLReadDekel {}, orgTGLWriteDekel {};
	static uint32_t wrapTGLReadDekel(void *port, uint32_t index);
	static void wrapTGLWriteDekel(void *port, uint32_t index, uint32_t value);
	static bool tglDekelAccess(void *port, uint32_t index, bool write, uint32_t &value);
	bool tglPlatformNVRAMReady {false};
	bool tglFramebufferInitReady {false};
 // The donor layer owns its hooks once, before the hardware backend runs.
 bool framebufferDonorAttempted {},framebufferDonorCommonReady {},framebufferBackendInstalled {};
 mach_vm_address_t orgFramebufferStart {},orgFramebufferInit {},orgFramebufferComputeLanes {},framebufferLaneCaller {};
 __attribute__((noinline)) bool processFramebufferKext(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 bool processDisplay13Shutdown(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 static uint32_t wrapDisplay13Shutdown(void *,void *);
 static void finishDisplay13TCShutdown(void *);
 mach_vm_address_t orgDisplay13Shutdown {},display13ShutdownPowerCaller {};
 __attribute__((noinline)) bool processFramebufferCommon(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 bool framebufferTrainingHooksReady {};
 bool framebufferStartInProgress {};
 uint32_t framebufferProtocolCalls {};
 void *framebufferStartedController {};
 __attribute__((noinline)) bool processFramebufferTraining(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 static bool wrapFramebufferStart(IOService *,IOService *);
 static bool wrapFramebufferInit(IOService *,IOService *,uint32_t);
 static bool wrapFramebufferComputeLanes(void *,const void *,uint32_t,uint32_t,uint32_t *);
 bool framebufferHDMIEligible(const uint32_t *) const;
 static void observeFramebufferUserClient(void *,uint32_t,void **,uint32_t);
 bool framebufferDonorRuntimeReady {};
 static XELP::LinkRequirements framebufferLinkRequirements(void *,uint32_t);
 static uint32_t framebufferPortWaitPolls(void *);
 bool processFramebufferPortWait(KernelPatcher &,size_t,mach_vm_address_t,size_t);
 bool processFramebufferDonorRuntime(KernelPatcher &,size_t,mach_vm_address_t,size_t);
	mach_vm_address_t orgTGLHDCP2Init {};
	static bool wrapTGLHDCP2Init(void *hdcp, void *path);
	mach_vm_address_t orgTGLHDCP1Dispatch {}, orgTGLHDCP1Timer {};
	static uint32_t wrapTGLHDCP1Dispatch(void *hdcp, uint32_t event);
	static void wrapTGLHDCP1Timer(void *hdcp, void *timer);
	static uint32_t tglObserveHDCP1(void *hdcp, uint32_t stage, uint32_t event,
		bool done, uint32_t result, uint32_t pipe = 0xFFFFFFFFU);
	bool tglFBIRQReady {true};
	mach_vm_address_t orgTGLFBEnableIRQ {}, orgTGLFBSetupIRQ {};
	static uint32_t wrapTGLFBEnableIRQ(void *controller);
	static void wrapTGLFBSetupIRQ(void *controller,void *workloop);
	mach_vm_address_t orgTGLAcceleratorStart {};
	mach_vm_address_t orgAlderLakeNConfigureDevice {};
	bool adlnParentBoundaryReady {false};
	bool xelpMemoryStageReady {false};
	bool adlnConfigStageReady {false};
	bool adlnEventStageReady {false};
	bool display13StageReady {false};
	bool adlnTaskBoundaryReady {false};
	mach_vm_address_t orgAlderLakeNNewEventMachine {};
	mach_vm_address_t orgAlderLakeNEventInit {},orgAlderLakeNNewDisplayMachine {};
	mach_vm_address_t orgDisplay13Init {},orgAlderLakeNNewStatistics {};
	mach_vm_address_t orgAlderLakeNKernelTask {};
	uint32_t xelpMemoryStageStarted {};
	IOService *xelpMemoryStageOwner {}; // Keep dummy-PTE backing alive until reboot.
	static bool wrapAlderLakeNConfigureDevice(IOService *that, IOPCIDevice *provider);
	static void *wrapAlderLakeNNewEventMachine(IOService *that);
	static bool wrapAlderLakeNEventInit(void *that, IOService *owner, uint32_t timeout, int stamps);
	static void *wrapAlderLakeNNewDisplayMachine(IOService *that);
	static void wrapDisplay13Init(void *that, IOService *owner);
	static void *wrapAlderLakeNNewStatistics(IOService *that);
	static void *wrapAlderLakeNKernelTask(IOService *that);
	__attribute__((noinline)) static bool startAlderLakeNParentBoundary(IOService *that, IOService *provider);
	__attribute__((noinline)) static bool runXELPMemoryStage(IOService *that, IOPCIDevice *provider);
	__attribute__((noinline)) static bool configureAlderLakeNWithGT(IOService *that, IOPCIDevice *provider, IOMemoryMap *map, bool &released);
	bool tglAcceleratorRequested {false}, tglAcceleratorReady {false};
	mach_vm_address_t orgTGLAcceleratorProbe {}, orgTGLAcceleratorFailure {};
	mach_vm_address_t orgTGLAcceleratorRegister {}, orgTGLAcceleratorStatusMemory {}, orgTGLAcceleratorEngine {};
	static IOService *wrapTGLAcceleratorProbe(IOService *that, IOService *provider, SInt32 *score);
	static void wrapTGLAcceleratorFailure(IOService *that, uint32_t reason);
	static bool wrapTGLAcceleratorRegister(IOService *that);
	static bool wrapTGLAcceleratorStatusMemory(IOService *that);
	static bool wrapTGLAcceleratorEngine(IOService *that);
	mach_vm_address_t orgAlderLakeNNativeMemory {}, orgAlderLakeNNativeGPUInfo {}, orgAlderLakeNNativeIRQ {};
	static bool wrapAlderLakeNNativeConfigure(IOService *that, IOPCIDevice *provider);
	static bool wrapAlderLakeNNativeMemory(IOService *that);
	static void wrapAlderLakeNNativeGPUInfo(IOService *that);
	static bool wrapAlderLakeNNativeIRQ(IOService *that);
	mach_vm_address_t orgTGLFastCopy {}, tglSourceCopy {};
	mach_vm_address_t orgTGLBlitDeferredInit {};
	mach_vm_address_t orgTGLSchedulerPush {}, tglPushGetStamps {};
	__attribute__((noinline)) bool installTGLSchedulerPush(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size);
	static bool wrapTGLSchedulerPush(void *scheduler,void *context,uint32_t start,uint32_t end,bool first,bool last);
	mach_vm_address_t orgTGLMTLBlitExecute {}, tglMTLBlitReplay {};
	static uint32_t wrapTGLMTLBlitExecute(uint32_t token, void *queue, void *resources,
	    const void *command, void *descriptor, void *heaps, void *accelerator,
	    void *context, void *event);
	static void wrapTGLBlitDeferredInit(void *context,void *params,const void *rects);
	mach_vm_address_t orgTGLSurfaceAux {};
	static void wrapTGLSurfaceAux(void *resource, void *entry, uint32_t *surface, uint32_t intent);
	mach_vm_address_t orgTGLHangRingDump {};
	static void wrapTGLHangRingDump(void *ring, void *registers);
	mach_vm_address_t orgTGLRecovery {};
	static void wrapTGLRecovery(void *channel);
	static void wrapTGLFastCopy(void *context, void *params, const void *rects, void *workarounds);
	mach_vm_address_t orgTGLHostSubmit {}, orgTGLHostWait {}, orgTGLHostCSB {}, orgTGLHostCSBPanic {}, orgTGLHostCSBIDPanic {};
	mach_vm_address_t orgTGLHostIRQEnable {}, orgTGLHostIRQClassEnable {}, orgTGLHostIRQClassDisable {};
	bool installTGLHostObservation(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	static void wrapTGLHostIRQClassEnable(void *bridge);
	static void wrapTGLHostIRQClassDisable(void *bridge);
	static void wrapTGLHostIRQEnable(void *bridge);
	mach_vm_address_t orgTGLHostIRQProcess {}, orgTGLHostIRQService {}, orgTGLHostSWInterrupt {};
	static void wrapTGLHostIRQProcess(void *bridge);
	static void wrapTGLHostIRQService(void *bridge, const uint64_t *bits);
	static void wrapTGLHostSWInterrupt(void *streamer, void *source, int count);
	static void wrapTGLHostCSBIDPanic(const uint32_t *entry);
	static void wrapTGLHostCSB(void *streamer, uint32_t *entry, uint32_t *index);
	bool installTGLCSB12(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
	mach_vm_address_t orgTGLCSBInit {}, orgTGLCSBReset {}, orgTGLCSBWake {}, orgTGLCSBProcess {};
	static bool wrapTGLCSBInit(void *streamer, void *owner, void *loop, void *scheduler, unsigned engine);
	static void wrapTGLCSBReset(void *streamer);
	static void wrapTGLCSBWake(void *streamer);
	static void wrapTGLCSBProcess(void *streamer, uint32_t flags);
	static void wrapTGLHostCSBPanic(const uint32_t *entry);
	mach_vm_address_t orgAlderLakeNExecutionWake {};
	static void wrapAlderLakeNExecutionWake(void *owner, bool enable, unsigned domains, unsigned client);
	static void wrapTGLHostSubmit(void *streamer, uint32_t flags);
	static bool wrapTGLHostWait(void *ring, uint32_t *stamp, uint32_t target, uint32_t timeout);
	mach_vm_address_t orgTGLGuCLoadBinary {}, orgTGLGuCDMA {}, orgTGLGuCHeaderPanic {}, orgTGLGlobalMapRange {};
	mach_vm_address_t orgTGLGuCBuffer {}, orgTGLGuCGPUAddress {};
	mach_vm_address_t orgTGLAcceleratorStop {};
	static void wrapTGLAcceleratorStop(IOService *that, IOService *provider);
	void *tglAcceleratorOwner {};
	uint64_t tglAcceleratorBARSize {};
	static void *wrapTGLGuCBuffer(void *task, size_t size, uint32_t options, uint32_t flags);
	static uint64_t wrapTGLGuCGPUAddress(void *buffer);
	static bool wrapTGLGuCLoadBinary(void *guc, bool reload);
	static bool wrapTGLGuCDMA(void *guc, uint64_t source, uint32_t destination, uint32_t size, uint32_t type, bool wait);
	static void wrapTGLGuCHeaderPanic(void *guc);
	static bool wrapTGLGlobalMapRange(void *table, const uint64_t *range, uint64_t physical, uint64_t flags);
	static void tglSampleGuCDMA(void *guc);
	static void tglInstallGuCFirmwarePTEs(uint32_t bufferIndex);
	static void tglObserveAccelerator(IOService *that, uint32_t stage, bool done, uint64_t result, uint64_t detail);
	mach_vm_address_t orgTGLLaneMask {};
	mach_vm_address_t orgTGLHPDState {};
	mach_vm_address_t orgTGLSetPortMode {};
	mach_vm_address_t orgTGLDPPower {};
	mach_vm_address_t orgTGLSinkCount {};
	mach_vm_address_t orgTGLEDID {};
	mach_vm_address_t orgTGLFBDDC {};
	static void tglTrace(uint32_t stage, uint32_t id, bool done, uint32_t a, uint32_t b, uint32_t result, uint64_t value);
	static void tglSnapshotFB(void *fb);
	mach_vm_address_t orgTGLTrainingEnd {};
	static uint32_t wrapTGLTrainingEnd(void *controller, void *request);
	mach_vm_address_t orgTGLTraining {};
	static uint32_t wrapTGLTraining(void *controller, void *request, void *output);
	mach_vm_address_t orgTGLTrainingBegin {};
	static uint32_t wrapTGLTrainingBegin(void *controller, void *request);
	mach_vm_address_t orgTGLAGDCPortStatus {};
	static uint32_t wrapTGLAGDCPortStatus(void *controller, void *request, void *output);
	mach_vm_address_t orgTGLAGDCAUX {};
	static uint32_t wrapTGLAGDCAUX(void *controller, void *request, void *output);
	mach_vm_address_t orgTGLFBSetAttr {};
	static uint32_t wrapTGLFBSetAttr(void *fb, uint32_t attribute, unsigned long value);
	mach_vm_address_t orgTGLFBGetAttr {};
	static uint32_t wrapTGLFBGetAttr(void *fb, uint32_t attribute, unsigned long *value);
	mach_vm_address_t orgTGLFBEnable {};
	static uint32_t wrapTGLFBEnable(void *fb);
	mach_vm_address_t orgTGLStreamRequest {};
	static uint32_t wrapTGLStreamRequest(void *controller, void *request, void *output);
	mach_vm_address_t orgTGLClientAttribute {};
	static uint32_t wrapTGLClientAttribute(void *client, uint32_t attribute, unsigned long *input, unsigned long inputSize, unsigned long *output, unsigned long *outputSize, void *arguments);
	mach_vm_address_t orgTGLLinkConfig {};
	static uint32_t wrapTGLLinkConfig(void *controller, void *request, void *output);
	mach_vm_address_t orgTGLGPUCapability {};
	static uint32_t wrapTGLGPUCapability(void *controller, void *output);
	mach_vm_address_t orgTGLTopDDC {};
	static uint32_t wrapTGLTopDDC(void *fb, int connection, uint32_t block, uint32_t type, uint32_t options, uint8_t *data, uint64_t *length);
	mach_vm_address_t orgTGLPortDDC {};
	static uint32_t wrapTGLPortDDC(void *port, uint32_t block, uint8_t *data, bool force);
	mach_vm_address_t orgTGLStreamEDID {};
	static uint32_t wrapTGLStreamEDID(void *controller, void *request, void *output);
	mach_vm_address_t orgTGLSetEDID {};
	static uint32_t wrapTGLSetEDID(void *controller, void *request);
	mach_vm_address_t orgTGLFBOnline {};
	static uint32_t wrapTGLFBOnline(void *controller, void *request);
	mach_vm_address_t orgTGLAGDCRegister {};
	static uint32_t wrapTGLAGDCRegister(void *controller, void *request);
	mach_vm_address_t orgTGLConnectionAttr {};
	static uint32_t wrapTGLConnectionAttr(void *fb, int connection, uint32_t attribute, unsigned long *value);

	static uint32_t wrapTGLFBDDC(void *fb, uint32_t block, uint8_t *data, uint64_t *length, uint32_t flags, void *path);
	mach_vm_address_t orgTGLPortState {};
	static uint32_t wrapTGLEDID(void *port, uint32_t address, uint32_t offset, uint8_t *data, uint32_t length);
	static uint32_t wrapTGLPortState(void *port);
	static uint32_t wrapTGLDPPower(void *port, uint8_t state);
	static uint32_t wrapTGLSinkCount(void *port, uint8_t *count);
	// Shared across TC ports: native HAL performs an unprotected FIA RMW.
	// Kept for the routed kext lifetime; distinct from path-pool/power locks.
	IORecursiveLock *tglModeTransitionLock {};
	uint32_t tglModeSerializedCalls {};
 TGLNativeFiaContext tglNativeFiaContext;
 bool tglNativeFiaReady {}; uint32_t tglModularProbed {},tglNativeFiaReads {},tglNativeFiaWrites {};
 mach_vm_address_t tglNativeFiaBase {},orgTGLPortReadReg {};
 static uint32_t wrapTGLPortReadReg(void *port,uint32_t reg);
 bool tglDPAltFiaReady {},tglDPModeReplaceReady {};
 mach_vm_address_t orgTGLConfiguredLanes {},orgTGLFIALaneCount {};
 static bool tglDPAltFia(void *port,TGLFiaPort &fia);
 static bool tglLegacyFia(void *port,TGLFiaPort &fia);
 static uint32_t wrapTGLConfiguredLanes(void *port);
 static void wrapTGLFIALaneCount(void *port,uint32_t lanes);
 static bool tglNativeFiaAccess(void *port,uint32_t reg,uintptr_t caller,bool write,TGLNativeFia &mapping);
	bool tglModeResultReady {false};
	uint32_t tglModeResultCorrections {};
	static uint32_t wrapTGLSetPortMode(void *port, uint32_t mode);
	static uint32_t wrapTGLHPDState(void *port);
	static uint32_t wrapTGLLaneMask(void *port);
	static uint32_t wrapTGLProbePort(void *port);
	static bool wrapTGLFramebufferStart(IOService *that, IOService *provider);
	static bool wrapTGLAcceleratorStart(IOService *that, IOService *provider);


    static XE *callbackXE;
    KernelPatcher::KextInfo *currentGraphics {};
    KernelPatcher::KextInfo *currentFramebuffer {};
    struct { uint32_t fStolenMemorySize {}; } framebufferPatch;
    struct { struct { bool FPFStolenMemorySize {}; } bits; } framebufferPatchFlags;
    DVMTCalcFix modDVMTCalcFix;
};
#endif
