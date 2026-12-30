//
//  VcnMediaController.hpp
//  TurboAPU
//
//  Copyright (c) 2026 weachy.
//  SPDX-License-Identifier: BSD-3-Clause
//

#pragma once

#include <Core/Config.hpp>
#include <Core/HardwareProfile.hpp>
#include <Core/ISubsystem.hpp>
#include <stdint.h>

#ifdef KERNEL
#include <Headers/kern_patcher.hpp>
#include <IOKit/IORegistryEntry.h>
#endif

namespace TurboAPU::Subsystems::Media {

enum CodecMask : uint8_t {
    CodecNone = 0,
    CodecAvc  = 1 << 0,
    CodecHevc = 1 << 1,
    CodecVp9  = 1 << 2,
};

/**
 * Computes enabled hardware video codec bitmask from APU VCN generation and boot-args.
 * Note: VCN 1.0 (Raven/Picasso/Raven2) is disabled by default due to hardware decode
 * instability unless overridden with -taforcevda.
 */
inline constexpr uint8_t selectCodecMask(const HardwareProfile& profile, const Config& cfg, bool hasExternalAmdGpu) {
    if (cfg.disableVda) {
        return CodecNone;
    }
    if (hasExternalAmdGpu && !cfg.forceVda) {
        return CodecNone;
    }
    if (profile.vcn == VcnVersion::Vcn10 && !cfg.forceVda) {
        return CodecNone;
    }
    if (profile.vcn == VcnVersion::None) {
        return CodecNone;
    }
    uint8_t mask = CodecAvc;
    if (!cfg.disableHevc) {
        mask |= CodecHevc;
    }
    return mask;
}

// The two shared clients have the same external method signature, but their
// hardware query and request slots differ. Never guess a provider on detach.
using StableClockFn = int32_t (*)(void* client, const void* input, void* output);

inline constexpr StableClockFn selectStableClockHandler(bool bridgeActive, bool isX5000, bool isX6000,
                                                        uint32_t x5000Bytes, uint32_t x6000Bytes,
                                                        StableClockFn x5000, StableClockFn x6000) {
    if (!bridgeActive) {
        return x6000;
    }
    if (isX5000 == isX6000) {
        return nullptr;
    }
    if (isX6000) {
        return x6000;
    }
    return x5000Bytes != 0 && x5000Bytes == x6000Bytes ? x5000 : nullptr;
}

// Renoir-family APUs (Renoir, Lucienne, Cezanne, Barcelo) share VCN 2.2 and
// the reused X5000HWLibs decode ring. Do not key this on the Renoir family
// enum alone: the 25G450 test unit (0x1636, revision 0xD1) is classified as
// Lucienne.
inline bool shouldClearDecodeRing(const HardwareProfile& profile, const Config& cfg,
                                  bool hasExternalAmdGpu, bool isTahoe) {
    return isTahoe && profile.architecture == ApuArchitecture::VegaGfx9 &&
           profile.vcn == VcnVersion::Vcn22 &&
           selectCodecMask(profile, cfg, hasExternalAmdGpu) != CodecNone;
}

// The decode channel's sent (+0x80) and done (+0x84) stamps are sampled before
// a queue reset. Both stamps wrap at 32 bits, so zero alone does not imply
// an empty queue. Engine and group recovery own the queue state.
inline constexpr bool shouldClearDecodeRingBeforeReset(bool channelValid, bool recoveryActive, uint32_t sent,
                                                       uint32_t done) {
    return channelValid && !recoveryActive && done == sent;
}

// A decode command ring is written by the CPU and read by VCN firmware. The
// driver's queue object stores a ring pointer and geometry; never trust it
// without a kernel-space and size check. The ring is 256 x 256 B on 25G450.
inline constexpr bool canClearVcnRing(uint64_t base, uint32_t slots, uint32_t stride,
                                      uint32_t allocated) {
    const uint64_t bytes = static_cast<uint64_t>(slots) * static_cast<uint64_t>(stride);
    return base >= 0xffffff8000000000ULL && (base & 7ULL) == 0ULL &&
           slots != 0U && slots <= 0x1000U &&
           stride >= 0x20U && stride <= 0x1000U &&
           bytes <= 0x100000ULL && bytes == allocated && base <= UINT64_MAX - bytes;
}

class VcnQuotaTracker {
public:
    static constexpr uint32_t kDefaultMaxConcurrent = 4;
    static constexpr uint32_t kDefaultCooldownMs    = 2000;

    bool tryAcquire(uint64_t nowMs) {
        if (isInCooldown(nowMs) || activeSessions >= kDefaultMaxConcurrent) {
            return false;
        }
        ++activeSessions;
        lastStartMs = nowMs;
        return true;
    }

    void release() {
        if (activeSessions > 0) {
            --activeSessions;
        }
    }

    void recordFault(uint64_t nowMs) { cooldownUntilMs = nowMs + kDefaultCooldownMs; }

    bool isInCooldown(uint64_t nowMs) const { return nowMs < cooldownUntilMs; }

    static bool shouldDelayHardwareRelease(uint64_t nowMs, uint64_t lastStart, uint32_t minOnMs) {
        return nowMs >= lastStart && (nowMs - lastStart) < minOnMs;
    }

    uint32_t activeCount() const { return activeSessions; }
    uint64_t lastStart() const { return lastStartMs; }

private:
    uint32_t activeSessions {0};
    uint64_t lastStartMs {0};
    uint64_t cooldownUntilMs {0};
};

#ifdef KERNEL
class VcnMediaController {
public:
    static void processHWLibs(KernelPatcher& patcher, size_t id, mach_vm_address_t slide, size_t size,
                              const HardwareProfile& profile, bool hasExternalAmdGpu);
    static void processX5000(KernelPatcher& patcher, size_t id, mach_vm_address_t slide, size_t size,
                             const HardwareProfile& profile, bool hasExternalAmdGpu);
    static void processX6000(KernelPatcher& patcher, size_t id, mach_vm_address_t slide, size_t size,
                             const HardwareProfile& profile, bool hasExternalAmdGpu);
    static void requestX6000Load();
    static bool isVcnReady();
    static OSObject* allocVcn2Engine();
    static void publishAcceleratorProperties(IORegistryEntry* accelService);
    static void publishDiagnostics(IORegistryEntry* target);
};
#endif

} // namespace TurboAPU::Subsystems::Media
