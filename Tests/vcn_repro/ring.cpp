// SPDX-License-Identifier: BSD-3-Clause
#include <Subsystems/Media/VcnMediaController.hpp>
#include <cassert>
#include <cstddef>
#include <cstdio>
#include <cstring>

using namespace TurboAPU::Subsystems::Media;
using thread_t = void*;

// The production address check requires a kernel pointer. Translate just the
// write to a guarded user-space buffer, leaving the validation code intact.
constexpr uint64_t ringAddress = 0xffffff8000010000ULL;
constexpr uint32_t ringBytes = 256U * 256U;
uint8_t storage[ringBytes + 2];
void clearKernelBytes(void* address, int value, size_t length) {
    assert(reinterpret_cast<uintptr_t>(address) == ringAddress);
    assert(value == 0 && length == ringBytes);
    std::memset(storage + 1, value, length);
}

#define memset clearKernelBytes
#include "ring.inc"
#undef memset

struct Queue {
    uint8_t prefix[0x18];
    uint32_t allocated;
    uint8_t padding[0x38 - 0x1C];
    uint64_t base;
    uint8_t reserved[0x54 - 0x40];
    uint32_t slots;
    uint32_t stride;
};
static_assert(offsetof(Queue, allocated) == 0x18 && offsetof(Queue, base) == 0x38);
static_assert(offsetof(Queue, slots) == 0x54 && offsetof(Queue, stride) == 0x58);

struct Channel {
    uint8_t prefix[kHwChannelSentOffset];
    uint32_t sent;
    uint32_t done;
};
static_assert(offsetof(Channel, done) == kHwChannelDoneOffset);
struct Engine {
    uint8_t prefix[kVcnEngineChannelsOffset];
    void* channel;
};

Queue queue {{}, ringBytes, {}, ringAddress, {}, 256, 256};
Channel channel {{}, 7, 7};
Engine engine {{}, &channel};
uint32_t nativeResult;
bool expectClearBeforeCall;
unsigned calls;

void checkBytes(bool cleared) {
    assert(storage[0] == 0xA5 && storage[ringBytes + 1] == 0xA5);
    for (size_t i = 1; i <= ringBytes; ++i) {
        assert(storage[i] == (cleared ? 0 : 0xA5));
    }
}

uint32_t nativeRing(void* q) {
    assert(q == &queue || q == nullptr);
    checkBytes(expectClearBeforeCall);
    ++calls;
    return nativeResult;
}

enum class Hook { Init, Reset };

void checkHook(Hook hook, bool clears, uint32_t result = 0, void* q = &queue) {
    const bool init = hook == Hook::Init;
    std::memset(storage, 0xA5, sizeof(storage));
    const uint32_t initCount = gVcnRingClears;
    const uint32_t resetCount = gVcnResetRingClears;
    nativeResult = result;
    expectClearBeforeCall = !init && clears;
    calls = 0;
    assert((init ? wrapHwInitRing(q) : wrapHwResetRing(q)) == result);
    assert(calls == 1);
    checkBytes(clears);
    assert(gVcnRingClears == initCount + (init && clears));
    assert(gVcnResetRingClears == resetCount + (!init && clears));
}

int main() {
    gOrgHwInitRing = nativeRing;
    gOrgHwResetRing = nativeRing;
    gVcn2EngineObj = &engine;
    gDecodeChannelLayoutVerified = true;

    checkHook(Hook::Init, true);
    checkHook(Hook::Init, false, 3);
    checkHook(Hook::Reset, true);
    checkHook(Hook::Reset, true, 3); // The clear precedes even a failed native reset.
    checkHook(Hook::Init, false, 0, nullptr);
    checkHook(Hook::Reset, false, 0, nullptr);

    channel.done = 6;
    checkHook(Hook::Reset, false);
    channel.sent = 0;
    channel.done = UINT32_MAX;
    checkHook(Hook::Reset, false);
    channel.sent = UINT32_MAX;
    checkHook(Hook::Reset, true);
    gEngineResetting = true;
    checkHook(Hook::Reset, false);
    gEngineResetting = false;
    gGroupResetting = true;
    checkHook(Hook::Reset, false);
    gGroupResetting = false;

    gDecodeChannelLayoutVerified = false;
    checkHook(Hook::Reset, false);
    gDecodeChannelLayoutVerified = true;
    gVcn2EngineObj = nullptr;
    checkHook(Hook::Reset, false);
    gVcn2EngineObj = &engine;
    engine.channel = nullptr;
    checkHook(Hook::Reset, false);
    engine.channel = &channel;

    const Queue valid = queue;
    const auto rejectLayout = [&valid] {
        checkHook(Hook::Init, false);
        checkHook(Hook::Reset, false);
        queue = valid;
    };
    queue.base = 0x1000;
    rejectLayout();
    queue.base += 1;
    rejectLayout();
    queue.allocated -= 1;
    rejectLayout();
    queue.slots = 0;
    queue.allocated = 0;
    rejectLayout();
    queue.slots = 4097;
    queue.allocated = queue.slots * queue.stride;
    rejectLayout();
    queue.stride = 16;
    queue.allocated = queue.slots * queue.stride;
    rejectLayout();
    queue.stride = 4097;
    queue.slots = 4;
    queue.allocated = queue.slots * queue.stride;
    rejectLayout();
    queue.stride = 4096;
    queue.slots = 257;
    queue.allocated = queue.slots * queue.stride;
    rejectLayout();

    gOrgHwInitRing = nullptr;
    gOrgHwResetRing = nullptr;
    assert(wrapHwInitRing(&queue) == 3 && wrapHwResetRing(&queue) == 0);
    checkBytes(false);
    assert(gVcnRingClears == 1 && gVcnResetRingClears == 3);
    std::puts("VCN2 decode ring: initialization and pre-reset checks passed");
}
