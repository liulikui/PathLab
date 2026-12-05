#include "pathlab/memory.hpp"
#include "pathlab/pathlab.h"

#include <algorithm>
#include <atomic>

namespace pathlab {
namespace {
thread_local Allocator active;
struct Counter {
    std::atomic<std::uint64_t> bytes{0}, peak{0}, blocks{0}, allocations{0};
};
constexpr auto category_count = static_cast<std::size_t>(MemoryKind::count);
std::array<Counter, category_count> counters;
struct Header {
    Allocator allocator;
    std::size_t total, bytes, alignment;
    MemoryKind kind;
};
}

bool set_allocator(Allocator allocator) noexcept {
    if (bool(allocator.allocate) != bool(allocator.deallocate)) return false;
    active = allocator;
    return true;
}

std::array<MemoryUsage, category_count> memory_usage() noexcept {
    std::array<MemoryUsage, category_count> result{};
    for (std::size_t i = 0; i < result.size(); ++i) {
        const auto& counter = counters[i];
        result[i] = {counter.bytes.load(std::memory_order_relaxed), counter.peak.load(std::memory_order_relaxed),
                     counter.blocks.load(std::memory_order_relaxed), counter.allocations.load(std::memory_order_relaxed)};
    }
    return result;
}

void* detail::allocate_memory(std::size_t bytes, std::size_t alignment, MemoryKind kind) {
    alignment = std::max(alignment, alignof(Header));
    const auto prefix = (sizeof(Header) + alignment - 1) & ~(alignment - 1);
    if (bytes > std::numeric_limits<std::size_t>::max() - prefix) throw std::bad_array_new_length();
    const auto total = prefix + bytes;
    const auto allocator = active;
    auto* base = static_cast<unsigned char*>(allocator.allocate ? allocator.allocate(total, alignment, allocator.user)
                                                               : ::operator new(total, std::align_val_t(alignment)));
    if (!base) throw std::bad_alloc();
    auto* data = base + prefix;
    new (data - sizeof(Header)) Header{allocator, total, bytes, alignment, kind};
    auto& counter = counters[static_cast<std::size_t>(kind)];
    const auto live = counter.bytes.fetch_add(bytes, std::memory_order_relaxed) + bytes;
    counter.blocks.fetch_add(1, std::memory_order_relaxed);
    counter.allocations.fetch_add(1, std::memory_order_relaxed);
    auto peak = counter.peak.load(std::memory_order_relaxed);
    while (peak < live && !counter.peak.compare_exchange_weak(peak, live, std::memory_order_relaxed)) {}
    return data;
}

void detail::free_memory(void* ptr) noexcept {
    if (!ptr) return;
    auto* data = static_cast<unsigned char*>(ptr);
    const auto header = *reinterpret_cast<const Header*>(data - sizeof(Header));
    auto& counter = counters[static_cast<std::size_t>(header.kind)];
    counter.bytes.fetch_sub(header.bytes, std::memory_order_relaxed);
    counter.blocks.fetch_sub(1, std::memory_order_relaxed);
    auto* base = data - (header.total - header.bytes);
    if (header.allocator.deallocate) {
        header.allocator.deallocate(base, header.total, header.alignment, header.allocator.user);
    } else {
        ::operator delete(base, std::align_val_t(header.alignment));
    }
}
} // namespace pathlab

extern "C" int pl_set_allocator(const pl_allocator* allocator) {
    return pathlab::set_allocator(allocator ? pathlab::Allocator{allocator->allocate, allocator->deallocate, allocator->user}
                                            : pathlab::Allocator{});
}

extern "C" int pl_get_memory_usage(pl_memory_kind kind, pl_memory_usage* output) {
    const auto index = static_cast<std::size_t>(kind);
    if (!output || index >= PL_MEMORY_COUNT) return 0;
    const auto usage = pathlab::memory_usage()[index];
    *output = {usage.bytes, usage.peak_bytes, usage.blocks, usage.allocations};
    return 1;
}
