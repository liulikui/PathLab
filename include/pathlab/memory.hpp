// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <vector>

namespace pathlab {
enum class MemoryKind : std::size_t { grid, terrain, occupancy, hierarchy, workspace, flow, count };
struct MemoryUsage { std::uint64_t bytes, peak_bytes, blocks, allocations; };
struct Allocator {
    void* (*allocate)(std::size_t bytes, std::size_t alignment, void* user) = nullptr;
    void (*deallocate)(void* ptr, std::size_t bytes, std::size_t alignment, void* user) = nullptr;
    void* user = nullptr;
};

// Selects callbacks for subsequent allocations on the current thread.
// Existing blocks keep their original callbacks. Keep user alive until they are freed.
bool set_allocator(Allocator allocator = {}) noexcept;
std::array<MemoryUsage, static_cast<std::size_t>(MemoryKind::count)> memory_usage() noexcept;

namespace detail {
void* allocate_memory(std::size_t bytes, std::size_t alignment, MemoryKind kind);
void free_memory(void* ptr) noexcept;

template<class T, MemoryKind Kind>
struct BufferAllocator {
    using value_type = T;
    template<class U> struct rebind { using other = BufferAllocator<U, Kind>; };
    BufferAllocator() noexcept = default;
    template<class U> BufferAllocator(const BufferAllocator<U, Kind>&) noexcept {}
    T* allocate(std::size_t count) {
        if (count > std::numeric_limits<std::size_t>::max() / sizeof(T)) throw std::bad_array_new_length();
        return static_cast<T*>(allocate_memory(count * sizeof(T), alignof(T), Kind));
    }
    void deallocate(T* pointer, std::size_t) noexcept { free_memory(pointer); }
    template<class U> bool operator==(const BufferAllocator<U, Kind>&) const noexcept { return true; }
    template<class U> bool operator!=(const BufferAllocator<U, Kind>&) const noexcept { return false; }
};
template<class T, MemoryKind Kind>
using Buffer = std::vector<T, BufferAllocator<T, Kind>>;
} // namespace detail
} // namespace pathlab
