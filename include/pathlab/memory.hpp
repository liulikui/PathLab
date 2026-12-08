// Copyright (c) 2026 liulikui. All rights reserved.
// Author: liulikui (original author and maintainer of PathLab)
//
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file memory.hpp
 * @brief Allocation strategy, per-category memory accounting and the custom
 *        STL-compatible allocator used internally by PathLab.
 *
 * The library separates its allocations into fixed categories so that
 * usage can be queried per category. A thread-local allocator can be
 * installed to redirect subsequent allocations; blocks already live keep
 * the allocator they were originally allocated with. Every allocated block
 * carries an internal header recording its original allocator, size,
 * alignment and category, so release never depends on the currently
 * installed callbacks.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <vector>

namespace pathlab {

/**
 * @brief Memory accounting category.
 *
 * Each category is tracked independently by the usage counters. @p count is
 * a sentinel holding the number of real categories; it is not allocated
 * from.
 */
enum class MemoryKind : std::size_t {
    grid,       /**< Discrete grid and clearance bitmaps. */
    terrain,    /**< RTS terrain tile storage. */
    occupancy,  /**< Dynamic agent occupancy bitmaps. */
    hierarchy,  /**< Hierarchical, static and annotated indexes. */
    workspace,  /**< Temporary search and repair workspace. */
    flow,       /**< Flow-field distance and next-cell buffers. */
    count       /**< Sentinel: number of real categories. */
};

/**
 * @brief Usage counters for one memory category.
 *
 * Fields: bytes = bytes currently live; peak_bytes = historical peak live
 * byte count; blocks = number of blocks currently live; allocations =
 * cumulative number of allocation calls.
 */
struct MemoryUsage { std::uint64_t bytes, peak_bytes, blocks, allocations; };

/**
 * @brief Custom allocator callbacks.
 *
 * Both callbacks must be set together, or both NULL to restore the default
 * allocator. The callbacks must not throw C++ exceptions.
 */
struct Allocator {
    /**
     * @brief Allocate a block of @p bytes with alignment @p alignment.
     * @param bytes     Requested byte count.
     * @param alignment Required alignment in bytes (a power of two).
     * @param user      Opaque @ref user pointer forwarded at install time.
     * @return Pointer to the block, or NULL on failure.
     */
    void* (*allocate)(std::size_t bytes, std::size_t alignment, void* user) = nullptr;
    /**
     * @brief Release a block previously returned by allocate.
     * @param ptr       Block pointer; never NULL on a valid call.
     * @param bytes     Original requested byte count.
     * @param alignment Original requested alignment.
     * @param user      Opaque @ref user pointer forwarded at install time.
     */
    void (*deallocate)(void* ptr, std::size_t bytes, std::size_t alignment, void* user) = nullptr;
    /** @brief Opaque context passed verbatim to both callbacks. */
    void* user = nullptr;
};

/**
 * @brief Install allocation callbacks for subsequent allocations on the
 *        current thread.
 *
 * Passing a default-constructed Allocator restores the default allocator.
 * Existing blocks keep their original callbacks, so that context must remain
 * alive until those blocks are freed.
 *
 * @param allocator Callback pair; the structure is copied.
 * @return true when the pair was accepted (both set or both NULL); false
 *         when only one of allocate/deallocate was supplied.
 */
bool set_allocator(Allocator allocator = {}) noexcept;

/**
 * @brief Read the usage counters for every category.
 *
 * Byte counts exclude allocator overhead (internal headers and alignment
 * padding).
 *
 * @return Array indexed by MemoryKind; entry @p count is unused.
 */
std::array<MemoryUsage, static_cast<std::size_t>(MemoryKind::count)> memory_usage() noexcept;

namespace detail {

/**
 * @brief Allocate a tagged block for one memory category.
 *
 * The call goes through the thread-local allocator when one is installed,
 * otherwise the aligned default operator new is used. Throws
 * std::bad_alloc on failure and std::bad_array_new_length on size overflow.
 *
 * @param bytes     Requested element-storage byte count.
 * @param alignment Required element alignment.
 * @param kind      Category the block is accounted under.
 * @return Pointer to the user-visible storage; an internal header precedes
 *         it.
 */
void* allocate_memory(std::size_t bytes, std::size_t alignment, MemoryKind kind);

/**
 * @brief Release a block previously returned by allocate_memory.
 *
 * The pointer may be NULL; the call is a no-op in that case. The original
 * allocator recorded in the block header performs the release.
 *
 * @param ptr User-visible storage pointer returned by allocate_memory.
 */
void free_memory(void* ptr) noexcept;

/**
 * @brief STL-compatible allocator that routes container memory through the
 *        tagged PathLab allocator.
 *
 * @tparam T     Element type.
 * @tparam Kind  Memory category the allocated blocks are accounted under.
 */
template<class T, MemoryKind Kind>
struct BufferAllocator {
    using value_type = T;

    /** @brief Rebind to allocate a different element type under the same category. */
    template<class U> struct rebind { using other = BufferAllocator<U, Kind>; };

    BufferAllocator() noexcept = default;
    template<class U> BufferAllocator(const BufferAllocator<U, Kind>&) noexcept {}

    /**
     * @brief Allocate storage for @p count elements of type T.
     * @param count Number of elements.
     * @return Pointer to @p count contiguous T slots.
     * @throws std::bad_array_new_length on overflow; std::bad_alloc on
     *         allocation failure.
     */
    T* allocate(std::size_t count) {
        if (count > std::numeric_limits<std::size_t>::max() / sizeof(T)) throw std::bad_array_new_length();
        return static_cast<T*>(allocate_memory(count * sizeof(T), alignof(T), Kind));
    }

    /**
     * @brief Release storage previously allocated by allocate().
     * @param pointer  Previously returned storage pointer.
     * @param count    Element count at allocation time (unused for release).
     */
    void deallocate(T* pointer, std::size_t) noexcept { free_memory(pointer); }

    /** @brief Allocators of the same category are equivalent and interchangeable. */
    template<class U> bool operator==(const BufferAllocator<U, Kind>&) const noexcept { return true; }
    template<class U> bool operator!=(const BufferAllocator<U, Kind>&) const noexcept { return false; }
};

/**
 * @brief Vector storage backed by the tagged PathLab allocator.
 *
 * @tparam T     Element type.
 * @tparam Kind  Memory category accounted for this buffer's allocations.
 */
template<class T, MemoryKind Kind>
using Buffer = std::vector<T, BufferAllocator<T, Kind>>;

} // namespace detail
} // namespace pathlab
