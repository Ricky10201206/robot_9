/**
 * @file queue.h
 * @brief 极简 SPSC 无锁队列
 */

#ifndef JOINT_DRIVER_UTILS_QUEUE_H
#define JOINT_DRIVER_UTILS_QUEUE_H

#include <atomic>
#include <array>
#include <cstddef>

namespace joint_driver
{

/**
 * 单生产者单消费者无锁队列
 * @tparam T 元素类型
 * @tparam N 队列容量 (必须是 2 的幂)
 */
template <typename T, size_t N> class SimpleQueue
{
    static_assert((N & (N - 1)) == 0, "N must be power of 2");

public:
    bool push(const T& item)
    {
        size_t w = write_idx_.load(std::memory_order_relaxed);
        size_t n = (w + 1) & (N - 1);

        if (n == read_idx_.load(std::memory_order_acquire)) return false; // 队列满

        buffer_[w] = item;
        write_idx_.store(n, std::memory_order_release);
        return true;
    }

    bool pop(T& item)
    {
        size_t r = read_idx_.load(std::memory_order_relaxed);

        if (r == write_idx_.load(std::memory_order_acquire)) return false; // 队列空

        item     = buffer_[r];
        size_t n = (r + 1) & (N - 1);
        read_idx_.store(n, std::memory_order_release);
        return true;
    }

    // consumer only
    void clear() { read_idx_.store(write_idx_.load(std::memory_order_acquire), std::memory_order_release); }

    bool empty() const
    { return read_idx_.load(std::memory_order_acquire) == write_idx_.load(std::memory_order_acquire); }

    size_t size() const
    {
        size_t r = read_idx_.load(std::memory_order_acquire);
        size_t w = write_idx_.load(std::memory_order_acquire);
        return (w - r) & (N - 1);
    }

    static constexpr size_t capacity() { return N - 1; }

private:
    std::array<T, N> buffer_;
    alignas(64) std::atomic<size_t> write_idx_{0};
    alignas(64) std::atomic<size_t> read_idx_{0};
};

} // namespace joint_driver

#endif // JOINT_DRIVER_UTILS_SIMPLE_QUEUE_H