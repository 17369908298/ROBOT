#pragma once

/**
 * @file power_id_recorder.hpp
 * @brief 电机功率辨识异步记录器（SPSC 环形缓冲 + 批量非阻塞 USB CDC/串口输出）。
 *
 * 实时语义：
 * - record() 在 1 kHz 控制任务内调用：O(1)，无阻塞、无动态分配、无格式化。
 * - flush() 在低优先级线程（如 defaultTask）调用：将多帧打入静态 tx_buf_，通过
 *   外部非阻塞 write 回调发出；若底层返回 0（例如 USB CDC 返回 USBD_BUSY），保留
 *   当前 tx_buf_ 等待下次重试，避免拆帧和丢失已出队数据。
 */

#include "power_id_frame.hpp"
#include "power_id_ring.hpp"
#include <cstddef>
#include <cstdint>

namespace Sentry::PowerId
{

struct RecorderStats
{
    uint32_t pushed{0U};
    uint32_t sent_frames{0U};
    uint32_t dropped{0U};
    uint32_t tx_busy{0U};
    uint32_t pending_frames{0U};
};

/**
 * @brief 异步二进制帧记录器。
 * @tparam N 电机数量（CHASSIS 全向底盘为 4）。
 * @tparam RingCapacity 环形缓冲帧数（必须为 2 的幂；64 帧 @4 电机约 5.5 KB RAM）。
 * @tparam TxBufferBytes 发送拼包缓冲区字节数（建议为单帧长度整数倍且适配 USB CDC 单包，默认 1024 B）。
 */
template <uint8_t N, size_t RingCapacity = 64U, size_t TxBufferBytes = 1024U> class PowerIdRecorder
{
    static_assert(TxBufferBytes >= Frame<N>::kEncodedSize,
                  "TxBufferBytes must hold at least one encoded frame");

  public:
    using FrameType = Frame<N>;
    using WriteFn = size_t (*)(const uint8_t *data, size_t len, void *ctx);

    void reset() noexcept
    {
        ring_.reset();
        next_seq_ = 0U;
        divider_ = 1U;
        tick_counter_ = 0U;
        tx_len_ = 0U;
        tx_frames_ = 0U;
        pushed_ = 0U;
        sent_frames_ = 0U;
        tx_busy_ = 0U;
    }

    /** @brief 设置采样分频（1 = 全速 1 kHz，5 = 200 Hz）。 */
    void set_divider(uint16_t divider) noexcept { divider_ = divider == 0U ? 1U : divider; }

    /**
     * @brief 在实时控制任务中记录一帧快照（O(1) 无锁）。
     * @param frame_in 业务层填入物理量后的帧（seq 与 dropped_total 由本类自动填充）。
     * @return 实际入队返回 true；被分频跳过或环满丢弃返回 false。
     */
    bool record(FrameType frame_in) noexcept
    {
        if (++tick_counter_ < divider_)
            return false;
        tick_counter_ = 0U;

        frame_in.seq = next_seq_++;
        const uint32_t drop = ring_.dropped();
        frame_in.dropped_total = drop > 65535U ? 65535U : static_cast<uint16_t>(drop);
        if (!ring_.push(frame_in))
            return false;
        ++pushed_;
        return true;
    }

    /**
     * @brief 在低优先级线程中批量发送缓存帧（如 defaultTask 调用 USB CDC）。
     * @param write_fn 非阻塞发送回调；全部接收返回 len，忙/暂不可写返回 0。
     * @param ctx 透传给 write_fn 的上下文指针。
     * @return 本次成功提交发送的帧数。
     */
    size_t flush(WriteFn write_fn, void *ctx = nullptr) noexcept
    {
        if (write_fn == nullptr)
            return 0U;

        // 若上次提交返回忙（例如 USBD_BUSY），优先原样重试当前已编码包，不拆帧、不丢帧。
        if (tx_len_ > 0U)
        {
            const size_t written = write_fn(tx_buf_, tx_len_, ctx);
            if (written == tx_len_)
            {
                const size_t flushed = tx_frames_;
                sent_frames_ += static_cast<uint32_t>(flushed);
                tx_len_ = 0U;
                tx_frames_ = 0U;
                return flushed;
            }
            ++tx_busy_;
            return 0U;
        }

        // 从环形缓冲批量出队并连续打包至 tx_buf_，直到剩余空间不足以容纳下一帧或队列为空。
        FrameType f{};
        while (tx_len_ + FrameType::kEncodedSize <= TxBufferBytes && ring_.pop(f))
        {
            const size_t encoded = encode_frame(f, tx_buf_ + tx_len_, TxBufferBytes - tx_len_);
            if (encoded == 0U)
                break;
            tx_len_ += encoded;
            ++tx_frames_;
        }

        if (tx_len_ == 0U)
            return 0U;

        const size_t written = write_fn(tx_buf_, tx_len_, ctx);
        if (written == tx_len_)
        {
            const size_t flushed = tx_frames_;
            sent_frames_ += static_cast<uint32_t>(flushed);
            tx_len_ = 0U;
            tx_frames_ = 0U;
            return flushed;
        }
        ++tx_busy_;
        return 0U;
    }

    RecorderStats stats() const noexcept
    {
        return RecorderStats{pushed_, sent_frames_, ring_.dropped(), tx_busy_,
                             ring_.size() + static_cast<uint32_t>(tx_frames_)};
    }

  private:
    SpscRing<FrameType, RingCapacity> ring_{};
    uint32_t next_seq_{0U};
    uint16_t divider_{1U};
    uint16_t tick_counter_{0U};

    uint8_t tx_buf_[TxBufferBytes]{};
    size_t tx_len_{0U};
    size_t tx_frames_{0U};

    uint32_t pushed_{0U};
    uint32_t sent_frames_{0U};
    uint32_t tx_busy_{0U};
};

} // namespace Sentry::PowerId
