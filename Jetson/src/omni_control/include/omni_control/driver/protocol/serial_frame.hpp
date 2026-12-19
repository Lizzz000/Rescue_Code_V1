#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace omni_control_driver
{

// 串口帧结构：消息 ID + 负载数据。
struct SerialFrame
{
  std::uint8_t msg_id{0U};
  std::vector<std::uint8_t> payload;
};

// 串口帧编解码器：帧头 0xA5 + 版本 + ID + 长度 + 负载 + CRC16-IBM。
class SerialFrameCodec
{
public:
  static constexpr std::uint8_t kSof = 0xA5U;
  static constexpr std::uint8_t kVersion = 0x02U;
  static constexpr std::size_t kHeaderSize = 4U;
  static constexpr std::size_t kCrcSize = 2U;
  static constexpr std::size_t kMaxPayload = 32U;

  static std::uint16_t crc16Ibm(const std::uint8_t * data, std::size_t len)
  {
    static constexpr std::uint16_t kNibble[16] = {
      0x0000U, 0xCC01U, 0xD801U, 0x1400U, 0xF001U, 0x3C00U, 0x2800U, 0xE401U,
      0xA001U, 0x6C00U, 0x7800U, 0xB401U, 0x5000U, 0x9C01U, 0x8801U, 0x4400U
    };
    std::uint16_t crc = 0xFFFFU;
    for (std::size_t i = 0U; i < len; ++i) {
      crc ^= static_cast<std::uint16_t>(data[i]);
      crc = static_cast<std::uint16_t>((crc >> 4U) ^ kNibble[crc & 0x0FU]);
      crc = static_cast<std::uint16_t>((crc >> 4U) ^ kNibble[crc & 0x0FU]);
    }
    return crc;
  }

  static std::vector<std::uint8_t> encode(
    std::uint8_t msg_id, const std::vector<std::uint8_t> & payload)
  {
    if (payload.size() > kMaxPayload) {
      return {};
    }
    std::vector<std::uint8_t> frame;
    frame.reserve(kHeaderSize + payload.size() + kCrcSize);
    frame.push_back(kSof);
    frame.push_back(kVersion);
    frame.push_back(msg_id);
    frame.push_back(static_cast<std::uint8_t>(payload.size()));
    frame.insert(frame.end(), payload.begin(), payload.end());
    const std::uint16_t crc = crc16Ibm(frame.data() + 1U, 3U + payload.size());
    frame.push_back(static_cast<std::uint8_t>(crc & 0xFFU));
    frame.push_back(static_cast<std::uint8_t>((crc >> 8U) & 0xFFU));
    return frame;
  }
};

// 流式串口帧解析器：支持分包/粘包重组与错误字节自动滑动同步。
class SerialFrameParser
{
public:
  void reset()
  {
    buffer_.clear();
    crc_errors_ = 0U;
  }

  void resetBuffer()
  {
    buffer_.clear();
  }

  std::uint64_t crcErrors() const noexcept { return crc_errors_; }

  std::vector<SerialFrame> feed(const std::uint8_t * data, std::size_t len)
  {
    std::vector<SerialFrame> out;
    if (data == nullptr || len == 0U) {
      return out;
    }
    buffer_.insert(buffer_.end(), data, data + len);

    std::size_t cursor = 0U;
    while (cursor < buffer_.size()) {
      if (buffer_[cursor] != SerialFrameCodec::kSof) {
        ++cursor;
        continue;
      }
      if ((buffer_.size() - cursor) < SerialFrameCodec::kHeaderSize) {
        break;
      }
      const std::uint8_t ver = buffer_[cursor + 1U];
      const std::uint8_t msg_id = buffer_[cursor + 2U];
      const std::uint8_t payload_len = buffer_[cursor + 3U];
      if (ver != SerialFrameCodec::kVersion || payload_len > SerialFrameCodec::kMaxPayload) {
        ++cursor;
        continue;
      }
      const std::size_t total_len =
        SerialFrameCodec::kHeaderSize + payload_len + SerialFrameCodec::kCrcSize;
      if ((buffer_.size() - cursor) < total_len) {
        break;
      }
      const std::uint16_t expected =
        SerialFrameCodec::crc16Ibm(&buffer_[cursor + 1U], 3U + payload_len);
      const std::uint16_t actual = static_cast<std::uint16_t>(
        buffer_[cursor + 4U + payload_len] |
        (static_cast<std::uint16_t>(buffer_[cursor + 5U + payload_len]) << 8U));
      if (expected != actual) {
        ++crc_errors_;
        ++cursor;
        continue;
      }
      SerialFrame frame;
      frame.msg_id = msg_id;
      frame.payload.assign(
        buffer_.begin() + static_cast<std::ptrdiff_t>(cursor + 4U),
        buffer_.begin() + static_cast<std::ptrdiff_t>(cursor + 4U + payload_len));
      out.push_back(std::move(frame));
      cursor += total_len;
    }

    if (cursor > 0U) {
      buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(cursor));
    }
    return out;
  }

private:
  std::vector<std::uint8_t> buffer_;
  std::uint64_t crc_errors_{0U};
};

}  // namespace omni_control_driver
