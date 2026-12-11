#include "stream_protocol.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <stdexcept>
#include <string_view>

namespace record {
namespace {
constexpr std::string_view boundary = "--gc-frame\r\n";
constexpr std::string_view header_end = "\r\n\r\n";

enum HeaderField { SourceId, Sequence, CaptureNs, Width, Height, Fps, Length, FieldCount };
constexpr std::array<std::string_view, FieldCount> header_names{
    "X-Source-Id", "X-Sequence", "X-Capture-Ns", "X-Width", "X-Height", "X-Fps", "Content-Length"};

std::size_t read_header(std::string_view lines, Frame& frame) {
  std::array<std::string_view, FieldCount> fields{};
  while (!lines.empty()) {
    const auto newline = lines.find('\n');
    auto line = lines.substr(0, newline);
    lines.remove_prefix(newline == std::string_view::npos ? line.size() : line.size() + 1);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    const auto colon = line.find(": ");
    if (colon == std::string_view::npos) throw std::runtime_error("invalid camera header");
    const auto found = std::find(header_names.begin(), header_names.end(), line.substr(0, colon));
    if (found == header_names.end()) continue;
    auto& value = fields[found - header_names.begin()];
    // 与旧解析器一致，保留首次出现的字段值。
    if (value.data() == nullptr) value = line.substr(colon + 2);
  }
  const auto field = [&](HeaderField index) {
    const auto value = fields[index];
    if (value.data() == nullptr)
      throw std::out_of_range("missing camera header: " + std::string(header_names[index]));
    return value;
  };
  const auto number = [&](HeaderField index, std::uint64_t maximum) {
    const auto text = field(index);
    std::uint64_t value = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() || !value || value > maximum)
      throw std::runtime_error("invalid camera header: " + std::string(header_names[index]));
    return value;
  };
  frame.source_id = field(SourceId);
  frame.sequence = number(Sequence, UINT64_MAX);
  frame.capture_ns = number(CaptureNs, INT64_MAX);
  frame.width = static_cast<int>(number(Width, 8192));
  frame.height = static_cast<int>(number(Height, 8192));
  frame.fps = static_cast<int>(number(Fps, 240));
  return static_cast<std::size_t>(number(Length, max_jpeg_bytes));
}
}  // namespace

std::string frame_header(const Frame& f) {
  return "--gc-frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(f.jpeg.size()) +
      "\r\nX-Source-Id: " + f.source_id + "\r\nX-Sequence: " + std::to_string(f.sequence) +
      "\r\nX-Capture-Ns: " + std::to_string(f.capture_ns) + "\r\nX-Width: " + std::to_string(f.width) +
      "\r\nX-Height: " + std::to_string(f.height) + "\r\nX-Fps: " + std::to_string(f.fps) + "\r\n\r\n";
}
void FrameParser::feed(const char* data, std::size_t length) {
  if (length > max_jpeg_bytes || buffer_.size() + length > max_jpeg_bytes * 2 + 4096)
    throw std::runtime_error("frame receive buffer exceeded its limit");
  buffer_.append(data, length);
  std::size_t consumed = 0;
  for (;;) {
    if (!expected_) {
      const auto unread = std::string_view(buffer_).substr(consumed);
      const auto end = unread.find(header_end);
      if (end == std::string_view::npos) {
        if (unread.size() > 2048) throw std::runtime_error("frame header too large");
        break;
      }
      if (end < boundary.size() || end > 2048 || unread.substr(0, boundary.size()) != boundary)
        throw std::runtime_error("unsupported camera stream framing");
      expected_ = read_header(unread.substr(boundary.size(), end - boundary.size()), frame_);
      consumed += end + header_end.size();
    }
    if (buffer_.size() - consumed < expected_ + 2) break;
    // 帧边界只查结尾 \r\n；JPEG 完整性交给 FFmpeg 解码器。
    if (buffer_.compare(consumed + expected_, 2, "\r\n"))
      throw std::runtime_error("incomplete camera JPEG");
    frame_.jpeg.assign(buffer_, consumed, expected_);
    consumed += expected_ + 2;
    expected_ = 0;
    receive_(std::make_shared<const Frame>(std::move(frame_)));
  }
  // 一次读取可能包含多帧，只搬移一次尚未解析的尾部。
  buffer_.erase(0, consumed);
}
}  // namespace record
