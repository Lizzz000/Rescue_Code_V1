// 离线构建配置、内嵌 ONNX 检查、稳定缓存身份和文件写入，不依赖 TensorRT 或 CUDA。
#include "yolo/engine/engine.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace vision {
std::size_t parseBuildInteger(
  std::string_view text, std::size_t minimum, std::size_t maximum, const char * name)
{
  if (text.empty()) {throw std::invalid_argument(std::string(name) + " must not be empty");}
  std::size_t value = 0;
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value, 10);
  if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() ||
    value < minimum || value > maximum)
  {
    throw std::invalid_argument(std::string(name) + " must be a decimal integer in " +
      std::to_string(minimum) + ".." + std::to_string(maximum));
  }
  return value;
}

bool writeBinaryPayload(std::ostream & stream, const void * data, std::size_t size)
{
  if (!data || size == 0 ||
    size > static_cast<std::size_t>(std::numeric_limits<std::streamsize>::max()))
  {return false;}
  stream.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
  stream.flush();
  return static_cast<bool>(stream);
}

bool writeBinaryComplete(
  const std::filesystem::path & path, const void * data, std::size_t size)
{
  if (!data || size == 0 ||
    size > static_cast<std::size_t>(std::numeric_limits<std::streamsize>::max()))
  {return false;}
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream) {return false;}
  const bool written = writeBinaryPayload(stream, data, size);
  stream.close();
  return written && !stream.fail();
}
}  // namespace vision

std::string buildPrecision(const BuildOptions & options, int trt_major, std::string & error)
{
  error.clear();
  std::string precision = options.precision;
  std::transform(precision.begin(), precision.end(), precision.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  if (trt_major >= 11) {
    if ((precision == "auto" || precision == "model") && options.int8_calib_dir.empty()) {
      return "model";
    }
    error = "TensorRT 11 uses ONNX precision. Use 'model' without int8_calib_dir";
    return {};
  }
  if (precision == "auto") {precision = "fp16";}
  if (precision != "fp16" && precision != "fp32" && precision != "int8") {
    error = "unknown precision '" + options.precision + "' (use auto, fp32, fp16 or int8)";
    return {};
  }
  const bool has_calibration = !options.int8_calib_dir.empty();
  if ((precision == "int8") != has_calibration) {
    error = "int8_calib_dir is required for int8 and invalid for other precisions";
    return {};
  }
  if (options.dla_core >= 0 && precision == "fp32") {
    error = "DLA requires fp16 or int8";
    return {};
  }
  return precision;
}

bool validateDlaCore(int core, int available, std::string & error)
{
  if (core == -1 || (core >= 0 && core < available)) {error.clear(); return true;}
  error = "invalid dla_core=" + std::to_string(core) + ", available DLA cores: " +
    std::to_string(available) + " (-1 selects GPU)";
  return false;
}

std::vector<std::string> calibrationImages(const std::string & dir)
{
  std::vector<std::string> images;
  std::error_code error;
  std::filesystem::directory_iterator entry(std::filesystem::path(dir), error);
  const std::filesystem::directory_iterator end;
  while (!error && entry != end) {
    std::error_code file_error;
    if (entry->is_regular_file(file_error)) {
      std::string extension = entry->path().extension().string();
      std::transform(extension.begin(), extension.end(), extension.begin(),
        [](unsigned char c) {return static_cast<char>(std::tolower(c));});
      if (extension == ".jpg" || extension == ".jpeg" || extension == ".png" ||
        extension == ".bmp" || extension == ".webp")
      {
        images.push_back(entry->path().string());
      }
    }
    entry.increment(error);
  }
  std::sort(images.begin(), images.end());
  return images;
}

std::string calibrationImageHash(const std::string & path)
{
  std::ifstream image(path, std::ios::binary);
  if (!image) {return "unreadable";}
  std::uint64_t hash = 14695981039346656037ULL;
  std::array<char, 65536> buffer;
  while (image) {
    image.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    for (std::streamsize i = 0; i < image.gcount(); ++i) {
      hash ^= static_cast<unsigned char>(buffer[static_cast<std::size_t>(i)]);
      hash *= 1099511628211ULL;
    }
  }
  if (!image.eof()) {return "unreadable";}
  std::ostringstream digest;
  digest << std::hex << hash;
  return digest.str();
}

std::string calibrationDatasetFingerprint(const std::string & dir)
{
  if (dir.empty()) {return "none";}
  const auto images = calibrationImages(dir);
  std::ostringstream fingerprint;
  fingerprint << dir.size() << ':' << dir << '#' << images.size();
  for (const auto & image : images) {
    const std::string name = std::filesystem::path(image).filename().string();
    fingerprint << '|' << name.size() << ':' << name << ':' << calibrationImageHash(image);
  }
  return fingerprint.str();
}

namespace vision::engine_cache {
// 保持现有稳定缓存键的散列初值和字段次序。
static std::string hash(const std::string & value)
{
  std::uint64_t digest = 1469598103934665603ULL;
  for (unsigned char byte : value) {
    digest ^= byte;
    digest *= 1099511628211ULL;
  }
  std::ostringstream text;
  text << std::hex << digest;
  return text.str();
}

namespace detail {
// nvonnxparser 不公开 ModelProto；本项目不引入第二份 protobuf/ONNX 运行时。
// 按 ONNX v1.17.0 的 onnx.proto（IR <= 10）遍历所有可包含 TensorProto 的路径。
// https://github.com/onnx/onnx/blob/v1.17.0/onnx/onnx.proto
// 这里只判定权重是否完全内嵌并防护 wire 边界，不替代 TensorRT 的语义解析。
// 未知字段/版本保守拒绝；raw_data、字符串和无张量类型元信息不按 protobuf 猜测。
class EmbeddedOnnxReader
{
  enum class Kind {None, Model, Graph, Node, Attribute, Tensor, Sparse, Training, Function};
  struct Field {unsigned wires{0}; Kind child{Kind::None};};
  static constexpr unsigned varint = 1U, fixed64 = 2U, bytes = 4U, fixed32 = 32U;

  static Field field(Kind kind, std::uint32_t id)
  {
    switch (kind) {
      case Kind::Model:
        switch (id) {
          case 1: case 5: return {varint};
          case 2: case 3: case 4: case 6: case 8: case 14: return {bytes};
          case 7: return {bytes, Kind::Graph};
          case 20: return {bytes, Kind::Training};
          case 25: return {bytes, Kind::Function};
        } break;
      case Kind::Graph:
        switch (id) {
          case 1: return {bytes, Kind::Node};
          case 5: return {bytes, Kind::Tensor};
          case 15: return {bytes, Kind::Sparse};
          case 2: case 10: case 11: case 12: case 13: case 14: case 16: return {bytes};
        } break;
      case Kind::Node:
        if (id == 5) {return {bytes, Kind::Attribute};}
        if (id >= 1 && id <= 9) {return {bytes};}
        break;
      case Kind::Attribute:
        switch (id) {
          case 5: case 10: return {bytes, Kind::Tensor};
          case 6: case 11: return {bytes, Kind::Graph};
          case 22: case 23: return {bytes, Kind::Sparse};
          case 1: case 4: case 9: case 13: case 14: case 15: case 21: return {bytes};
          case 2: return {fixed32};
          case 3: case 20: return {varint};
          case 7: return {bytes | fixed32};
          case 8: return {bytes | varint};
        } break;
      case Kind::Tensor:
        switch (id) {
          case 1: case 5: case 7: case 11: return {varint | bytes};
          case 2: case 14: return {varint};
          case 3: case 6: case 8: case 9: case 12: case 13: case 16: return {bytes};
          case 4: return {bytes | fixed32};
          case 10: return {bytes | fixed64};
        } break;
      case Kind::Sparse:
        if (id == 1 || id == 2) {return {bytes, Kind::Tensor};}
        if (id == 3) {return {varint | bytes};}
        break;
      case Kind::Training:
        if (id == 1 || id == 2) {return {bytes, Kind::Graph};}
        if (id == 3 || id == 4) {return {bytes};}
        break;
      case Kind::Function:
        if (id == 7) {return {bytes, Kind::Node};}
        if (id == 11) {return {bytes, Kind::Attribute};}
        if (id == 2 || id == 3) {return {varint};}  // IR < 8 的已废弃字段。
        if (id == 1 || (id >= 4 && id <= 14)) {return {bytes};}
        break;
      case Kind::None: break;
    }
    return {};
  }

public:
  EmbeddedOnnxReader(std::istream & stream, std::uintmax_t size, std::string & error)
  : stream_(stream), size_(size), error_(error) {}

  bool read(std::string & digest)
  {
    if (!message(Kind::Model, size_, 0)) {return false;}
    if (!has_version_ || !has_graph_ || stream_.peek() != std::char_traits<char>::eof() ||
      stream_.bad())
    {
      return fail("ONNX model is incomplete or changed while reading");
    }
    std::ostringstream text;
    text << std::hex << hash_;
    digest = text.str();
    error_.clear();
    return true;
  }

private:
  bool fail(const char * reason) {error_ = reason; return false;}
  void hashByte(unsigned char byte)
  {hash_ ^= byte; hash_ *= 1099511628211ULL;}

  bool integer(std::uintmax_t end, std::uint64_t & value)
  {
    value = 0;
    for (unsigned index = 0; index < 10; ++index) {
      if (position_ >= end) {return fail("truncated ONNX varint");}
      const int next = stream_.get();
      if (next == std::char_traits<char>::eof()) {return fail("truncated ONNX file");}
      ++position_;
      const auto byte = static_cast<unsigned char>(next);
      hashByte(byte);
      if (index == 9 && byte > 1) {return fail("overflowing ONNX varint");}
      value |= static_cast<std::uint64_t>(byte & 127U) << (index * 7);
      if ((byte & 128U) == 0) {return true;}
    }
    return fail("overflowing ONNX varint");
  }

  bool consume(std::uintmax_t count, std::uintmax_t end)
  {
    if (count > end - position_) {return fail("truncated ONNX field");}
    std::array<char, 65536> buffer;
    while (count != 0) {
      const auto chunk = static_cast<std::streamsize>(std::min<std::uintmax_t>(count, buffer.size()));
      stream_.read(buffer.data(), chunk);
      if (stream_.gcount() != chunk) {return fail("truncated ONNX file");}
      for (std::streamsize i = 0; i < chunk; ++i) {hashByte(static_cast<unsigned char>(buffer[i]));}
      position_ += static_cast<std::uintmax_t>(chunk);
      count -= static_cast<std::uintmax_t>(chunk);
    }
    return true;
  }

  bool message(Kind kind, std::uintmax_t end, unsigned depth)
  {
    if (depth > 64) {return fail("ONNX nesting exceeds the supported limit");}
    while (position_ < end) {
      if (++fields_ > 1000000) {return fail("ONNX field count exceeds the supported limit");}
      std::uint64_t tag = 0, value = 0;
      if (!integer(end, tag)) {return false;}
      if (tag > std::numeric_limits<std::uint32_t>::max() || (tag >> 3) == 0) {
        return fail("invalid ONNX field tag");
      }
      const auto id = static_cast<std::uint32_t>(tag >> 3);
      const auto wire = static_cast<unsigned>(tag & 7U);
      const auto descriptor = field(kind, id);
      if ((descriptor.wires & (1U << wire)) == 0) {
        return fail("unsupported ONNX field or wire type; export a binary ONNX with IR <= 10");
      }
      if (kind == Kind::Tensor && id == 13) {
        return fail("ONNX external_data is unsupported; embed all weights before using the engine cache");
      }
      if (wire == 0) {
        if (!integer(end, value)) {return false;}
        if (kind == Kind::Tensor && id == 14 && value != 0) {
          return fail("ONNX external data_location is unsupported; embed all weights");
        }
        if (kind == Kind::Model && id == 1) {
          if (value == 0 || value > 10 || has_version_) {
            return fail("unsupported or repeated ONNX IR version; expected 1..10");
          }
          has_version_ = true;
        }
      } else if (wire == 2) {
        if (!integer(end, value)) {return false;}
        if (value > end - position_) {return fail("truncated ONNX message or data");}
        if (kind == Kind::Model && id == 7) {has_graph_ = true;}
        if (descriptor.child != Kind::None) {
          if (!message(descriptor.child, position_ + value, depth + 1)) {return false;}
        } else if (!consume(value, end)) {return false;}
      } else if (!consume(wire == 1 ? 8 : 4, end)) {return false;}
    }
    return true;
  }

  std::istream & stream_;
  const std::uintmax_t size_;
  std::string & error_;
  std::uintmax_t position_{0};
  std::uint64_t hash_{14695981039346656037ULL};
  std::size_t fields_{0};
  bool has_version_{false}, has_graph_{false};
};
}  // namespace detail

static bool readEmbeddedOnnx(
  const std::filesystem::path & model, std::uintmax_t bytes,
  std::string & content_hash, std::string & error)
{
  std::ifstream stream(model, std::ios::binary);
  if (!stream) {error = "cannot open ONNX model"; return false;}
  detail::EmbeddedOnnxReader reader(stream, bytes, error);
  return reader.read(content_hash);
}

bool readModel(const std::filesystem::path & model, Identity & identity, std::string & error)
{
  std::error_code code;
  identity.filename = model.filename().string();
  identity.bytes = std::filesystem::file_size(model, code);
  if (code) {error = "cannot read model size: " + code.message(); return false;}
  // 必须先拒绝外置权重，再生成任何可命中现有引擎的身份；内嵌模型沿用原键。
  return readEmbeddedOnnx(model, identity.bytes, identity.content_hash, error);
}

std::string key(const Identity & identity)
{
  std::ostringstream text;
  text << identity.filename << '|' << identity.bytes << '|';
  text << identity.content_hash << '|' << identity.precision << '|' << identity.dla_core << '|'
       << identity.gpu << '|' << identity.tensor_rt << '|' << identity.builder_revision;
  // 旧 DLA 计划可能含 GPU 层，不能在严格 DLA 请求中复用。纯 GPU 的键保持不变。
  if (identity.dla_core >= 0) {text << "-strict-dla";}
  text << '|' << identity.workspace_mb << '|' << identity.optimization_level << '|'
       << identity.calibration << '|' << hash(identity.calibration);
  return hash(text.str());
}

Paths paths(const std::filesystem::path & directory, const Identity & identity)
{
  const auto stem = std::filesystem::path(identity.filename).stem().string() +
    "." + key(identity);
  std::ostringstream timing;
  timing << identity.gpu << '|' << identity.tensor_rt << '|' << identity.precision
         << '|' << identity.dla_core << '|' << identity.optimization_level;
  return {directory / (stem + ".trt"),
    directory / (hash(timing.str()) + ".timing.cache"), directory / (stem + ".trt.calib")};
}
}  // namespace vision::engine_cache
