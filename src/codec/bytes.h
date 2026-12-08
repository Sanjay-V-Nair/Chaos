#pragma once

// Little-endian payload writing and bounds-checked reading, shared by every chunk payload.

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace chaos {

static_assert(std::endian::native == std::endian::little, "payload code assumes a little-endian host");

class ByteWriter {
 public:
  template <class T>
    requires std::is_arithmetic_v<T>
  void put(T v) {
    const auto* p = reinterpret_cast<const std::byte*>(&v);
    out_.insert(out_.end(), p, p + sizeof(T));
  }
  void put_bytes(std::string_view s) {
    const auto* p = reinterpret_cast<const std::byte*>(s.data());
    out_.insert(out_.end(), p, p + s.size());
  }
  std::vector<std::byte> take() { return std::move(out_); }

 private:
  std::vector<std::byte> out_;
};

// Every read is bounds-checked; after the first overrun all reads return 0 and ok() is false.
class ByteReader {
 public:
  explicit ByteReader(std::span<const std::byte> data) : data_(data) {}

  template <class T>
    requires std::is_arithmetic_v<T>
  T get() {
    T v{};
    if (!take(sizeof(T))) return v;
    std::memcpy(&v, data_.data() + pos_ - sizeof(T), sizeof(T));
    return v;
  }
  std::string get_string(size_t n) {
    if (!take(n)) return {};
    return {reinterpret_cast<const char*>(data_.data() + pos_ - n), n};
  }
  // True if n more bytes exist; use before reserving memory for a count read from the file.
  bool has(std::uint64_t n) const { return ok_ && n <= data_.size() - pos_; }
  bool ok() const { return ok_; }

 private:
  bool take(size_t n) {
    if (!has(n)) {
      ok_ = false;
      return false;
    }
    pos_ += n;
    return true;
  }

  std::span<const std::byte> data_;
  size_t pos_ = 0;
  bool ok_ = true;
};

}  // namespace chaos
