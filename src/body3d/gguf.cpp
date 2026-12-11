#include "body3d/gguf.h"

#include "core/file_io.h"

#include <bit>
#include <cstring>

namespace chaos {
namespace {

struct Cursor {
  std::span<const std::byte> buf;
  size_t pos = 0;
  bool ok = true;

  template <class T>
  T get() {
    T v{};
    if (pos + sizeof(T) > buf.size()) {
      ok = false;
      return v;
    }
    std::memcpy(&v, buf.data() + pos, sizeof(T));
    pos += sizeof(T);
    return v;
  }
  std::string str() {
    const auto n = get<uint64_t>();
    if (!ok || n > buf.size() - pos) {
      ok = false;
      return {};
    }
    std::string s(reinterpret_cast<const char*>(buf.data() + pos), n);
    pos += n;
    return s;
  }
  void skip(uint64_t n) {
    if (n > buf.size() - pos) ok = false;
    else pos += n;
  }
};

constexpr uint32_t kTypeString = 8, kTypeArray = 9;

// Size of one scalar of a GGUF metadata type, 0 for string/array/unknown.
uint64_t scalar_size(uint32_t t) {
  switch (t) {
    case 0: case 1: case 7: return 1;
    case 2: case 3: return 2;
    case 4: case 5: case 6: return 4;
    case 10: case 11: case 12: return 8;
    default: return 0;
  }
}

bool skip_value(Cursor& c, uint32_t type) {
  if (type == kTypeString) {
    c.str();
    return c.ok;
  }
  if (type == kTypeArray) {
    const auto elem = c.get<uint32_t>();
    const auto n = c.get<uint64_t>();
    for (uint64_t i = 0; c.ok && i < n; ++i)
      if (!skip_value(c, elem)) return false;
    return c.ok;
  }
  const uint64_t s = scalar_size(type);
  if (s == 0) return false;
  c.skip(s);
  return c.ok;
}

float half_to_float(uint16_t h) {
  const uint32_t sign = (h & 0x8000u) << 16, exp = (h >> 10) & 0x1f, man = h & 0x3ffu;
  uint32_t bits;
  if (exp == 0) {
    if (man == 0) {
      bits = sign;
    } else {  // subnormal: renormalise
      int e = -1;
      uint32_t m = man;
      do {
        ++e;
        m <<= 1;
      } while (!(m & 0x400u));
      bits = sign | ((127 - 15 - e) << 23) | ((m & 0x3ffu) << 13);
    }
  } else if (exp == 31) {
    bits = sign | 0x7f800000u | (man << 13);
  } else {
    bits = sign | ((exp + 127 - 15) << 23) | (man << 13);
  }
  return std::bit_cast<float>(bits);
}

}  // namespace

Result<GgufTensors> read_gguf(const std::filesystem::path& path) {
  auto file = read_file(path);
  if (!file) return std::unexpected(file.error());
  Cursor c{*file};
  const auto truncated = [&] { return std::unexpected(make_error(Errc::truncated, "gguf truncated: " + path.string())); };

  const auto magic = c.get<uint32_t>();
  const auto version = c.get<uint32_t>();
  const auto n_tensors = c.get<uint64_t>();
  const auto n_kv = c.get<uint64_t>();
  if (!c.ok) return truncated();
  if (magic != 0x46554747u) return std::unexpected(make_error(Errc::bad_signature, "not a gguf file"));
  if (version != 3) return std::unexpected(make_error(Errc::unsupported_version, "gguf version must be 3"));

  uint64_t alignment = 32;
  for (uint64_t i = 0; i < n_kv; ++i) {
    const std::string key = c.str();
    const auto type = c.get<uint32_t>();
    if (!c.ok) return truncated();
    if (key == "general.alignment" && type == 4) {
      alignment = c.get<uint32_t>();
    } else if (!skip_value(c, type)) {
      return c.ok ? std::unexpected(make_error(Errc::unsupported_version, "unknown gguf value type")) : truncated();
    }
  }

  struct Info {
    std::string name;
    std::vector<int64_t> dims;
    uint32_t type;
    uint64_t offset;
  };
  std::vector<Info> infos;
  for (uint64_t i = 0; c.ok && i < n_tensors; ++i) {
    Info t;
    t.name = c.str();
    const auto nd = c.get<uint32_t>();
    if (!c.ok || nd > 4) return c.ok ? std::unexpected(make_error(Errc::out_of_range, "gguf tensor rank > 4")) : truncated();
    for (uint32_t d = 0; d < nd; ++d) t.dims.push_back(static_cast<int64_t>(c.get<uint64_t>()));
    t.type = c.get<uint32_t>();
    t.offset = c.get<uint64_t>();
    infos.push_back(std::move(t));
  }
  if (!c.ok) return truncated();
  if (alignment == 0) return std::unexpected(make_error(Errc::invalid_argument, "gguf alignment 0"));
  const uint64_t data_start = (c.pos + alignment - 1) / alignment * alignment;

  GgufTensors out;
  for (const auto& t : infos) {
    uint64_t n = 1;
    for (int64_t d : t.dims) {
      if (d < 0 || d > (1 << 24)) return std::unexpected(make_error(Errc::out_of_range, "gguf tensor dim"));
      n *= static_cast<uint64_t>(d);
    }
    if (t.type != 0 && t.type != 1) return std::unexpected(make_error(Errc::unsupported_version, "gguf tensor type must be F32 or F16"));
    const uint64_t bytes = n * (t.type == 0 ? 4 : 2);
    if (t.offset > file->size() || data_start > file->size() - t.offset || bytes > file->size() - data_start - t.offset)
      return truncated();
    const std::byte* p = file->data() + data_start + t.offset;
    GgufTensor g{t.dims, std::vector<float>(n)};
    for (uint64_t k = 0; k < n; ++k) {
      if (t.type == 0) {
        std::memcpy(&g.data[k], p + 4 * k, 4);
      } else {
        uint16_t h;
        std::memcpy(&h, p + 2 * k, 2);
        g.data[k] = half_to_float(h);
      }
    }
    out.emplace(t.name, std::move(g));
  }
  return out;
}

}  // namespace chaos
