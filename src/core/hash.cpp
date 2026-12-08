#include "core/hash.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <vector>

#define XXH_INLINE_ALL
#include <xxhash.h>

namespace chaos {

Result<std::string> hash_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return std::unexpected(make_error(Errc::io, "cannot open '" + path.string() + "': " + std::strerror(errno)));

  std::unique_ptr<XXH64_state_t, decltype(&XXH64_freeState)> state(XXH64_createState(), &XXH64_freeState);
  XXH64_reset(state.get(), 0);
  std::vector<char> block(1 << 20);
  while (in) {
    in.read(block.data(), static_cast<std::streamsize>(block.size()));
    XXH64_update(state.get(), block.data(), static_cast<size_t>(in.gcount()));
  }
  if (in.bad()) return std::unexpected(make_error(Errc::io, "cannot read '" + path.string() + "'"));

  char hex[17];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(XXH64_digest(state.get())));
  return std::string(hex);
}

}  // namespace chaos
