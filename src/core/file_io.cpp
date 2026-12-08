#include "core/file_io.h"

#include <cerrno>
#include <cstring>
#include <fstream>
#include <string>

#include <fcntl.h>
#include <unistd.h>

// shortcut: POSIX only (open/write/fsync), add a Windows branch when porting.

namespace chaos {
namespace {

Error io_error(std::string what, const std::filesystem::path& path, int err) {
  return make_error(Errc::io, what + " '" + path.string() + "': " + std::strerror(err));
}

// Writes all bytes to fd, retrying on short writes and EINTR. Returns errno or 0.
int write_all(int fd, std::span<const std::byte> data) {
  const auto* p = reinterpret_cast<const char*>(data.data());
  size_t left = data.size();
  while (left > 0) {
    ssize_t n = ::write(fd, p, left);
    if (n < 0) {
      if (errno == EINTR) continue;
      return errno;
    }
    p += n;
    left -= static_cast<size_t>(n);
  }
  return 0;
}

}  // namespace

Result<std::vector<std::byte>> read_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) return std::unexpected(io_error("cannot open", path, errno));
  const std::streamsize size = in.tellg();
  if (size < 0) return std::unexpected(io_error("cannot size", path, errno));
  std::vector<std::byte> out(static_cast<size_t>(size));
  in.seekg(0);
  if (size > 0 && !in.read(reinterpret_cast<char*>(out.data()), size))
    return std::unexpected(io_error("cannot read", path, errno));
  return out;
}

Result<void> write_file_atomic(const std::filesystem::path& path, std::span<const std::byte> data) {
  std::filesystem::path tmp = path;
  tmp += ".tmp-" + std::to_string(::getpid());

  int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) return std::unexpected(io_error("cannot create", tmp, errno));

  int err = write_all(fd, data);
  if (err == 0 && ::fsync(fd) != 0) err = errno;
  if (::close(fd) != 0 && err == 0) err = errno;
  if (err != 0) {
    ::unlink(tmp.c_str());
    return std::unexpected(io_error("cannot write", tmp, err));
  }

  if (::rename(tmp.c_str(), path.c_str()) != 0) {
    err = errno;
    ::unlink(tmp.c_str());
    return std::unexpected(io_error("cannot replace", path, err));
  }
  return {};
}

}  // namespace chaos
