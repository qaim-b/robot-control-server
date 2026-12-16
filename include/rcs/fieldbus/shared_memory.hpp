// Shared-memory plumbing: POSIX shared-memory objects, mapping them, and creating or attaching to
// a ProcessImage. Nothing in this header is RT-safe (syscalls, allocation, exceptions): it runs
// before the RT loop starts, and the RT loop then only touches the mapped ProcessImage.
//
// Lifetime: a POSIX shm object (/dev/shm/<name>) outlives the processes that map it until someone
// unlinks it. The plant creates it and, by default, leaves it in place on exit: a restarted plant
// then reuses the same object, and a server that stayed attached sees the new plant's heartbeat
// without re-mapping. Tests and benches use unique names and unlink them at the end.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

#include "rcs/fieldbus/process_image.hpp"

namespace rcs::fieldbus {

/// Throws std::invalid_argument unless `name` is a portable POSIX shm name: '/' followed by 1 to
/// 250 characters, none of them '/'.
void validate_shm_name(const std::string& name);

/// A mapped POSIX shared-memory object (shm_open + mmap). Move-only. Unmaps on destruction; never
/// unlinks.
class SharedMemory {
 public:
  enum class Mode {
    kCreateOrOpen,  ///< create (zero-filled, `size` bytes) if missing, else open
    kOpenExisting,  ///< open only; std::system_error with ENOENT if missing
  };

  /// Maps the whole object shared and read-write with MAP_POPULATE, so the first access from the
  /// RT loop does not page-fault. Throws std::system_error on a failed syscall and
  /// std::runtime_error if an existing object is not exactly `size` bytes.
  SharedMemory(std::string name, std::size_t size, Mode mode);
  ~SharedMemory();

  SharedMemory(SharedMemory&& other) noexcept;
  SharedMemory& operator=(SharedMemory&& other) noexcept;
  SharedMemory(const SharedMemory&) = delete;
  SharedMemory& operator=(const SharedMemory&) = delete;

  [[nodiscard]] void* data() const noexcept { return addr_; }
  [[nodiscard]] std::size_t size() const noexcept { return size_; }
  [[nodiscard]] const std::string& name() const noexcept { return name_; }
  /// This constructor call created the object.
  [[nodiscard]] bool created() const noexcept { return created_; }

  /// Removes the name (existing mappings stay valid). True if it existed and was removed.
  static bool unlink(const std::string& name) noexcept;
  /// True if an object with this name exists.
  [[nodiscard]] static bool exists(const std::string& name) noexcept;

 private:
  void release() noexcept;

  std::string name_;
  void* addr_{nullptr};
  std::size_t size_{0};
  bool created_{false};
};

/// Empty if `header` belongs to an initialised image of this layout version; otherwise a short
/// description of the problem.
[[nodiscard]] std::string header_problem(const ImageHeader& header);

/// A SharedMemory that holds a valid ProcessImage.
class ImageMapping {
 public:
  /// Plant side. Maps `name`, creating and initialising the image if it does not exist. A valid
  /// image of this version is reused as it is. Anything else under that name (another layout
  /// version, a half-initialised object) is unlinked and created again, and `replaced()` says so.
  static ImageMapping create_or_reuse(const std::string& name);

  /// Server or observer side. Maps an existing, initialised image, retrying every millisecond
  /// until `timeout` while it does not exist yet or is not initialised. Throws
  /// std::runtime_error after the timeout, naming the problem.
  static ImageMapping attach(const std::string& name, std::chrono::milliseconds timeout);

  [[nodiscard]] ProcessImage& image() const noexcept { return *image_; }
  [[nodiscard]] const std::string& name() const noexcept { return memory_.name(); }
  /// create_or_reuse made a new image (fresh object, or a replaced incompatible one).
  [[nodiscard]] bool initialised_here() const noexcept { return initialised_here_; }
  [[nodiscard]] bool replaced() const noexcept { return replaced_; }

 private:
  ImageMapping(SharedMemory memory, ProcessImage* image, bool initialised_here, bool replaced)
      : memory_(std::move(memory)),
        image_(image),
        initialised_here_(initialised_here),
        replaced_(replaced) {}

  SharedMemory memory_;
  ProcessImage* image_;
  bool initialised_here_;
  bool replaced_;
};

/// True if the channel's heartbeat (or session) changes within `window`: some process is still
/// writing it. A channel that was never written returns false at once. Used before taking over
/// the writer role of a channel, to refuse a second live writer.
[[nodiscard]] bool command_writer_alive(const ProcessImage& image,
                                        std::chrono::milliseconds window);
[[nodiscard]] bool feedback_writer_alive(const ProcessImage& image,
                                         std::chrono::milliseconds window);

/// A random, non-zero 64-bit session id (std::random_device mixed with the time and the pid).
[[nodiscard]] std::uint64_t new_session_id();

}  // namespace rcs::fieldbus
