#include "rcs/fieldbus/shared_memory.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <memory>
#include <new>
#include <random>
#include <stdexcept>
#include <system_error>
#include <thread>

#include "rcs/common/log.hpp"
#include "rcs/rt/clock.hpp"

namespace rcs::fieldbus {
namespace {

[[noreturn]] void throw_errno(int err, const std::string& what) {
  throw std::system_error(err, std::generic_category(), what);
}

// Closes an fd on scope exit.
struct FdCloser {
  int fd;
  ~FdCloser() {
    if (fd >= 0) {
      ::close(fd);
    }
  }
};

template <typename Msg>
bool writer_alive(const ShmSeqlock<Msg>& channel, std::chrono::milliseconds window) {
  if (channel.version() == 0) {
    return false;  // never written
  }
  Msg first{};
  const bool got_first = channel.load_bounded(first, 64);
  const auto deadline = std::chrono::steady_clock::now() + window;
  while (std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::microseconds(500));
    Msg now{};
    if (channel.load_bounded(now, 64)) {
      if (!got_first || now.heartbeat != first.heartbeat || now.session != first.session) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace

void validate_shm_name(const std::string& name) {
  if (name.size() < 2 || name.size() > 251 || name.front() != '/' ||
      name.find('/', 1) != std::string::npos) {
    throw std::invalid_argument(
        "fieldbus: shared-memory name must be '/' followed by 1-250 "
        "characters without '/', got '" +
        name + "'");
  }
}

SharedMemory::SharedMemory(std::string name, std::size_t size, Mode mode) : name_(std::move(name)) {
  validate_shm_name(name_);
  if (size == 0) {
    throw std::invalid_argument("fieldbus: shared-memory size must be positive");
  }
  int fd = -1;
  if (mode == Mode::kCreateOrOpen) {
    // Try to create it exclusively first, so we know whether we are the creator.
    fd = ::shm_open(name_.c_str(), O_RDWR | O_CREAT | O_EXCL, 0660);
    if (fd >= 0) {
      created_ = true;
    } else if (errno == EEXIST) {
      fd = ::shm_open(name_.c_str(), O_RDWR, 0);
    }
  } else {
    fd = ::shm_open(name_.c_str(), O_RDWR, 0);
  }
  if (fd < 0) {
    throw_errno(errno, "fieldbus: shm_open(" + name_ + ")");
  }
  const FdCloser closer{fd};

  if (created_) {
    if (::ftruncate(fd, static_cast<off_t>(size)) != 0) {
      const int err = errno;
      ::shm_unlink(name_.c_str());
      throw_errno(err, "fieldbus: ftruncate(" + name_ + ")");
    }
  } else {
    struct stat st {};
    if (::fstat(fd, &st) != 0) {
      throw_errno(errno, "fieldbus: fstat(" + name_ + ")");
    }
    // Mapping more than the object holds would SIGBUS on access, so a size mismatch is fatal.
    if (static_cast<std::size_t>(st.st_size) != size) {
      throw std::runtime_error("fieldbus: shared-memory object " + name_ + " is " +
                               std::to_string(st.st_size) + " bytes, expected " +
                               std::to_string(size));
    }
  }

  void* addr = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_POPULATE, fd, 0);
  if (addr == MAP_FAILED) {
    throw_errno(errno, "fieldbus: mmap(" + name_ + ")");
  }
  addr_ = addr;
  size_ = size;
}

SharedMemory::~SharedMemory() {
  release();
}

SharedMemory::SharedMemory(SharedMemory&& other) noexcept
    : name_(std::move(other.name_)),
      addr_(std::exchange(other.addr_, nullptr)),
      size_(std::exchange(other.size_, 0)),
      created_(other.created_) {}

SharedMemory& SharedMemory::operator=(SharedMemory&& other) noexcept {
  if (this != &other) {
    release();
    name_ = std::move(other.name_);
    addr_ = std::exchange(other.addr_, nullptr);
    size_ = std::exchange(other.size_, 0);
    created_ = other.created_;
  }
  return *this;
}

void SharedMemory::release() noexcept {
  if (addr_ != nullptr) {
    ::munmap(addr_, size_);
    addr_ = nullptr;
  }
}

bool SharedMemory::unlink(const std::string& name) noexcept {
  return ::shm_unlink(name.c_str()) == 0;
}

bool SharedMemory::exists(const std::string& name) noexcept {
  const int fd = ::shm_open(name.c_str(), O_RDONLY, 0);
  if (fd < 0) {
    return false;
  }
  ::close(fd);
  return true;
}

std::string header_problem(const ImageHeader& header) {
  // acquire: pairs with the release store of magic in create_or_reuse, so the other header
  // fields read below are the initialised ones.
  const std::uint64_t magic = header.magic.load(std::memory_order_acquire);
  if (magic != kImageMagic) {
    return magic == 0 ? "not initialised" : "bad magic";
  }
  const std::uint32_t version = header.version.load(std::memory_order_relaxed);
  if (version != kImageVersion) {
    return "layout version " + std::to_string(version) + ", expected " +
           std::to_string(kImageVersion);
  }
  if (header.image_size.load(std::memory_order_relaxed) != sizeof(ProcessImage)) {
    return "image size " + std::to_string(header.image_size.load(std::memory_order_relaxed)) +
           ", expected " + std::to_string(sizeof(ProcessImage));
  }
  if (header.num_joints.load(std::memory_order_relaxed) != kNumJoints) {
    return "joint count " + std::to_string(header.num_joints.load(std::memory_order_relaxed)) +
           ", expected " + std::to_string(kNumJoints);
  }
  return {};
}

ImageMapping ImageMapping::create_or_reuse(const std::string& name) {
  bool replaced = false;
  auto map = [&]() {
    try {
      return SharedMemory(name, sizeof(ProcessImage), SharedMemory::Mode::kCreateOrOpen);
    } catch (const std::runtime_error& e) {
      if (dynamic_cast<const std::system_error*>(&e) != nullptr) {
        throw;  // a syscall failed: not a stale object
      }
      // Wrong size: an image of another layout version. Replace it.
      log::warn("fieldbus: replacing %s (%s)", name.c_str(), e.what());
      SharedMemory::unlink(name);
      replaced = true;
      return SharedMemory(name, sizeof(ProcessImage), SharedMemory::Mode::kCreateOrOpen);
    }
  };
  SharedMemory memory = map();
  void* raw = memory.data();
  auto* existing = std::launder(static_cast<ProcessImage*>(raw));
  const std::string problem =
      memory.created() ? std::string("new") : header_problem(existing->header);
  if (problem.empty()) {
    return ImageMapping(std::move(memory), existing, false, replaced);
  }
  if (!memory.created()) {
    log::warn("fieldbus: re-initialising %s (%s)", name.c_str(), problem.c_str());
    replaced = true;
  }
  // The mapping is zero-filled (new object) or holds an unusable image. Construct the image in
  // place: value-initialisation zeroes every atomic, then the header is filled in and the magic
  // published last.
  ProcessImage* image = std::construct_at(static_cast<ProcessImage*>(raw));
  ImageHeader& h = image->header;
  h.version.store(kImageVersion, std::memory_order_relaxed);
  h.image_size.store(static_cast<std::uint32_t>(sizeof(ProcessImage)), std::memory_order_relaxed);
  h.num_joints.store(static_cast<std::uint32_t>(kNumJoints), std::memory_order_relaxed);
  // release: whoever acquires the magic sees the fields above.
  h.magic.store(kImageMagic, std::memory_order_release);
  return ImageMapping(std::move(memory), image, true, replaced);
}

ImageMapping ImageMapping::attach(const std::string& name, std::chrono::milliseconds timeout) {
  validate_shm_name(name);
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::string problem;
  for (;;) {
    try {
      SharedMemory memory(name, sizeof(ProcessImage), SharedMemory::Mode::kOpenExisting);
      // The attaching process did not construct the object; launder tells the compiler that a
      // ProcessImage lives at this address (std::start_lifetime_as in C++23 terms).
      auto* image = std::launder(static_cast<ProcessImage*>(memory.data()));
      problem = header_problem(image->header);
      if (problem.empty()) {
        return ImageMapping(std::move(memory), image, false, false);
      }
    } catch (const std::system_error& e) {
      if (e.code().value() != ENOENT) {
        throw;
      }
      problem = "does not exist";
    } catch (const std::runtime_error& e) {
      problem = e.what();  // wrong size, possibly being replaced right now
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("fieldbus: cannot attach to process image " + name + ": " + problem);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

bool command_writer_alive(const ProcessImage& image, std::chrono::milliseconds window) {
  return writer_alive(image.command, window);
}

bool feedback_writer_alive(const ProcessImage& image, std::chrono::milliseconds window) {
  return writer_alive(image.feedback, window);
}

std::uint64_t new_session_id() {
  std::random_device device;
  std::uint64_t id = (static_cast<std::uint64_t>(device()) << 32U) ^ device();
  id ^= static_cast<std::uint64_t>(rt::now_ns()) * 0x9e3779b97f4a7c15ULL;
  id ^= static_cast<std::uint64_t>(::getpid()) << 17U;
  return id == 0 ? 1 : id;
}

}  // namespace rcs::fieldbus
