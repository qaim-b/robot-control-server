// Binary logger: file format, round trip, drop counting, and the RT side never allocating.
#include "rcs/obs/binary_logger.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

#include "rcs/rt/alloc_guard.hpp"

namespace {

using rcs::obs::BinaryLogger;
using rcs::obs::BinaryLoggerConfig;
using rcs::obs::LogFileHeader;
using rcs::obs::LogRecord;

class TempFile {
 public:
  TempFile() {
    char path[] = "/tmp/rcs_log_test_XXXXXX";
    const int fd = mkstemp(path);
    if (fd >= 0) {
      close(fd);
    }
    path_ = path;
  }
  ~TempFile() { std::remove(path_.c_str()); }
  TempFile(const TempFile&) = delete;
  TempFile& operator=(const TempFile&) = delete;
  TempFile(TempFile&&) = delete;
  TempFile& operator=(TempFile&&) = delete;
  [[nodiscard]] const std::string& path() const { return path_; }

 private:
  std::string path_;
};

std::vector<char> read_all(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

struct ParsedLog {
  LogFileHeader header{};
  std::string schema;
  std::vector<LogRecord> records;
  std::size_t trailing_bytes{0};
};

ParsedLog parse(const std::string& path) {
  const std::vector<char> bytes = read_all(path);
  ParsedLog out;
  if (bytes.size() < sizeof(LogFileHeader)) {
    ADD_FAILURE() << "file too short";
    return out;
  }
  std::memcpy(&out.header, bytes.data(), sizeof(LogFileHeader));
  out.schema.assign(bytes.data() + sizeof(LogFileHeader), out.header.schema_size);
  const std::size_t body = bytes.size() - out.header.header_size;
  out.records.resize(body / sizeof(LogRecord));
  std::memcpy(static_cast<void*>(out.records.data()), bytes.data() + out.header.header_size,
              out.records.size() * sizeof(LogRecord));
  out.trailing_bytes = body % sizeof(LogRecord);
  return out;
}

LogRecord make_record(std::uint64_t i) {
  LogRecord r;
  r.cycle = i;
  r.scheduled_ns = static_cast<std::int64_t>(i) * 1'000'000;
  r.wake_ns = r.scheduled_ns + 7;
  r.end_ns = r.wake_ns + 11;
  for (std::size_t j = 0; j < rcs::driver::kNumJoints; ++j) {
    r.q[j] = static_cast<double>(i) + 0.1 * static_cast<double>(j);
    r.cmd[j] = -r.q[j];
  }
  r.state = static_cast<std::uint8_t>(i % 7);
  r.flags = static_cast<std::uint32_t>(i);
  return r;
}

TEST(BinaryLogger, HeaderSchemaAndRecordsRoundTrip) {
  TempFile file;
  {
    BinaryLoggerConfig config;
    config.period_ns = 1'000'000;
    BinaryLogger logger(config);
    logger.start(file.path(), "states=A,B\n");
    for (std::uint64_t i = 0; i < 5000; ++i) {
      while (!logger.try_log(make_record(i))) {
        std::this_thread::yield();  // test producer may wait; the RT thread never does
      }
    }
    logger.stop();
    EXPECT_EQ(logger.written(), 5000U);
    EXPECT_EQ(logger.bytes_written(), 5000U * sizeof(LogRecord));
    EXPECT_EQ(logger.write_errors(), 0U);
  }
  const ParsedLog log = parse(file.path());
  EXPECT_EQ(std::memcmp(log.header.magic.data(), "RCSLOG\0\0", 8), 0);
  EXPECT_EQ(log.header.version, rcs::obs::kLogVersion);
  EXPECT_EQ(log.header.record_size, sizeof(LogRecord));
  EXPECT_EQ(log.header.num_joints, 6U);
  EXPECT_EQ(log.header.period_ns, 1'000'000);
  EXPECT_EQ(log.header.header_size % 64U, 0U);
  EXPECT_GE(log.header.header_size, sizeof(LogFileHeader) + log.header.schema_size);
  EXPECT_GT(log.header.start_realtime_ns, 0);
  EXPECT_EQ(log.schema, rcs::obs::log_fields_schema() + "states=A,B\n");
  ASSERT_EQ(log.records.size(), 5000U);
  EXPECT_EQ(log.trailing_bytes, 0U);
  for (std::uint64_t i = 0; i < 5000; ++i) {
    const LogRecord expected = make_record(i);
    ASSERT_EQ(std::memcmp(&log.records[i], &expected, sizeof(LogRecord)), 0) << i;
  }
}

TEST(BinaryLogger, SchemaListsEveryFieldWithItsOffset) {
  const std::string schema = rcs::obs::log_fields_schema();
  EXPECT_EQ(schema.rfind("fields=cycle:u8:1:0,scheduled_ns:i8:1:8,", 0), 0U) << schema;
  for (const auto& f : rcs::obs::kLogFields) {
    const std::string entry = std::string(f.name) + ":" + f.type + ":" + std::to_string(f.count) +
                              ":" + std::to_string(f.offset);
    EXPECT_NE(schema.find(entry), std::string::npos) << entry;
  }
  EXPECT_EQ(sizeof(LogRecord), 336U);
  EXPECT_EQ(offsetof(LogRecord, flags), 332U);
}

TEST(BinaryLogger, FullRingDropsAndCountsWithoutBlocking) {
  TempFile file;
  BinaryLoggerConfig config;
  config.ring_capacity = 8;
  BinaryLogger logger(config);
  // Not started yet: nobody drains, so the ring fills after 8 records.
  int accepted = 0;
  for (std::uint64_t i = 0; i < 20; ++i) {
    accepted += logger.try_log(make_record(i)) ? 1 : 0;
  }
  EXPECT_EQ(accepted, 8);
  EXPECT_EQ(logger.pushed(), 8U);
  EXPECT_EQ(logger.dropped(), 12U);
  EXPECT_EQ(logger.depth(), 8U);
  logger.start(file.path());
  logger.stop();
  const ParsedLog log = parse(file.path());
  ASSERT_EQ(log.records.size(), 8U);
  EXPECT_EQ(log.records.back().cycle, 7U);  // the oldest records are kept, the newest dropped
}

TEST(BinaryLogger, RtSideDoesNotAllocateWhileTheLoggerRuns) {
  TempFile file;
  BinaryLogger logger;
  logger.start(file.path());
  std::uint64_t accepted = 0;
  {
    const rcs::rt::ScopedRtFlag rt;
    for (std::uint64_t i = 0; i < 20000; ++i) {
      accepted += logger.try_log(make_record(i)) ? 1U : 0U;
    }
  }
  logger.stop();
  EXPECT_EQ(logger.written(), accepted);
  EXPECT_EQ(logger.pushed() + logger.dropped(), 20000U);
}

TEST(BinaryLogger, ConcurrentProducerKeepsOrderAndContent) {
  TempFile file;
  BinaryLoggerConfig config;
  config.ring_capacity = 256;
  config.batch_records = 64;
  BinaryLogger logger(config);
  logger.start(file.path());
  constexpr std::uint64_t kCount = 100'000;
  std::thread producer([&] {
    for (std::uint64_t i = 0; i < kCount; ++i) {
      while (!logger.try_log(make_record(i))) {
        std::this_thread::yield();
      }
    }
  });
  producer.join();
  logger.stop();
  const ParsedLog log = parse(file.path());
  ASSERT_EQ(log.records.size(), kCount);
  for (std::uint64_t i = 0; i < kCount; ++i) {
    ASSERT_EQ(log.records[i].cycle, i);
    ASSERT_EQ(log.records[i].q[5], static_cast<double>(i) + 0.5);
  }
}

TEST(BinaryLogger, LifecycleErrors) {
  BinaryLogger logger;
  logger.stop();  // never started: no-op
  EXPECT_THROW(logger.start("/nonexistent-dir/x.rcslog"), std::system_error);
  TempFile file;
  logger.start(file.path());
  EXPECT_THROW(logger.start(file.path()), std::logic_error);
  logger.stop();
  logger.stop();
  BinaryLoggerConfig bad;
  bad.ring_capacity = 100;  // not a power of two
  EXPECT_THROW(BinaryLogger{bad}, std::invalid_argument);
}

}  // namespace
