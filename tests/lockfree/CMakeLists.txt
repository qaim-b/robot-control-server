rcs_add_test(rcs_lockfree_test
  SOURCES spsc_ring_test.cpp seqlock_test.cpp
  LIBS rcs::lockfree rcs::rt
  LABELS lockfree)
target_include_directories(rcs_lockfree_test PRIVATE "${PROJECT_SOURCE_DIR}/bench/lockfree")
