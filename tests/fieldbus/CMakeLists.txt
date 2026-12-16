# M3 fieldbus: process image, cross-process seqlock (incl. the two-thread torn-read stress, run
# under TSan in the tsan preset), ShmDriver and PlantLink. No arm-motion-control needed.
rcs_add_test(rcs_fieldbus_test
  SOURCES process_image_test.cpp shm_seqlock_test.cpp shm_driver_test.cpp
  LIBS rcs::fieldbus rcs::rt
  LABELS fieldbus)
target_include_directories(rcs_fieldbus_test PRIVATE "${PROJECT_SOURCE_DIR}/bench/fieldbus")
