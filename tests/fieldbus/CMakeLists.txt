# M3 fieldbus: process image, cross-process seqlock (incl. the two-thread torn-read stress, run
# under TSan in the tsan preset), ShmDriver and PlantLink. No arm-motion-control needed.
# timing: a second writer is refused only if the first one, a thread writing every 1 ms, is seen
# writing within the 50 ms writer check; a scheduling stall of 50 ms lets the second one in.
rcs_add_test(rcs_fieldbus_test
  SOURCES process_image_test.cpp shm_seqlock_test.cpp shm_driver_test.cpp
  LIBS rcs::fieldbus rcs::rt
  LABELS fieldbus
  TIMING FieldbusLink.ASecondServerIsRefusedWhileTheFirstIsWriting
         FieldbusLink.ASecondPlantIsRefusedWhileTheFirstIsWriting)
target_include_directories(rcs_fieldbus_test PRIVATE "${PROJECT_SOURCE_DIR}/bench/fieldbus")
