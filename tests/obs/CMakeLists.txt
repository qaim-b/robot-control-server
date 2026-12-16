rcs_add_test(rcs_obs_test
  SOURCES metrics_test.cpp binary_logger_test.cpp
  LIBS rcs::obs rcs::rt
  LABELS obs unit)

# timing: the live loop must advance every 60 ms and stay Idle (no overrun-storm fault).
rcs_add_test(rcs_metrics_http_test
  SOURCES metrics_http_test.cpp
  LIBS rcs::obs_http rcs::control rcs::rt PkgConfig::HTTPLIB
  LABELS obs http
  SERIAL
  TIMING MetricsHttp.ScrapesALiveControlLoop)
