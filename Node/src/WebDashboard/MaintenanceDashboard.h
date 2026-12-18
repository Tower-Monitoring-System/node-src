#ifndef NODE_MAINTENANCE_DASHBOARD_H
#define NODE_MAINTENANCE_DASHBOARD_H

#include <esp_http_server.h>
#include "../Imu/MpuSampler.h"

namespace nodeweb {
class MaintenanceDashboard {
 public:
  MaintenanceDashboard(nodeimu::MpuSampler& sampler, uint16_t nodeId) : sampler_(sampler), nodeId_(nodeId) {}
  bool start(uint32_t now);
  void stop(uint32_t now);
  void service(uint32_t now);
  bool ownsAdc2() const { return radioOn_; }

 private:
  static esp_err_t page(httpd_req_t* request);
  static esp_err_t snapshot(httpd_req_t* request);
  static esp_err_t control(httpd_req_t* request);
  nodeimu::MpuSampler& sampler_;
  uint16_t nodeId_;
  httpd_handle_t server_ = nullptr;
  bool radioOn_ = false;
  bool stopping_ = false;
  uint32_t lastStopAttemptAt_ = 0;

  void attemptStop(uint32_t now);
};
} // namespace nodeweb
#endif
