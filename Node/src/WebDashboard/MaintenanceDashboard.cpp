#include "MaintenanceDashboard.h"
#include "DashboardPage.h"
#include "MaintenanceConfig.h"
#include <Arduino.h>
#include <WiFi.h>
#include <stdio.h>
#include <string.h>

namespace nodeweb {
namespace {
constexpr uint32_t kStopRetryMs = 500;

const char* flag(bool on) { return on ? "true" : "false"; }

void number(char (&out)[24], float value) {
  if (isfinite(value)) snprintf(out, sizeof(out), "%.9g", double(value));
  else strcpy(out, "null");
}

const char* stateName(nodeimu::BaselineState state) {
  static constexpr const char* names[] = {
    "Idle", "Waiting for stability", "Collecting", "Validating", "Saving", "Complete",
    "Motion detected", "Sensor unavailable", "Invalid sample", "Timeout", "Cancelled", "Storage error"
  };
  return names[static_cast<unsigned>(state)];
}

const char* resetName(nodeimu::ResetState state) {
  static constexpr const char* names[] = {"idle", "clearing", "cleared", "error"};
  return names[static_cast<unsigned>(state)];
}

esp_err_t reply(httpd_req_t* request, const char* status, const char* json) {
  httpd_resp_set_status(request, status);
  httpd_resp_set_type(request, "application/json");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  return httpd_resp_sendstr(request, json);
}
} // namespace

bool MaintenanceDashboard::start(uint32_t now) {
  if (radioOn_ || stopping_) return false;
  char ssid[32];
  snprintf(ssid, sizeof(ssid), "%s-%02u", kApSsidPrefix, unsigned(nodeId_));
  const IPAddress ip(192, 168, 4, 1);
  WiFi.persistent(false);
  radioOn_ = true;
  if (!WiFi.mode(WIFI_AP) || !WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0)) ||
      !WiFi.softAP(ssid, kApPassword, 1, false, 2)) {
    stop(now);
    Serial.println("[WEB] AP start failed");
    return false;
  }

  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.max_open_sockets = 3;
  config.lru_purge_enable = true;
  config.recv_wait_timeout = 1;
  config.send_wait_timeout = 1;
  if (httpd_start(&server_, &config) != ESP_OK) {
    stop(now);
    Serial.println("[WEB] HTTP start failed");
    return false;
  }
  httpd_uri_t routes[3]{};
  routes[0].uri = "/"; routes[0].method = HTTP_GET; routes[0].handler = page;
  routes[1].uri = "/api/snapshot"; routes[1].method = HTTP_GET; routes[1].handler = snapshot;
  routes[2].uri = "/api/control"; routes[2].method = HTTP_POST; routes[2].handler = control;
  for (auto& route : routes) {
    route.user_ctx = this;
    if (httpd_register_uri_handler(server_, &route) != ESP_OK) {
      stop(now);
      Serial.println("[WEB] HTTP route registration failed");
      return false;
    }
  }
  sampler_.setMaintenance(true);
  Serial.printf("[WEB] %s | http://192.168.4.1\n", ssid);
  return true;
}

void MaintenanceDashboard::stop(uint32_t now) {
  sampler_.setMaintenance(false);
  stopping_ = true;
  attemptStop(now);
  if (stopping_) Serial.println("[WEB] Shutdown pending; retrying");
}

void MaintenanceDashboard::service(uint32_t now) {
  if (stopping_ && now - lastStopAttemptAt_ >= kStopRetryMs) attemptStop(now);
}

void MaintenanceDashboard::attemptStop(uint32_t now) {
  lastStopAttemptAt_ = now;
  if (server_ && httpd_stop(server_) == ESP_OK) server_ = nullptr;

  // Request full shutdown once per attempt. Clearing the AP configuration
  // separately neither releases ADC2 nor proves that Wi-Fi has stopped.
  if (radioOn_ && WiFi.mode(WIFI_OFF) && WiFi.getMode() == WIFI_OFF) {
    radioOn_ = false;
    Serial.println("[WEB] AP off; ADC2 released");
  }
  stopping_ = radioOn_ || server_;
}

esp_err_t MaintenanceDashboard::page(httpd_req_t* request) {
  httpd_resp_set_type(request, "text/html; charset=utf-8");
  httpd_resp_set_hdr(request, "Content-Security-Policy",
                     "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  return httpd_resp_send(request, kDashboardPage, sizeof(kDashboardPage) - 1);
}

esp_err_t MaintenanceDashboard::snapshot(httpd_req_t* request) {
  auto& dashboard = *static_cast<MaintenanceDashboard*>(request->user_ctx);
  nodeimu::Snapshot s;
  const bool fresh = dashboard.sampler_.snapshot(s);
  const bool ready = fresh && s.connected && s.measurementsReady();
  const bool valid = fresh && s.connected && s.inclination.valid();
  const auto& b = s.baseline;
  char x[24], y[24], z[24], bx[24], by[24], bz[24];
  number(x, valid ? s.inclination.absolute.roll : NAN);
  number(y, valid ? nodeimu::legacyPitch(s.inclination) : NAN);
  number(z, valid ? s.inclination.absolute.tilt : NAN);
  const bool confirmed = fresh && b.confirmed;
  number(bx, confirmed ? b.saved.angles.roll : NAN);
  number(by, confirmed ? b.saved.angles.pitch : NAN);
  number(bz, confirmed ? b.saved.angles.tilt : NAN);
  char body[720];
  const int n = snprintf(body, sizeof(body),
    "{\"fresh\":%s,\"connected\":%s,\"seq\":%lu,\"timeUs\":%lld,\"live\":[%s,%s,%s],"
    "\"ready\":%s,\"controlRevision\":%lu,\"reset\":\"%s\",\"canReset\":%s,\"canCancel\":%s,\"gyroSaveFailed\":%s,\"calibrationCancelled\":%s,"
    "\"calibrating\":%s,\"gyro\":%s,\"calibrationTimedOut\":%s,\"canCalibrate\":%s,\"canBaseline\":%s,"
    "\"baseline\":{\"state\":\"%s\",\"active\":%s,\"confirmed\":%s,\"savedSamples\":%lu,"
    "\"collected\":%lu,\"target\":%lu,\"angles\":[%s,%s,%s]}}",
    flag(fresh), flag(fresh && s.connected), static_cast<unsigned long>(s.sequence),
    static_cast<long long>(s.timeUs), x, y, z, flag(ready), static_cast<unsigned long>(s.controlRevision),
    resetName(s.reset), flag(fresh && s.canReset), flag(fresh && s.canCancel()), flag(s.gyroSaveFailed),
    flag(s.calibration == imu::CalibrationState::Cancelled),
    flag(fresh && s.calibrating), flag(fresh && s.gyroConfirmed),
    flag(s.calibration == imu::CalibrationState::Timeout), flag(fresh && s.canCalibrate),
    flag(fresh && s.canStartBaseline()), stateName(b.state),
    flag(fresh && b.active()), flag(confirmed), static_cast<unsigned long>(confirmed ? b.saved.samples : 0),
    static_cast<unsigned long>(confirmed ? b.saved.samples : fresh && b.active() ? b.collected : 0),
    static_cast<unsigned long>(b.target), bx, by, bz);
  if (n < 0 || static_cast<size_t>(n) >= sizeof(body)) return reply(request, "500 Internal Server Error", "{}");
  return reply(request, "200 OK", body);
}

esp_err_t MaintenanceDashboard::control(httpd_req_t* request) {
  char key[8];
  if (request->content_len != 0 ||
      httpd_req_get_hdr_value_str(request, "X-Monitor-Control", key, sizeof(key)) != ESP_OK || strcmp(key, "1"))
    return reply(request, "403 Forbidden", "{\"message\":\"Control request rejected\"}");
  char query[40], action[16];
  if (httpd_req_get_url_query_str(request, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "action", action, sizeof(action)) != ESP_OK)
    return reply(request, "400 Bad Request", "{\"message\":\"Unknown action\"}");
  using nodeimu::MaintenanceCommand;
  MaintenanceCommand command;
  if (!strcmp(action, "calibrate")) command = MaintenanceCommand::Calibrate;
  else if (!strcmp(action, "baseline")) command = MaintenanceCommand::Baseline;
  else if (!strcmp(action, "cancel")) command = MaintenanceCommand::Cancel;
  else if (!strcmp(action, "reset")) command = MaintenanceCommand::Reset;
  else return reply(request, "400 Bad Request", "{\"message\":\"Unknown action\"}");
  auto& dashboard = *static_cast<MaintenanceDashboard*>(request->user_ctx);
  if (!dashboard.sampler_.requestMaintenance(command))
    return reply(request, "409 Conflict", "{\"message\":\"Sensor unavailable, unsettled, or busy\"}");
  return reply(request, "202 Accepted", "{\"message\":\"Request queued\"}");
}
} // namespace nodeweb
