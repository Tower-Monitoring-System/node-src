#pragma once
#include <cstddef>
#include "esp_err.h"
using httpd_handle_t = void*;
struct httpd_req_t { void* user_ctx; size_t content_len; };
enum { HTTP_GET, HTTP_POST };
struct httpd_uri_t {
  const char* uri;
  int method;
  esp_err_t (*handler)(httpd_req_t*);
  void* user_ctx;
};
struct httpd_config_t {
  int max_open_sockets;
  bool lru_purge_enable;
  int recv_wait_timeout, send_wait_timeout;
};
#define HTTPD_DEFAULT_CONFIG() httpd_config_t{}

namespace mock { inline bool httpRunning = false; }
inline esp_err_t httpd_start(httpd_handle_t* handle, const httpd_config_t*) {
  *handle = &mock::httpRunning;
  mock::httpRunning = true;
  return ESP_OK;
}
inline esp_err_t httpd_stop(httpd_handle_t) { mock::httpRunning = false; return ESP_OK; }
inline esp_err_t httpd_register_uri_handler(httpd_handle_t, const httpd_uri_t*) { return ESP_OK; }
inline esp_err_t httpd_resp_set_status(httpd_req_t*, const char*) { return ESP_OK; }
inline esp_err_t httpd_resp_set_type(httpd_req_t*, const char*) { return ESP_OK; }
inline esp_err_t httpd_resp_set_hdr(httpd_req_t*, const char*, const char*) { return ESP_OK; }
inline esp_err_t httpd_resp_sendstr(httpd_req_t*, const char*) { return ESP_OK; }
inline esp_err_t httpd_resp_send(httpd_req_t*, const char*, size_t) { return ESP_OK; }
inline esp_err_t httpd_req_get_hdr_value_str(httpd_req_t*, const char*, char*, size_t) { return ESP_FAIL; }
inline esp_err_t httpd_req_get_url_query_str(httpd_req_t*, char*, size_t) { return ESP_FAIL; }
inline esp_err_t httpd_query_key_value(const char*, const char*, char*, size_t) { return ESP_FAIL; }
