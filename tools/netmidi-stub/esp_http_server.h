#pragma once

#include <sys/types.h>
#include <cstddef>
#include <cstring>
#include <string>
#include <vector>
#include "esp_err.h"

#define HTTPD_RESP_USE_STRLEN -1

enum httpd_method_t { HTTP_GET, HTTP_POST };
enum httpd_err_code_t { HTTPD_400_BAD_REQUEST = 400, HTTPD_500_INTERNAL_SERVER_ERROR = 500 };

struct httpd_req_t {
    const char* uri;
    size_t content_len;
    std::string body;
    size_t consumed = 0;
    int status = 200;
};

typedef void* httpd_handle_t;
typedef bool (*httpd_uri_match_func_t)(const char*, const char*, size_t);

struct httpd_config_t {
    int server_port;
    int max_uri_handlers;
    int max_open_sockets;
    httpd_uri_match_func_t uri_match_fn;
};

#define HTTPD_DEFAULT_CONFIG() httpd_config_t{80, 8, 7, nullptr}

struct httpd_uri_t {
    const char* uri;
    httpd_method_t method;
    esp_err_t (*handler)(httpd_req_t*);
    void* user_ctx;
};

inline httpd_config_t witness_config{};
inline std::vector<httpd_uri_t> witness_uris;

inline bool httpd_uri_match_wildcard(const char* tpl, const char* uri, size_t upto) {
    const size_t len = strlen(tpl);
    if (len > 0 && tpl[len - 1] == '*') return upto >= len - 1 && strncmp(tpl, uri, len - 1) == 0;
    return len == upto && strncmp(tpl, uri, upto) == 0;
}

inline esp_err_t httpd_start(httpd_handle_t* handle, const httpd_config_t* config) {
    witness_config = *config;
    *handle = &witness_config;
    return ESP_OK;
}
inline esp_err_t httpd_stop(httpd_handle_t) { witness_uris.clear(); return ESP_OK; }
inline esp_err_t httpd_register_uri_handler(httpd_handle_t, const httpd_uri_t* uri) {
    witness_uris.push_back(*uri);
    return ESP_OK;
}
inline esp_err_t httpd_resp_send_err(httpd_req_t* req, httpd_err_code_t code, const char*) {
    req->status = code;
    return ESP_OK;
}
inline esp_err_t httpd_resp_set_status(httpd_req_t* req, const char* status) {
    req->status = std::stoi(status);
    return ESP_OK;
}
inline esp_err_t httpd_resp_set_type(httpd_req_t*, const char*) { return ESP_OK; }
inline esp_err_t httpd_resp_send(httpd_req_t*, const char*, ssize_t) { return ESP_OK; }
inline int httpd_req_recv(httpd_req_t* req, char* buf, size_t len) {
    const size_t left = req->body.size() - req->consumed;
    const size_t n = left < len ? left : len;
    memcpy(buf, req->body.data() + req->consumed, n);
    req->consumed += n;
    return (int)n;
}

inline int witness_dispatch(httpd_method_t method, const std::string& uri, const std::string& body) {
    const size_t path_len = strcspn(uri.c_str(), "?#");
    for (const httpd_uri_t& entry : witness_uris) {
        const bool match = witness_config.uri_match_fn
            ? witness_config.uri_match_fn(entry.uri, uri.c_str(), path_len)
            : (strlen(entry.uri) == path_len && strncmp(entry.uri, uri.c_str(), path_len) == 0);
        if (!match || entry.method != method) continue;
        httpd_req_t req{uri.c_str(), body.size(), body};
        entry.handler(&req);
        return req.status;
    }
    return 404;
}
