#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

typedef enum {
    NERD_HTTP_PRIORITY_NORMAL = 0,
    NERD_HTTP_PRIORITY_HIGH   = 1
} nerd_http_priority_t;

typedef esp_err_t (*nerd_http_response_cb_t)(
    int http_status,
    const char *body,
    size_t body_len,
    void *ctx
);

typedef struct {
    const char *name;
    const char *url;
    unsigned interval_ms;
    nerd_http_priority_t priority;
    nerd_http_response_cb_t callback;
    void *ctx;
} nerd_http_poll_job_t;

esp_err_t nerd_http_worker_start(void);

bool nerd_http_worker_submit_get(
    const char *url,
    nerd_http_priority_t priority,
    nerd_http_response_cb_t callback,
    void *ctx
);

esp_err_t nerd_http_worker_register_poll(
    const nerd_http_poll_job_t *job
);
