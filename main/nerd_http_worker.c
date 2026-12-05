#include "nerd_http_worker.h"
#include "ethernet_manager.h"

#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"

#define MAX_URL_LEN 160
#define MAX_BODY_LEN 1024
#define QUEUE_LEN 12
#define MAX_POLL_JOBS 8

typedef struct {
    char url[MAX_URL_LEN];
    nerd_http_response_cb_t callback;
    void *ctx;
} http_request_t;

typedef struct {
    bool used;
    char name[32];
    char url[MAX_URL_LEN];
    unsigned interval_ms;
    int64_t next_due_us;
    nerd_http_priority_t priority;
    nerd_http_response_cb_t callback;
    void *ctx;
} poll_job_t;

static const char *TAG = "NERD_HTTP";
static QueueHandle_t high_q;
static QueueHandle_t normal_q;
static TaskHandle_t worker_task;
static poll_job_t jobs[MAX_POLL_JOBS];

static esp_err_t perform_get(const http_request_t *req)
{
    char *body = calloc(1, MAX_BODY_LEN + 1);
    if(!body) return ESP_ERR_NO_MEM;

    esp_http_client_config_t cfg = {
        .url = req->url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 1800,
        .buffer_size = 512,
        .buffer_size_tx = 256,
        .keep_alive_enable = true
    };

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if(!client) {
        free(body);
        return ESP_FAIL;
    }

    esp_err_t err = esp_http_client_open(client, 0);
    int status = 0;
    size_t total = 0;

    if(err == ESP_OK) {
        esp_http_client_fetch_headers(client);

        while(total < MAX_BODY_LEN) {
            int n = esp_http_client_read(
                client,
                body + total,
                MAX_BODY_LEN - total
            );

            if(n < 0) {
                err = ESP_FAIL;
                break;
            }

            if(n == 0) break;
            total += (size_t)n;
        }

        body[total] = '\0';
        status = esp_http_client_get_status_code(client);
    }

    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    if(req->callback) {
        esp_err_t cb_err = req->callback(
            status,
            body,
            total,
            req->ctx
        );
        if(err == ESP_OK) err = cb_err;
    }

    if(err != ESP_OK)
        ESP_LOGW(TAG, "GET failed: %s", req->url);

    free(body);
    return err;
}

static bool queue_get(
    QueueHandle_t queue,
    const char *url,
    nerd_http_response_cb_t cb,
    void *ctx
)
{
    if(!queue || !url) return false;

    http_request_t req = {0};
    strlcpy(req.url, url, sizeof(req.url));
    req.callback = cb;
    req.ctx = ctx;

    return xQueueSend(queue, &req, 0) == pdTRUE;
}

bool nerd_http_worker_submit_get(
    const char *url,
    nerd_http_priority_t priority,
    nerd_http_response_cb_t callback,
    void *ctx
)
{
    QueueHandle_t q =
        priority == NERD_HTTP_PRIORITY_HIGH ? high_q : normal_q;

    bool ok = queue_get(q, url, callback, ctx);

    if(ok && worker_task)
        xTaskNotifyGive(worker_task);

    return ok;
}

esp_err_t nerd_http_worker_register_poll(
    const nerd_http_poll_job_t *job
)
{
    if(!job || !job->url || job->interval_ms == 0)
        return ESP_ERR_INVALID_ARG;

    for(int i = 0; i < MAX_POLL_JOBS; i++) {
        if(!jobs[i].used) {
            jobs[i].used = true;
            strlcpy(jobs[i].name,
                    job->name ? job->name : "poll",
                    sizeof(jobs[i].name));
            strlcpy(jobs[i].url, job->url, sizeof(jobs[i].url));
            jobs[i].interval_ms = job->interval_ms;
            jobs[i].priority = job->priority;
            jobs[i].callback = job->callback;
            jobs[i].ctx = job->ctx;
            jobs[i].next_due_us = esp_timer_get_time();
            return ESP_OK;
        }
    }

    return ESP_ERR_NO_MEM;
}

static void enqueue_due_polls(void)
{
    int64_t now = esp_timer_get_time();

    for(int i = 0; i < MAX_POLL_JOBS; i++) {
        if(!jobs[i].used || now < jobs[i].next_due_us)
            continue;

        nerd_http_worker_submit_get(
            jobs[i].url,
            jobs[i].priority,
            jobs[i].callback,
            jobs[i].ctx
        );

        jobs[i].next_due_us =
            now + ((int64_t)jobs[i].interval_ms * 1000LL);
    }
}

static void worker(void *arg)
{
    (void)arg;
    http_request_t req;

    while(true) {
        if(!ethernet_manager_is_ready()) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(250));
            continue;
        }

        enqueue_due_polls();

        if(xQueueReceive(high_q, &req, 0) == pdTRUE) {
            perform_get(&req);
            continue;
        }

        if(xQueueReceive(normal_q, &req, pdMS_TO_TICKS(50)) == pdTRUE) {
            perform_get(&req);
            continue;
        }
    }
}

esp_err_t nerd_http_worker_start(void)
{
    if(worker_task) return ESP_OK;

    high_q = xQueueCreate(QUEUE_LEN, sizeof(http_request_t));
    normal_q = xQueueCreate(QUEUE_LEN, sizeof(http_request_t));

    if(!high_q || !normal_q)
        return ESP_ERR_NO_MEM;

    if(xTaskCreate(
        worker,
        "nerd_http",
        6144,
        NULL,
        6,
        &worker_task
    ) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Shared HTTP worker started");
    return ESP_OK;
}
