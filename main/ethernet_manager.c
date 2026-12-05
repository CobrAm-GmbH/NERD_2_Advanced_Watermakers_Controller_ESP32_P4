#include "ethernet_manager.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_eth.h"

#include "lwip/ip4_addr.h"
#include "ethernet_init.h"

static const char *TAG = "NERD_ETH";

static bool eth_ready = false;
static esp_eth_handle_t *eth_handles = NULL;
static uint8_t eth_count = 0;
static esp_netif_t *eth_netif = NULL;

static void eth_event_handler(
    void *arg,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data
)
{
    (void)arg;
    (void)event_data;

    if(event_base != ETH_EVENT)
        return;

    switch(event_id) {
        case ETHERNET_EVENT_CONNECTED:
            eth_ready = true;
            ESP_LOGI(TAG, "Ethernet link connected");
            break;

        case ETHERNET_EVENT_DISCONNECTED:
        case ETHERNET_EVENT_STOP:
            eth_ready = false;
            ESP_LOGW(TAG, "Ethernet not ready");
            break;

        case ETHERNET_EVENT_START:
            ESP_LOGI(TAG, "Ethernet started");
            break;

        default:
            break;
    }
}

static void set_static_ip(esp_netif_t *netif)
{
    esp_netif_ip_info_t ip_info;

    IP4_ADDR(&ip_info.ip, 192, 168, 0, 80);
    IP4_ADDR(&ip_info.gw, 192, 168, 0, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

    esp_err_t err = esp_netif_dhcpc_stop(netif);
    if(err != ESP_OK &&
       err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
        ESP_ERROR_CHECK(err);
    }

    ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip_info));

    ESP_LOGI(TAG, "Static IP configured: " IPSTR, IP2STR(&ip_info.ip));
}

void ethernet_manager_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());

    esp_err_t loop_err = esp_event_loop_create_default();
    if(loop_err != ESP_OK && loop_err != ESP_ERR_INVALID_STATE)
        ESP_ERROR_CHECK(loop_err);

    ESP_ERROR_CHECK(esp_event_handler_register(
        ETH_EVENT,
        ESP_EVENT_ANY_ID,
        eth_event_handler,
        NULL
    ));

    ESP_ERROR_CHECK(example_eth_init(&eth_handles, &eth_count));

    if(eth_count < 1) {
        ESP_LOGE(TAG, "No Ethernet interface found");
        return;
    }

    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_ETH();
    eth_netif = esp_netif_new(&cfg);
    ESP_ERROR_CHECK(eth_netif == NULL ? ESP_FAIL : ESP_OK);

    ESP_ERROR_CHECK(esp_netif_attach(
        eth_netif,
        esp_eth_new_netif_glue(eth_handles[0])
    ));

    set_static_ip(eth_netif);
    ESP_ERROR_CHECK(esp_eth_start(eth_handles[0]));

    ESP_LOGI(TAG, "Waiting for Ethernet link");
}

bool ethernet_manager_is_ready(void)
{
    return eth_ready;
}
