
/*
 *   Source [web.c]
 */

#include "web.h"
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "secrets.h"

#define MAX_CLIENTS 7

static httpd_handle_t server;

static void      on_network_event(void *arg, esp_event_base_t base, int32_t id, void *data);
static void      wifi_init(void);
static esp_err_t receive_and_ignore_frame(httpd_req_t *request);
static void      send_to_clients_and_free(void *text);

/*
 *   Public API
 */

void WEB_Init(void)
{
	wifi_init();

	httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
	cfg.max_open_sockets = MAX_CLIENTS;
	ESP_ERROR_CHECK(httpd_start(&server, &cfg));

	httpd_uri_t ws_uri = {
		.uri          = "/ws",
		.method       = HTTP_GET,
		.handler      = receive_and_ignore_frame,
		.is_websocket = true,
	};

	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &ws_uri));
}

void WEB_BroadcastText(const char *text)
{
	char *text_copy = strdup(text);
	bool out_of_memory = text_copy == NULL;
	if (out_of_memory)
		return;

	bool send_is_queued = httpd_queue_work(server, send_to_clients_and_free, text_copy) == ESP_OK;
	if (!send_is_queued)
		free(text_copy);
}

/*
 *   Internal Methods
 */

static void on_network_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	bool wifi_started      = base == WIFI_EVENT && id == WIFI_EVENT_STA_START;
	bool wifi_disconnected = base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED;
	bool ip_assigned       = base == IP_EVENT && id == IP_EVENT_STA_GOT_IP;

	if (wifi_started || wifi_disconnected) {
		esp_wifi_connect();
	}
	else if (ip_assigned) {
		ip_event_got_ip_t *event = data;
		printf("WiFi connected - IP: " IPSTR "\n", IP2STR(&event->ip_info.ip));
	}
}

static void wifi_init(void)
{
	esp_err_t nvs_status = nvs_flash_init();
	bool nvs_needs_erase = nvs_status == ESP_ERR_NVS_NO_FREE_PAGES || nvs_status == ESP_ERR_NVS_NEW_VERSION_FOUND;
	if (nvs_needs_erase) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		nvs_status = nvs_flash_init();
	}

	ESP_ERROR_CHECK(nvs_status);
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	esp_netif_create_default_wifi_sta();

	wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_network_event, NULL));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_network_event, NULL));

	wifi_config_t wifi_cfg = {
		.sta = { .ssid = WIFI_SSID, .password = WIFI_PASSWORD },
	};

	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
	ESP_ERROR_CHECK(esp_wifi_start());
}

static esp_err_t receive_and_ignore_frame(httpd_req_t *request)
{
	uint8_t ignored_data[32] = {};
	httpd_ws_frame_t ignored_frame = { .payload = ignored_data };
	return httpd_ws_recv_frame(request, &ignored_frame, sizeof(ignored_data));
}

static void send_to_clients_and_free(void *text)
{
	httpd_ws_frame_t frame = {
		.type    = HTTPD_WS_TYPE_TEXT,
		.payload = text,
		.len     = strlen(text),
	};

	int client_sockets[MAX_CLIENTS];
	size_t client_count = MAX_CLIENTS;
	bool clients_listed = httpd_get_client_list(server, &client_count, client_sockets) == ESP_OK;
	if (clients_listed) {
		for (size_t i = 0; i < client_count; i++) {
			bool is_websocket = httpd_ws_get_fd_info(server, client_sockets[i]) == HTTPD_WS_CLIENT_WEBSOCKET;
			if (is_websocket) {
				httpd_ws_send_frame_async(server, client_sockets[i], &frame);
			}
		}
	}

	free(text);
}

