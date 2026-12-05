// NERD S3 Sensor Node 2 - ESP-IDF 5.5.4
// W5500 LAN + HTTP API + sensor acquisition + DS18B20 temperature bus

#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_eth_mac_spi.h"
#include "esp_http_server.h"

#include "onewire_bus.h"
#include "ds18b20.h"

#include "lwip/ip4_addr.h"

// -------------------- Node identity --------------------

#define NODE_NAME          "nerd-s3-sensor-node-2"
#define NODE_TYPE          "sensor"

// -------------------- W5500 Ethernet pins --------------------

#define W5500_MISO_PIN     12
#define W5500_MOSI_PIN     11
#define W5500_SCLK_PIN     13
#define W5500_CS_PIN       14
#define W5500_RST_PIN      9
#define W5500_INT_PIN      10
#define W5500_SPI_HOST     SPI2_HOST

// -------------------- Existing sensor pins --------------------

#define FLOW_PIN           39
#define TDS_ADC_PIN        16
#define PRESSURE_ADC_PIN   2

// -------------------- DS18B20 / OneWire temperature bus --------------------

#define ONEWIRE_GPIO             38
#define DS18B20_MAX_SENSORS      5
#define DS18B20_PULLUP_OHMS      4700
#define DS18B20_MAX_CONSECUTIVE_ERRORS 5

typedef struct {
    const char *name;
    float celsius;
    bool valid;
    uint8_t consecutive_errors;
} temperature_sensor_t;

static temperature_sensor_t temperatures[DS18B20_MAX_SENSORS] = {
    { "feed_water_temp", 0.0f, false, 0 },
    { "hp_pump_temp",   0.0f, false, 0 },
    { "feed_pump_temp", 0.0f, false, 0 },
    { "hp_relay_temp",  0.0f, false, 0 },
    { "relays_box_temp",0.0f, false, 0 }
};

static onewire_bus_handle_t temperature_bus = NULL;

static ds18b20_device_handle_t
    ds18b20_devices[DS18B20_MAX_SENSORS] = { NULL };

static onewire_device_address_t
    ds18b20_addresses[DS18B20_MAX_SENSORS] = { 0 };

static int ds18b20_device_count = 0;

static const char *TAG = "NERD_SENSOR_2";

static bool eth_ready = false;

static float flow_hz = 0.0f;
static volatile uint32_t flow_pulse_count = 0;
static uint32_t flow_last_count = 0;

static float tds_voltage = 0.0f;
static adc_oneshot_unit_handle_t adc2_handle;

static float pressure_voltage = 0.0f;
static adc_oneshot_unit_handle_t adc1_handle;

// -------------------- Flow input --------------------

static void IRAM_ATTR flow_isr_handler(void *arg)
{
    flow_pulse_count++;
}

static void init_flow_input(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << FLOW_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };

    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_ERROR_CHECK(gpio_isr_handler_add(FLOW_PIN, flow_isr_handler, NULL));

    ESP_LOGI(TAG, "Flow input started on GPIO%d", FLOW_PIN);
}

static void update_flow_hz(void)
{
    uint32_t current_count = flow_pulse_count;
    uint32_t delta = current_count - flow_last_count;

    flow_last_count = current_count;
    flow_hz = (float)delta;
}

// -------------------- TDS ADC --------------------

static void init_tds_adc(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_2,
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc2_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_5, &config));

    ESP_LOGI(TAG, "TDS ADC started on GPIO%d", TDS_ADC_PIN);
}

static void update_tds_voltage(void)
{
    int raw_sum = 0;

    for(int i = 0; i < 32; i++) {
        int raw = 0;
        adc_oneshot_read(adc2_handle, ADC_CHANNEL_5, &raw);
        raw_sum += raw;
    }

    float raw_avg = raw_sum / 32.0f;
    tds_voltage = (raw_avg / 4095.0f) * 3.3f;
}

// -------------------- Pressure ADC --------------------

static void init_pressure_adc(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_1, &config));

    ESP_LOGI(TAG, "Pressure ADC started on GPIO%d", PRESSURE_ADC_PIN);
}

static void update_pressure_voltage(void)
{
    int raw_sum = 0;

    for(int i = 0; i < 32; i++) {
        int raw = 0;
        adc_oneshot_read(adc1_handle, ADC_CHANNEL_1, &raw);
        raw_sum += raw;
    }

    float raw_avg = raw_sum / 32.0f;
    pressure_voltage = (raw_avg / 4095.0f) * 3.3f;
}

// -------------------- DS18B20 temperature bus --------------------

static void init_temperature_bus(void)
{
    onewire_bus_config_t bus_config = {
        .bus_gpio_num = ONEWIRE_GPIO,
        .flags = {
            /*
             * External 4.7 kOhm pull-up is installed between
             * DATA and 3.3 V.
             */
            .en_pull_up = false,
        }
    };

    onewire_bus_rmt_config_t rmt_config = {
        /*
         * 1 byte ROM command
         * + 8 byte ROM address
         * + 1 byte device command
         */
        .max_rx_bytes = 10,
    };

    ESP_ERROR_CHECK(
        onewire_new_bus_rmt(
            &bus_config,
            &rmt_config,
            &temperature_bus
        )
    );

    ESP_LOGI(
        TAG,
        "DS18B20 OneWire bus installed on GPIO%d, external pull-up %d ohm",
        ONEWIRE_GPIO,
        DS18B20_PULLUP_OHMS
    );

    onewire_device_iter_handle_t iter = NULL;
    onewire_device_t next_device;
    esp_err_t search_result = ESP_OK;

    ESP_ERROR_CHECK(
        onewire_new_device_iter(
            temperature_bus,
            &iter
        )
    );

    ESP_LOGI(TAG, "Searching DS18B20 devices...");

    do {
        search_result =
            onewire_device_iter_get_next(
                iter,
                &next_device
            );

        if(search_result == ESP_OK) {
            if(ds18b20_device_count >= DS18B20_MAX_SENSORS) {
                ESP_LOGW(
                    TAG,
                    "Maximum number of DS18B20 devices reached: %d",
                    DS18B20_MAX_SENSORS
                );
                break;
            }

            ds18b20_config_t ds_config = { 0 };

            esp_err_t err =
                ds18b20_new_device_from_enumeration(
                    &next_device,
                    &ds_config,
                    &ds18b20_devices[ds18b20_device_count]
                );

            if(err == ESP_OK) {
                ESP_ERROR_CHECK(
                    ds18b20_get_device_address(
                        ds18b20_devices[ds18b20_device_count],
                        &ds18b20_addresses[ds18b20_device_count]
                    )
                );

                ESP_LOGI(
                    TAG,
                    "DS18B20[%d] ROM=%016llX -> %s",
                    ds18b20_device_count,
                    (unsigned long long)
                        ds18b20_addresses[ds18b20_device_count],
                    temperatures[ds18b20_device_count].name
                );

                ds18b20_device_count++;
            } else {
                ESP_LOGW(
                    TAG,
                    "Unknown OneWire device ROM=%016llX",
                    (unsigned long long)next_device.address
                );
            }
        }

    } while(search_result != ESP_ERR_NOT_FOUND);

    ESP_ERROR_CHECK(
        onewire_del_device_iter(iter)
    );

    ESP_LOGI(
        TAG,
        "DS18B20 search completed: %d device(s) found",
        ds18b20_device_count
    );

    if(ds18b20_device_count != DS18B20_MAX_SENSORS) {
        ESP_LOGW(
            TAG,
            "Expected %d DS18B20 sensors but found %d",
            DS18B20_MAX_SENSORS,
            ds18b20_device_count
        );
    }
}

static void temperature_register_failure(int index, const char *reason)
{
    if(index < 0 || index >= DS18B20_MAX_SENSORS)
        return;

    if(temperatures[index].consecutive_errors < 255)
        temperatures[index].consecutive_errors++;

    /*
     * Keep the last good value during short OneWire disturbances.
     * Only mark the sensor invalid after several consecutive failures.
     */
    if(temperatures[index].consecutive_errors >=
       DS18B20_MAX_CONSECUTIVE_ERRORS) {
        temperatures[index].valid = false;
    }

    ESP_LOGW(
        TAG,
        "TEMP[%d] %s read failed (%s), error %u/%u, valid=%s",
        index,
        temperatures[index].name,
        reason ? reason : "unknown",
        (unsigned)temperatures[index].consecutive_errors,
        (unsigned)DS18B20_MAX_CONSECUTIVE_ERRORS,
        temperatures[index].valid ? "true" : "false"
    );
}

static void update_temperature_sensors(void)
{
    if(temperature_bus == NULL ||
       ds18b20_device_count <= 0) {
        return;
    }

    /*
     * Do not clear all valid flags at the beginning of the cycle.
     *
     * The HTTP server runs concurrently and may serve /status while the
     * OneWire conversion is in progress. Clearing the flags here made all
     * five temperatures briefly appear invalid and caused the P4 display
     * to alternate between the value and "--- °C".
     */
    esp_err_t err =
        ds18b20_trigger_temperature_conversion_for_all(
            temperature_bus
        );

    if(err != ESP_OK) {
        ESP_LOGW(
            TAG,
            "DS18B20 conversion failed: %s",
            esp_err_to_name(err)
        );

        for(int i = 0;
            i < ds18b20_device_count &&
            i < DS18B20_MAX_SENSORS;
            i++) {
            temperature_register_failure(
                i,
                esp_err_to_name(err)
            );
        }

        return;
    }

    for(int i = 0;
        i < ds18b20_device_count &&
        i < DS18B20_MAX_SENSORS;
        i++) {

        float temperature_c = 0.0f;

        err = ds18b20_get_temperature(
            ds18b20_devices[i],
            &temperature_c
        );

        if(err == ESP_OK &&
           temperature_c >= -55.0f &&
           temperature_c <= 125.0f) {

            temperatures[i].celsius = temperature_c;
            temperatures[i].valid = true;
            temperatures[i].consecutive_errors = 0;

            ESP_LOGI(
                TAG,
                "TEMP[%d] %s ROM=%016llX -> %.2f C",
                i,
                temperatures[i].name,
                (unsigned long long)ds18b20_addresses[i],
                temperature_c
            );

        } else {
            temperature_register_failure(
                i,
                err == ESP_OK
                    ? "out of range"
                    : esp_err_to_name(err)
            );
        }
    }
}

// -------------------- HTTP API --------------------

static esp_err_t send_status(httpd_req_t *req)
{
    char json[1536];

    snprintf(json, sizeof(json),
        "{"
        "\"node\":\"%s\","
        "\"type\":\"%s\","
        "\"ok\":true,"
        "\"eth\":%s,"
        "\"ip\":\"192.168.0.81\","
        "\"flow_hz\":%.2f,"
        "\"tds_voltage\":%.3f,"
        "\"pressure_voltage\":%.3f,"
        "\"temperatures\":["
            "{\"name\":\"%s\",\"c\":%.2f,\"valid\":%s},"
            "{\"name\":\"%s\",\"c\":%.2f,\"valid\":%s},"
            "{\"name\":\"%s\",\"c\":%.2f,\"valid\":%s},"
            "{\"name\":\"%s\",\"c\":%.2f,\"valid\":%s},"
            "{\"name\":\"%s\",\"c\":%.2f,\"valid\":%s}"
        "]"
        "}",
        NODE_NAME,
        NODE_TYPE,
        eth_ready ? "true" : "false",
        flow_hz,
        tds_voltage,
        pressure_voltage,

        temperatures[0].name, temperatures[0].celsius, temperatures[0].valid ? "true" : "false",
        temperatures[1].name, temperatures[1].celsius, temperatures[1].valid ? "true" : "false",
        temperatures[2].name, temperatures[2].celsius, temperatures[2].valid ? "true" : "false",
        temperatures[3].name, temperatures[3].celsius, temperatures[3].valid ? "true" : "false",
        temperatures[4].name, temperatures[4].celsius, temperatures[4].valid ? "true" : "false"
    );

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    return send_status(req);
}

static void start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_uri_handlers = 4;

    httpd_handle_t server = NULL;

    ESP_ERROR_CHECK(httpd_start(&server, &config));

    httpd_uri_t status_uri = {
        .uri = "/status",
        .method = HTTP_GET,
        .handler = status_handler,
        .user_ctx = NULL
    };

    httpd_register_uri_handler(server, &status_uri);

    ESP_LOGI(TAG, "HTTP server started on port 80");
}

// -------------------- Ethernet --------------------

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    if(event_id == ETHERNET_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "Ethernet connected");
    } else if(event_id == ETHERNET_EVENT_DISCONNECTED) {
        ESP_LOGI(TAG, "Ethernet disconnected");
        eth_ready = false;
    } else if(event_id == ETHERNET_EVENT_START) {
        ESP_LOGI(TAG, "Ethernet started");
    } else if(event_id == ETHERNET_EVENT_STOP) {
        ESP_LOGI(TAG, "Ethernet stopped");
        eth_ready = false;
    }
}

static void got_ip_event_handler(void *arg, esp_event_base_t event_base,
                                 int32_t event_id, void *event_data)
{
    ip_event_got_ip_t *event = (ip_event_got_ip_t *) event_data;
    eth_ready = true;

    ESP_LOGI(TAG, "Ethernet got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    ESP_LOGI(TAG, "Test: http://" IPSTR "/status", IP2STR(&event->ip_info.ip));
}

static void init_w5500_ethernet(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);

    spi_bus_config_t buscfg = {
        .miso_io_num = W5500_MISO_PIN,
        .mosi_io_num = W5500_MOSI_PIN,
        .sclk_io_num = W5500_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(W5500_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .mode = 0,
        .clock_speed_hz = 20 * 1000 * 1000,
        .spics_io_num = W5500_CS_PIN,
        .queue_size = 20,
    };

    eth_w5500_config_t w5500_config =
        ETH_W5500_DEFAULT_CONFIG(W5500_SPI_HOST, &devcfg);

    w5500_config.int_gpio_num = W5500_INT_PIN;

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.reset_gpio_num = W5500_RST_PIN;

    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&w5500_config, &mac_config);
    esp_eth_phy_t *phy = esp_eth_phy_new_w5500(&phy_config);

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);

    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));

    // Unique MAC address for Sensor Node 2
    uint8_t mac_addr[6] = {0x02, 0x23, 0x45, 0x67, 0x89, 0x81};
    ESP_ERROR_CHECK(esp_eth_ioctl(eth_handle, ETH_CMD_S_MAC_ADDR, mac_addr));

    ESP_ERROR_CHECK(esp_netif_attach(
        eth_netif,
        esp_eth_new_netif_glue(eth_handle)));

    // Static IP: 192.168.0.81
    esp_netif_ip_info_t ip_info;

    IP4_ADDR(&ip_info.ip,      192, 168, 0, 81);
    IP4_ADDR(&ip_info.gw,      192, 168, 0, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(eth_netif));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(eth_netif, &ip_info));

    ESP_LOGI(TAG, "Static IP configured: " IPSTR, IP2STR(&ip_info.ip));

    ESP_ERROR_CHECK(esp_event_handler_register(
        ETH_EVENT,
        ESP_EVENT_ANY_ID,
        &eth_event_handler,
        NULL));

    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT,
        IP_EVENT_ETH_GOT_IP,
        &got_ip_event_handler,
        NULL));

    ESP_ERROR_CHECK(esp_eth_start(eth_handle));
}

// -------------------- Main --------------------

void app_main(void)
{
    printf("\nNERD S3 SENSOR NODE 2 - LAN HTTP SENSOR + TEMP BUS\n");

    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    init_flow_input();
    init_tds_adc();
    init_pressure_adc();
    init_temperature_bus();

    init_w5500_ethernet();
    start_http_server();

    while(1) {
        update_flow_hz();
        update_tds_voltage();
        update_pressure_voltage();
        update_temperature_sensors();

        ESP_LOGI(TAG,
                 "alive node=%s eth=%s flow_hz=%.2f tds_voltage=%.3f pressure_voltage=%.3f temp_bus_gpio=%d",
                 NODE_NAME,
                 eth_ready ? "true" : "false",
                 flow_hz,
                 tds_voltage,
                 pressure_voltage,
                 ONEWIRE_GPIO);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
