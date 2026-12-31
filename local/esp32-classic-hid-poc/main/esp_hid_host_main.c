/*
 * Magic Trackpad bridge for the classic ESP32: connects over Bluetooth Classic, switches the trackpad to
 * multitouch mode and copies its touch reports to HubBLE over UART, unchanged.
 *
 * Bluedroid's HID host is used directly: the touch report (0x31) is not in the trackpad's report descriptor,
 * so the esp_hid component would drop it.
 */
#include <string.h>

#include "driver/uart.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_hidh_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "trackpad";

#define CLASSIC_UART_PORT UART_NUM_2
#define CLASSIC_UART_TX_GPIO 17
#define CLASSIC_UART_BAUD 921600
#define CLASSIC_PACKET_START 0xA5

#define REPORT_TOUCH 0x31
/* Two reports packed into one transfer: 0xF7, length of the first, first, second. */
#define REPORT_DOUBLE 0xF7
#define TOUCH_HEADER_LEN 4
#define TOUCH_LEN 9
#define TOUCH_REPORT_MAX (TOUCH_HEADER_LEN + 15 * TOUCH_LEN)

#define RETRY_MS 10000
#define INQUIRY_LENGTH 7 /* x 1.28 s */
/* Raw reports logged after each connection, to check the layout on hardware. */
#define LOGGED_REPORTS 20

static volatile bool s_connected;
static int s_logged;

/* Called from the Bluetooth task only, so frames never interleave. */
static void uart_send(const uint8_t *report, uint8_t len)
{
    uint8_t head[2] = {CLASSIC_PACKET_START, len};
    uint8_t crc = len;
    for (int i = 0; i < len; i++) {
        crc ^= report[i];
    }
    uart_write_bytes(CLASSIC_UART_PORT, head, sizeof(head));
    uart_write_bytes(CLASSIC_UART_PORT, report, len);
    uart_write_bytes(CLASSIC_UART_PORT, &crc, 1);
}

static void forward(const uint8_t *data, size_t len)
{
    if (len >= 2 && data[0] == REPORT_DOUBLE) {
        size_t first = data[1];
        if (first <= len - 2) {
            forward(data + 2, first);
            forward(data + 2 + first, len - 2 - first);
        }
        return;
    }
    if (len < TOUCH_HEADER_LEN || len > TOUCH_REPORT_MAX || data[0] != REPORT_TOUCH ||
        (len - TOUCH_HEADER_LEN) % TOUCH_LEN != 0) {
        return;
    }
    uart_send(data, (uint8_t)len);
}

static void hid_cb(esp_hidh_cb_event_t event, esp_hidh_cb_param_t *param)
{
    switch (event) {
    case ESP_HIDH_OPEN_EVT:
        if (param->open.status == ESP_HIDH_OK && param->open.conn_status == ESP_HIDH_CONN_STATE_CONNECTED) {
            static uint8_t multitouch[] = {0xF1, 0x02, 0x01};
            ESP_LOGI(TAG, "connected");
            s_connected = true;
            s_logged = 0;
            esp_bt_hid_host_set_report(param->open.bd_addr, ESP_HIDH_REPORT_TYPE_FEATURE, multitouch,
                                       sizeof(multitouch));
        }
        break;
    case ESP_HIDH_SET_RPT_EVT:
        ESP_LOGI(TAG, "multitouch enable status %d", param->set_rpt.status);
        break;
    case ESP_HIDH_DATA_IND_EVT:
        if (param->data_ind.status == ESP_HIDH_OK && param->data_ind.data) {
            if (s_logged < LOGGED_REPORTS) {
                s_logged++;
                ESP_LOG_BUFFER_HEX(TAG, param->data_ind.data, param->data_ind.len);
            }
            forward(param->data_ind.data, param->data_ind.len);
        }
        break;
    case ESP_HIDH_CLOSE_EVT:
        if (param->close.conn_status == ESP_HIDH_CONN_STATE_DISCONNECTED) {
            /* No fingers, no click: nothing stays held on the host. */
            static const uint8_t release[TOUCH_HEADER_LEN] = {REPORT_TOUCH};
            ESP_LOGI(TAG, "disconnected");
            s_connected = false;
            uart_send(release, sizeof(release));
        }
        break;
    default:
        break;
    }
}

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        for (int i = 0; i < param->disc_res.num_prop; i++) {
            esp_bt_gap_dev_prop_t *prop = &param->disc_res.prop[i];
            const uint8_t *name = NULL;
            uint8_t len = 0;
            if (prop->type == ESP_BT_GAP_DEV_PROP_BDNAME) {
                name = prop->val;
                len = strnlen(prop->val, prop->len);
            } else if (prop->type == ESP_BT_GAP_DEV_PROP_EIR) {
                name = esp_bt_gap_resolve_eir_data(prop->val, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &len);
            }
            if (name && len == strlen(CONFIG_EXAMPLE_PEER_DEVICE_NAME) &&
                memcmp(name, CONFIG_EXAMPLE_PEER_DEVICE_NAME, len) == 0) {
                esp_bt_gap_cancel_discovery();
                esp_bt_hid_host_connect(param->disc_res.bda);
                break;
            }
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;
    }
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "authentication status %d", param->auth_cmpl.stat);
        /* The trackpad was paired elsewhere since: forget the stale key so it can be paired again. */
        if (param->auth_cmpl.stat != ESP_BT_STATUS_SUCCESS) {
            esp_bt_gap_remove_bond_device(param->auth_cmpl.bda);
        }
        break;
    default:
        break;
    }
}

void app_main(void)
{
    const uart_config_t uart = {
        .baud_rate = CLASSIC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CLASSIC_UART_PORT, 256, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CLASSIC_UART_PORT, &uart));
    ESP_ERROR_CHECK(uart_set_pin(CLASSIC_UART_PORT, CLASSIC_UART_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* Dual mode, matching the Bluedroid build configuration (BLE is enabled there). */
    esp_bt_controller_config_t bt = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(gap_cb));
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    ESP_ERROR_CHECK(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap)));
    ESP_ERROR_CHECK(esp_bt_hid_host_register_callback(hid_cb));
    ESP_ERROR_CHECK(esp_bt_hid_host_init());
    ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE));

    /* Let the HID host finish starting before the first attempt. */
    vTaskDelay(pdMS_TO_TICKS(1000));
    for (;;) {
        if (!s_connected) {
            int count = 1;
            esp_bd_addr_t bda;
            if (esp_bt_gap_get_bond_device_list(&count, &bda) == ESP_OK && count > 0) {
                esp_bt_hid_host_connect(bda);
            } else {
                esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, INQUIRY_LENGTH, 0);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
    }
}
