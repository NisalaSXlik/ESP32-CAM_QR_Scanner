#include <stdio.h>
#include <string.h>

#include <stdlib.h>

#include "jpeg_decoder.h"
#include "quirc.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "img_converters.h"
#include "esp_heap_caps.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_camera.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"

static const char *TAG = "CAM_PREVIEW";

#define WIFI_SSID "ESP32_QR_CAMERA"
#define WIFI_PASSWORD "12345678"

static SemaphoreHandle_t preview_mutex = NULL;
static uint8_t *preview_buf = NULL;
static size_t preview_len = 0;
static size_t preview_width = 0;
static size_t preview_height = 0;

/* AI-Thinker ESP32-CAM pin mapping */

#define CAM_PIN_PWDN 32
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 0
#define CAM_PIN_SIOD 26
#define CAM_PIN_SIOC 27

#define CAM_PIN_D7 35
#define CAM_PIN_D6 34
#define CAM_PIN_D5 39
#define CAM_PIN_D4 36
#define CAM_PIN_D3 21
#define CAM_PIN_D2 19
#define CAM_PIN_D1 18
#define CAM_PIN_D0 5

#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF 23
#define CAM_PIN_PCLK 22

static struct quirc *qr = NULL;

static int image_width = 0;
static int image_height = 0;

#define QR_PAYLOAD_MAX 512

static char latest_qr_payload[QR_PAYLOAD_MAX] = "";
static portMUX_TYPE qr_payload_mux = portMUX_INITIALIZER_UNLOCKED;

#define QR_QUEUE_SIZE 1

typedef struct
{
    uint8_t *data;
    size_t len;
    size_t width;
    size_t height;
} qr_frame_t;

static QueueHandle_t qr_queue;

static esp_err_t camera_init(void)
{
    camera_config_t config = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,

        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,

        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,

        .xclk_freq_hz = 5000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_GRAYSCALE,
        .frame_size = FRAMESIZE_QVGA, // 640x480: fast decode, fits in RAM, sharp enough for QR
        //.jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST

    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Camera init failed with error 0x%x", err);
        return err;
    }

    // pointer to the sensor
    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL)
    {
        s->set_sharpness(s, 2); // Range: -2 to 2 (2 makes QR edges very crisp)
        s->set_contrast(s, 1);  // Range: -2 to 2 (helps separate black/white squares)
        s->set_hmirror(s, 1);
    }

    return ESP_OK;
}

static esp_err_t wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASSWORD,
            .ssid_len = sizeof(WIFI_SSID) - 1,
            .channel = 1,
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK}};

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(
        WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi AP started");
    ESP_LOGI(TAG, "SSID: %s", WIFI_SSID);
    ESP_LOGI(TAG, "Password: %s", WIFI_PASSWORD);
    ESP_LOGI(TAG, "Open http://192.168.4.1");

    return ESP_OK;
}

static bool qr_init(void)
{
    qr = quirc_new();

    if (!qr)
    {
        ESP_LOGE(TAG, "Failed to allocate quirc");
        return false;
    }

    ESP_LOGI(TAG, "QR decoder allocated");

    return true;
}

static bool prepare_image_buffers(camera_fb_t *fb)
{
    if (!fb || !fb->buf || fb->width == 0 || fb->height == 0)
    {
        ESP_LOGE(TAG, "Invalid grayscale frame dimensions");
        return false;
    }

    // Already sized properly for quirc
    if (image_width == fb->width && image_height == fb->height)
    {
        return true;
    }

    if (quirc_resize(qr, fb->width, fb->height) < 0)
    {
        ESP_LOGE(TAG, "quirc resize failed (%dx%d)", fb->width, fb->height);
        return false;
    }

    image_width = fb->width;
    image_height = fb->height;

    ESP_LOGI(TAG, "quirc resized for grayscale: %dx%d", image_width, image_height);
    return true;
}

static void qr_process_frame(camera_fb_t *fb)
{
    if (!prepare_image_buffers(fb))
        return;

    int width = 0;
    int height = 0;

    uint8_t *image = quirc_begin(qr, &width, &height);
    if (!image)
    {
        ESP_LOGE(TAG, "quirc image buffer unavailable");
        return;
    }

    if (width != image_width || height != image_height)
    {
        ESP_LOGE(TAG, "quirc dimensions mismatch");
        quirc_end(qr);
        return;
    }

    memcpy(image, fb->buf, (size_t)width * height);
    quirc_end(qr);
    vTaskDelay(1);

    int count = quirc_count(qr);
    if (count > 0)
    {
        ESP_LOGI(TAG, "QR candidates: %d", count);
    }

    for (int i = 0; i < count; i++)
    {
        struct quirc_code code = {0};
        struct quirc_data data = {0};

        quirc_extract(qr, i, &code);
        quirc_decode_error_t err = quirc_decode(&code, &data);

        if (err != QUIRC_SUCCESS)
        {
            struct quirc_code flipped = code;
            quirc_flip(&flipped);
            err = quirc_decode(&flipped, &data);
        }

        // Only update payload when decode actually succeeds!
        if (err == QUIRC_SUCCESS)
        {
            char payload[QR_PAYLOAD_MAX];
            size_t len = data.payload_len;
            if (len >= sizeof(payload))
            {
                len = sizeof(payload) - 1;
            }

            memcpy(payload, data.payload, len);
            payload[len] = '\0';

            portENTER_CRITICAL(&qr_payload_mux);
            memcpy(latest_qr_payload, payload, len + 1);
            portEXIT_CRITICAL(&qr_payload_mux);

            ESP_LOGI(TAG, "QR CODE DECODED | Payload: %s", payload);
        }

        vTaskDelay(1);
    }
}

static void qr_worker_task(void *arg)
{
    ESP_LOGI(TAG, "QR worker stack before processing: %u",
             (unsigned)uxTaskGetStackHighWaterMark(NULL));

    qr_frame_t frame;

    while (1)
    {
        if (xQueueReceive(qr_queue, &frame, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        camera_fb_t fb = {
            .buf = frame.data,
            .len = frame.len,
            .width = frame.width,
            .height = frame.height,
            .format = PIXFORMAT_GRAYSCALE};

        qr_process_frame(&fb);

        ESP_LOGI(TAG, "QR worker stack after processing: %u",
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));

        heap_caps_free(frame.data);
    }
}

static void camera_capture_task(void *arg)
{
    uint8_t frame_count = 0;

    while (1)
    {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // 1. Feed QR worker queue whenever space is available
        if (uxQueueSpacesAvailable(qr_queue) > 0)
        {
            uint8_t *copy = heap_caps_malloc(fb->len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (copy)
            {
                memcpy(copy, fb->buf, fb->len);
                qr_frame_t frame = {
                    .data = copy,
                    .len = fb->len,
                    .width = fb->width,
                    .height = fb->height};

                if (xQueueSend(qr_queue, &frame, 0) != pdTRUE)
                {
                    heap_caps_free(copy);
                }
            }
        }

        // 2. Update preview buffer every 2nd frame so /capture works
        frame_count++;
        if (preview_mutex && (frame_count % 2 == 0))
        {
            if (xSemaphoreTake(preview_mutex, 0) == pdTRUE)
            {
                if (!preview_buf || preview_len != fb->len)
                {
                    heap_caps_free(preview_buf);
                    preview_buf = heap_caps_malloc(fb->len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                }
                if (preview_buf)
                {
                    memcpy(preview_buf, fb->buf, fb->len);
                    preview_len = fb->len;
                    preview_width = fb->width;
                    preview_height = fb->height;
                }
                xSemaphoreGive(preview_mutex);
            }
        }

        esp_camera_fb_return(fb);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

static esp_err_t index_handler(httpd_req_t *req)
{
    const char *html =
        "<!DOCTYPE html>"
        "<html><head>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>ESP32 Camera</title>"
        "<style>"
        "body{background:#111;color:white;font-family:Arial;"
        "text-align:center;margin:20px}"
        "img{width:100%;max-width:800px;height:auto;"
        "border:2px solid #555}"
        ".result{background:#222;padding:15px;margin:20px auto;"
        "max-width:800px;border-radius:8px;word-break:break-all}"
        "#payload{color:#00e676;font-size:18px}"
        "</style></head><body>"
        "<h2>ESP32-CAM Live Preview</h2>"
        "<img id='cam' src='/capture'>"
        "<p>Live camera feed</p>"
        "<div class='result'>"
        "<h3>QR Detection Result</h3>"
        "<p id='payload'>Waiting for QR code...</p>"
        "</div>"
        "<script>"
        "const img=document.getElementById('cam');"
        "function refresh(){"
        "img.src='/capture?t='+Date.now();"
        "}"
        "img.onload=()=>setTimeout(refresh,150);"
        "img.onerror=()=>setTimeout(refresh,1000);"
        "async function updateQR(){"
        "try{"
        "const r=await fetch('/qr?t='+Date.now());"
        "const d=await r.json();"
        "document.getElementById('payload').textContent="
        "d.payload||'Waiting for QR code...';"
        "}catch(e){}"
        "}"
        "setInterval(updateQR,500);"
        "updateQR();"
        "</script></body></html>";

    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t capture_handler(httpd_req_t *req)
{
    if (!preview_mutex || xSemaphoreTake(preview_mutex, pdMS_TO_TICKS(200)) != pdTRUE)
    {
        ESP_LOGE(TAG, "preview_mutex NULL or timeout");
        return httpd_resp_send_500(req);
    }

    if (!preview_buf || preview_len == 0)
    {
        xSemaphoreGive(preview_mutex);
        ESP_LOGE(TAG, "preview_buf empty");
        return httpd_resp_send_500(req);
    }

    // Wrap the grayscale preview buffer in a temporary camera_fb_t for frame2jpg
    camera_fb_t gray_fb = {
        .buf = preview_buf,
        .len = preview_len,
        .width = preview_width,
        .height = preview_height,
        .format = PIXFORMAT_GRAYSCALE};

    uint8_t *jpg_buf = NULL;
    size_t jpg_len = 0;
    bool ok = frame2jpg(&gray_fb, 70, &jpg_buf, &jpg_len);

    // Release mutex immediately after JPEG conversion finishes
    xSemaphoreGive(preview_mutex);

    if (!ok || !jpg_buf)
    {
        ESP_LOGE(TAG, "Grayscale to JPEG conversion failed");
        return httpd_resp_send_500(req);
    }

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");

    esp_err_t res = httpd_resp_send(req, (const char *)jpg_buf, jpg_len);

    free(jpg_buf); // Always free the allocated JPEG buffer
    return res;
}

static esp_err_t qr_handler(httpd_req_t *req)
{
    char payload[QR_PAYLOAD_MAX];

    portENTER_CRITICAL(&qr_payload_mux);
    memcpy(payload, latest_qr_payload, sizeof(payload));
    portEXIT_CRITICAL(&qr_payload_mux);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char response[QR_PAYLOAD_MAX + 32];

    snprintf(response, sizeof(response),
             "{\"payload\":\"%s\"}", payload);

    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

static void web_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_uri_handlers = 4;
    config.stack_size = 8192; // Increases HTTP task stack from 4KB to 8KB for frame2jpg()

    httpd_handle_t server = NULL;

    ESP_ERROR_CHECK(httpd_start(&server, &config));

    httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_handler};

    httpd_uri_t capture_uri = {
        .uri = "/capture",
        .method = HTTP_GET,
        .handler = capture_handler};

    httpd_uri_t qr_uri = {
        .uri = "/qr",
        .method = HTTP_GET,
        .handler = qr_handler,
        .user_ctx = NULL};

    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &index_uri));

    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &capture_uri));

    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &qr_uri));

    ESP_LOGI(TAG, "HTTP server started");
}

void app_main(void)
{
    esp_err_t nvs_ret = nvs_flash_init();

    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(nvs_ret);

    ESP_LOGI(TAG, "Starting ESP32 camera preview");

    ESP_ERROR_CHECK(camera_init());

    ESP_LOGI(TAG, "Camera initialized");

    if (!qr_init())
    {
        ESP_LOGE(TAG, "QR initialization failed");
        return;
    }

    qr_queue = xQueueCreate(QR_QUEUE_SIZE, sizeof(qr_frame_t));

    if (!qr_queue)
    {
        ESP_LOGE(TAG, "QR queue creation failed");
        return;
    }

    preview_mutex = xSemaphoreCreateMutex();
    if (!preview_mutex)
    {
        ESP_LOGE(TAG, "Failed to create preview_mutex");
        return;
    }

    // Put lightweight camera capture on Core 0(takes < 1ms per frame)
    xTaskCreatePinnedToCore(camera_capture_task, "cam_capture", 3072, NULL, 5, NULL, 0);

    // Give heavy quirc math 100% of Core 1
    xTaskCreatePinnedToCore(qr_worker_task, "qr_worker", 32768, NULL, 5, NULL, 1);

    ESP_ERROR_CHECK(wifi_init());

    web_server_start();

    ESP_LOGI(TAG, "Camera preview ready");
}
