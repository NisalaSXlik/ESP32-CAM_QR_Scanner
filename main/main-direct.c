#include <stdio.h>
#include <string.h>

#include <stdlib.h>
#include <stdint.h>

#include "jpeg_decoder.h"
#include "quirc.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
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
static uint8_t *rgb_buffer = NULL;
static uint8_t *gray_buffer = NULL;

static int image_width = 0;
static int image_height = 0;

static size_t rgb_buffer_size = 0;

#define QR_PAYLOAD_MAX 512

static char latest_qr_payload[QR_PAYLOAD_MAX] = "";
static portMUX_TYPE qr_payload_mux = portMUX_INITIALIZER_UNLOCKED;

#define QR_QUEUE_SIZE 1

typedef struct
{
    uint8_t *data;
    size_t len;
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

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_320X320, // 640x480: fast decode, fits in RAM, sharp enough for QR
        .jpeg_quality = 12,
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

    // 2. PASTE HERE (right after esp_camera_init succeeds)
    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL)
    {
        s->set_sharpness(s, 2); // Range: -2 to 2 (2 makes QR edges very crisp)
        s->set_contrast(s, 1);  // Range: -2 to 2 (helps separate black/white squares)
    }

    return ESP_OK;
}

#define LOG_BUF_SIZE (32 * 1024) // 32 KB log buffer in PSRAM

static char *log_ring_buf = NULL;
static size_t log_head = 0;
static bool log_wrapped = false;
static SemaphoreHandle_t log_mutex = NULL;
static vprintf_like_t orig_vprintf = NULL;

static int web_log_vprintf(const char *fmt, va_list args)
{
    // 1. Still print to USB Serial Monitor as normal
    va_list args_copy;
    va_copy(args_copy, args);
    int len = orig_vprintf(fmt, args_copy);
    va_end(args_copy);

    // 2. Save into PSRAM ring buffer (skip if called from an ISR)
    if (log_ring_buf && log_mutex && !xPortInIsrContext()) {
        char temp[256];
        int n = vsnprintf(temp, sizeof(temp), fmt, args);
        if (n > 0) {
            if (n >= sizeof(temp)) n = sizeof(temp) - 1;
            if (xSemaphoreTake(log_mutex, 0) == pdTRUE) {
                for (int i = 0; i < n; i++) {
                    log_ring_buf[log_head] = temp[i];
                    log_head = (log_head + 1) % LOG_BUF_SIZE;
                    if (log_head == 0) log_wrapped = true;
                }
                xSemaphoreGive(log_mutex);
            }
        }
    }
    return len;
}

static void init_web_logger(void)
{
    log_mutex = xSemaphoreCreateMutex();
    log_ring_buf = heap_caps_malloc(LOG_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (log_ring_buf && log_mutex) {
        orig_vprintf = esp_log_set_vprintf(web_log_vprintf);
    }
}

static esp_err_t logs_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    if (!log_ring_buf || !log_mutex) {
        return httpd_resp_sendstr(req, "Logger not initialized");
    }

    char *snapshot = heap_caps_malloc(LOG_BUF_SIZE + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!snapshot) {
        return httpd_resp_send_500(req);
    }

    size_t total = 0;
    if (xSemaphoreTake(log_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (log_wrapped) {
            size_t tail_len = LOG_BUF_SIZE - log_head;
            memcpy(snapshot, log_ring_buf + log_head, tail_len);
            memcpy(snapshot + tail_len, log_ring_buf, log_head);
            total = LOG_BUF_SIZE;
        } else {
            memcpy(snapshot, log_ring_buf, log_head);
            total = log_head;
        }
        xSemaphoreGive(log_mutex);
    }
    snapshot[total] = '\0';

    esp_err_t res = httpd_resp_send(req, snapshot, total);
    free(snapshot);
    return res;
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
    esp_jpeg_image_cfg_t jpeg_cfg = {
        .indata = fb->buf,
        .indata_size = fb->len,
        .outbuf = NULL,
        .outbuf_size = 0,
        .out_format = JPEG_IMAGE_FORMAT_RGB888,
        .out_scale = JPEG_IMAGE_SCALE_0};

    esp_jpeg_image_output_t outimg = {0};

    esp_err_t err = esp_jpeg_get_image_info(
        &jpeg_cfg,
        &outimg);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "JPEG image information failed: %s",
                 esp_err_to_name(err));
        return false;
    }

    if (image_width == outimg.width &&
        image_height == outimg.height &&
        rgb_buffer && gray_buffer)
    {
        return true;
    }

    free(rgb_buffer);
    free(gray_buffer);

    rgb_buffer = heap_caps_malloc(
        outimg.output_len,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    rgb_buffer_size = outimg.output_len;

    gray_buffer = heap_caps_malloc(
        (size_t)outimg.width * outimg.height,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!rgb_buffer || !gray_buffer)
    {
        ESP_LOGE(TAG, "Image buffer allocation failed");
        free(rgb_buffer);
        free(gray_buffer);
        rgb_buffer = NULL;
        gray_buffer = NULL;
        return false;
    }

    image_width = outimg.width;
    image_height = outimg.height;

    if (quirc_resize(qr, image_width, image_height) < 0)
    {
        ESP_LOGE(TAG, "quirc resize failed");
        return false;
    }

    ESP_LOGI(TAG, "Image buffers ready: %dx%d, RGB=%u bytes",
             image_width,
             image_height,
             (unsigned)outimg.output_len);

    return true;
}

static bool jpeg_to_grayscale(camera_fb_t *fb)
{
    if (!prepare_image_buffers(fb))
    {
        return false;
    }

    esp_jpeg_image_cfg_t jpeg_cfg = {
        .indata = fb->buf,
        .indata_size = fb->len,
        .outbuf = rgb_buffer,
        .outbuf_size = rgb_buffer_size,
        .out_format = JPEG_IMAGE_FORMAT_RGB888,
        .out_scale = JPEG_IMAGE_SCALE_0};

    esp_jpeg_image_output_t outimg = {0};

    esp_err_t err = esp_jpeg_decode(&jpeg_cfg, &outimg);

    ESP_LOGI(TAG, "RGB sample: %u %u %u | %u %u %u",
             rgb_buffer[0], rgb_buffer[1], rgb_buffer[2],
             rgb_buffer[300], rgb_buffer[301], rgb_buffer[302]);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "JPEG decoding failed: %s",
                 esp_err_to_name(err));
        return false;
    }

    if (outimg.width != image_width ||
        outimg.height != image_height)
    {
        ESP_LOGE(TAG, "Unexpected decoded dimensions");
        return false;
    }

    size_t pixels = (size_t)image_width * image_height;

    for (size_t i = 0; i < pixels; i++)
    {
        uint8_t r = rgb_buffer[i * 3];
        uint8_t g = rgb_buffer[i * 3 + 1];
        uint8_t b = rgb_buffer[i * 3 + 2];

        gray_buffer[i] =
            (uint8_t)((77 * r + 150 * g + 29 * b) >> 8);
    }

    uint8_t min_val = 255;
    uint8_t max_val = 0;

    for (size_t i = 0; i < pixels; i++)
    {
        if (gray_buffer[i] < min_val)
            min_val = gray_buffer[i];

        if (gray_buffer[i] > max_val)
            max_val = gray_buffer[i];
    }

    ESP_LOGI(TAG, "Grayscale: min=%u max=%u first=%u middle=%u last=%u",
             min_val, max_val,
             gray_buffer[0],
             gray_buffer[pixels / 2],
             gray_buffer[pixels - 1]);

    return true;
}

static void qr_process_frame(camera_fb_t *fb)
{
    if (!jpeg_to_grayscale(fb))
    {
        ESP_LOGW(TAG, "Grayscale conversion failed");
        return;
    }

    int width;
    int height;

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

    memcpy(
        image,
        gray_buffer,
        (size_t)width * height);

    quirc_end(qr);
    vTaskDelay(1);

    int count = quirc_count(qr);

    ESP_LOGI(TAG, "QR candidates: %d", count);

    for (int i = 0; i < count; i++)
    {
        struct quirc_code code = {0};
        struct quirc_data data = {0};

        ESP_LOGI(TAG, "Extracting QR candidate %d", i);

        quirc_extract(qr, i, &code);

        for (int j = 0; j < 4; j++)
        {
            ESP_LOGI(TAG, "Corner %d: x=%d y=%d", j, code.corners[j].x, code.corners[j].y);
        }

        ESP_LOGI(TAG, "Extracted QR grid (%d x %d):", code.size, code.size);

        for (int y = 0; y < code.size; y++)
        {
            char row[QUIRC_MAX_GRID_SIZE + 1];

            for (int x = 0; x < code.size; x++)
            {
                int i = y * code.size + x;

                uint8_t bit = code.cell_bitmap[i >> 3] & (1 << (i & 7));

                row[x] = bit ? '#' : '.';
            }

            row[code.size] = '\0';

            ESP_LOGI(TAG, "Row %02d: %s", y, row);
        }

        ESP_LOGI(TAG, "Decoding QR candidate %d", i);

        quirc_decode_error_t err = quirc_decode(&code, &data);

        ESP_LOGI(TAG, "Decode result: %d (%s)", (int)err, quirc_strerror(err));

        if (err != QUIRC_SUCCESS)
        {
            struct quirc_code flipped = code;

            quirc_flip(&flipped);

            err = quirc_decode(&flipped, &data);

            ESP_LOGI(TAG, "Flipped decode: %s",
                     quirc_strerror(err));
        }

        ESP_LOGI(TAG, "QR CODE DECODED");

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

        ESP_LOGI(TAG, "Payload: %s", payload);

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
            .format = PIXFORMAT_JPEG};

        qr_process_frame(&fb);

        ESP_LOGI(TAG, "QR worker stack after processing: %u",
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));

        heap_caps_free(frame.data);
    }
}

static void qr_submit_frame(camera_fb_t *fb)
{
    static uint32_t frame_counter = 0;

    frame_counter++;

    if (frame_counter % 3 != 0)
    {
        return;
    }

    if (!qr_queue || !fb || fb->format != PIXFORMAT_JPEG)
    {
        return;
    }

    uint8_t *copy = heap_caps_malloc(
        fb->len,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!copy)
    {
        ESP_LOGW(TAG, "QR frame allocation failed");
        return;
    }

    memcpy(copy, fb->buf, fb->len);

    qr_frame_t frame = {
        .data = copy,
        .len = fb->len};

    if (xQueueSend(qr_queue, &frame, 0) != pdTRUE)
    {
        heap_caps_free(copy);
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
    camera_fb_t *fb = esp_camera_fb_get();

    if (!fb)
    {
        ESP_LOGE(TAG, "Camera capture failed");
        return httpd_resp_send_500(req);
    }

    if (fb->format != PIXFORMAT_JPEG)
    {
        esp_camera_fb_return(fb);
        return httpd_resp_send_500(req);
    }

    qr_submit_frame(fb);

    httpd_resp_set_type(req, "image/jpeg");

    httpd_resp_set_hdr(
        req,
        "Cache-Control",
        "no-store, no-cache, must-revalidate");

    esp_err_t res = httpd_resp_send(
        req,
        (const char *)fb->buf,
        fb->len);

    ESP_LOGI(TAG, "Frame: %ux%u, %u bytes",
             (unsigned)fb->width,
             (unsigned)fb->height,
             (unsigned)fb->len);

    esp_camera_fb_return(fb);

    return res;
}

static esp_err_t grayscale_handler(httpd_req_t *req)
{
    if (gray_buffer == NULL)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "Grayscale buffer unavailable");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "image/x-portable-graymap");

    char header[64];
    snprintf(header, sizeof(header),
             "P5\n%d %d\n255\n", image_width, image_height);

    httpd_resp_send_chunk(req, header, strlen(header));
    httpd_resp_send_chunk(req, (const char *)gray_buffer,
                          image_width * image_height);
    httpd_resp_send_chunk(req, NULL, 0);

    return ESP_OK;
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

    httpd_uri_t grayscale_uri = {
        .uri = "/grayscale",
        .method = HTTP_GET,
        .handler = grayscale_handler,
        .user_ctx = NULL};

    httpd_uri_t qr_uri = {
        .uri = "/qr",
        .method = HTTP_GET,
        .handler = qr_handler,
        .user_ctx = NULL};

        httpd_uri_t logs_uri = {
    .uri = "/logs", .method = HTTP_GET, .handler = logs_handler
};
httpd_register_uri_handler(server, &logs_uri);


    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &index_uri));

    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &capture_uri));

    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &grayscale_uri));

    ESP_ERROR_CHECK(httpd_register_uri_handler(
        server, &qr_uri));

    ESP_LOGI(TAG, "HTTP server started");
}

void app_main(void)
{
    esp_err_t nvs_ret = nvs_flash_init();

    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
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

    BaseType_t task_result = xTaskCreate(
        qr_worker_task,
        "qr_worker",
        32768,
        NULL,
        4,
        NULL);

    if (task_result != pdPASS)
    {
        ESP_LOGE(TAG, "QR worker creation failed");
        return;
    }

    ESP_ERROR_CHECK(wifi_init());

    web_server_start();

    ESP_LOGI(TAG, "Camera preview ready");
}
