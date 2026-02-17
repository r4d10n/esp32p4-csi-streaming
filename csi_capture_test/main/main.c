/*
 * Camera Streamer over USB Serial — ESP32-P4 + OV5647
 * Waveshare ESP32-P4-NANO board
 *
 * Two streaming modes switchable at runtime via serial commands:
 *   'a' — ASCII art (160x48 chars, VT100 in-place update)
 *   'b' — Binary pixel frames (base64-encoded grayscale lines)
 *
 * Pipeline: OV5647 RAW8 -> MIPI CSI -> ISP -> RGB565 -> downsample -> serial
 *
 * Binary frame protocol:  F<WWWW><HHHH><base64_grayscale>\n
 *   WWWW/HHHH = 4-char hex width/height, grayscale = 1 byte/pixel
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_cache.h"
#include "esp_ldo_regulator.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_cache_private.h"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_ctlr.h"
#include "esp_sccb_intf.h"
#include "example_sensor_init.h"
#include "mbedtls/base64.h"

static const char *TAG = "cam_stream";

/* --- Board Configuration (Waveshare ESP32-P4-NANO) --- */
#define CAM_SCCB_SCL_IO            8
#define CAM_SCCB_SDA_IO            7

/* --- Capture Configuration --- */
#define CAM_HRES                   800
#define CAM_VRES                   640
#define BITS_PER_PIXEL             16       /* RGB565 output from ISP */
#define MIPI_CSI_LANE_BITRATE_MBPS 200
#define LDO_CHAN_ID                3
#define LDO_VOLTAGE_MV             2500
#define CAM_FORMAT                 "MIPI_2lane_24Minput_RAW8_800x640_50fps"

/* --- Streaming Modes --- */
#define STREAM_ASCII               0
#define STREAM_BINARY              1

/* --- ASCII Rendering Configuration --- */
#define ASCII_COLS                 160
#define ASCII_ROWS                 48
#define BLOCK_W                    (CAM_HRES / ASCII_COLS)   /* 5 */
#define BLOCK_H                    (CAM_VRES / ASCII_ROWS)   /* 13 */

static const char ASCII_RAMP[] = " .:-=+*#%@";
#define RAMP_LEN                   (sizeof(ASCII_RAMP) - 1)

#define ASCII_BUF_SIZE             (3 + (ASCII_COLS + 1) * ASCII_ROWS + 80 + 1)
static char ascii_buf[ASCII_BUF_SIZE];

/* --- Binary Pixel Configuration --- */
#define BIN_COLS                   320
#define BIN_ROWS                   240
#define GRAY_BUF_SIZE              (BIN_COLS * BIN_ROWS)
/* base64 expands 3 bytes -> 4 chars, plus header + newline */
#define B64_BUF_SIZE               (9 + ((GRAY_BUF_SIZE + 2) / 3) * 4 + 2)

static uint8_t *gray_buf;   /* grayscale downsample buffer (PSRAM) */
static char *b64_buf;       /* base64 output buffer (PSRAM) */

/* OV5647 register addresses */
#define OV5647_REG_STREAM          0x0100
#define OV5647_REG_MIPI_CTRL00     0x4800
#define OV5647_REG_PLL_MULT        0x3036
#define OV5647_REG_PLL_DIV         0x3035
#define OV5647_REG_FORMAT          0x3034
#define OV5647_REG_TEST_PATTERN    0x503D

/* --- Frame state --- */
static volatile int new_buf_count = 0;
static volatile int trans_done_count = 0;

static void *frame_buf_a;
static void *frame_buf_b;
static size_t frame_buf_size;

static SemaphoreHandle_t s_frame_sem;

/* --- OV5647 register access via SCCB --- */
static esp_err_t ov5647_read_reg(esp_sccb_io_handle_t sccb, uint16_t reg, uint8_t *val)
{
    return esp_sccb_transmit_receive_reg_a16v8(sccb, reg, val);
}

static esp_err_t ov5647_write_reg(esp_sccb_io_handle_t sccb, uint16_t reg, uint8_t val)
{
    return esp_sccb_transmit_reg_a16v8(sccb, reg, val);
}

static void ov5647_dump_regs(esp_sccb_io_handle_t sccb)
{
    uint8_t val;
    struct { uint16_t reg; const char *name; } regs[] = {
        {0x0100, "STREAM"},
        {0x0101, "ORIENT"},
        {0x3034, "FORMAT"},
        {0x3035, "PLL_DIV"},
        {0x3036, "PLL_MULT"},
        {0x303c, "PLL_SYS"},
        {0x3106, "PLL_CLK"},
        {0x4800, "MIPI_CTRL"},
        {0x4801, "MIPI_CTRL01"},
        {0x503D, "TEST_PAT"},
    };
    printf("  OV5647 Register Dump:\n");
    for (int i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        if (ov5647_read_reg(sccb, regs[i].reg, &val) == ESP_OK) {
            printf("    [0x%04X] %-12s = 0x%02X\n", regs[i].reg, regs[i].name, val);
        } else {
            printf("    [0x%04X] %-12s = READ ERROR\n", regs[i].reg, regs[i].name);
        }
    }
}

/* --- CSI Callbacks (ISR context) --- */
static bool IRAM_ATTR on_get_new_trans(esp_cam_ctlr_handle_t handle,
                                        esp_cam_ctlr_trans_t *trans,
                                        void *user_data)
{
    new_buf_count++;
    trans->buffer = (new_buf_count % 2) ? frame_buf_b : frame_buf_a;
    trans->buflen = frame_buf_size;
    return false;
}

static bool IRAM_ATTR on_trans_finished(esp_cam_ctlr_handle_t handle,
                                         esp_cam_ctlr_trans_t *trans,
                                         void *user_data)
{
    trans_done_count++;
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(s_frame_sem, &hp);
    return (hp == pdTRUE);
}

/* --- Inline luminance from RGB565 pixel --- */
static inline uint8_t rgb565_to_luma(uint16_t px)
{
    uint32_t r5 = (px >> 11) & 0x1F;
    uint32_t g6 = (px >> 5) & 0x3F;
    uint32_t b5 = px & 0x1F;
    uint32_t lum = (r5 * 630 + g6 * 608 + b5 * 240) >> 8;
    return (lum > 255) ? 255 : lum;
}

/* --- ASCII Frame Renderer --- */
static int render_ascii_frame(const void *buf, char *out)
{
    const uint16_t *pixels = (const uint16_t *)buf;
    char *p = out;

    *p++ = '\033'; *p++ = '['; *p++ = 'H';

    for (int row = 0; row < ASCII_ROWS; row++) {
        int y = row * BLOCK_H + BLOCK_H / 2;
        const uint16_t *row_pixels = &pixels[y * CAM_HRES];

        for (int col = 0; col < ASCII_COLS; col++) {
            int x = col * BLOCK_W + BLOCK_W / 2;
            uint8_t lum = rgb565_to_luma(row_pixels[x]);
            *p++ = ASCII_RAMP[lum * (RAMP_LEN - 1) / 255];
        }
        *p++ = '\n';
    }

    *p = '\0';
    return (int)(p - out);
}

/* --- Binary Frame Renderer ---
 *
 * Downsamples the RGB565 frame to BIN_COLS x BIN_ROWS grayscale,
 * then base64-encodes and outputs as a single line:
 *   F<WWWW><HHHH><base64_data>\n
 */
static int render_binary_frame(const void *buf, uint8_t *gray, char *out)
{
    const uint16_t *pixels = (const uint16_t *)buf;

    /* Downsample to grayscale */
    for (int row = 0; row < BIN_ROWS; row++) {
        int y = row * CAM_VRES / BIN_ROWS;
        const uint16_t *row_pixels = &pixels[y * CAM_HRES];
        uint8_t *gray_row = &gray[row * BIN_COLS];

        for (int col = 0; col < BIN_COLS; col++) {
            int x = col * CAM_HRES / BIN_COLS;
            gray_row[col] = rgb565_to_luma(row_pixels[x]);
        }
    }

    /* Header: F + 4-char hex width + 4-char hex height */
    int hlen = sprintf(out, "F%04x%04x", BIN_COLS, BIN_ROWS);

    /* Base64-encode grayscale pixels */
    size_t olen = 0;
    mbedtls_base64_encode((unsigned char *)out + hlen, B64_BUF_SIZE - hlen,
                          &olen, gray, GRAY_BUF_SIZE);
    hlen += (int)olen;
    out[hlen++] = '\n';
    out[hlen] = '\0';

    return hlen;
}

void app_main(void)
{
    printf("\n");
    printf("============================================\n");
    printf("  ESP32-P4 Camera Streamer (OV5647)\n");
    printf("  Waveshare ESP32-P4-NANO\n");
    printf("  %dx%d RAW8->RGB565\n", CAM_HRES, CAM_VRES);
    printf("  ASCII: %dx%d | Pixel: %dx%d gray\n",
           ASCII_COLS, ASCII_ROWS, BIN_COLS, BIN_ROWS);
    printf("  Send 'a' for ASCII, 'b' for binary\n");
    printf("============================================\n\n");

    s_frame_sem = xSemaphoreCreateBinary();

    /* --- Step 1: MIPI PHY LDO --- */
    ESP_LOGI(TAG, "[1/6] Enabling MIPI PHY LDO (ch%d, %dmV)", LDO_CHAN_ID, LDO_VOLTAGE_MV);
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {
        .chan_id = LDO_CHAN_ID,
        .voltage_mv = LDO_VOLTAGE_MV,
    };
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &ldo));

    /* --- Step 2: Allocate buffers --- */
    frame_buf_size = CAM_HRES * CAM_VRES * BITS_PER_PIXEL / 8;
    size_t align = 0;
    ESP_ERROR_CHECK(esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &align));
    ESP_LOGI(TAG, "[2/6] Allocating buffers in PSRAM");

    frame_buf_a = heap_caps_aligned_calloc(align, 1, frame_buf_size,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    frame_buf_b = heap_caps_aligned_calloc(align, 1, frame_buf_size,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    gray_buf = heap_caps_malloc(GRAY_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    b64_buf = heap_caps_malloc(B64_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!frame_buf_a || !frame_buf_b || !gray_buf || !b64_buf) {
        ESP_LOGE(TAG, "Failed to allocate buffers in PSRAM!");
        return;
    }
    ESP_LOGI(TAG, "  frame=%zuKB x2, gray=%dKB, b64=%dKB",
             frame_buf_size / 1024, GRAY_BUF_SIZE / 1024, B64_BUF_SIZE / 1024);

    /* --- Step 3: Initialize OV5647 sensor --- */
    ESP_LOGI(TAG, "[3/6] Initializing OV5647 sensor (SCL=GPIO%d, SDA=GPIO%d)",
             CAM_SCCB_SCL_IO, CAM_SCCB_SDA_IO);

    example_sensor_handle_t sensor_handle = {0};
    example_sensor_config_t sensor_cfg = {
        .i2c_port_num = I2C_NUM_0,
        .i2c_sda_io_num = CAM_SCCB_SDA_IO,
        .i2c_scl_io_num = CAM_SCCB_SCL_IO,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .format_name = CAM_FORMAT,
    };
    example_sensor_init(&sensor_cfg, &sensor_handle);
    ESP_LOGI(TAG, "  Sensor format: %s", CAM_FORMAT);

    ESP_LOGI(TAG, "  Stopping sensor stream (will restart after CSI init)");
    ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_STREAM, 0x00));
    ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_MIPI_CTRL00, 0x25));
    vTaskDelay(pdMS_TO_TICKS(10));

    ov5647_dump_regs(sensor_handle.sccb_handle);

    /* --- Step 4: CSI controller --- */
    ESP_LOGI(TAG, "[4/6] Initializing MIPI CSI controller");

    esp_cam_ctlr_csi_config_t csi_cfg = {
        .ctlr_id = 0,
        .h_res = CAM_HRES,
        .v_res = CAM_VRES,
        .lane_bit_rate_mbps = MIPI_CSI_LANE_BITRATE_MBPS,
        .input_data_color_type = CAM_CTLR_COLOR_RAW8,
        .output_data_color_type = CAM_CTLR_COLOR_RGB565,
        .data_lane_num = 2,
        .byte_swap_en = false,
        .queue_items = 1,
    };
    esp_cam_ctlr_handle_t cam = NULL;
    ESP_ERROR_CHECK(esp_cam_new_csi_ctlr(&csi_cfg, &cam));

    esp_cam_ctlr_evt_cbs_t csi_cbs = {
        .on_get_new_trans = on_get_new_trans,
        .on_trans_finished = on_trans_finished,
    };
    ESP_ERROR_CHECK(esp_cam_ctlr_register_event_callbacks(cam, &csi_cbs, NULL));
    ESP_ERROR_CHECK(esp_cam_ctlr_enable(cam));

    /* --- Step 5: ISP (RAW8 -> RGB565) --- */
    ESP_LOGI(TAG, "[5/6] Initializing ISP pipeline");

    isp_proc_handle_t isp = NULL;
    esp_isp_processor_cfg_t isp_cfg = {
        .clk_hz = 80 * 1000 * 1000,
        .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
        .input_data_color_type = ISP_COLOR_RAW8,
        .output_data_color_type = ISP_COLOR_RGB565,
        .has_line_start_packet = false,
        .has_line_end_packet = false,
        .h_res = CAM_HRES,
        .v_res = CAM_VRES,
    };
    ESP_ERROR_CHECK(esp_isp_new_processor(&isp_cfg, &isp));
    ESP_ERROR_CHECK(esp_isp_enable(isp));

    /* --- Step 6: Start CSI, then restart sensor stream --- */
    ESP_LOGI(TAG, "[6/6] Starting capture pipeline");

    esp_cam_ctlr_trans_t trans = {
        .buffer = frame_buf_a,
        .buflen = frame_buf_size,
    };

    ESP_ERROR_CHECK(esp_cam_ctlr_start(cam));
    ESP_ERROR_CHECK(esp_cam_ctlr_receive(cam, &trans, ESP_CAM_CTLR_MAX_DELAY));

    /* Retry up to 3 times — DPHY can miss LP->HS after USB-JTAG reset */
    bool got_frame = false;
    for (int attempt = 0; attempt < 3; attempt++) {
        ESP_LOGI(TAG, "  Starting OV5647 MIPI stream (attempt %d)...", attempt + 1);

        ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_STREAM, 0x00));
        ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_MIPI_CTRL00, 0x25));
        vTaskDelay(pdMS_TO_TICKS(50));

        ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_MIPI_CTRL00, 0x04));
        vTaskDelay(pdMS_TO_TICKS(5));
        ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_STREAM, 0x01));

        printf("--- Waiting for first frame... ---\n");

        if (xSemaphoreTake(s_frame_sem, pdMS_TO_TICKS(2000)) == pdTRUE) {
            got_frame = true;
            break;
        }

        ESP_LOGW(TAG, "  Timeout (new_buf=%d trans_done=%d), retrying...",
                 new_buf_count, trans_done_count);
    }

    if (!got_frame) {
        ESP_LOGE(TAG, "Failed after 3 attempts!");
        ov5647_dump_regs(sensor_handle.sccb_handle);
        printf("  Check CSI cable and camera module.\n");
        return;
    }

    ESP_LOGI(TAG, "Streaming started! Send 'a' for ASCII, 'b' for binary pixel mode.");

    /* Suppress logging to avoid corrupting stream output */
    esp_log_level_set("*", ESP_LOG_NONE);

    /* Set stdin non-blocking for runtime mode switching */
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

    /* Start in binary pixel mode by default */
    int stream_mode = STREAM_BINARY;
    fflush(stdout);

    /* --- Main streaming loop --- */
    int64_t fps_timer = esp_timer_get_time();
    int frame_count = 0;
    float fps = 0.0f;

    while (1) {
        /* Check for mode switch command from host */
        char cmd;
        if (read(STDIN_FILENO, &cmd, 1) == 1) {
            if ((cmd == 'a' || cmd == 'A') && stream_mode != STREAM_ASCII) {
                stream_mode = STREAM_ASCII;
                printf("\033[2J\033[?25l");
                fflush(stdout);
                frame_count = 0;
                fps = 0;
                fps_timer = esp_timer_get_time();
            } else if ((cmd == 'b' || cmd == 'B') && stream_mode != STREAM_BINARY) {
                stream_mode = STREAM_BINARY;
                printf("\033[?25h");  /* restore cursor */
                fflush(stdout);
                frame_count = 0;
                fps = 0;
                fps_timer = esp_timer_get_time();
            }
        }

        void *done_buf = (trans_done_count % 2) ? frame_buf_a : frame_buf_b;
        esp_cache_msync(done_buf, frame_buf_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C);

        int len;
        if (stream_mode == STREAM_ASCII) {
            len = render_ascii_frame(done_buf, ascii_buf);
            len += snprintf(ascii_buf + len, ASCII_BUF_SIZE - len,
                            "--- %.1f fps | frame %d | free %zuKB ---",
                            fps, frame_count,
                            heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
            fwrite(ascii_buf, 1, len, stdout);
        } else {
            len = render_binary_frame(done_buf, gray_buf, b64_buf);
            fwrite(b64_buf, 1, len, stdout);
        }
        fflush(stdout);

        frame_count++;

        if (frame_count % 10 == 0) {
            int64_t now = esp_timer_get_time();
            fps = 10000000.0f / (float)(now - fps_timer);
            fps_timer = now;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
        xSemaphoreTake(s_frame_sem, pdMS_TO_TICKS(1000));
    }
}
