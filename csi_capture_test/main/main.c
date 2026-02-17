/*
 * ASCII Video Player over USB Serial — ESP32-P4 + OV5647
 * Waveshare ESP32-P4-NANO board
 *
 * Captures MIPI CSI frames and renders them as continuous ASCII art
 * over the USB serial interface. View with any terminal emulator.
 *
 * Pipeline: OV5647 RAW8 -> MIPI CSI -> ISP -> RGB565 -> ASCII -> Serial
 *
 * Key fix: The sensor stream is stopped after init and restarted AFTER
 * the CSI controller is started, so the DPHY catches the LP->HS transition.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

static const char *TAG = "ascii_cam";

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

/* --- ASCII Rendering Configuration --- */
#define ASCII_COLS                 160      /* Terminal columns */
#define ASCII_ROWS                 48       /* Terminal rows */
#define BLOCK_W                    (CAM_HRES / ASCII_COLS)   /* 5 pixels */
#define BLOCK_H                    (CAM_VRES / ASCII_ROWS)   /* 13 pixels */

/* Luminance-to-ASCII ramp: 10 levels from dark (space) to bright (@) */
static const char ASCII_RAMP[] = " .:-=+*#%@";
#define RAMP_LEN                   (sizeof(ASCII_RAMP) - 1)

/* Output buffer: \033[H + (cols + \n) * rows + status line + \0 */
#define ASCII_BUF_SIZE             (3 + (ASCII_COLS + 1) * ASCII_ROWS + 80 + 1)
static char ascii_buf[ASCII_BUF_SIZE];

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

/* Double-buffer: one for DMA, one for rendering */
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

/* --- ASCII Frame Renderer ---
 *
 * Samples the center pixel of each block (BLOCK_W x BLOCK_H) to compute
 * luminance, then maps to an ASCII character. Returns the length of the
 * output string written to `out`.
 *
 * Fixed-point luminance: Y = (R5*630 + G6*608 + B5*240) >> 8
 * where R5/G6/B5 are the raw RGB565 channel values.
 */
static int render_ascii_frame(const void *buf, char *out)
{
    const uint16_t *pixels = (const uint16_t *)buf;
    char *p = out;

    /* VT100 cursor home — reposition without clearing */
    *p++ = '\033';
    *p++ = '[';
    *p++ = 'H';

    for (int row = 0; row < ASCII_ROWS; row++) {
        int y = row * BLOCK_H + BLOCK_H / 2;
        const uint16_t *row_pixels = &pixels[y * CAM_HRES];

        for (int col = 0; col < ASCII_COLS; col++) {
            int x = col * BLOCK_W + BLOCK_W / 2;
            uint16_t px = row_pixels[x];

            /* Extract RGB565 channels */
            uint32_t r5 = (px >> 11) & 0x1F;
            uint32_t g6 = (px >> 5) & 0x3F;
            uint32_t b5 = px & 0x1F;

            /* Fixed-point luminance (result 0–255) */
            uint32_t lum = (r5 * 630 + g6 * 608 + b5 * 240) >> 8;
            if (lum > 255) lum = 255;

            /* Map luminance to ASCII ramp character */
            *p++ = ASCII_RAMP[lum * (RAMP_LEN - 1) / 255];
        }
        *p++ = '\n';
    }

    *p = '\0';
    return (int)(p - out);
}

void app_main(void)
{
    printf("\n");
    printf("============================================\n");
    printf("  ESP32-P4 ASCII Video Player (OV5647)\n");
    printf("  Waveshare ESP32-P4-NANO\n");
    printf("  %dx%d RAW8->RGB565 -> %dx%d ASCII\n",
           CAM_HRES, CAM_VRES, ASCII_COLS, ASCII_ROWS);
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

    /* --- Step 2: Allocate frame buffers --- */
    frame_buf_size = CAM_HRES * CAM_VRES * BITS_PER_PIXEL / 8;
    size_t align = 0;
    ESP_ERROR_CHECK(esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &align));
    ESP_LOGI(TAG, "[2/6] Allocating frame buffers (%zu KB each, align=%zu) in PSRAM",
             frame_buf_size / 1024, align);

    frame_buf_a = heap_caps_aligned_calloc(align, 1, frame_buf_size,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    frame_buf_b = heap_caps_aligned_calloc(align, 1, frame_buf_size,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!frame_buf_a || !frame_buf_b) {
        ESP_LOGE(TAG, "Failed to allocate frame buffers in PSRAM!");
        return;
    }
    ESP_LOGI(TAG, "  buf_a=%p buf_b=%p", frame_buf_a, frame_buf_b);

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

    /*
     * CRITICAL: example_sensor_init already started the stream via
     * ESP_CAM_SENSOR_IOC_S_STREAM. But the CSI DPHY isn't initialized yet,
     * so it misses the LP->HS transition. Stop the stream now and restart
     * it after the CSI controller is ready.
     */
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

    esp_cam_ctlr_evt_cbs_t cbs = {
        .on_get_new_trans = on_get_new_trans,
        .on_trans_finished = on_trans_finished,
    };
    ESP_ERROR_CHECK(esp_cam_ctlr_register_event_callbacks(cam, &cbs, NULL));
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

    /* --- Step 6: Start CSI, enqueue buffer, then restart sensor stream --- */
    ESP_LOGI(TAG, "[6/6] Starting capture pipeline");

    esp_cam_ctlr_trans_t trans = {
        .buffer = frame_buf_a,
        .buflen = frame_buf_size,
    };

    ESP_ERROR_CHECK(esp_cam_ctlr_start(cam));
    ESP_ERROR_CHECK(esp_cam_ctlr_receive(cam, &trans, ESP_CAM_CTLR_MAX_DELAY));

    /* Now restart the OV5647 stream - the CSI DPHY is ready to catch LP->HS */
    ESP_LOGI(TAG, "  Restarting OV5647 MIPI stream...");
    ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_MIPI_CTRL00, 0x04));
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_ERROR_CHECK(ov5647_write_reg(sensor_handle.sccb_handle, OV5647_REG_STREAM, 0x01));

    uint8_t stream_val = 0;
    ov5647_read_reg(sensor_handle.sccb_handle, OV5647_REG_STREAM, &stream_val);
    ESP_LOGI(TAG, "  Stream register readback: 0x%02X (expect 0x01)", stream_val);

    /* --- Wait for first frame --- */
    printf("\n--- Waiting for first frame... ---\n");

    if (xSemaphoreTake(s_frame_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
        ESP_LOGE(TAG, "Timeout waiting for first frame!");
        ESP_LOGI(TAG, "Callbacks: new_buf=%d trans_done=%d", new_buf_count, trans_done_count);
        printf("\n  Post-timeout register dump:\n");
        ov5647_dump_regs(sensor_handle.sccb_handle);
        printf("\n  Possible causes:\n");
        printf("    1) CSI FPC cable not properly seated or reversed\n");
        printf("    2) Camera crystal frequency mismatch (expected ~25MHz)\n");
        printf("    3) MIPI lane connection issue\n");
        printf("    4) Camera module hardware fault\n");
        return;
    }

    ESP_LOGI(TAG, "First frame received — starting ASCII stream!");

    /* Suppress all logging so it doesn't corrupt the VT100 output */
    esp_log_level_set("*", ESP_LOG_NONE);

    /* Clear terminal and hide cursor for clean rendering */
    printf("\033[2J\033[?25l");
    fflush(stdout);

    /* --- Infinite ASCII rendering loop --- */
    int64_t fps_timer = esp_timer_get_time();
    int frame_count = 0;
    float fps = 0.0f;

    while (1) {
        /* Determine which buffer just finished DMA */
        void *done_buf = (trans_done_count % 2) ? frame_buf_a : frame_buf_b;

        /* Invalidate cache so CPU sees what DMA wrote to PSRAM */
        esp_cache_msync(done_buf, frame_buf_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C);

        /* Render RGB565 frame to ASCII */
        int len = render_ascii_frame(done_buf, ascii_buf);

        /* Append status line */
        len += snprintf(ascii_buf + len, ASCII_BUF_SIZE - len,
                        "--- %.1f fps | frame %d | free %zuKB ---",
                        fps, frame_count,
                        heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);

        /* Single write for the entire frame — minimizes syscall overhead */
        fwrite(ascii_buf, 1, len, stdout);
        fflush(stdout);

        frame_count++;

        /* Update FPS every 10 rendered frames */
        if (frame_count % 10 == 0) {
            int64_t now = esp_timer_get_time();
            fps = 10000000.0f / (float)(now - fps_timer);
            fps_timer = now;
        }

        /* Yield to IDLE task so it can reset the task watchdog */
        vTaskDelay(pdMS_TO_TICKS(1));

        /* Wait for next frame (binary semaphore — skips intermediate frames) */
        xSemaphoreTake(s_frame_sem, pdMS_TO_TICKS(1000));
    }
}
