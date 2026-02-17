/*
 * I2C Camera Scanner for ESP32-P4
 * Scans the SCCB/I2C bus on the MIPI CSI camera interface and
 * identifies connected camera sensors by reading chip ID registers.
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "cam_scanner";

/* --- Pin Configuration (Waveshare ESP32-P4 CSI) --- */
#define CAM_SCCB_SCL_IO  8
#define CAM_SCCB_SDA_IO  7
#define CAM_SCCB_FREQ_HZ 100000  /* 100 kHz - safe for detection */

/* --- Known Camera Database --- */
typedef struct {
    const char *name;
    uint8_t i2c_addr_7bit;
    uint16_t id_reg_high;    /* Register address for chip ID high byte */
    uint16_t id_reg_low;     /* Register address for chip ID low byte */
    uint16_t expected_id;    /* Expected chip ID value */
    bool reg_addr_16bit;     /* true = 16-bit register addressing */
} camera_info_t;

static const camera_info_t known_cameras[] = {
    /* OmniVision sensors (16-bit reg addr, regs 0x300A/0x300B) */
    {"OV5647",   0x36, 0x300A, 0x300B, 0x5647, true},
    {"OV5640",   0x3C, 0x300A, 0x300B, 0x5640, true},
    {"OV2640",   0x30, 0x0A,   0x0B,   0x2640, false},  /* 8-bit reg addr */
    {"OV2640",   0x21, 0x0A,   0x0B,   0x2640, false},
    {"OV2710",   0x36, 0x300A, 0x300B, 0x2710, true},
    {"OV9281",   0x60, 0x300A, 0x300B, 0x9281, true},
    {"OV9281",   0x10, 0x300A, 0x300B, 0x9281, true},

    /* SmartSens sensors (16-bit reg addr, regs 0x3107/0x3108) */
    {"SC2336",   0x30, 0x3107, 0x3108, 0xCB3A, true},
    {"SC2310",   0x30, 0x3107, 0x3108, 0x2311, true},
    {"SC1346",   0x30, 0x3107, 0x3108, 0xDA4D, true},
    {"SC101IOT", 0x68, 0x3107, 0x3108, 0xDA1C, true},

    /* Sony sensors (16-bit reg addr) */
    {"IMX219",   0x10, 0x0000, 0x0001, 0x0219, true},
    {"IMX290",   0x1A, 0x301E, 0x301F, 0xB201, true},
    {"IMX477",   0x1A, 0x0016, 0x0017, 0x0477, true},

    /* GalaxyCore sensors (8-bit reg addr, regs 0xF0/0xF1) */
    {"GC2145",   0x3C, 0xF0,   0xF1,   0x2145, false},
    {"GC0308",   0x21, 0x00,   0x00,   0x009B, false},  /* single byte ID */
    {"GC032A",   0x21, 0xF0,   0xF1,   0x232A, false},
};

#define NUM_KNOWN_CAMERAS (sizeof(known_cameras) / sizeof(known_cameras[0]))

/* --- I2C Read Helpers --- */

/**
 * Read a single byte from an 8-bit register address
 */
static esp_err_t i2c_read_reg8(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *data)
{
    return i2c_master_transmit_receive(dev, &reg, 1, data, 1, 100);
}

/**
 * Read a single byte from a 16-bit register address
 */
static esp_err_t i2c_read_reg16(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t *data)
{
    uint8_t reg_buf[2] = { (reg >> 8) & 0xFF, reg & 0xFF };
    return i2c_master_transmit_receive(dev, reg_buf, 2, data, 1, 100);
}

/**
 * Probe an I2C address - returns ESP_OK if a device ACKs
 */
static esp_err_t i2c_probe_addr(i2c_master_bus_handle_t bus, uint8_t addr)
{
    return i2c_master_probe(bus, addr, 50);
}

/**
 * Read chip ID from a camera using its register map
 */
static esp_err_t read_chip_id(i2c_master_bus_handle_t bus, const camera_info_t *cam, uint16_t *chip_id)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = cam->i2c_addr_7bit,
        .scl_speed_hz = CAM_SCCB_FREQ_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &dev);
    if (ret != ESP_OK) return ret;

    uint8_t id_h = 0, id_l = 0;

    if (cam->reg_addr_16bit) {
        ret = i2c_read_reg16(dev, cam->id_reg_high, &id_h);
        if (ret == ESP_OK) {
            ret = i2c_read_reg16(dev, cam->id_reg_low, &id_l);
        }
    } else {
        ret = i2c_read_reg8(dev, (uint8_t)cam->id_reg_high, &id_h);
        if (ret == ESP_OK) {
            ret = i2c_read_reg8(dev, (uint8_t)cam->id_reg_low, &id_l);
        }
    }

    if (ret == ESP_OK) {
        *chip_id = ((uint16_t)id_h << 8) | id_l;
    }

    i2c_master_bus_rm_device(dev);
    return ret;
}

/**
 * Dump a range of registers for debugging
 */
static void dump_registers(i2c_master_bus_handle_t bus, uint8_t addr, bool reg16bit,
                           uint16_t start_reg, uint16_t count)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = CAM_SCCB_FREQ_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK) return;

    printf("\n  Register dump (0x%02X, %s addr):\n", addr, reg16bit ? "16-bit" : "8-bit");
    printf("       ");
    for (int c = 0; c < 16; c++) printf("  %X", c);
    printf("\n");

    for (uint16_t r = start_reg; r < start_reg + count; r += 16) {
        printf("  %04X:", r);
        for (int c = 0; c < 16 && (r + c) < (start_reg + count); c++) {
            uint8_t val = 0;
            esp_err_t ret;
            if (reg16bit) {
                ret = i2c_read_reg16(dev, r + c, &val);
            } else {
                ret = i2c_read_reg8(dev, (uint8_t)(r + c), &val);
            }
            if (ret == ESP_OK) {
                printf(" %02X", val);
            } else {
                printf(" --");
            }
        }
        printf("\n");
    }

    i2c_master_bus_rm_device(dev);
}

void app_main(void)
{
    printf("\n");
    printf("============================================\n");
    printf("  ESP32-P4 I2C Camera Scanner\n");
    printf("  SCL=GPIO%d  SDA=GPIO%d  Freq=%d Hz\n", CAM_SCCB_SCL_IO, CAM_SCCB_SDA_IO, CAM_SCCB_FREQ_HZ);
    printf("============================================\n\n");

    /* Initialize I2C master bus */
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = CAM_SCCB_SCL_IO,
        .sda_io_num = CAM_SCCB_SDA_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    /* --- Phase 1: Full I2C Bus Scan --- */
    printf("--- Phase 1: I2C Bus Scan (0x03-0x77) ---\n\n");
    printf("     0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F\n");

    uint8_t found_addrs[128];
    int found_count = 0;

    for (int row = 0; row < 8; row++) {
        printf("%02X: ", row * 16);
        for (int col = 0; col < 16; col++) {
            uint8_t addr = row * 16 + col;
            if (addr < 0x03 || addr > 0x77) {
                printf("   ");
                continue;
            }
            if (i2c_probe_addr(bus, addr) == ESP_OK) {
                printf("%02X ", addr);
                if (found_count < 128) {
                    found_addrs[found_count++] = addr;
                }
            } else {
                printf("-- ");
            }
        }
        printf("\n");
    }

    printf("\nFound %d device(s) on bus.\n", found_count);
    if (found_count == 0) {
        printf("\n*** No I2C devices found! ***\n");
        printf("Possible causes:\n");
        printf("  - Camera not connected or not seated properly\n");
        printf("  - Wrong I2C pins (try other GPIO pairs)\n");
        printf("  - Camera needs power/reset sequence\n");
        printf("  - Pull-up resistors missing (internal pull-ups may be too weak)\n");
        goto cleanup;
    }

    /* --- Phase 2: Camera Identification --- */
    printf("\n--- Phase 2: Camera Identification ---\n\n");

    bool identified = false;

    for (int i = 0; i < found_count; i++) {
        uint8_t addr = found_addrs[i];
        printf("Device at 0x%02X:\n", addr);

        /* Try matching against known cameras */
        for (int c = 0; c < NUM_KNOWN_CAMERAS; c++) {
            if (known_cameras[c].i2c_addr_7bit != addr) continue;

            uint16_t chip_id = 0;
            esp_err_t ret = read_chip_id(bus, &known_cameras[c], &chip_id);

            if (ret == ESP_OK) {
                printf("  Chip ID read: 0x%04X (expected 0x%04X for %s)\n",
                       chip_id, known_cameras[c].expected_id, known_cameras[c].name);

                if (chip_id == known_cameras[c].expected_id) {
                    printf("  >>> MATCH: %s <<<\n", known_cameras[c].name);
                    identified = true;
                }
            } else {
                printf("  Failed to read ID regs (0x%04X/0x%04X) for %s candidate\n",
                       known_cameras[c].id_reg_high, known_cameras[c].id_reg_low,
                       known_cameras[c].name);
            }
        }

        /* Dump registers for further analysis */
        printf("\n  --- Register dumps for manual identification ---\n");

        /* OV-style: 16-bit addr, chip ID at 0x300A-0x300F */
        dump_registers(bus, addr, true, 0x3000, 16);

        /* OV-style: 16-bit addr, more ID regs 0x3100-0x310F */
        dump_registers(bus, addr, true, 0x3100, 16);

        /* SC-style: 16-bit addr, 0x3107/0x3108 */
        /* (already covered in 0x3100 dump above) */

        /* GC / OV2640-style: 8-bit addr, 0x00-0x0F and 0xF0-0xFF */
        dump_registers(bus, addr, false, 0x00, 16);
        dump_registers(bus, addr, false, 0xF0, 16);

        /* IMX-style: 16-bit addr, 0x0000-0x001F */
        dump_registers(bus, addr, true, 0x0000, 32);

        printf("\n");
    }

    if (!identified) {
        printf("--- No known camera matched. ---\n");
        printf("Use the register dumps above to identify manually.\n");
        printf("Common chip ID locations:\n");
        printf("  OV:  16-bit addr 0x300A/0x300B\n");
        printf("  SC:  16-bit addr 0x3107/0x3108\n");
        printf("  IMX: 16-bit addr 0x0000/0x0001\n");
        printf("  GC:  8-bit addr  0xF0/0xF1\n");
    }

cleanup:
    printf("\n============================================\n");
    printf("  Scan complete.\n");
    printf("============================================\n");

    i2c_del_master_bus(bus);

    /* Keep alive so serial monitor stays connected */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
