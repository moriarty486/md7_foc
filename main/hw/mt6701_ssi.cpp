/*
 * mt6701_ssi.cpp — MT6701QT SSI Encoder Driver Implementation
 *
 * Uses ESP-IDF spi_master driver in polling mode.
 * SSI protocol:
 *   1. CS LOW  → sensor starts driving DO
 *   2. Clock 25+ bits → read SSI frame
 *   3. CS HIGH → sensor tri-states DO
 *
 * We read 32 bits (4 bytes) in one transaction with CS held low
 * throughout, then extract the 14-bit angle from the SSI frame.
 */

#include "hw/mt6701_ssi.h"
#include "esp_log.h"
#include <cstring>

static const char *TAG = "MT6701SSI";

/* MT6701 polynomial x^6 + x + 1, matching the vendor's 18-bit SSI
 * payload CRC and Espressif's reference MT6701 implementation. */
static const uint8_t s_crc6_table[64] = {
    0x00, 0x03, 0x06, 0x05, 0x0C, 0x0F, 0x0A, 0x09,
    0x18, 0x1B, 0x1E, 0x1D, 0x14, 0x17, 0x12, 0x11,
    0x30, 0x33, 0x36, 0x35, 0x3C, 0x3F, 0x3A, 0x39,
    0x28, 0x2B, 0x2E, 0x2D, 0x24, 0x27, 0x22, 0x21,
    0x23, 0x20, 0x25, 0x26, 0x2F, 0x2C, 0x29, 0x2A,
    0x3B, 0x38, 0x3D, 0x3E, 0x37, 0x34, 0x31, 0x32,
    0x13, 0x10, 0x15, 0x16, 0x1F, 0x1C, 0x19, 0x1A,
    0x0B, 0x08, 0x0D, 0x0E, 0x07, 0x04, 0x01, 0x02,
};

static uint8_t mt6701_crc6(uint32_t payload18)
{
    uint8_t index = (uint8_t)((payload18 >> 12) & 0x3F);
    uint8_t block = (uint8_t)((payload18 >> 6) & 0x3F);
    index = block ^ s_crc6_table[index];
    block = (uint8_t)(payload18 & 0x3F);
    index = block ^ s_crc6_table[index];
    return s_crc6_table[index];
}

/* ─────────────────────────────────────────────────────────────────
 *  Constructor
 * ───────────────────────────────────────────────────────────────── */
MT6701SSI::MT6701SSI(gpio_num_t cs_pin, gpio_num_t clk_pin,
                     gpio_num_t do_pin, spi_host_device_t host)
    : _cs_pin(cs_pin)
    , _clk_pin(clk_pin)
    , _do_pin(do_pin)
    , _host(host)
    , _spi_handle(nullptr)
    , _last_angle_raw(0)
    , _last_status(0)
    , _has_valid_angle(false)
    , _ready(false)
    , _consecutive_invalid_reads(0)
    , _crc_error_count(0)
    , _spi_error_count(0)
{
}

/* ─────────────────────────────────────────────────────────────────
 *  Destructor
 * ───────────────────────────────────────────────────────────────── */
MT6701SSI::~MT6701SSI()
{
    if (_spi_handle) {
        spi_bus_remove_device(_spi_handle);
        _spi_handle = nullptr;
    }
    _ready = false;
}

/* ─────────────────────────────────────────────────────────────────
 *  init — configure SPI bus and add device
 * ───────────────────────────────────────────────────────────────── */
void MT6701SSI::init()
{
    _ready = false;
    _has_valid_angle = false;
    _consecutive_invalid_reads = 0;

    ESP_LOGI(TAG, "Initializing MT6701 SSI: CS=GPIO%d CLK=GPIO%d DO=GPIO%d  host=SPI%d",
             _cs_pin, _clk_pin, _do_pin, _host + 1);

    /* ── Bus configuration ─────────────────────────────── */
    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num    = GPIO_NUM_NC;   /* MT6701 is read-only, no MOSI */
    bus_cfg.miso_io_num    = _do_pin;
    bus_cfg.sclk_io_num    = _clk_pin;
    bus_cfg.quadwp_io_num  = GPIO_NUM_NC;
    bus_cfg.quadhd_io_num  = GPIO_NUM_NC;
    bus_cfg.max_transfer_sz = 32;            /* 4 bytes */

    esp_err_t ret = spi_bus_initialize(_host, &bus_cfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(ret));
        return;
    }

    /* ── Device configuration ──────────────────────────── */
    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.mode           = 2;             /* SPI mode 2: CPOL=1, CPHA=0 */
    dev_cfg.clock_speed_hz = 1 * 1000 * 1000; /* 1 MHz */
    dev_cfg.spics_io_num   = _cs_pin;       /* hardware CS control */
    dev_cfg.queue_size     = 1;
    dev_cfg.flags          = SPI_DEVICE_HALFDUPLEX; /* no MOSI phase needed */
    dev_cfg.cs_ena_pretrans = 0;            /* let SPI driver manage CS timing */
    dev_cfg.cs_ena_posttrans = 0;

    ret = spi_bus_add_device(_host, &dev_cfg, &_spi_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(ret));
        return;
    }

    /* Seed the fallback angle before SimpleFOC initializes its rotation and
     * velocity history. A disconnected or corrupt sensor must stop startup. */
    for (int attempt = 0; attempt < 8 && !_has_valid_angle; attempt++) {
        readRawAngle();
    }
    if (!_has_valid_angle) {
        ESP_LOGE(TAG, "No CRC-valid MT6701 frame on SPI%d", _host + 1);
        spi_bus_remove_device(_spi_handle);
        _spi_handle = nullptr;
        spi_bus_free(_host);
        return;
    }

    /* ── Base class init ───────────────────────────────── */
    this->Sensor::init();
    _ready = true;

    ESP_LOGI(TAG, "MT6701 SSI initialized — CPR=%.0f", (double)MT6701_CPR);
}

/* ─────────────────────────────────────────────────────────────────
 *  getSensorAngle — return mechanical angle in radians [0, 2π)
 * ───────────────────────────────────────────────────────────────── */
float MT6701SSI::getSensorAngle()
{
    uint16_t raw = readRawAngle();
    float angle_rad = ((float)raw / MT6701_CPR) * 6.283185307f; /* _2PI */
    return angle_rad;
}

/* ─────────────────────────────────────────────────────────────────
 *  readRawAngle — SSI read of the 14-bit angle register
 *
 *  MT6701 SSI frame (25 bits, MSB first):
 *    [24]    dummy / always 0
 *    [23:10] 14-bit angle (0–16383)
 *    [ 9: 6] 4-bit status
 *    [ 5: 0] 6-bit CRC
 *
 *  We read 32 bits, so the SSI frame occupies bits [31:7].
 *  Angle sits at bits [30:17] of the 32-bit word.
 * ───────────────────────────────────────────────────────────────── */
uint16_t MT6701SSI::readRawAngle()
{
    for (int attempt = 0; attempt < 3; attempt++) {
        spi_transaction_t trans = {};
        trans.flags    = SPI_TRANS_USE_RXDATA;
        trans.length   = 0;
        trans.rxlength = 32;

        esp_err_t ret = spi_device_polling_transmit(_spi_handle, &trans);
        if (ret != ESP_OK) {
            _spi_error_count++;
            if (_spi_error_count == 1 || (_spi_error_count % 1000) == 0) {
                ESP_LOGW(TAG, "SPI%d read errors: %lu (%s)", _host + 1,
                         (unsigned long)_spi_error_count, esp_err_to_name(ret));
            }
            continue;
        }

        uint32_t raw32 = ((uint32_t)trans.rx_data[0] << 24)
                       | ((uint32_t)trans.rx_data[1] << 16)
                       | ((uint32_t)trans.rx_data[2] <<  8)
                       |  (uint32_t)trans.rx_data[3];

        uint32_t payload18 = (raw32 >> 13) & 0x3FFFF;
        uint8_t received_crc = (uint8_t)((raw32 >> 7) & 0x3F);
        uint8_t expected_crc = mt6701_crc6(payload18);
        if (received_crc != expected_crc) {
            _crc_error_count++;
            if (_crc_error_count == 1 || (_crc_error_count % 1000) == 0) {
                ESP_LOGW(TAG, "SPI%d CRC errors: %lu", _host + 1,
                         (unsigned long)_crc_error_count);
            }
            continue;
        }

        _last_angle_raw = (uint16_t)((raw32 >> 17) & 0x3FFF);
        _last_status = (uint8_t)((raw32 >> 13) & 0x0F);
        _has_valid_angle = true;
        _consecutive_invalid_reads = 0;
        return _last_angle_raw;
    }

    _consecutive_invalid_reads++;
    return _last_angle_raw;
}
