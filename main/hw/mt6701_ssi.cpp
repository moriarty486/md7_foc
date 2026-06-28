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
    , _last_status(0)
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
}

/* ─────────────────────────────────────────────────────────────────
 *  init — configure SPI bus and add device
 * ───────────────────────────────────────────────────────────────── */
void MT6701SSI::init()
{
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

    /* ── Base class init ───────────────────────────────── */
    this->Sensor::init();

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
    /* ── Prepare transaction ────────────────────────────── */
    spi_transaction_t trans = {};
    trans.flags    = SPI_TRANS_USE_RXDATA;   /* use rx_data[] shortcut */
    trans.length   = 0;                       /* no MOSI bits to send     */
    trans.rxlength = 32;                      /* read 32 bits = 4 bytes   */

    esp_err_t ret = spi_device_polling_transmit(_spi_handle, &trans);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI transmit error: %s", esp_err_to_name(ret));
        return 0;
    }

    /* rx_data[0..3] contain the 4 received bytes (MSB first).
     * Assemble into a 32-bit word.                               */
    uint32_t raw32 = ((uint32_t)trans.rx_data[0] << 24)
                   | ((uint32_t)trans.rx_data[1] << 16)
                   | ((uint32_t)trans.rx_data[2] <<  8)
                   |  (uint32_t)trans.rx_data[3];

    /* ── Extract 14-bit angle ─────────────────────────────
     * SSI frame sits at bits [31:7] of the 32-bit word.
     * Angle is bits [30:17]:
     *   raw32 bit 31 = dummy
     *   raw32 bits 30..17 = angle[13:0] (14 bits)             */
    uint16_t angle = (raw32 >> 17) & 0x3FFF;

    /* ── Cache 4-bit status field ────────────────────────
     * Status sits at raw32 bits [16:13] (SSI bits [9:6]) */
    _last_status = (raw32 >> 13) & 0x0F;

    return angle;
}
