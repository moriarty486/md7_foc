/*
 * mt6701_ssi.h — MT6701QT Magnetic Encoder SSI Driver (ESP-IDF)
 *
 * Implements the Sensor interface for the SimpleFOC library using
 * the MT6701's SSI (Synchronous Serial Interface) output mode.
 *
 * Pin mapping (MT6701 → ESP32):
 *   A / DO  → MISO (data output from sensor)
 *   B / CLK → SCLK (clock from master)
 *   Z / CSN → CS   (chip select, active low)
 *
 * SSI frame (25 bits): 1 dummy | 14 angle | 4 status | 6 CRC
 * SPI mode 2 (CPOL=1, CPHA=0): clock idle high, sample on falling edge.
 */

#pragma once

#include "common/base_classes/Sensor.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

/* ── MT6701 constants ──────────────────────────────────────────── */
#define MT6701_CPR         16384.0f   /* counts per revolution (14-bit) */

/* ── MT6701 status field bits (4-bit field in SSI frame) ──────── */
#define MT6701_ST_MAG_HIGH  0x8       /* magnetic field too strong     */
#define MT6701_ST_MAG_LOW   0x4       /* magnetic field too weak       */
#define MT6701_ST_RESV1     0x2       /* reserved                      */
#define MT6701_ST_RESV0     0x1       /* reserved / tracking error     */

class MT6701SSI : public Sensor {
public:
    /**
     * @param cs_pin  Chip select pin (Z / CSN)
     * @param clk_pin Clock pin (B / CLK)
     * @param do_pin  Data output pin (A / DO)
     * @param host    SPI host peripheral (default SPI2_HOST)
     */
    MT6701SSI(gpio_num_t cs_pin, gpio_num_t clk_pin, gpio_num_t do_pin,
              spi_host_device_t host = SPI2_HOST);
    ~MT6701SSI();

    /** Initialise the SPI bus, add device, and call Sensor::init(). */
    void init();

    /** Return mechanical angle in radians [0, 2π). */
    float getSensorAngle() override;

    /** True after SPI setup and at least one CRC-valid SSI frame. */
    bool isReady() const { return _ready; }

    /** False after a sustained run of invalid frames; requires reboot. */
    bool isHealthy() const { return _ready && _consecutive_invalid_reads < 10; }

    /** Return last-read 4-bit status field (magnetic field flags). */
    uint8_t getFieldStatus() const { return _last_status; }

    /** Check if magnetic field is too strong. */
    bool isMagTooStrong() const { return (_last_status & MT6701_ST_MAG_HIGH) != 0; }

    /** Check if magnetic field is too weak. */
    bool isMagTooWeak()  const { return (_last_status & MT6701_ST_MAG_LOW)  != 0; }

private:
    /** Read raw 14-bit angle + 4-bit status via SSI. */
    uint16_t readRawAngle();

    gpio_num_t          _cs_pin;
    gpio_num_t          _clk_pin;
    gpio_num_t          _do_pin;
    spi_host_device_t   _host;
    spi_device_handle_t _spi_handle;
    uint16_t            _last_angle_raw;
    uint8_t             _last_status;  /* cached status from last SSI read */
    bool                _has_valid_angle;
    bool                _ready;
    uint32_t            _consecutive_invalid_reads;
    uint32_t            _crc_error_count;
    uint32_t            _spi_error_count;
};
