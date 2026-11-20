#pragma once

#include <driver/gpio.h>
#include <driver/i2s.h>

// T3-S3 SX1280PA header pins. These are not used by radio, SD, OLED, or USB.
// ESP32 master shares the same I2S bus with the PCM5122:
//   ESP32 GPIO 25  ->  PCM5122 BCK   and T3-S3 GPIO 15
//   ESP32 GPIO 33  ->  PCM5122 WSEL  and T3-S3 GPIO 16
//   ESP32 GPIO 32  ->  PCM5122 DIN   and T3-S3 GPIO 38
//   GND common. Leave PCM5122 MCK unconnected.
#define I2S_LINK_PORT        I2S_NUM_0
#define I2S_LINK_BCK_PIN     15
#define I2S_LINK_WS_PIN      16
#define I2S_LINK_SD_PIN      38
#define I2S_LINK_DMA_COUNT   8
#define I2S_LINK_DMA_LEN     64

inline bool i2sLinkBegin(i2s_mode_t direction, uint32_t sampleRate)
{
    i2s_config_t cfg = {
        .mode = direction,
        .sample_rate = sampleRate,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = I2S_LINK_DMA_COUNT,
        .dma_buf_len = I2S_LINK_DMA_LEN,
        .use_apll = false,
        .tx_desc_auto_clear = (direction & I2S_MODE_TX) != 0,
        .fixed_mclk = 0,
    };

    i2s_pin_config_t pins = {
        .mck_io_num = I2S_PIN_NO_CHANGE,
        .bck_io_num = I2S_LINK_BCK_PIN,
        .ws_io_num = I2S_LINK_WS_PIN,
        .data_out_num = (direction & I2S_MODE_TX) ? I2S_LINK_SD_PIN : I2S_PIN_NO_CHANGE,
        .data_in_num = (direction & I2S_MODE_RX) ? I2S_LINK_SD_PIN : I2S_PIN_NO_CHANGE,
    };

    if (i2s_driver_install(I2S_LINK_PORT, &cfg, 0, NULL) != ESP_OK) {
        return false;
    }
    if (i2s_set_pin(I2S_LINK_PORT, &pins) != ESP_OK) {
        return false;
    }
    // Weakest pad drive: 512 kHz I2S edges sit next to the 2.4 GHz radio.
    gpio_set_drive_capability((gpio_num_t)I2S_LINK_BCK_PIN, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)I2S_LINK_WS_PIN, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)I2S_LINK_SD_PIN, GPIO_DRIVE_CAP_0);
    i2s_zero_dma_buffer(I2S_LINK_PORT);
    return true;
}

inline void i2sLinkStop()
{
    i2s_stop(I2S_LINK_PORT);
}

inline void i2sLinkStart()
{
    i2s_zero_dma_buffer(I2S_LINK_PORT);
    i2s_start(I2S_LINK_PORT);
}

inline bool i2sLinkBeginSlaveRx(uint32_t sampleRate)
{
    return i2sLinkBegin((i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_RX), sampleRate);
}

inline bool i2sLinkBeginMasterTx(uint32_t sampleRate)
{
    if (!i2sLinkBegin((i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX), sampleRate)) {
        return false;
    }
    i2sLinkStop();
    return true;
}
