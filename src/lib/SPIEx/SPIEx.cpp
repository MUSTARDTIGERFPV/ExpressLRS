#include "SPIEx.h"

#if defined(PLATFORM_ESP32)
#include <soc/spi_struct.h>
#endif

#if defined(PLATFORM_ESP32)
// The ESP32 SPI data buffer is 16 words (64 bytes). A longer transfer used to run off the end of data_buf into the
// registers behind it (an MLINK 128 B packet broke the SX1280 that way). Longer transfers now go out in 64-byte
// pieces with CS held low in between (cs_keep_active, as ESP-IDF's spi_ll_master_keep_cs), so the radio sees one
// command and every driver gets it, including the LR1121/LR2021 single-shot commands (WriteBuffer8+SetTx etc.).
#define SPIEX_FIFO_BYTES 64

static inline void ICACHE_RAM_ATTR spiExKeepCs(spi_dev_t *spi, bool keep)
{
#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
    spi->misc.cs_keep_active = keep;
#else
    spi->pin.cs_keep_active = keep;
#endif
}
#endif

void ICACHE_RAM_ATTR SPIExClass::_transfer(uint8_t cs_mask, uint8_t *data, uint32_t size, bool reading)
{
    if (size == 0)
        return;
#if defined(PLATFORM_ESP32)
    spi_dev_t *spi = *(reinterpret_cast<spi_dev_t**>(bus()));
    // wait for SPI to become non-busy
    while(spi->cmd.usr) {}

    // Set the CS pins which we want controlled by the SPI module for this operation
    spiDisableSSPins(bus(), ~cs_mask);
    spiEnableSSPins(bus(), cs_mask);

#if !defined(PLATFORM_ESP32_S3) && !defined(PLATFORM_ESP32_C3)
    bool releaseCs = false;
#endif
    if (size > SPIEX_FIFO_BYTES)
    {
        // all but the last piece: CS stays low, wait for each piece (and copy it back when reading)
        spiExKeepCs(spi, true);
        while (size > SPIEX_FIFO_BYTES)
        {
#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
            spi->ms_dlen.ms_data_bitlen = (SPIEX_FIFO_BYTES * 8) - 1;
#else
            spi->mosi_dlen.usr_mosi_dbitlen = (SPIEX_FIFO_BYTES * 8) - 1;
            spi->miso_dlen.usr_miso_dbitlen = (SPIEX_FIFO_BYTES * 8) - 1;
#endif
            auto * const w = reinterpret_cast<uint32_t *>(data);
            for (int i = 0; i < SPIEX_FIFO_BYTES / 4; i++)
                spi->data_buf[i] = w[i];
#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
            spi->cmd.update = 1;
            while (spi->cmd.update) {}
#endif
            spi->cmd.usr = 1;
            while (spi->cmd.usr) {}
            if (reading)
                for (int i = 0; i < SPIEX_FIFO_BYTES / 4; i++)
                    w[i] = spi->data_buf[i];
            data += SPIEX_FIFO_BYTES;
            size -= SPIEX_FIFO_BYTES;
        }
        // the last piece releases CS when it ends. S3/C3 latch misc at cmd.update (below), as ESP-IDF does it; the
        // ESP32's pin register acts at once, so there it is cleared only after the last piece has started (no CS
        // glitch in the gap)
#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
        spiExKeepCs(spi, false);
#else
        releaseCs = true;
#endif
    }

#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
    spi->ms_dlen.ms_data_bitlen = (size*8)-1;
#else
    spi->mosi_dlen.usr_mosi_dbitlen = ((size * 8) - 1);
    spi->miso_dlen.usr_miso_dbitlen = ((size * 8) - 1);
#endif

    // write the data to the SPI FIFO
    const uint32_t words = (size + 3) / 4;
    auto * const wordsBuf = reinterpret_cast<uint32_t *>(data);
    for(int i=0; i<words; i++)
    {
        spi->data_buf[i] = wordsBuf[i]; //copy buffer to spi fifo
    }

#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
    spi->cmd.update = 1;
    while (spi->cmd.update) {}
#endif
    // start the SPI module
    spi->cmd.usr = 1;
#if !defined(PLATFORM_ESP32_S3) && !defined(PLATFORM_ESP32_C3)
    if (releaseCs)
        spiExKeepCs(spi, false); // CS goes high when this last piece ends
#endif

    if (reading)
    {
        // wait for SPI write to complete
        while(spi->cmd.usr) {}

        for(int i=0; i<words; i++)
        {
            wordsBuf[i] = spi->data_buf[i]; //copy spi fifo to buffer
        }
    }
#elif defined(PLATFORM_ESP8266)
    // we support only one hardware controlled CS pin, so theres nothing to do to configure it at this point

    // wait for SPI to become non-busy
    while(SPI1CMD & SPIBUSY) {}

    // Set in/out Bits to transfer
    const uint32_t mask = ~((SPIMMOSI << SPILMOSI) | (SPIMMISO << SPILMISO));
    const auto bits = (size * 8) - 1;
    SPI1U1 = ((SPI1U1 & mask) | ((bits << SPILMOSI) | (bits << SPILMISO)));

    // write the data to the SPI FIFO
    volatile uint32_t * const fifoPtr = &SPI1W0;
    const uint8_t outSize = ((size + 3) / 4);
    uint32_t * const dataPtr = (uint32_t*) data;
    for(int i=0; i<outSize; i++)
    {
        fifoPtr[i] = dataPtr[i];
    }

    // start the SPI module
    SPI1CMD |= SPIBUSY;

    if (reading)
    {
        // wait for SPI write to complete
        while(SPI1CMD & SPIBUSY) {}

        // read data from the FIFO back to the application buffer
        for(int i=0; i<outSize; i++)
        {
            dataPtr[i] = fifoPtr[i];
        }
    }
#endif
}

#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
SPIExClass SPIEx(FSPI);
#elif defined(PLATFORM_ESP32)
SPIExClass SPIEx(VSPI);
#else
SPIExClass SPIEx;
#endif
