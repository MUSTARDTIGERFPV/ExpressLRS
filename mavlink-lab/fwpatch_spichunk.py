import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# The ESP32 SPIEx path is one hardware-FIFO shot (data_buf = 16 words = 64 bytes). Longer transfers overrun into the
# next SPI registers. Split radio buffer reads/writes into <= 60-byte pieces at increasing FIFO offsets.
H = 'lib/SX1280Driver/SX1280_hal.cpp'
rep(H, '''void ICACHE_RAM_ATTR SX1280Hal::WriteBuffer(uint8_t offset, uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber)
{
    WORD_ALIGNED_ATTR uint8_t OutBuffer[WORD_PADDED(size + 2)] = {''', '''#define SX1280_SPI_CHUNK 60
void ICACHE_RAM_ATTR SX1280Hal::WriteBuffer(uint8_t offset, uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber)
{
    while (size > SX1280_SPI_CHUNK)
    {
        WriteBuffer(offset, buffer, SX1280_SPI_CHUNK, radioNumber);
        offset += SX1280_SPI_CHUNK;
        buffer += SX1280_SPI_CHUNK;
        size -= SX1280_SPI_CHUNK;
    }
    WORD_ALIGNED_ATTR uint8_t OutBuffer[WORD_PADDED(size + 2)] = {''')
rep(H, '''void ICACHE_RAM_ATTR SX1280Hal::ReadBuffer(uint8_t offset, uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber)
{
    WORD_ALIGNED_ATTR uint8_t OutBuffer[WORD_PADDED(size + 3)] = {''', '''void ICACHE_RAM_ATTR SX1280Hal::ReadBuffer(uint8_t offset, uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber)
{
    while (size > SX1280_SPI_CHUNK)
    {
        ReadBuffer(offset, buffer, SX1280_SPI_CHUNK, radioNumber);
        offset += SX1280_SPI_CHUNK;
        buffer += SX1280_SPI_CHUNK;
        size -= SX1280_SPI_CHUNK;
    }
    WORD_ALIGNED_ATTR uint8_t OutBuffer[WORD_PADDED(size + 3)] = {''')
