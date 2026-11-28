#include "WS2815.hpp"

extern "C" {
#include "main.h"
}

namespace ws2815 {
namespace {

constexpr std::size_t BITS_PER_LED = 24;
constexpr uint16_t    CODE_0       = 0x0E00; // 111 000000000
constexpr uint16_t    CODE_1       = 0x0FF0; // 11111111 0000
constexpr uint32_t    BIT_TIME_NS  = 1200;   // 12 bitów SPI × 100 ns

SPI_HandleTypeDef s_spi{};
DMA_HandleTypeDef s_dma{};

Rgb      s_pixels[MAX_LEDS]{};
uint16_t s_tx[MAX_LEDS * BITS_PER_LED]{};

std::size_t s_count{0};
uint8_t     s_brightness{255};
bool        s_ready{false};
uint32_t    s_last_show_ms{0};
uint32_t    s_min_interval_ms{1};
uint32_t    s_errors{0};

inline uint8_t scale(uint8_t v) {
    return static_cast<uint8_t>((static_cast<uint16_t>(v) * (s_brightness + 1u)) >> 8);
}

inline uint16_t *encode_byte(uint16_t *out, uint8_t v) {
    for (uint8_t mask = 0x80; mask != 0; mask >>= 1)
        *out++ = (v & mask) ? CODE_1 : CODE_0;
    return out;
}

void encode() {
    uint16_t *out = s_tx;
    for (std::size_t i = 0; i < s_count; ++i) {
        // WS2815: kolejność GRB, MSB first
        out = encode_byte(out, scale(s_pixels[i].g));
        out = encode_byte(out, scale(s_pixels[i].r));
        out = encode_byte(out, scale(s_pixels[i].b));
    }
}

} // namespace

bool init(std::size_t led_count) {
    if (led_count == 0 || led_count > MAX_LEDS)
        return false;
    s_count = led_count;

    // Czas jednej ramki + reset (>280 µs) zaokrąglony w górę do ms, +1 ms zapasu
    // na granulację HAL_GetTick().
    const uint32_t frame_us = static_cast<uint32_t>(s_count * BITS_PER_LED) * BIT_TIME_NS / 1000u;
    s_min_interval_ms       = (frame_us + 300u + 999u) / 1000u + 1u;

    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    // PB15 jest już ustawiony jako AF5 SPI2_MOSI w MX_GPIO_Init().

    s_spi.Instance               = SPI2;
    s_spi.Init.Mode              = SPI_MODE_MASTER;
    s_spi.Init.Direction         = SPI_DIRECTION_1LINE; // tylko MOSI (TX)
    s_spi.Init.DataSize          = SPI_DATASIZE_12BIT;
    s_spi.Init.CLKPolarity       = SPI_POLARITY_LOW;
    s_spi.Init.CLKPhase          = SPI_PHASE_1EDGE;
    s_spi.Init.NSS               = SPI_NSS_SOFT;
    s_spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; // 160 MHz / 16 = 10 MHz
    s_spi.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    s_spi.Init.TIMode            = SPI_TIMODE_DISABLE;
    s_spi.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    s_spi.Init.CRCPolynomial     = 7;
    s_spi.Init.CRCLength         = SPI_CRC_LENGTH_DATASIZE;
    s_spi.Init.NSSPMode          = SPI_NSS_PULSE_DISABLE; // brak przerw między ramkami!
    if (HAL_SPI_Init(&s_spi) != HAL_OK)
        return false;

    s_dma.Instance                 = DMA1_Channel1;
    s_dma.Init.Request             = DMA_REQUEST_SPI2_TX;
    s_dma.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    s_dma.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_dma.Init.MemInc              = DMA_MINC_ENABLE;
    s_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_dma.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    s_dma.Init.Mode                = DMA_NORMAL;
    s_dma.Init.Priority            = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&s_dma) != HAL_OK)
        return false;

    // Tryb polling (bez przerwań): DMA karmi SPI2->DR, my sprawdzamy CNDTR.
    SPI_1LINE_TX(&s_spi);
    SET_BIT(SPI2->CR2, SPI_CR2_TXDMAEN);
    __HAL_SPI_ENABLE(&s_spi);

    clear();
    s_ready        = true;
    s_last_show_ms = HAL_GetTick();
    return true;
}

std::size_t size() { return s_count; }

void set_brightness(uint8_t brightness) { s_brightness = brightness; }

void set(std::size_t idx, Rgb c) {
    if (idx < s_count)
        s_pixels[idx] = c;
}

void fill(Rgb c) {
    for (std::size_t i = 0; i < s_count; ++i)
        s_pixels[i] = c;
}

void clear() { fill({0, 0, 0}); }

bool busy() {
    if (!s_ready)
        return false;
    if (s_dma.State == HAL_DMA_STATE_BUSY && __HAL_DMA_GET_COUNTER(&s_dma) != 0u)
        return true;
    // DMA skończyło, ale FIFO/rejestr przesuwny SPI jeszcze wysyła
    return (SPI2->SR & (SPI_SR_FTLVL | SPI_SR_BSY)) != 0u;
}

bool show() {
    if (!s_ready || busy())
        return false;

    const uint32_t now = HAL_GetTick();
    if (now - s_last_show_ms < s_min_interval_ms)
        return false;

    encode();

    // Poprzedni transfer zakończony — przywróć stan READY (polling mode).
    if (s_dma.State == HAL_DMA_STATE_BUSY)
        (void)HAL_DMA_Abort(&s_dma);

    if (HAL_DMA_Start(&s_dma, reinterpret_cast<uint32_t>(s_tx),
                      reinterpret_cast<uint32_t>(&SPI2->DR),
                      static_cast<uint32_t>(s_count * BITS_PER_LED)) != HAL_OK) {
        s_errors++;
        return false;
    }
    s_last_show_ms = now;
    return true;
}

uint32_t error_count() { return s_errors; }

} // namespace ws2815
