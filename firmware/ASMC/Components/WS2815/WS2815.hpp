#pragma once
// ============================================================================
//  WS2815 — driver paska LED (ASSI) przez SPI2_MOSI + DMA1_Channel1
//
//  Sprzęt: PB15 (ASSI_SIG1, AF5 SPI2_MOSI) → 74AHCT1G125 (3V3→5V) → ASSI_OUT1
//
//  Kodowanie: SPI 10 MHz (160 MHz / 16), ramka 12-bit = 1 bit WS2815 (1,2 µs)
//    bit 0 → 0b1110'0000'0000  T0H = 300 ns, T0L = 900 ns
//    bit 1 → 0b1111'1111'0000  T1H = 800 ns, T1L = 400 ns
//  Reset/latch: linia LOW > 280 µs między wywołaniami show().
//
//  Zasilanie paska idzie z kanału PDU ASSI (IC1 OUT1) — bez niego paska nie
//  zobaczysz, choć dane wychodzą poprawnie.
// ============================================================================
#include <cstddef>
#include <cstdint>

namespace ws2815 {

struct Rgb {
    uint8_t r{0};
    uint8_t g{0};
    uint8_t b{0};
};

constexpr std::size_t MAX_LEDS = 64;

/// Konfiguruje SPI2 + DMA. Zwraca false przy błędzie HAL lub złym led_count.
bool init(std::size_t led_count);

std::size_t size();

/// Globalna jasność 0–255 (skaluje wszystkie kolory przy show()).
void set_brightness(uint8_t brightness);

void set(std::size_t idx, Rgb c);
void fill(Rgb c);
void clear();

/// true dopóki DMA/SPI wysyła poprzednią ramkę.
bool busy();

/// Nieblokujące: koduje bufor i startuje DMA. Zwraca false gdy poprzednia
/// transmisja trwa albo nie minął czas resetu (wtedy zawołaj ponownie później).
bool show();

/// Licznik błędów (nieudany start DMA itp.) — do podglądu w debuggerze/CAN.
uint32_t error_count();

} // namespace ws2815
