#pragma once
// ============================================================================
//  ASSI — Autonomous System Status Indicator (pasek WS2815)
//
//  Wzorce wg FS Rules (DV):
//    AS Off        → wyłączony
//    AS Ready      → żółty, ciągły
//    AS Driving    → żółty, migający
//    AS Emergency  → niebieski, migający
//    AS Finished   → niebieski, ciągły
//  Miganie: 2–5 Hz, wypełnienie 50 % (tu 3 Hz).
// ============================================================================
#include <cstddef>
#include <cstdint>

/// Liczba diod na pasku ASSI. Dopasuj do faktycznego paska.
constexpr std::size_t ASSI_LED_COUNT = 14;

enum class AssiState : uint8_t {
    OFF = 0,
    READY,
    DRIVING,
    EMERGENCY,
    FINISHED,
};

bool assi_init();
void assi_set_state(AssiState s);
AssiState assi_get_state();

/// Renderuje bieżący stan i wysyła ramkę. Wołać cyklicznie (np. co 10 ms).
void assi_update(uint32_t now_ms);

/// Sekwencja testowa (zapętlona):
///   1. kolory R, G, B, W  — sprawdzenie kolejności GRB i wszystkich kanałów
///   2. "chase" — jedna dioda biegnie po pasku, sprawdza każdy piksel
///   3. wszystkie stany AS po kolei (OFF → READY → DRIVING → EMERGENCY → FINISHED)
void assi_test_update(uint32_t now_ms);

/// Restartuje sekwencję testową od kroku 0 przy następnym assi_test_update().
void assi_test_restart();

/// Numer bieżącego kroku testu (do podglądu w debuggerze).
uint8_t assi_test_step();
