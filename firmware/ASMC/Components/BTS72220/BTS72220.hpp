/**
 * @file BTS72220.hpp
 * @brief Sterownik niskopoziomowy Infineon BTS72220-4ESA (SPOC+2).
 *
 * Jedna instancja odpowiada jednemu układowi z osobnym pinem CS.
 * Nie obsługuje konfiguracji daisy-chain. Brak logiki aplikacyjnej —
 * wyłącznie operacje na rejestrach, ramkach SPI i diagnostyka.
 *
 * @par Wymagania SPI (nota aplikacyjna, rozdz. 10)
 * - Tryb 1: CPOL=0, CPHA=1 (SI próbkowane na zboczu opadającym SCLK)
 * - 8 bit, MSB first, f_SCLK ≤ 5 MHz
 * - CS sterowany programowo (GPIO), w spoczynku wysoki
 *
 * @par Protokół odpowiedzi
 * Odpowiedź na komendę N przychodzi w ramce N+1 (rozdz. 10.5 noty).
 * Każda operacja wysyła komendę i odczytuje STDDIAG, dzięki czemu
 * stan układu (TER, SLP, VSMON, LHI) aktualizowany jest bezpłatnie
 * przy każdym transferze.
 */

#pragma once

#include <cstdint>

extern "C" {
#include "main.h"
}

/// Przestrzeń nazw sterownika BTS72220.
namespace BTS {

/// Liczba kanałów wyjściowych w jednym układzie.
constexpr uint8_t CHANNEL_COUNT = 4;

// ============================================================================
//  Ramki SPI (tabele 32, 34–37, 41 noty aplikacyjnej)
// ============================================================================

/** @brief Kody komend i funkcje pomocnicze do budowania bajtów SPI. */
namespace cmd {
    constexpr uint8_t READ_WRNDIAG = 0x01; ///< Odczyt rejestru WRNDIAG
    constexpr uint8_t READ_STDDIAG = 0x02; ///< Odczyt rejestru STDDIAG
    constexpr uint8_t READ_ERRDIAG = 0x03; ///< Odczyt rejestru ERRDIAG
    constexpr uint8_t READ_OUT     = 0x00; ///< Odczyt rejestru OUT
    constexpr uint8_t READ_OCR     = 0x04; ///< Odczyt rejestru OCR
    constexpr uint8_t READ_KRC     = 0x05; ///< Odczyt rejestru KRC
    constexpr uint8_t READ_HWCR    = 0x06; ///< Odczyt rejestru HWCR
    constexpr uint8_t READ_DCR     = 0x07; ///< Odczyt rejestru DCR
    constexpr uint8_t READ_RCS     = 0x08; ///< Odczyt rejestru RCS
    constexpr uint8_t READ_SRC     = 0x09; ///< Odczyt rejestru SRC
    constexpr uint8_t READ_RCD     = 0x0C; ///< Odczyt rejestru RCD
    constexpr uint8_t READ_PCS     = 0x0D; ///< Odczyt rejestru PCS
    constexpr uint8_t READ_ICS     = 0x0E; ///< Odczyt rejestru ICS

    /// @brief Buduje bajt zapisu rejestru OUT (100x dddd). Niezależny od DCR.SWR.
    constexpr uint8_t write_out(uint8_t mask)  { return 0x80 | (mask & 0x0F); }
    /// @brief Buduje bajt zapisu rejestru OCR (przy DCR.SWR=0).
    constexpr uint8_t write_ocr(uint8_t mask)  { return 0xC0 | (mask & 0x0F); }
    /// @brief Buduje bajt zapisu rejestru KRC (przy DCR.SWR=0).
    constexpr uint8_t write_krc(uint8_t mask)  { return 0xD0 | (mask & 0x0F); }
    /**
     * @brief Buduje bajt zapisu rejestru HWCR (przy DCR.SWR=0).
     * @param col Bit COL — zbiorowe wyłączenie kanałów
     * @param rst Bit RST — reset liczników restartów
     * @param clc Bit CLC — kasowanie zatrzasków ERRDIAG
     */
    constexpr uint8_t write_hwcr(bool col, bool rst, bool clc) {
        return 0xE0 | (col ? 0x04 : 0) | (rst ? 0x02 : 0) | (clc ? 0x01 : 0);
    }
    /// @brief Buduje bajt zapisu rejestru RCD (przy DCR.SWR=1).
    constexpr uint8_t write_rcd(uint8_t mask)  { return 0xC0 | (mask & 0x0F); }
    /**
     * @brief Buduje bajt zapisu rejestru DCR (zawsze dostępny).
     * @param swr Bit SWR — przełącza cel zapisu (0 = KRC/OCR, 1 = RCD)
     * @param mux Bity MUX[2:0] — wybór trybu pomiaru IS
     */
    constexpr uint8_t write_dcr(bool swr, uint8_t mux) {
        return 0xF0 | (swr ? 0x08 : 0) | (mux & 0x07);
    }
} // namespace cmd

/** @brief Stałe dla pola MUX w rejestrze DCR. */
namespace mux {
    constexpr uint8_t VERIFY    = 0b101; ///< Tryb weryfikacji pomiaru (I_IS ≈ 500 µA)
    constexpr uint8_t SENSE_OFF = 0b110; ///< IS w stanie wysokiej impedancji
    constexpr uint8_t SLEEP     = 0b111; ///< Tryb uśpienia układu
} // namespace mux

// ============================================================================
//  Typy danych
// ============================================================================

/**
 * @brief Zawartość rejestru STDDIAG.
 *
 * Automatycznie aktualizowana po każdym transferze SPI.
 * Format: 00 TER CSV LHI SLP SBM VSMON.
 */
struct StdDiag {
    uint8_t raw{0x24}; ///< Surowa wartość rejestru (domyślna po POR: 0x24)

    bool ter()   const { return raw & 0x20; } ///< Błąd transmisji / reset VDD
    bool csv()   const { return raw & 0x10; } ///< Błąd sumy kontrolnej ramki SPI
    bool lhi()   const { return raw & 0x08; } ///< Wysoki poziom na pinie LHI
    bool slp()   const { return raw & 0x04; } ///< Układ w trybie Sleep
    bool sbm()   const { return raw & 0x02; } ///< VDS powyżej progu (wybrany kanał MUX)
    bool vsmon() const { return raw & 0x01; } ///< Napięcie VS poniżej progu V_S(UV)
};

/** @brief Kody błędów zwracane przez wszystkie metody sterownika. */
enum class Status : uint8_t {
    OK,           ///< Operacja zakończona sukcesem
    SPI_ERROR,    ///< Błąd HAL (timeout, arbitraż, zajęte SPI)
    BAD_RESPONSE, ///< Odpowiedź niezgodna z oczekiwanym wzorcem bitowym
    BAD_ARG,      ///< Nieprawidłowy argument (np. numer kanału > 3)
};

/** @brief Parametry konfiguracyjne przekazywane do @ref Bts72220::init(). */
struct Config {
    uint8_t krc_low_range_mask{0};     ///< KRC.KRCn = 1 → niski zakres k_ILIS (lepsza rozdzielczość przy małych prądach)
    uint8_t ocr_low_threshold_mask{0}; ///< OCR.OCTn = 1 → niższy sprzętowy próg przeciążenia
    uint8_t rcd_latch_mask{0};         ///< RCD.RCDn = 1 → brak auto-restartu (tryb zatrzaskowy)
};

// ============================================================================
//  Klasa sterownika
// ============================================================================

/**
 * @brief Sterownik jednego układu BTS72220-4ESA.
 *
 * @par Wątek bezpieczeństwa
 * Brak własnych mechanizmów synchronizacji. Ochronę przed równoległym
 * dostępem zapewnia warstwa wyżej (PDU_Task).
 */
class Bts72220 {
public:
    /**
     * @brief Konstruktor — przypisuje peryferia SPI i CS.
     * @param hspi    Uchwyt SPI (skonfigurowany przez CubeMX).
     * @param cs_port Port GPIO pinu CS.
     * @param cs_pin  Numer pinu CS.
     */
    Bts72220(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);

    /**
     * @brief Testuje połączenie SPI i odczytuje STDDIAG.
     * @return OK jeśli układ odpowiada prawidłową ramką.
     */
    Status probe();

    /**
     * @brief Wybudza układ (MUX=110) i zapisuje konfigurację KRC/OCR/RCD.
     * @note  Nie zmienia stanu wyjść (rejestr OUT pozostaje bez zmian).
     * @param cfg Konfiguracja układu.
     * @return OK przy sukcesie.
     */
    Status init(const Config &cfg);

    /**
     * @brief Usypia układ (MUX=111).
     * @warning Wszystkie wyjścia sterowane przez SPI gasną natychmiast.
     */
    Status sleep();

    /**
     * @brief Ustawia stan wyjść.
     * @param mask Maska bitowa: bit n = kanał n (1 = ON).
     */
    Status set_outputs(uint8_t mask);

    /**
     * @brief Odczytuje aktualny stan rejestru OUT.
     * @param mask Wynik — maska aktualnych wyjść.
     */
    Status read_outputs(uint8_t &mask);

    /**
     * @brief Przełącza multiplekser IS na wybrany kanał.
     * @param ch Numer kanału (0..3).
     * @return BAD_ARG jeśli ch > 3.
     */
    Status set_sense_channel(uint8_t ch);

    /** @brief Wyłącza pomiar IS (IS w stanie wysokiej impedancji). */
    Status sense_off();

    /**
     * @brief Włącza tryb weryfikacji toru pomiarowego (I_IS ≈ 500 µA).
     * Po ok. 2 ms zmierz napięcie na R_SENSE ADC-em i sprawdź zakres.
     */
    Status sense_verify();

    /** @brief Zwraca aktualną wartość MUX (jeden z @ref mux). */
    uint8_t sense_mux() const { return mux_; }

    /**
     * @brief Odczytuje rejestr WRNDIAG.
     *
     * Bit n = 1 oznacza przetężenie lub przegrzanie na kanale n od ostatniego
     * odczytu (w tym ostrzeżenia przechwycone jako odpowiedzi na zapisy).
     * @param wrn Wynik — maska ostrzeżeń.
     */
    Status read_wrndiag(uint8_t &wrn);

    /**
     * @brief Odczytuje rejestr ERRDIAG.
     *
     * Bit n = 1 oznacza, że kanał n został zatrzaśnięty sprzętowo
     * po wyczerpaniu licznika auto-restartów.
     * @param err Wynik — maska błędów.
     */
    Status read_errdiag(uint8_t &err);

    /**
     * @brief Kasuje liczniki restartów i zatrzaski wszystkich kanałów (HWCR.CLC).
     *
     * Należy wywołać przed ponownym włączeniem kanału po awarii, aby
     * układ nie zablokował go od razu nowym ERRDIAG.
     */
    Status clear_latches();

    /** @brief Zwraca ostatnio odebrane STDDIAG. */
    StdDiag last_stddiag() const { return stddiag_; }

    /**
     * @brief Sprawdza, czy wykryto reset VDD układu.
     *
     * Układ zgłasza Sleep po utracie VDD nawet gdy SPI było sprawne.
     * Gdy true, należy ponownie wywołać @ref init().
     * Flaga kasowana przez init().
     */
    bool reset_detected() const { return reset_detected_; }

    /** @brief Łączna liczba błędów SPI od startu (diagnostyka). */
    uint32_t error_count() const { return errors_; }

private:
    Status transfer(uint8_t tx, uint8_t &rx);
    Status exchange(uint8_t command, uint8_t &response);
    Status write(uint8_t command);
    Status set_swr(bool swr);
    void   on_stddiag(uint8_t frame);
    void   cs_delay() const;

    SPI_HandleTypeDef *hspi_;
    GPIO_TypeDef      *cs_port_;
    uint16_t           cs_pin_;

    Config   cfg_{};
    StdDiag  stddiag_{};
    uint8_t  mux_{mux::SLEEP};
    bool     swr_{false};
    bool     primed_{false};       ///< Poprzednia ramka była odczytem STDDIAG (tryb pre-charge)
    bool     awake_{false};
    bool     reset_detected_{false};
    uint8_t  wrn_pending_{0};      ///< Ostrzeżenia przechwycone jako odpowiedzi na zapisy
    uint32_t errors_{0};
};

} // namespace BTS
