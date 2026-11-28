#include "ASSI.hpp"
#include "WS2815.hpp"

namespace {

constexpr ws2815::Rgb COLOR_OFF{0, 0, 0};
constexpr ws2815::Rgb COLOR_YELLOW{255, 170, 0};
constexpr ws2815::Rgb COLOR_BLUE{0, 0, 255};

constexpr uint32_t FLASH_PERIOD_MS = 334; // ~3 Hz
constexpr uint32_t FLASH_ON_MS     = FLASH_PERIOD_MS / 2;

AssiState s_state{AssiState::OFF};
bool      s_ok{false};

inline bool flash_on(uint32_t now_ms) { return (now_ms % FLASH_PERIOD_MS) < FLASH_ON_MS; }

void render_state(AssiState st, uint32_t now_ms) {
    switch (st) {
    case AssiState::READY:     ws2815::fill(COLOR_YELLOW); break;
    case AssiState::DRIVING:   ws2815::fill(flash_on(now_ms) ? COLOR_YELLOW : COLOR_OFF); break;
    case AssiState::EMERGENCY: ws2815::fill(flash_on(now_ms) ? COLOR_BLUE : COLOR_OFF); break;
    case AssiState::FINISHED:  ws2815::fill(COLOR_BLUE); break;
    case AssiState::OFF:
    default:                   ws2815::clear(); break;
    }
}

// ---------------------------------------------------------------------------
//  Sekwencja testowa
// ---------------------------------------------------------------------------
enum class StepKind : uint8_t { SOLID, CHASE, STATE };

struct TestStep {
    StepKind    kind;
    uint32_t    duration_ms;
    ws2815::Rgb color; // SOLID / CHASE
    AssiState   state; // STATE
};

constexpr uint32_t CHASE_STEP_MS = 50;

constexpr TestStep TEST_SEQ[] = {
    {StepKind::SOLID, 2000, {255, 0, 0}, AssiState::OFF},     // czerwony
    {StepKind::SOLID, 2000, {0, 255, 0}, AssiState::OFF},     // zielony
    {StepKind::SOLID, 2000, {0, 0, 255}, AssiState::OFF},     // niebieski
    {StepKind::SOLID, 2000, {255, 255, 255}, AssiState::OFF}, // biały
    {StepKind::CHASE, CHASE_STEP_MS * ASSI_LED_COUNT * 2, {255, 255, 255}, AssiState::OFF},
    {StepKind::STATE, 3000, {}, AssiState::OFF},
    {StepKind::STATE, 5000, {}, AssiState::READY},
    {StepKind::STATE, 5000, {}, AssiState::DRIVING},
    {StepKind::STATE, 5000, {}, AssiState::EMERGENCY},
    {StepKind::STATE, 5000, {}, AssiState::FINISHED},
};
constexpr uint8_t TEST_SEQ_LEN = sizeof(TEST_SEQ) / sizeof(TEST_SEQ[0]);

uint8_t  s_step{0};
uint32_t s_step_start_ms{0};
bool     s_test_started{false};

} // namespace

bool assi_init() {
    s_ok = ws2815::init(ASSI_LED_COUNT);
    return s_ok;
}

void assi_set_state(AssiState s) { s_state = s; }

AssiState assi_get_state() { return s_state; }

void assi_update(uint32_t now_ms) {
    if (!s_ok)
        return;
    render_state(s_state, now_ms);
    (void)ws2815::show();
}

void assi_test_update(uint32_t now_ms) {
    if (!s_ok)
        return;

    if (!s_test_started) {
        s_test_started  = true;
        s_step          = 0;
        s_step_start_ms = now_ms;
    }

    uint32_t elapsed = now_ms - s_step_start_ms;
    if (elapsed >= TEST_SEQ[s_step].duration_ms) {
        s_step          = static_cast<uint8_t>((s_step + 1u) % TEST_SEQ_LEN);
        s_step_start_ms = now_ms;
        elapsed         = 0;
    }

    const TestStep &st = TEST_SEQ[s_step];
    switch (st.kind) {
    case StepKind::SOLID:
        ws2815::fill(st.color);
        break;
    case StepKind::CHASE: {
        // tam i z powrotem
        const std::size_t n   = ASSI_LED_COUNT;
        std::size_t       pos = (elapsed / CHASE_STEP_MS) % (2u * n);
        if (pos >= n)
            pos = 2u * n - 1u - pos;
        ws2815::clear();
        ws2815::set(pos, st.color);
        break;
    }
    case StepKind::STATE:
        s_state = st.state;
        render_state(st.state, now_ms);
        break;
    }
    (void)ws2815::show();
}

void assi_test_restart() { s_test_started = false; }

uint8_t assi_test_step() { return s_step; }
