#include "bus_window.hpp"

#include "FreeRTOS.h"
#include "board.hpp"
#include "task.h"

namespace bus_window {
namespace {

struct Subscriber {
    TaskHandle_t task;
    uint32_t bit;
};

constexpr int kMaxSubscribers = 4;
Subscriber g_subscribers[kMaxSubscribers] = {};
int g_n_subscribers = 0;

volatile uint32_t g_edge_us = 0;    // the ICM-20948 edge the current window follows
volatile uint32_t g_period_us = 0;  // 0 until the first window
uint32_t g_claimed_edge_us = 0;     // the window the claims below are in
uint32_t g_claimed_until_us = 0;    // end of the bus time claimed so far in it

bool stopped_at(uint32_t now, uint32_t edge, uint32_t period) { return period == 0 || now - edge > 2 * period; }

// Claims budget_us after the claims already made in this window, if it ends before the next edge.
bool try_claim(uint32_t budget_us) {
    bool ok = false;
    taskENTER_CRITICAL();
    const uint32_t now = bsp::timer::micros();
    const uint32_t edge = g_edge_us;
    const uint32_t period = g_period_us;
    if (stopped_at(now, edge, period)) {
        ok = true;
    } else {
        uint32_t start = now;
        if (g_claimed_edge_us == edge && static_cast<int32_t>(g_claimed_until_us - now) > 0) {
            start = g_claimed_until_us;
        }
        if ((start - edge) + budget_us < period) {
            g_claimed_edge_us = edge;
            g_claimed_until_us = start + budget_us;
            ok = true;
        }
    }
    taskEXIT_CRITICAL();
    return ok;
}

}  // namespace

void open(uint32_t edge_us, uint32_t period_us) {
    g_edge_us = edge_us;
    g_period_us = period_us;
    for (int i = 0; i < g_n_subscribers; ++i) {
        xTaskNotify(g_subscribers[i].task, g_subscribers[i].bit, eSetBits);
    }
}

void subscribe(uint32_t notify_bit) {
    taskENTER_CRITICAL();
    configASSERT(g_n_subscribers < kMaxSubscribers);
    g_subscribers[g_n_subscribers] = Subscriber{xTaskGetCurrentTaskHandle(), notify_bit};
    ++g_n_subscribers;
    taskEXIT_CRITICAL();
}

bool stopped() { return stopped_at(bsp::timer::micros(), g_edge_us, g_period_us); }

void wait(uint32_t budget_us, uint32_t notify_bit) {
    // Give up waiting after a few windows: the claim can only fail this often if the window is
    // always full, and a late read beats none.
    for (int wakes = 0; wakes < 8; ++wakes) {
        if (try_claim(budget_us)) {
            return;
        }
        uint32_t bits = 0;
        // Wake in time to notice the windows stopping (the period is under 5 ms).
        const uint32_t wait_us = 2 * g_period_us + 500;
        if (xTaskNotifyWait(0, notify_bit, &bits, pdMS_TO_TICKS((wait_us + 999) / 1000)) == pdFALSE &&
            stopped()) {
            return;
        }
    }
}

}  // namespace bus_window
