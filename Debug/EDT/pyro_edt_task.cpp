#include "FreeRTOS.h"
#include "task.h"
#include "edt_rtt.h"
#include "edt_scope.h"

static_assert(configTICK_RATE_HZ == 1000,
              "EDT scope timestamps use a 1 ms FreeRTOS tick");

extern "C" void pyro_edt_task(void *arg)
{
    (void)arg;
    pyro::edt_rtt_t::instance().init();
    auto &scope = pyro::edt_scope_t::instance();
    scope.init(1000u, 0u);

    TickType_t last_wake = xTaskGetTickCount();
    for (;;)
    {
        // Use the same tick as vTaskDelayUntil; TIM5 can shift phase after a debug halt.
        scope.task(static_cast<uint32_t>(xTaskGetTickCount()));
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}
