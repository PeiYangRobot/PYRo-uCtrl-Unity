#include "edt_rtt.h"
#include "SEGGER_RTT.h"

#if defined(SEGGER_RTT_MAX_NUM_UP_BUFFERS) && (SEGGER_RTT_MAX_NUM_UP_BUFFERS < 3)
#error "edt_rtt requires SEGGER_RTT_MAX_NUM_UP_BUFFERS >= 3 (Terminal=0, EDT_SCOPE=1, EDT_LOG=2)"
#endif
#if defined(SEGGER_RTT_MAX_NUM_DOWN_BUFFERS) && (SEGGER_RTT_MAX_NUM_DOWN_BUFFERS < 2)
#error "edt_rtt requires SEGGER_RTT_MAX_NUM_DOWN_BUFFERS >= 2 (Terminal=0, EDT_CTRL=1)"
#endif

/* ELF-visible diagnostic symbol inspected by host Agent / scripts. */
extern "C" {
volatile int edt_rtt_init_status = -1;
}

namespace pyro
{

/* Zero-initialized singleton storage lives purely in .bss (0 bytes in Flash .data). */
edt_rtt_t edt_rtt_t::_instance{};

edt_rtt_t &edt_rtt_t::instance()
{
    return _instance;
}

void edt_rtt_t::init()
{
    if (_initialized)
    {
        return;
    }
    /* One writer per physical channel; Terminal (0) remains available to printf.
     * Initialize once: a later SEGGER_RTT_Init() would erase all configured channels. */
    SEGGER_RTT_Init();
    const int scope = SEGGER_RTT_ConfigUpBuffer(
        UP_SCOPE_CH, "EDT_SCOPE", _scope_buf, sizeof(_scope_buf),
        SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    const int log = SEGGER_RTT_ConfigUpBuffer(
        UP_LOG_CH, "EDT_LOG", _log_buf, sizeof(_log_buf),
        SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    const int control = SEGGER_RTT_ConfigDownBuffer(
        DOWN_CTRL_CH, "EDT_CTRL", _ctrl_buf, sizeof(_ctrl_buf),
        SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    edt_rtt_init_status = (scope < 0 || log < 0 || control < 0) ? -1 : 0;
    _initialized        = true;
}

bool edt_rtt_t::is_ready() const
{
    return _initialized && (edt_rtt_init_status == 0);
}

size_t edt_rtt_t::write(const uint8_t *data, size_t len)
{
    if (edt_rtt_init_status != 0 || data == nullptr || len == 0u)
    {
        return 0u;
    }
    return SEGGER_RTT_Write(UP_SCOPE_CH, data, static_cast<unsigned>(len));
}

size_t edt_rtt_t::write_log(const uint8_t *data, size_t len)
{
    if (edt_rtt_init_status != 0 || data == nullptr || len == 0u)
    {
        return 0u;
    }
    return SEGGER_RTT_Write(UP_LOG_CH, data, static_cast<unsigned>(len));
}

size_t edt_rtt_t::read_down(uint8_t *data, size_t len)
{
    if (edt_rtt_init_status != 0 || data == nullptr || len == 0u)
    {
        return 0u;
    }
    return SEGGER_RTT_Read(DOWN_CTRL_CH, data, static_cast<unsigned>(len));
}

} // namespace pyro

extern "C" {

void edt_rtt_init(void)
{
    pyro::edt_rtt_t::instance().init();
}

size_t edt_rtt_write(const uint8_t *data, size_t len)
{
    return pyro::edt_rtt_t::instance().write(data, len);
}

size_t edt_rtt_write_log(const uint8_t *data, size_t len)
{
    return pyro::edt_rtt_t::instance().write_log(data, len);
}

size_t edt_rtt_read_down(uint8_t *data, size_t len)
{
    return pyro::edt_rtt_t::instance().read_down(data, len);
}

} // extern "C"
