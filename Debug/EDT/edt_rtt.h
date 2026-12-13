/**
 * @file edt_rtt.h
 * @brief EDT Scope Stream SEGGER RTT transport wrapper.
 */

#ifndef EDT_RTT_H
#define EDT_RTT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus

namespace pyro
{

class edt_rtt_t
{
  public:
    static constexpr unsigned UP_SCOPE_CH  = 1u;
    static constexpr unsigned UP_LOG_CH    = 2u;
    static constexpr unsigned DOWN_CTRL_CH = 1u;
    static constexpr size_t SCOPE_BUF_SIZE = 8192u;
    static constexpr size_t LOG_BUF_SIZE   = 512u;
    static constexpr size_t CTRL_BUF_SIZE  = 256u;

    static edt_rtt_t &instance();

    edt_rtt_t(const edt_rtt_t &)            = delete;
    edt_rtt_t &operator=(const edt_rtt_t &) = delete;

    void init();
    [[nodiscard]] bool is_ready() const;

    size_t write(const uint8_t *data, size_t len);
    size_t write_log(const uint8_t *data, size_t len);
    size_t read_down(uint8_t *data, size_t len);

  private:
    constexpr edt_rtt_t() = default;
    static edt_rtt_t _instance;

    alignas(4) uint8_t _scope_buf[SCOPE_BUF_SIZE]{};
    alignas(4) uint8_t _log_buf[LOG_BUF_SIZE]{};
    alignas(4) uint8_t _ctrl_buf[CTRL_BUF_SIZE]{};
    bool _initialized{false};
};

} // namespace pyro

extern "C" {
#endif

void edt_rtt_init(void);
size_t edt_rtt_write(const uint8_t *data, size_t len);
size_t edt_rtt_write_log(const uint8_t *data, size_t len);
size_t edt_rtt_read_down(uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif // EDT_RTT_H
