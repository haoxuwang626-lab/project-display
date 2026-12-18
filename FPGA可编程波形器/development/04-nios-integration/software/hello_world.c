#include <stdint.h>
#include "system.h"
#include "io.h"

int main(void)
{
    const int low = -10;
    const int high = 10;
    const unsigned ramp_steps = 8;
    const unsigned ramp_duration = ramp_steps - 1;
    const unsigned endpoint_duration = 1;

    /* GBF uses 14 fractional bits for the ramp increment. */
    const uint32_t increment =
        ((uint32_t)(high - low) << 14) / ramp_steps;

    /* Pack the signed 10-bit endpoints as required by the GBF registers. */
    const uint32_t vb = (uint32_t)low & 0x3FFu;
    const uint32_t vh = (uint32_t)high & 0x3FFu;

    const uint8_t parameters[16] = {
        endpoint_duration, (uint8_t)(vb << 6), (uint8_t)(vb >> 2),
        ramp_duration, 0,
        (uint8_t)increment, (uint8_t)(increment >> 8), (uint8_t)(increment >> 16),

        endpoint_duration, (uint8_t)(vh << 6), (uint8_t)(vh >> 2),
        ramp_duration, 0,
        (uint8_t)increment, (uint8_t)(increment >> 8), (uint8_t)(increment >> 16)
    };

    for (unsigned offset = 0; offset < sizeof parameters; ++offset) {
        IOWR_8DIRECT(GBF_0_BASE, offset, parameters[offset]);
    }

    IOWR_8DIRECT(GBF_0_BASE, 0x10, 0x00);

    for (;;) {
    }
}
