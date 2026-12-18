#include <stdint.h>
#include <unistd.h>

#include "altera_avalon_pio_regs.h"
#include "io.h"
#include "sys/alt_stdio.h"
#include "system.h"

struct waveform {
    uint16_t low_ticks;
    uint16_t rise_ticks;
    uint16_t high_ticks;
    uint16_t fall_ticks;
    const char *label;
    const char *jtag_message;
};

/* Table index matches the physical KEY number. Each tick is 1 us. */
static const struct waveform waveforms[] = {
    { 4, 8,  4, 8, "trAP  ", "KEY[0]: TRAPEZE\n" },
    { 1, 8,  1, 8, "trIAn ", "KEY[1]: TRIANGLE\n" },
    { 1, 8,  1, 1, "SCIE  ", "KEY[2]: DENT DE SCIE\n" },
    {11, 1, 11, 1, "CArrE ", "KEY[3]: CARRE\n" }
};

/* Bit 0 is segment a, bit 6 is segment g. Invert for active-low HEX. */
static uint32_t hex_segments(char letter)
{
    uint32_t lit;

    switch (letter) {
    case 'A': lit = 0x77; break;
    case 'C': lit = 0x39; break;
    case 'E': lit = 0x79; break;
    case 'I': lit = 0x06; break;
    case 'P': lit = 0x73; break;
    case 'S': lit = 0x6d; break;
    case 'n': lit = 0x54; break;
    case 'r': lit = 0x50; break;
    case 't': lit = 0x78; break;
    default:  lit = 0;    break;
    }

    return lit ^ 0x7fu;
}

static uint32_t pack_hex(const char *digits)
{
    return (hex_segments(digits[0]) << 14)
         | (hex_segments(digits[1]) << 7)
         |  hex_segments(digits[2]);
}

static void program_waveform(const struct waveform *wave)
{
    const int low = -10;
    const int high = 10;
    const uint32_t vb = (uint32_t)low & 0x3ffu;
    const uint32_t vh = (uint32_t)high & 0x3ffu;
    const uint32_t span = (uint32_t)(high - low) << 14;
    const uint32_t rise = span / wave->rise_ticks;
    const uint32_t fall = span / wave->fall_ticks;

    /* 14-bit durations, signed 10-bit endpoints, 24-bit increments. */
    const uint8_t parameters[] = {
        (uint8_t)wave->low_ticks,
        (uint8_t)((vb << 6) | (wave->low_ticks >> 8)),
        (uint8_t)(vb >> 2),
        (uint8_t)wave->rise_ticks, (uint8_t)(wave->rise_ticks >> 8),
        (uint8_t)rise, (uint8_t)(rise >> 8), (uint8_t)(rise >> 16),

        (uint8_t)wave->high_ticks,
        (uint8_t)((vh << 6) | (wave->high_ticks >> 8)),
        (uint8_t)(vh >> 2),
        (uint8_t)wave->fall_ticks, (uint8_t)(wave->fall_ticks >> 8),
        (uint8_t)fall, (uint8_t)(fall >> 8), (uint8_t)(fall >> 16)
    };

    for (unsigned offset = 0; offset < sizeof parameters; ++offset) {
        IOWR_8DIRECT(GBF_0_BASE, offset, parameters[offset]);
    }

    /* Commit the staged bytes. GBF applies them when etat_bas arrives. */
    IOWR_8DIRECT(GBF_0_BASE, 0x10, 0);
}

static void select_waveform(unsigned key)
{
    const struct waveform *wave = &waveforms[key];

    program_waveform(wave);
    IOWR_ALTERA_AVALON_PIO_DATA(HEX_HI_PIO_BASE, pack_hex(wave->label));
    IOWR_ALTERA_AVALON_PIO_DATA(HEX_LO_PIO_BASE, pack_hex(wave->label + 3));
    alt_putstr(wave->jtag_message);
}

int main(void)
{
    unsigned last_sample = 0;
    unsigned stable_samples = 0;
    unsigned stable_keys = 0;

    alt_putstr("GBF ready. Press one KEY to select a waveform.\n");
    select_waveform(1);

    for (;;) {
        const unsigned pressed =
            ~IORD_ALTERA_AVALON_PIO_DATA(KEYS_PIO_BASE) & 0x0fu;

        if (pressed != last_sample) {
            last_sample = pressed;
            stable_samples = 0;
        } else if (stable_samples < 20 && ++stable_samples == 20) {
            const unsigned new_press = pressed & ~stable_keys;
            stable_keys = pressed;

            switch (new_press == pressed ? new_press : 0) {
            case 1u: select_waveform(0); break;
            case 2u: select_waveform(1); break;
            case 4u: select_waveform(2); break;
            case 8u: select_waveform(3); break;
            default: break;
            }
        }

        usleep(1000);
    }
}
