#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include "system.h"
#include "io.h"
#include "sys/alt_stdio.h"
#include "altera_avalon_pio_regs.h"
#include "altera_avalon_timer_regs.h"

/* Avalon-MM 32-bit word register helpers for custom FFT / IFFT IPs */
#define WR_REG(base, word_idx, val) IOWR_32DIRECT((base), (uint32_t)((word_idx) * 4u), (uint32_t)(val))
#define RD_REG(base, word_idx)      ((int32_t)IORD_32DIRECT((base), (uint32_t)((word_idx) * 4u)))

#define DATA_SHIFT   8
#define Q8_HALF      128
#define MAX_COEFF    200
#define SW_TW_SQRT2  46341LL

/* Active-LOW 7-segment codes for DE10-Standard {g,f,e,d,c,b,a} */
static const uint8_t SEG_DIGIT[10] = {
    0x40, /* 0 */
    0x79, /* 1 */
    0x24, /* 2 */
    0x30, /* 3 */
    0x19, /* 4 */
    0x12, /* 5 */
    0x02, /* 6 */
    0x78, /* 7 */
    0x00, /* 8 */
    0x10  /* 9 */
};
#define SEG_MINUS 0x3F
#define SEG_BLANK 0x7F

typedef struct {
    int32_t a[8];
    int32_t b[8];
    int32_t A_q8_re[8];
    int32_t A_q8_im[8];
    int32_t B_q8_re[8];
    int32_t B_q8_im[8];
    int32_t C_hw[8];
    int32_t C_ref[8];
    uint32_t hw_cycles;
    uint32_t sw_fft_cycles;
    int      pass;
    int      has_result;
    int      preset_idx;
} app_state_t;

static const int32_t PRESET_A[4][4] = {
    { 1,   1,   0,   0 },
    { 1,   2,   3,   4 },
    {-5,  12,  -3,   8 },
    {50, -25,  10,  -5 }
};

static const int32_t PRESET_B[4][4] = {
    { 1,   1,   0,   0 },
    { 1,   1,   0,   0 },
    { 4,  -7,   2,  -9 },
    { 2,   3,  -4,   5 }
};

static const char *PRESET_LABEL[4] = {
    "Preset 1: (1 + x) * (1 + x)",
    "Preset 2: (1 + 2x + 3x^2 + 4x^3) * (1 + x)",
    "Preset 3: (-5 + 12x - 3x^2 + 8x^3) * (4 - 7x + 2x^2 - 9x^3)",
    "Preset 4: (50 - 25x + 10x^2 - 5x^3) * (2 + 3x - 4x^2 + 5x^3)"
};

/* ---------------- Fixed-Point Helpers ---------------- */

static int32_t round_q8(int64_t x) {
    if (x >= 0) {
        return (int32_t)((x + Q8_HALF) >> DATA_SHIFT);
    } else {
        return -(int32_t)(((-x) + Q8_HALF) >> DATA_SHIFT);
    }
}

static int32_t mul_inv_sqrt2_q16_sw(int64_t x) {
    int64_t prod = x * SW_TW_SQRT2 + 32768LL;
    return (int32_t)(prod >> 16);
}

static void print_q8_val(int32_t v, int force_plus) {
    int neg = (v < 0);
    uint32_t mag = neg ? (uint32_t)(-v) : (uint32_t)v;
    uint32_t ipart = mag >> DATA_SHIFT;
    uint32_t frac = (((mag & 0xFFu) * 100u) + 128u) >> DATA_SHIFT;
    if (frac >= 100u) {
        ipart++;
        frac -= 100u;
    }
    if (neg) {
        printf("-%lu.%02lu", (unsigned long)ipart, (unsigned long)frac);
    } else if (force_plus) {
        printf("+%lu.%02lu", (unsigned long)ipart, (unsigned long)frac);
    } else {
        printf("%lu.%02lu", (unsigned long)ipart, (unsigned long)frac);
    }
}

/* ---------------- Interval Timer (50 MHz Cycle Counter) ---------------- */

static void timer_init_freerun(void) {
    IOWR_ALTERA_AVALON_TIMER_CONTROL(TIMER_0_BASE, ALTERA_AVALON_TIMER_CONTROL_STOP_MSK);
    IOWR_ALTERA_AVALON_TIMER_STATUS(TIMER_0_BASE, 0);
    IOWR_ALTERA_AVALON_TIMER_PERIODL(TIMER_0_BASE, 0xFFFF);
    IOWR_ALTERA_AVALON_TIMER_PERIODH(TIMER_0_BASE, 0xFFFF);
    IOWR_ALTERA_AVALON_TIMER_CONTROL(TIMER_0_BASE,
        ALTERA_AVALON_TIMER_CONTROL_CONT_MSK | ALTERA_AVALON_TIMER_CONTROL_START_MSK);
}

static uint32_t timer_snap(void) {
    IOWR_ALTERA_AVALON_TIMER_SNAPL(TIMER_0_BASE, 0);
    uint32_t lo = (uint32_t)IORD_ALTERA_AVALON_TIMER_SNAPL(TIMER_0_BASE) & 0xFFFFu;
    uint32_t hi = (uint32_t)IORD_ALTERA_AVALON_TIMER_SNAPH(TIMER_0_BASE) & 0xFFFFu;
    return (hi << 16) | lo;
}

/* ---------------- DE10-Standard Board Peripherals ---------------- */

static void write_hex6(uint8_t h5, uint8_t h4, uint8_t h3, uint8_t h2, uint8_t h1, uint8_t h0) {
    uint32_t lo = ((uint32_t)h3 << 24) | ((uint32_t)h2 << 16) |
                  ((uint32_t)h1 << 8)  | (uint32_t)h0;
    uint32_t hi = ((uint32_t)h5 << 8)  | (uint32_t)h4;
    IOWR_ALTERA_AVALON_PIO_DATA(PIO_HEX3_0_BASE, lo);
    IOWR_ALTERA_AVALON_PIO_DATA(PIO_HEX5_4_BASE, hi);
}

static void display_unsigned_6d(uint32_t val) {
    uint8_t seg[6];
    if (val > 999999u) val = 999999u;
    for (int i = 0; i < 6; i++) {
        if (i == 0 || val > 0u) {
            seg[i] = SEG_DIGIT[val % 10u];
            val /= 10u;
        } else {
            seg[i] = SEG_BLANK;
        }
    }
    write_hex6(seg[5], seg[4], seg[3], seg[2], seg[1], seg[0]);
}

static void display_coeff_on_hex(uint32_t idx, int32_t val, int has_result) {
    uint8_t seg[5] = { SEG_BLANK, SEG_BLANK, SEG_BLANK, SEG_BLANK, SEG_BLANK };
    uint8_t h5 = SEG_DIGIT[idx & 0x7u];

    if (!has_result) {
        write_hex6(h5, SEG_MINUS, SEG_MINUS, SEG_MINUS, SEG_MINUS, SEG_MINUS);
        return;
    }

    int neg = (val < 0);
    uint32_t mag = neg ? (uint32_t)(-val) : (uint32_t)val;

    if (neg && mag > 9999u) {
        /* Saturate display for negative values below -9999 */
        write_hex6(h5, SEG_MINUS, SEG_DIGIT[9], SEG_DIGIT[9], SEG_DIGIT[9], SEG_DIGIT[9]);
        return;
    }
    if (!neg && mag > 99999u) {
        write_hex6(h5, SEG_DIGIT[9], SEG_DIGIT[9], SEG_DIGIT[9], SEG_DIGIT[9], SEG_DIGIT[9]);
        return;
    }

    int pos = 0;
    do {
        seg[pos++] = SEG_DIGIT[mag % 10u];
        mag /= 10u;
    } while (mag > 0u && pos < 5);

    if (neg && pos < 5) {
        seg[pos] = SEG_MINUS;
    }

    write_hex6(h5, seg[4], seg[3], seg[2], seg[1], seg[0]);
}

static void update_board_display(const app_state_t *st) {
    uint32_t sw = IORD_ALTERA_AVALON_PIO_DATA(PIO_SW_BASE) & 0x3FFu;
    uint32_t led = (1u << 9); /* LEDR[9]: System Ready */

    if (st->has_result) {
        for (int i = 0; i < 8; i++) {
            if (st->C_hw[i] != 0) {
                led |= (1u << i);
            }
        }
        if (st->pass) {
            led |= (1u << 8); /* LEDR[8]: Self-check PASS */
        }
    }
    IOWR_ALTERA_AVALON_PIO_DATA(PIO_LED_BASE, led);

    if (sw & (1u << 9)) {
        display_unsigned_6d(st->has_result ? st->hw_cycles : 0u);
    } else {
        uint32_t idx = sw & 0x7u;
        display_coeff_on_hex(idx, st->C_hw[idx], st->has_result);
    }
}

/* ---------------- Hardware IP Drivers (Avalon-MM) ---------------- */

static void ip_soft_reset(uint32_t base) {
    WR_REG(base, 2, 1);
}

static void run_fft_8pt_hw(uint32_t base, const int32_t in_re[8], const int32_t in_im[8],
                           int32_t out_re[8], int32_t out_im[8]) {
    ip_soft_reset(base);
    for (int i = 0; i < 8; i++) {
        WR_REG(base, 0, in_re[i]);
        WR_REG(base, 1, in_im[i]);
    }
    while (RD_REG(base, 2) & 0x1) {}
    for (int i = 0; i < 8; i++) {
        WR_REG(base, 3, i);
        out_re[i] = RD_REG(base, 3);
        out_im[i] = RD_REG(base, 4);
    }
}

static void run_ifft_8pt_hw(uint32_t base, const int32_t in_re[8], const int32_t in_im[8],
                            int32_t out_re[8]) {
    ip_soft_reset(base);
    for (int i = 0; i < 8; i++) {
        WR_REG(base, 0, in_re[i]);
        WR_REG(base, 1, in_im[i]);
    }
    while (RD_REG(base, 2) & 0x1) {}
    for (int i = 0; i < 8; i++) {
        WR_REG(base, 3, i);
        out_re[i] = RD_REG(base, 3);
    }
}

/* ---------------- Pure Software 8-pt FFT/IFFT (For Fair Speedup Benchmark) ---------------- */

static void sw_fft_8pt(int32_t re[8], int32_t im[8]) {
    int32_t t;
    /* Bit-reversal */
    t = re[1]; re[1] = re[4]; re[4] = t;  t = im[1]; im[1] = im[4]; im[4] = t;
    t = re[3]; re[3] = re[6]; re[6] = t;  t = im[3]; im[3] = im[6]; im[6] = t;

    /* Stage 1 */
    for (int i = 0; i < 8; i += 2) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 1], vi = im[i + 1];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 1] = ur - vr; im[i + 1] = ui - vi;
    }

    /* Stage 2 */
    for (int i = 0; i < 8; i += 4) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 2], vi = im[i + 2];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 2] = ur - vr; im[i + 2] = ui - vi;

        ur = re[i + 1]; ui = im[i + 1]; vr = re[i + 3]; vi = im[i + 3];
        re[i + 1] = ur + vi; im[i + 1] = ui - vr;
        re[i + 3] = ur - vi; im[i + 3] = ui + vr;
    }

    /* Stage 3 */
    {
        int32_t ur = re[0], ui = im[0], vr = re[4], vi = im[4];
        re[0] = ur + vr; im[0] = ui + vi;
        re[4] = ur - vr; im[4] = ui - vi;
    }
    {
        int32_t ur = re[1], ui = im[1], vr = re[5], vi = im[5];
        int32_t vwr = mul_inv_sqrt2_q16_sw((int64_t)vr + (int64_t)vi);
        int32_t vwi = mul_inv_sqrt2_q16_sw((int64_t)vi - (int64_t)vr);
        re[1] = ur + vwr; im[1] = ui + vwi;
        re[5] = ur - vwr; im[5] = ui - vwi;
    }
    {
        int32_t ur = re[2], ui = im[2], vr = re[6], vi = im[6];
        re[2] = ur + vi; im[2] = ui - vr;
        re[6] = ur - vi; im[6] = ui + vr;
    }
    {
        int32_t ur = re[3], ui = im[3], vr = re[7], vi = im[7];
        int32_t vwr = mul_inv_sqrt2_q16_sw((int64_t)vi - (int64_t)vr);
        int32_t vwi = -mul_inv_sqrt2_q16_sw((int64_t)vr + (int64_t)vi);
        re[3] = ur + vwr; im[3] = ui + vwi;
        re[7] = ur - vwr; im[7] = ui - vwi;
    }
}

static void sw_poly_mul_fft(const int32_t a[8], const int32_t b[8], int32_t c_out[8]) {
    int32_t ar[8], ai[8], br[8], bi[8], pr[8], pi[8];
    for (int i = 0; i < 8; i++) {
        ar[i] = a[i] << DATA_SHIFT; ai[i] = 0;
        br[i] = b[i] << DATA_SHIFT; bi[i] = 0;
    }
    sw_fft_8pt(ar, ai);
    sw_fft_8pt(br, bi);
    for (int k = 0; k < 8; k++) {
        int64_t a_r = ar[k], a_i = ai[k], b_r = br[k], b_i = bi[k];
        pr[k] = round_q8(a_r * b_r - a_i * b_i);
        pi[k] = -round_q8(a_r * b_i + a_i * b_r); /* conjugate for IFFT */
    }
    sw_fft_8pt(pr, pi);
    for (int i = 0; i < 8; i++) {
        int32_t scaled = (int32_t)(((int64_t)pr[i] + 4LL) >> 3);
        c_out[i] = round_q8(scaled);
    }
}

static void poly_mul_sw_ref(const int32_t a[8], const int32_t b[8], int32_t c_ref[8]) {
    for (int i = 0; i < 8; i++) c_ref[i] = 0;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            c_ref[i + j] += a[i] * b[j];
        }
    }
}

/* ---------------- Polynomial Printing & Execution ---------------- */

static void print_poly_expr(const char *name, const int32_t c[8], int max_deg) {
    printf("%s = ", name);
    int first = 1;
    for (int d = 0; d <= max_deg; d++) {
        if (c[d] != 0) {
            if (!first) printf(c[d] > 0 ? " + " : " - ");
            else if (c[d] < 0) printf("-");
            int32_t v = (c[d] < 0) ? -c[d] : c[d];
            if (d == 0 || v != 1) printf("%ld", (long)v);
            if (d == 1) printf("x");
            else if (d > 1) printf("x^%d", d);
            first = 0;
        }
    }
    if (first) printf("0");
    printf("\n");
}

static void execute_and_report(app_state_t *st, const char *header) {
    int32_t a_q8[8], b_q8[8], zero[8] = {0};
    int32_t P_re[8], P_im[8], C_q8_re[8];
    int32_t C_sw_fft[8];

    /* Hardware FFT + Pointwise Mul + Hardware IFFT (timed) */
    uint32_t t0 = timer_snap();
    for (int i = 0; i < 8; i++) {
        a_q8[i] = st->a[i] << DATA_SHIFT;
        b_q8[i] = st->b[i] << DATA_SHIFT;
    }
    run_fft_8pt_hw(FFT_0_BASE, a_q8, zero, st->A_q8_re, st->A_q8_im);
    run_fft_8pt_hw(FFT_0_BASE, b_q8, zero, st->B_q8_re, st->B_q8_im);
    for (int k = 0; k < 8; k++) {
        int64_t ar = st->A_q8_re[k], ai = st->A_q8_im[k];
        int64_t br = st->B_q8_re[k], bi = st->B_q8_im[k];
        P_re[k] = round_q8(ar * br - ai * bi);
        P_im[k] = round_q8(ar * bi + ai * br);
    }
    run_ifft_8pt_hw(IFFT_0_BASE, P_re, P_im, C_q8_re);
    for (int i = 0; i < 8; i++) {
        st->C_hw[i] = round_q8(C_q8_re[i]);
    }
    uint32_t t1 = timer_snap();
    st->hw_cycles = (uint32_t)(t0 - t1);

    /* Pure Software FFT + IFFT Benchmark (timed) */
    uint32_t t2 = timer_snap();
    sw_poly_mul_fft(st->a, st->b, C_sw_fft);
    uint32_t t3 = timer_snap();
    st->sw_fft_cycles = (uint32_t)(t2 - t3);

    /* Exact reference convolution check */
    poly_mul_sw_ref(st->a, st->b, st->C_ref);
    st->pass = 1;
    for (int i = 0; i < 8; i++) {
        if (st->C_hw[i] != st->C_ref[i]) {
            st->pass = 0;
        }
    }
    st->has_result = 1;
    update_board_display(st);

    if (header != NULL) {
        printf("\n>>> %s\n", header);
    }
    print_poly_expr("A(x)", st->a, 3);
    print_poly_expr("B(x)", st->b, 3);

    printf("\n--- KET QUA TRUNG GIAN SAU FFT (Q24.8 -> thap phan) ---\n");
    printf("FFT(A): ");
    for (int k = 0; k < 8; k++) {
        printf("(");
        print_q8_val(st->A_q8_re[k], 0);
        print_q8_val(st->A_q8_im[k], 1);
        printf("j) ");
    }
    printf("\nFFT(B): ");
    for (int k = 0; k < 8; k++) {
        printf("(");
        print_q8_val(st->B_q8_re[k], 0);
        print_q8_val(st->B_q8_im[k], 1);
        printf("j) ");
    }

    printf("\n\n--- KET QUA CUOI SAU IFFT ---\n");
    printf("He so HW C[0..7] : ");
    for (int i = 0; i < 8; i++) printf("%ld ", (long)st->C_hw[i]);
    printf("\nHe so REF[0..7]  : ");
    for (int i = 0; i < 8; i++) printf("%ld ", (long)st->C_ref[i]);
    printf("\n");
    print_poly_expr("C(x)", st->C_hw, 7);
    printf("Kiem chung       : [%s]\n", st->pass ? "PASS - Sai so = 0" : "FAIL - Co sai lech!");

    uint32_t speedup_x100 = (st->hw_cycles > 0u)
        ? (uint32_t)(((uint64_t)st->sw_fft_cycles * 100ULL + (st->hw_cycles / 2u)) / st->hw_cycles)
        : 0u;
    printf("--- BENCHMARK TIMER (50 MHz) ---\n");
    printf("HW IP (FFT+IFFT) : %lu cycles (%lu us)\n",
           (unsigned long)st->hw_cycles, (unsigned long)(st->hw_cycles / 50u));
    printf("SW C  (FFT+IFFT) : %lu cycles (%lu us)\n",
           (unsigned long)st->sw_fft_cycles, (unsigned long)(st->sw_fft_cycles / 50u));
    printf("Tang toc Speedup : %lu.%02lux\n",
           (unsigned long)(speedup_x100 / 100u), (unsigned long)(speedup_x100 % 100u));
}

static void run_next_preset(app_state_t *st) {
    int p = st->preset_idx;
    st->preset_idx = (st->preset_idx + 1) % 4;
    for (int i = 0; i < 8; i++) {
        st->a[i] = (i < 4) ? PRESET_A[p][i] : 0;
        st->b[i] = (i < 4) ? PRESET_B[p][i] : 0;
    }
    execute_and_report(st, PRESET_LABEL[p]);
}

static void handle_board_buttons(app_state_t *st, const char *reprompt) {
    uint32_t edge = IORD_ALTERA_AVALON_PIO_EDGE_CAP(PIO_KEY_BASE) & 0x7u;
    if (edge == 0u) return;

    /* Clear captured edges immediately */
    IOWR_ALTERA_AVALON_PIO_EDGE_CAP(PIO_KEY_BASE, edge);

    if (edge & 0x1u) {
        /* KEY[1]: Run built-in Demo Preset */
        run_next_preset(st);
        if (reprompt != NULL) alt_putstr(reprompt);
    } else if (edge & 0x2u) {
        /* KEY[2]: Re-run benchmark on current polynomials */
        if (st->has_result) {
            execute_and_report(st, "KEY[2] - Chay lai Benchmark HW vs SW");
        } else {
            run_next_preset(st);
        }
        if (reprompt != NULL) alt_putstr(reprompt);
    } else if (edge & 0x4u) {
        /* KEY[3]: Soft-reset IPs and clear display */
        ip_soft_reset(FFT_0_BASE);
        ip_soft_reset(IFFT_0_BASE);
        for (int i = 0; i < 8; i++) st->C_hw[i] = 0;
        st->has_result = 0;
        st->pass = 0;
        update_board_display(st);
        printf("\n[KEY[3]] Da soft-reset IP FFT/IFFT va xoa ket qua.\n");
        if (reprompt != NULL) alt_putstr(reprompt);
    }
}

/* Non-blocking JTAG UART line reader that keeps DE10-Standard SW/KEY/HEX live */
static void read_line_interactive(int uart_fd, char *buf, int max_len,
                                  app_state_t *st, const char *prompt) {
    static int last_was_cr = 0;
    int i = 0;
    char ch;

    alt_putstr(prompt);
    while (i < max_len - 1) {
        update_board_display(st);
        handle_board_buttons(st, (i == 0) ? prompt : NULL);

        int n = read(uart_fd, &ch, 1);
        if (n <= 0) {
            continue;
        }
        if (ch == '\r') {
            last_was_cr = 1;
            alt_putchar('\n');
            break;
        }
        if (ch == '\n') {
            if (last_was_cr && i == 0) {
                last_was_cr = 0;
                continue;
            }
            last_was_cr = 0;
            alt_putchar('\n');
            break;
        }
        last_was_cr = 0;
        if (ch == '\b' || ch == 0x7F) {
            if (i > 0) {
                i--;
                alt_putstr("\b \b");
            }
            continue;
        }
        if (ch >= 32 && ch <= 126) {
            buf[i++] = ch;
            alt_putchar(ch);
        }
    }
    buf[i] = '\0';
}

static int parse_poly_space(int uart_fd, const char *prompt, int32_t coeff[8], app_state_t *st) {
    char line[128];
    int32_t tmp[8];

    while (1) {
        for (int i = 0; i < 8; i++) tmp[i] = 0;
        read_line_interactive(uart_fd, line, sizeof(line), st, prompt);

        if (line[0] == 'q' || line[0] == 'Q') {
            return 0;
        }

        char *tok = strtok(line, " \t\r\n");
        int idx = 0;
        int valid = 1;
        while (tok != NULL && idx < 4) {
            char *endp = NULL;
            long val = strtol(tok, &endp, 10);
            if (endp == tok || *endp != '\0') {
                printf("[LOI] Gia tri '%s' khong phai so nguyen hop le! Vui long nhap lai.\n", tok);
                valid = 0;
                break;
            }
            if (val < -MAX_COEFF || val > MAX_COEFF) {
                printf("[CANH BAO] He so %ld vuot nguong an toan [%d..%d] (tranh tran 32-bit). Nhap lai!\n",
                       val, -MAX_COEFF, MAX_COEFF);
                valid = 0;
                break;
            }
            tmp[idx++] = (int32_t)val;
            tok = strtok(NULL, " \t\r\n");
        }
        if (valid && idx == 0) {
            printf("[LOI] Chua nhap he so nao. Vi du: 1 2 3 4\n");
            valid = 0;
        }
        if (valid && tok != NULL) {
            printf("[LUU Y] Chi lay 4 he so dau tien (bac <= 3 cho FFT 8 diem).\n");
        }
        if (valid) {
            memcpy(coeff, tmp, sizeof(tmp));
            return 1;
        }
    }
}

int main(void) {
    app_state_t st;
    memset(&st, 0, sizeof(st));

    timer_init_freerun();
    IOWR_ALTERA_AVALON_PIO_EDGE_CAP(PIO_KEY_BASE, 0x7u);
    ip_soft_reset(FFT_0_BASE);
    ip_soft_reset(IFFT_0_BASE);

    int uart_fd = open(JTAG_UART_0_NAME, O_RDONLY | O_NONBLOCK);
    if (uart_fd < 0) {
        uart_fd = 0;
    }

    printf("=====================================================\n");
    printf("          DO AN SOC DE10-STANDARD - NHOM 3           \n");
    printf("   NHAN DA THUC QUA IP FFT / IFFT 8 DIEM (Q24.8)     \n");
    printf("=====================================================\n");
    printf("Dieu khien tren board DE10-Standard:\n");
    printf("  KEY[0]   : Reset toan he thong\n");
    printf("  KEY[1]   : Chay nhanh 4 bo da thuc Demo Preset\n");
    printf("  KEY[2]   : Chay lai Benchmark HW vs SW (Timer 50MHz)\n");
    printf("  KEY[3]   : Soft-reset IP FFT/IFFT & xoa ket qua\n");
    printf("  SW[2:0]  : Chon chi so i (0..7) xem C[i] tren HEX5..0\n");
    printf("  SW[9]    : 0 = Xem C[i] | 1 = Xem so chu ky HW\n");
    printf("  LEDR[7:0]: He so C[i] != 0 | LEDR[8]=PASS | LEDR[9]=RDY\n");
    printf("=====================================================\n");

    /* Auto-run Preset 1 on boot so HEX/LEDR show a verified result immediately */
    run_next_preset(&st);

    while (1) {
        char cmd[32];
        printf("\n");
        if (!parse_poly_space(uart_fd,
                "Nhap da thuc A (x^0 -> x^3, -200..200, cach nhau Space, hoac 'q'): ",
                st.a, &st)) {
            break;
        }
        if (!parse_poly_space(uart_fd,
                "Nhap da thuc B (x^0 -> x^3, -200..200, cach nhau Space, hoac 'q'): ",
                st.b, &st)) {
            break;
        }

        execute_and_report(&st, "KET QUA NHAP TU BAN PHIM");

        read_line_interactive(uart_fd, cmd, sizeof(cmd), &st,
            "\nNhan Enter de tinh tiep (hoac bam KEY[1..3] tren board, go 'q' de thoat): ");
        if (cmd[0] == 'q' || cmd[0] == 'Q') {
            break;
        }
    }

    printf("Ket thuc chuong trinh.\n");
    return 0;
}
