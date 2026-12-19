/*
 * ED-7275 Omni-Directional Robot (ATmega128 + LM628/629)
 * Equilateral triangle trajectory using 3-wheel omni kinematics.
 */

#define F_CPU 16000000UL

#include <stdint.h>
#include <avr/io.h>
#include <util/delay.h>

#if !defined(__AVR_ATmega128__)
#error "Build with -mmcu=atmega128"
#endif

/* Memory-mapped peripheral addresses */
#define REG8(addr) (*(volatile uint8_t *)(uintptr_t)(addr))
#define LCD_PORT   REG8(0x2000u)
#define LCD_CTL    REG8(0x2100u)
#define KEYS       REG8(0x2200u)
#define GATE       REG8(0x4A00u)
#define CTRL(n)    REG8(0x4000u + 0x200u * (n))
#define DATA(n)    REG8(0x4100u + 0x200u * (n))

/* Motion parameters (encoder counts) */
#define TRAVEL        1157
#define MAX_VEL       4096u
#define ACCEL         80u
#define TOL           12

/* Timer1 runs at 11.0592 MHz / 1024 (~10800 ticks/sec) */
#define TIMER_HZ      (11059200UL / 1024UL)
#define COUNTDOWN_SEC 3u
#define COUNT_LABEL   "TRIANGLE "
#define TIME_LIMIT_MS 16000UL
#define MAX_TICKS     (TIMER_HZ * TIME_LIMIT_MS / 1000UL)
#define SAMPLE_TICKS  (TIMER_HZ / 2UL)
#define CORNER_MS     500

#define AXES  3
#define SIDES 3

/*
 * Wheel targets per side for 120-degree omni wheels.
 * Each row sums to 0 (no rotation), and each column sums to 0 (closed triangle).
 */
static const int16_t path[SIDES][AXES] = {
    {  TRAVEL, -TRAVEL,       0 },
    {       0,  TRAVEL, -TRAVEL },
    { -TRAVEL,       0,  TRAVEL }
};

#if defined(MCUCSR)
#define RESET_FLAGS MCUCSR
#else
#define RESET_FLAGS MCUSR
#endif

static uint8_t side;
static int32_t prev[AXES];
static uint8_t phase, axis, status_byte, monitoring, running;
static uint16_t last_timer;
static uint32_t motion_ticks;

static void end_test(const char *message) __attribute__((noreturn));

static void inhibit(void) {
    GATE = 0xF8;
    PORTE |= 0x40;
    DDRE |= 0x40;
    TCCR1B = 0;
    running = 0;
}

static void check_stop(void) {
    if (monitoring && KEYS != 0xFF) {
        end_test("KEY STOP");
    }
    if (running) {
        uint16_t now = TCNT1;
        motion_ticks += (uint16_t)(now - last_timer);
        last_timer = now;
        if (motion_ticks >= MAX_TICKS) {
            end_test("TIME LIMIT");
        }
    }
}

static void lcd(uint8_t rs, uint8_t value) {
    check_stop();
    LCD_CTL = rs;
    LCD_PORT = value;
    _delay_us(5);
    LCD_CTL = rs | 4;
    _delay_us(5);
    LCD_CTL = rs;
    _delay_ms(2);
}

static void text_at(uint8_t addr, const char *s) {
    lcd(0, addr);
    while (*s) {
        lcd(1, (uint8_t)*s++);
    }
}

static void show_hex(uint8_t n) {
    const char *h = "0123456789ABCDEF";
    lcd(1, h[n >> 4]);
    lcd(1, h[n & 15]);
}

static void screen_init(void) {
    LCD_CTL = 0;
    _delay_ms(100);
    for (uint8_t i = 0; i < 3; i++) {
        lcd(0, 0x30);
        _delay_ms(5);
    }
    lcd(0, 0x38);
    lcd(0, 0x0C);
    lcd(0, 0x01);
    lcd(0, 0x06);
}

static void end_test(const char *message) {
    inhibit();
    monitoring = 0;
    lcd(0, 0x01);
    text_at(0x80, message);
    if (phase == 0) {
        text_at(0xC0, "BOOT S=");
        show_hex(status_byte);
    } else {
        text_at(0xC0, "L");
        lcd(1, '1' + side);
        text_at(0xC3, "M");
        lcd(1, '0' + axis);
        text_at(0xC6, "P");
        show_hex(phase);
        text_at(0xCA, "S=");
        show_hex(status_byte);
    }
    for (;;) {}
}

static void wait_checked(uint16_t ms) {
    while (ms--) {
        check_stop();
        _delay_ms(1);
    }
    check_stop();
}

/* LM628/629 bus helpers (big-endian word transfers) */
static uint8_t ready(uint8_t i) {
    axis = i;
    for (uint16_t n = 0; n < 400; n++) {
        check_stop();
        _delay_us(5);
        status_byte = CTRL(i);
        if (status_byte & 0x01) continue;
        if (status_byte & 0x20) end_test("POSITION ERROR");
        if (status_byte & 0x02) end_test("COMMAND ERROR");
        return status_byte;
    }
    end_test("BUSY TIMEOUT");
}

static void command(uint8_t i, uint8_t op) {
    ready(i);
    CTRL(i) = op;
}

static void send_word(uint8_t i, uint16_t v) {
    ready(i);
    DATA(i) = (uint8_t)(v >> 8);
    DATA(i) = (uint8_t)v;
}

static void send_long(uint8_t i, uint32_t v) {
    send_word(i, (uint16_t)(v >> 16));
    send_word(i, (uint16_t)v);
}

static void prepare(uint8_t i, int32_t target) {
    phase = 2;
    command(i, 0x1D);
    send_word(i, 0);              /* clear interrupts */

    command(i, 0x1E);
    send_word(i, 0x000E);         /* PID filter coefficients */
    send_word(i, 2000);
    send_word(i, 2);
    send_word(i, 500);
    command(i, 0x04);             /* update filter */
    wait_checked(2);

    phase = 3;
    command(i, 0x1A);
    send_word(i, TOL);            /* position error stop threshold */

    command(i, 0x1F);
    send_word(i, 0x002B);         /* relative trapezoidal trajectory */
    send_long(i, ACCEL);
    send_long(i, MAX_VEL);
    send_long(i, (uint32_t)target);

    uint8_t s = ready(i);
    if (!(s & 0x80)) end_test("AXIS ACTIVE");
    if (s & 0x04) end_test("FLAG NOT CLEARED");
}

static int32_t read_position(uint8_t i) {
    command(i, 0x0A);
    uint32_t raw = 0;
    for (uint8_t k = 0; k < 2; k++) {
        ready(i);
        raw = (raw << 8) | DATA(i);
        _delay_us(3);
        raw = (raw << 8) | DATA(i);
    }
    return (int32_t)raw;
}

static void check_positions(uint8_t final) {
    for (uint8_t i = 0; i < AXES; i++) {
        const int32_t goal = path[side][i];
        const int32_t distance = goal < 0 ? -goal : goal;
        int32_t raw = read_position(i);

        if (raw < -(distance + TOL) || raw > distance + TOL) {
            end_test(goal ? "OUT OF RANGE" : "IDLE WHEEL MOVED");
        }
        if (!goal) continue;

        int32_t pos = (goal < 0) ? -raw : raw;
        if (pos < -TOL || pos < prev[i] - TOL) {
            end_test("WRONG DIRECTION");
        }
        if (pos < distance - TOL) {
            if (final) end_test("CHECK ENCODERS");
            if (pos < prev[i] + 4) end_test("NO PROGRESS");
        }
        prev[i] = pos;
    }
}

static void stop_and_verify(void) {
    phase = 6;
    for (uint8_t i = 0; i < AXES; i++) {
        if (!path[side][i]) continue;
        command(i, 0x1F);
        send_word(i, 0x0100);     /* motor off */
        command(i, 0x01);
    }
    wait_checked(2);

    for (uint8_t i = 0; i < AXES; i++) {
        if (!(ready(i) & 0x80)) end_test("CHECK STOP");
    }

    GATE = 0xF8;
    phase = 7;
    check_positions(1);
    inhibit();
}

static void run_side(void) {
    phase = 1;
    check_stop();
    lcd(0, 0x01);
    text_at(0x80, "SIDE ");
    lcd(1, '1' + side);
    lcd(1, '/');
    lcd(1, '0' + SIDES);
    text_at(0xC0, "ANY KEY = STOP");

    /* Release LM628/629 reset line to zero encoders for the new leg */
    PORTE &= (uint8_t)~0x40;
    wait_checked(10);

    for (uint8_t i = 0; i < AXES; i++) {
        prev[i] = 0;
        if ((ready(i) & 0xBF) != 0x84) end_test("BAD RESET STATUS");
        int32_t zero = read_position(i);
        if (zero < -2 || zero > 2) end_test("CHECK ZERO");
    }

    for (uint8_t i = 0; i < AXES; i++) {
        if (path[side][i]) prepare(i, path[side][i]);
    }

    phase = 4;
    for (uint8_t i = 0; i < AXES; i++) {
        if (!(ready(i) & 0x80)) end_test("AXIS ACTIVE");
    }
    check_stop();

    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    last_timer = 0;
    motion_ticks = 0;
    uint32_t next_sample = SAMPLE_TICKS;
    TCCR1B = (1 << CS12) | (1 << CS10);
    running = 1;

    /* Enable motor drivers and start motion on active axes */
    GATE = 0x07;
    for (uint8_t i = 0; i < AXES; i++) {
        if (path[side][i]) command(i, 0x01);
    }

    phase = 5;
    for (uint16_t polls = 0; polls < TIME_LIMIT_MS; polls++) {
        wait_checked(1);
        uint8_t all_done = 1;

        for (uint8_t i = 0; i < AXES; i++) {
            uint8_t s = ready(i);
            if (!path[side][i]) {
                if (!(s & 0x80)) end_test("AXIS ACTIVE");
                continue;
            }
            if (s & 0x80) end_test("MOTOR OFF");
            if (!(s & 0x04)) all_done = 0;
        }

        if (all_done) {
            stop_and_verify();
            return;
        }

        if (motion_ticks >= next_sample) {
            check_positions(0);
            next_sample += SAMPLE_TICKS;
        }
    }

    end_test("TIME LIMIT");
}

int main(void) {
    const uint8_t reason = RESET_FLAGS & 0x1F;
    RESET_FLAGS = 0;

    /* Enable external memory interface for LCD, keypad, and motor controllers */
    MCUCR = 0x80;
    XMCRA = 0x44;
    XMCRB = 0x80;

    inhibit();
    uint8_t held_at_boot = (KEYS != 0xFF);
    screen_init();
    status_byte = reason;

    /* Allow power-on reset only */
    if (reason != 0x01 && reason != 0x03) {
        end_test("RESET LOCK");
    }
    if (held_at_boot) {
        end_test("KEY STOP");
    }

    monitoring = 1;
    check_stop();
    text_at(0x80, COUNT_LABEL);
    text_at(0xC0, "ANY KEY = STOP");

    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    TCCR1B = (1 << CS12) | (1 << CS10);

    uint16_t deadline = 0;
    for (uint8_t sec = COUNTDOWN_SEC; sec > 0; --sec) {
        deadline += (uint16_t)TIMER_HZ;
        lcd(0, 0x80u + sizeof(COUNT_LABEL) - 1u);
        lcd(1, '0' + sec / 10);
        lcd(1, '0' + sec % 10);
        while (TCNT1 < deadline) {
            check_stop();
            _delay_ms(1);
        }
        check_stop();
    }
    TCCR1B = 0;

    for (side = 0; side < SIDES; side++) {
        run_side();
        if (side + 1 < SIDES) {
            phase = 8;
            text_at(0x80, "CORNER PAUSE");
            wait_checked(CORNER_MS);
        }
    }

    inhibit();
    monitoring = 0;
    lcd(0, 0x01);
    text_at(0x80, "TRIANGLE DONE");
    text_at(0xC0, "3/3 MOTORS OFF");

    for (;;) {}
}
