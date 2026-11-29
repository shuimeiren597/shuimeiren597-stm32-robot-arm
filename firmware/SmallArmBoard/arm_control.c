#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))
#define GPIOA 0x40010800u
#define GPIOB 0x40010C00u
#define TIM4  0x40000800u
#define UART1 0x40013800u
#define UART3 0x40004800u
#define ADC1 0x40012400u

typedef struct {
    unsigned sum, low, high, samples, center;
    unsigned neutral;
    int candidate;
    unsigned deflection;
    int calibrated, armed, manual;
} JoystickAxis;

static void axis_init(JoystickAxis *axis)
{
    axis->sum = axis->samples = axis->high = axis->neutral = 0;
    axis->low = 4095;
    axis->center = 2048;
    axis->calibrated = axis->armed = axis->manual = 0;
    axis->candidate = 0;
    axis->deflection = 0;
}

static void axis_remote(JoystickAxis *axis)
{
    axis->armed = axis->manual = 0;
    axis->neutral = 0;
    axis->candidate = 0;
    axis->deflection = 0;
}

/* A remote target stays in control until 100 ms at center, then a new deflection. */
static int axis_direction(JoystickAxis *axis, int sample)
{
    int offset;
    if (sample < 0) {
        axis_remote(axis);
        return 0;
    }
    if (!axis->calibrated) {
        axis->sum += (unsigned)sample;
        if ((unsigned)sample < axis->low) axis->low = (unsigned)sample;
        if ((unsigned)sample > axis->high) axis->high = (unsigned)sample;
        if (++axis->samples == 32u) {
            unsigned center = axis->sum / 32u;
            /* With a 3.3 V joystick supply, center must be near half-scale.
             * Reject a held stick or a center shifted toward the ADC rails. */
            if (center >= 1400u && center <= 2700u && axis->high - axis->low <= 120u) {
                axis->center = center;
                axis->calibrated = 1;
            }
            axis->sum = axis->samples = axis->high = 0;
            axis->low = 4095;
        }
        return 0;
    }
    offset = sample - (int)axis->center;
    if (offset >= -300 && offset <= 300) {
        axis->candidate = 0;
        axis->deflection = 0;
        if (axis->neutral < 5u) ++axis->neutral;
        if (axis->neutral == 5u) axis->armed = 1;
        return 0;
    }
    axis->neutral = 0;
    if (offset >= -450 && offset <= 450) {
        axis->candidate = 0;
        axis->deflection = 0;
        return 0;
    }
    if (axis->candidate != (offset > 0 ? 1 : -1)) {
        axis->candidate = offset > 0 ? 1 : -1;
        axis->deflection = 0;
    }
    if (axis->deflection < 3u) ++axis->deflection;
    if (axis->deflection < 3u) return 0;
    if (axis->armed) axis->manual = 1;
    if (!axis->manual) return 0;
    return offset > 0 ? 1 : -1;
}

typedef struct {
    char text[5];
    unsigned length;
    int discard;
} Command;

void Reset_Handler(void);
static void fault(void);
__attribute__((used, section("RESET"))) const uintptr_t vectors[] = {
    0x20005000u, (uintptr_t)Reset_Handler, (uintptr_t)fault, (uintptr_t)fault,
    (uintptr_t)fault, (uintptr_t)fault, (uintptr_t)fault, 0, 0, 0, 0,
    (uintptr_t)fault, (uintptr_t)fault, 0, (uintptr_t)fault, (uintptr_t)fault
};

static void fault(void)
{
    for (;;) {}
}

static void gpio(unsigned port, unsigned pin, unsigned mode)
{
    unsigned address = port + 4u * (pin / 8u);
    unsigned shift = 4u * (pin % 8u);
    REG(address) = (REG(address) & ~(15u << shift)) | (mode << shift);
}

static int adc_setup(void)
{
    unsigned timeout;
    REG(0x40021018u) |= 1u << 9;
    gpio(GPIOA, 2, 0);
#if defined(MAIN_BOARD)
    gpio(GPIOA, 3, 0);
    gpio(GPIOA, 1, 8);
    REG(GPIOA + 16) = 1u << 1;
#endif
    REG(ADC1 + 0x10) = (7u << 6) | (7u << 9);
    REG(ADC1 + 8) = 1u;
    for (timeout = 0; timeout < 2u; ++timeout) {
        while (!(REG(0xE000E010u) & (1u << 16))) {}
    }
    REG(ADC1 + 8) |= 1u << 3;
    timeout = 100000;
    while ((REG(ADC1 + 8) & (1u << 3)) && --timeout) {}
    if (!timeout) return 0;
    REG(ADC1 + 8) |= 1u << 2;
    timeout = 100000;
    while ((REG(ADC1 + 8) & (1u << 2)) && --timeout) {}
    if (!timeout) return 0;
    REG(ADC1 + 8) |= (7u << 17) | (1u << 20);
    return 1;
}

static int adc_read(unsigned channel)
{
    unsigned sum = 0, i, timeout;
    REG(ADC1 + 0x34) = channel;
    for (i = 0; i < 4u; ++i) {
        REG(ADC1 + 8) |= 1u << 22;
        timeout = 100000;
        while (!(REG(ADC1) & 2u) && --timeout) {}
        if (!timeout) return -1;
        sum += REG(ADC1 + 0x4C);
    }
    return (int)(sum / 4u);
}

static unsigned joystick_goal(unsigned current, int direction, unsigned step,
                              unsigned minimum, unsigned maximum)
{
    int next = (int)current + direction * (int)step;
    if (next < (int)minimum) return minimum;
    if (next > (int)maximum) return maximum;
    return (unsigned)next;
}

static void serial_setup(unsigned uart)
{
    REG(uart + 8) = 833; /* 8 MHz / 9600 baud, 8N1 */
    REG(uart + 12) = (1u << 13) | (1u << 3) | (1u << 2);
}

#if defined(MAIN_BOARD)
static void send_char(unsigned uart, char byte)
{
    while (!(REG(uart) & (1u << 7))) {}
    REG(uart + 4) = (unsigned char)byte;
}

static void send(unsigned uart, const char *message)
{
    while (*message) send_char(uart, *message++);
}
#else
static struct {
    unsigned head, tail;
    char data[128];
} link_tx;

static void drain_tx(unsigned uart)
{
    if (link_tx.tail != link_tx.head && (REG(uart) & (1u << 7))) {
        REG(uart + 4) = (unsigned char)link_tx.data[link_tx.tail];
        link_tx.tail = (link_tx.tail + 1u) % sizeof(link_tx.data);
    }
}

static void send(unsigned uart, const char *message)
{
    unsigned cursor = link_tx.head;
    (void)uart; /* USART3 is the only serial interface on the small board. */
    while (*message) {
        unsigned next = (cursor + 1u) % sizeof(link_tx.data);
        /* Only publish complete frames. A congested transmitter must not stall H or the lease. */
        if (next == link_tx.tail) return;
        link_tx.data[cursor] = *message++;
        cursor = next;
    }
    link_tx.head = cursor;
}
#endif

/* Returns a channel letter or query, with an angle only for a complete line. */
static char receive(unsigned uart, Command *line, unsigned *angle)
{
    unsigned status = REG(uart);
    char byte;
    unsigned i;
    char command;
    if (!(status & 0x2Fu)) return 0;
    byte = (char)REG(uart + 4);
    if (status & 15u) {
        line->discard = 1;
        return 0;
    }
    if (byte != '\r' && byte != '\n') {
        if (line->length < sizeof(line->text)) line->text[line->length++] = byte;
        else line->discard = 1;
        return 0;
    }
    command = 0;
    *angle = 0;
    if (!line->discard && line->length == 1u) {
        char token = line->text[0];
        if (token == '?' || token == 'H' || token == 'K') command = token;
    }
    if (!line->discard && line->length >= 2u && line->length <= 4u) {
        command = line->text[0];
        for (i = 1; i < line->length; ++i) {
            if (line->text[i] < '0' || line->text[i] > '9') {
                command = 0;
                break;
            }
            *angle = 10u * *angle + (unsigned)(line->text[i] - '0');
        }
        if (*angle > 180u || command == '?' || command == 'H' || command == 'K') command = 0;
        if ((command == 'F' || command == 'G') && line->length != 4u) command = 0;
    }
    line->length = 0;
    line->discard = 0;
    return command;
}

static unsigned pulse(unsigned angle)
{
    return 500u + (angle * 2000u + 90u) / 180u;
}

static unsigned move_toward(unsigned current, unsigned goal, unsigned step)
{
    if (goal > current && goal - current > step) return current + step;
    if (current > goal && current - goal > step) return current - step;
    return goal;
}

#if defined(MAIN_BOARD)
static void forward_small(unsigned angle)
{
    send_char(UART3, 'S');
    send_char(UART3, '0' + angle / 100u);
    send_char(UART3, '0' + angle / 10u % 10u);
    send_char(UART3, '0' + angle % 10u);
    send_char(UART3, '\n');
}
#else
static void report_interlock(char tag, unsigned ceiling, unsigned small)
{
    char reply[] = "f000,0000\n";
    reply[0] = tag == 'F' ? 'f' : 'g';
    reply[1] += ceiling / 100u;
    reply[2] += ceiling / 10u % 10u;
    reply[3] += ceiling % 10u;
    reply[5] += small / 1000u;
    reply[6] += small / 100u % 10u;
    reply[7] += small / 10u % 10u;
    reply[8] += small % 10u;
    send(UART3, reply);
}
#endif

void Reset_Handler(void)
{
    Command line;
    unsigned ticks = 0;
    unsigned angle;
    char command;
    int adc_ready;
    JoystickAxis y;
#if defined(MAIN_BOARD)
    JoystickAxis x;
    unsigned button_sample = 1, button_state = 1, button_ticks = 0;
    unsigned base = pulse(90), arm = pulse(90), claw = pulse(10);
    unsigned base_goal = base, arm_goal = arm, claw_goal = claw;
#else
    unsigned small = pulse(150), goal = small, previous_small = small;
    const unsigned arm_gap_us = 223u; /* Round the 20-degree separation up to whole microseconds. */
    unsigned ceiling = 90u, floor_us = pulse(ceiling) + arm_gap_us;
    unsigned interlock_ready = 0;
    const unsigned lease_ticks = 40u; /* One tick per 20 ms of control time. */
    unsigned lease = 0, report_done = 0;
#endif

    line.length = 0;
    line.discard = 0;
#if !defined(MAIN_BOARD)
    link_tx.head = link_tx.tail = 0; /* Reset_Handler does not run CRT initialization. */
#endif
    axis_init(&y);
#if defined(MAIN_BOARD)
    axis_init(&x);
#endif
    REG(0xE000ED08u) = 0x08000000u;
    REG(0xE000E014u) = 7999u;
    REG(0xE000E018u) = 0;
    REG(0xE000E010u) = 5u;
    REG(0x40021018u) |= (1u << 2) | (1u << 3) | (1u << 14);
    REG(0x4002101Cu) |= (1u << 18) | (1u << 2);
    (void)REG(0x4002101Cu);
    adc_ready = adc_setup();
    gpio(GPIOB, 10, 0xAu);
    gpio(GPIOB, 11, 0x8u);
    REG(GPIOB + 16) = 1u << 11; /* RX idle high when disconnected. */
    serial_setup(UART3);
    REG(TIM4 + 0x28) = 7;
    REG(TIM4 + 0x2C) = 19999;
    REG(TIM4 + 0x18) = 0x6868u;
    REG(TIM4 + 0x1C) = 0x6868u;
    REG(TIM4) = 1u << 7;
#if defined(MAIN_BOARD)
    gpio(GPIOA, 9, 0xAu);
    gpio(GPIOA, 10, 0x8u);
    REG(GPIOA + 16) = 1u << 10;
    serial_setup(UART1);
    REG(TIM4 + 0x34) = base;
    REG(TIM4 + 0x3C) = arm;
    REG(TIM4 + 0x40) = claw;
    gpio(GPIOB, 6, 0xAu);
    gpio(GPIOB, 8, 0xAu);
    gpio(GPIOB, 9, 0xAu);
    REG(TIM4 + 0x20) = 0x1101u;
#else
    REG(TIM4 + 0x38) = small;
    REG(TIM4 + 0x20) = 0;
#endif
    REG(TIM4 + 0x14) = 1;
    REG(TIM4) |= 1;

    for (;;) {
#if defined(MAIN_BOARD)
        command = receive(UART1, &line, &angle);
        if (command == '?') {
            send(UART1, "MAIN OK\r\n");
            send(UART3, "?\n");
        } else if (command == 'B' && angle >= 5u && angle <= 175u) {
            axis_remote(&x);
            base_goal = pulse(angle);
            send(UART1, "BASE OK\r\n");
        } else if (command == 'A' && angle >= 20u && angle <= 150u) {
            axis_remote(&y);
            arm_goal = pulse(angle);
            send(UART1, "ARM OK\r\n");
        } else if (command == 'C' && angle >= 10u && angle <= 120u) {
            claw_goal = pulse(angle);
            send(UART1, "CLAW OK\r\n");
        } else if (command == 'S') {
            forward_small(angle);
        } else if (command) {
            send(UART1, "ERR\r\n");
        }
        if (REG(UART3) & 0x2Fu) {
            unsigned status = REG(UART3);
            char byte = (char)REG(UART3 + 4);
            if (!(status & 15u)) send_char(UART1, byte);
        }
#else
        drain_tx(UART3);
        command = receive(UART3, &line, &angle);
        if (command == '?') {
            send(UART3, "SMALL OK\r\n");
        } else if (command == 'F' || command == 'G') {
            unsigned requested_floor = pulse(angle) + arm_gap_us;
            /* TIM4 may still be transmitting the previous preload. */
            unsigned safe_pulse = small < previous_small ? small : previous_small;
            if (angle >= 20u && angle <= 150u && (!interlock_ready || safe_pulse >= requested_floor)) {
                ceiling = angle;
                floor_us = requested_floor;
                if (!interlock_ready) {
                    if (small < floor_us) small = floor_us;
                    previous_small = small;
                    goal = small;
                    REG(TIM4 + 0x38) = small;
                    REG(TIM4 + 0x14) = 1; /* Latch the safe pulse before enabling CC2. */
                    gpio(GPIOB, 7, 0xAu);
                    REG(TIM4 + 0x20) = 0x10u;
                    interlock_ready = 1;
                }
                if (goal < floor_us) {
                    goal = floor_us;
                    report_done = 0;
                }
            }
            if (interlock_ready) report_interlock(command, ceiling, small);
            else send(UART3, "e\n");
        } else if (command == 'S' || command == 'P') {
            unsigned requested = pulse(angle);
            if (!interlock_ready || (command == 'P' && requested < floor_us)) {
                if (lease) {
                    goal = small;
                    lease = report_done = 0;
                }
                send(UART3, command == 'P' ? "e\n" : "SMALL OFFLINE\r\n");
            } else {
                if (command == 'S') axis_remote(&y);
                else y.manual = 0;
                goal = requested < floor_us ? floor_us : requested;
                report_done = command == 'P';
                lease = report_done ? lease_ticks : 0u;
                if (lease) send(UART3, "p\n");
                else send(UART3, goal == requested ? "SMALL OK\r\n" : "SMALL LIMIT\r\n");
            }
        } else if (command == 'K' && lease) {
            lease = lease_ticks;
            send(UART3, "k\n");
        } else if (command == 'H' && lease) {
            goal = small;
            lease = report_done = 0;
        }
#endif
        if (!(REG(0xE000E010u) & (1u << 16))) continue;
        if (++ticks < 20u) continue;
        ticks = 0;
#if defined(MAIN_BOARD)
        if (adc_ready) {
            int dx = axis_direction(&x, adc_read(3));
            int dy = axis_direction(&y, adc_read(2));
            unsigned button = (REG(GPIOA + 8) >> 1) & 1u;
            if (x.manual) base_goal = joystick_goal(base, dx, 22, pulse(5), pulse(175));
            if (y.manual) arm_goal = joystick_goal(arm, dy, 22, pulse(20), pulse(150));
            if (button != button_sample) {
                button_sample = button;
                button_ticks = 0;
            } else if (button_ticks < 3u) {
                ++button_ticks;
                if (button_ticks == 3u && button != button_state) {
                    button_state = button;
                    claw_goal = pulse(button ? 10u : 120u);
                }
            }
        }
        base = move_toward(base, base_goal, 22);
        arm = move_toward(arm, arm_goal, 22);
        claw = move_toward(claw, claw_goal, 22);
        REG(TIM4 + 0x34) = base;
        REG(TIM4 + 0x3C) = arm;
        REG(TIM4 + 0x40) = claw;
#else
        if (adc_ready && interlock_ready) {
            /* An operator may already be holding the stick when a stage starts. */
            if (lease && y.calibrated) y.armed = 1;
            int dy = axis_direction(&y, adc_read(2));
            if (y.manual) {
                if (lease) {
                    lease = report_done = 0;
                    send(UART3, "j\n");
                }
                goal = joystick_goal(small, dy, 8, floor_us, pulse(180));
            }
        }
        if (lease && --lease == 0) {
            goal = small;
            report_done = 0;
        }
        previous_small = small;
        small = move_toward(small, goal, 8);
        if (small < floor_us) small = floor_us;
        REG(TIM4 + 0x38) = small;
        if (report_done && small == goal) {
            report_done = 0;
            send(UART3, "d\n");
        }
#endif
    }
}
