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
    int calibrated, armed, manual;
} JoystickAxis;

static void axis_init(JoystickAxis *axis)
{
    axis->sum = axis->samples = axis->high = axis->neutral = 0;
    axis->low = 4095;
    axis->center = 2048;
    axis->calibrated = axis->armed = axis->manual = 0;
}

static void axis_remote(JoystickAxis *axis)
{
    axis->armed = axis->manual = 0;
    axis->neutral = 0;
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
            if (center >= 900u && center <= 3200u && axis->high - axis->low <= 120u) {
                axis->center = center;
                axis->calibrated = 1;
            }
            axis->sum = axis->samples = axis->high = 0;
            axis->low = 4095;
        }
        return 0;
    }
    offset = sample - (int)axis->center;
    if (offset >= -220 && offset <= 220) {
        if (axis->neutral < 5u) ++axis->neutral;
        if (axis->neutral == 5u) axis->armed = 1;
        return 0;
    }
    axis->neutral = 0;
    if (offset >= -320 && offset <= 320) return 0;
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

/* Poll both UART receivers even while a full response is being transmitted. */
typedef struct { unsigned head, tail; char data[128]; } TxQueue;
static TxQueue pc_tx, link_tx;

static void drain_tx(unsigned uart, TxQueue *q)
{
    if (q->tail != q->head && (REG(uart) & (1u << 7))) {
        REG(uart + 4) = (unsigned char)q->data[q->tail];
        q->tail = (q->tail + 1u) % sizeof(q->data);
    }
}

static void send(unsigned uart, const char *message)
{
    TxQueue *q = uart == UART1 ? &pc_tx : &link_tx;
    unsigned head = q->head;
    while (*message) {
        unsigned next = (head + 1u) % sizeof(q->data);
        if (next == q->tail) return;
        q->data[head] = *message++;
        head = next;
    }
    q->head = head;
}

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
    if (!line->discard && line->length == 1u && line->text[0] == '?') command = '?';
    if (!line->discard && line->length >= 2u && line->length <= 4u) {
        command = line->text[0];
        for (i = 1; i < line->length; ++i) {
            if (line->text[i] < '0' || line->text[i] > '9') {
                command = 0;
                break;
            }
            *angle = 10u * *angle + (unsigned)(line->text[i] - '0');
        }
        if (*angle > 180u || command == '?') command = 0;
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
static void small_angle(char command, unsigned angle)
{
    char message[6];
    message[0] = command;
    message[1] = '0' + angle / 100u;
    message[2] = '0' + angle / 10u % 10u;
    message[3] = '0' + angle % 10u;
    message[4] = '\n';
    message[5] = 0;
    send(UART3, message);
}
#include "button1.h"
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
    ButtonTask job;
    ArmLink limits;
    unsigned previous_arm = arm;
    ReplyLine reply;
    unsigned press_filter = 0, button_enabled = 0;
    unsigned display_filter = 0, display_enabled = 0;
    pc_tx.head = pc_tx.tail = link_tx.head = link_tx.tail = 0;
    job.active = 0;
    limits.cap = limits.requested = 90;
    limits.age = LINK_TIMEOUT;
    limits.small_us = limits.interval = 0;
    limits.ready = limits.waiting = limits.tag = 0;
    reply.length = reply.discard = 0;
#else
    unsigned small = pulse(150), goal = small;
#endif

    line.length = 0;
    line.discard = 0;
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
    REG(GPIOA + 16) = (1u << 4) | (1u << 5);
    gpio(GPIOA, 4, 8);
    gpio(GPIOA, 5, 8);
    REG(TIM4 + 0x34) = base;
    REG(TIM4 + 0x3C) = arm;
    REG(TIM4 + 0x40) = claw;
    gpio(GPIOB, 6, 0xAu);
    gpio(GPIOB, 8, 0xAu);
    gpio(GPIOB, 9, 0xAu);
    REG(TIM4 + 0x20) = 0x1001u; /* PB8 stays off until the peer grants an A limit. */
#else
    REG(TIM4 + 0x38) = small;
    gpio(GPIOB, 7, 0xAu);
    REG(TIM4 + 0x20) = 0x10u;
#endif
    REG(TIM4 + 0x14) = 1;
    REG(TIM4) |= 1;

    for (;;) {
#if defined(MAIN_BOARD)
        drain_tx(UART1, &pc_tx);
        drain_tx(UART3, &link_tx);
        if (link_line(&reply)) {
            if (reply.text[0] == 'f' || reply.text[0] == 'g') {
                grant_reply(&limits, reply.text, &arm, &arm_goal);
            } else if (reply.text[1] == 0) {
                switch (reply.text[0]) {
                case 'j':
                case 'e':
                    stop_job(&job, base, arm, claw, &base_goal, &arm_goal, &claw_goal);
                    break;
                case 'p':
                    if (job.active) { job.accepted = 1; job.silence = 0; }
                    break;
                case 'd':
                    if (job.active && job.accepted) { job.small_done = 1; job.silence = 0; }
                    break;
                case 'k':
                    if (job.active) job.silence = 0;
                    break;
                }
            } else if (reply.text[0] == 'S') {
                send(UART1, reply.text);
                send(UART1, "\r\n");
            }
        }
        command = receive(UART1, &line, &angle);
        if (command == 'B' || command == 'S' ||
            (command == 'A' && angle >= 20u && angle <= 150u) ||
            (command == 'C' && angle >= 10u && angle <= 120u)) {
            stop_job(&job, base, arm, claw, &base_goal, &arm_goal, &claw_goal);
        }
        if (command == '?') {
            send(UART1, "MAIN OK\r\n");
            send(UART3, "?\n");
        } else if (command == 'B') {
            axis_remote(&x);
            base_goal = pulse(angle);
            send(UART1, "BASE OK\r\n");
        } else if (command == 'A' && angle >= 20u && angle <= 150u) {
            axis_remote(&y);
            if (!limits.ready) send(UART1, "ERR small link\r\n");
            else {
                unsigned ceiling = available_arm(&limits);
                arm_goal = pulse(angle);
                if (arm_goal > ceiling) {
                    arm_goal = ceiling;
                    send(UART1, "ARM LIMIT\r\n");
                } else send(UART1, "ARM OK\r\n");
            }
        } else if (command == 'C' && angle >= 10u && angle <= 120u) {
            claw_goal = pulse(angle);
            send(UART1, "CLAW OK\r\n");
        } else if (command == 'S') {
            small_angle('S', angle);
        } else if (command) {
            send(UART1, "ERR\r\n");
        }
#else
        command = receive(UART3, &line, &angle);
        if (command == '?') send(UART3, "SMALL OK\r\n");
        if (command == 'S') {
            axis_remote(&y);
            goal = pulse(angle);
            send(UART3, "SMALL OK\r\n");
        }
#endif
        if (!(REG(0xE000E010u) & (1u << 16))) continue;
        if (++ticks < 20u) continue;
        ticks = 0;
#if defined(MAIN_BOARD)
        int takeover = 0;
        if (adc_ready) {
            /* During playback a calibrated stick may interrupt on its first
             * effective deflection, including just after a button press. */
            if (job.active) {
                x.armed = x.calibrated;
                y.armed = y.calibrated;
            }
            int dx = axis_direction(&x, adc_read(3));
            int dy = axis_direction(&y, adc_read(2));
            unsigned button = (REG(GPIOA + 8) >> 1) & 1u;
            takeover = dx != 0 || dy != 0;
            if (button != button_sample) {
                button_sample = button;
                button_ticks = 0;
            } else if (button_ticks < 3u) {
                ++button_ticks;
                if (button_ticks == 3u && button != button_state) {
                    button_state = button;
                    takeover = 1;
                    stop_job(&job, base, arm, claw, &base_goal, &arm_goal, &claw_goal);
                    claw_goal = pulse(button ? 10u : 120u);
                }
            }
            if (takeover) stop_job(&job, base, arm, claw, &base_goal, &arm_goal, &claw_goal);
            if (x.manual && !job.active) base_goal = joystick_goal(base, dx, 22, pulse(0), pulse(180));
            if (limits.ready && y.manual && !job.active)
                arm_goal = joystick_goal(arm, dy, 22, pulse(20),
                                         available_arm(&limits) < pulse(150) ? available_arm(&limits) : pulse(150));
        }
        unsigned levels = (REG(GPIOA + 8) >> 4) & 3u;
        int first = button_edge(levels & 1u, &press_filter, &button_enabled);
        int second = button_edge(levels >> 1, &display_filter, &display_enabled);
        if (first || second) {
            if (job.active) stop_job(&job, base, arm, claw, &base_goal, &arm_goal, &claw_goal);
            else if (levels != 0u && !takeover && adc_ready && x.calibrated && y.calibrated &&
                     limits.ready && limits.age < LINK_TIMEOUT) {
                const Move *route = second ? display_path : path;
                unsigned count = second ? sizeof(display_path)/sizeof(display_path[0]) : sizeof(path)/sizeof(path[0]);
                if (path_keeps_axes_apart(route, count)) {
                    axis_remote(&x);
                    axis_remote(&y);
                    base_goal = base; arm_goal = arm; claw_goal = claw;
                    start_job(&job, route, count);
                }
            }
        }
        if (job.active) {
            run_job(&job, &limits, base, arm, claw, &base_goal, &arm_goal, &claw_goal);
        }
        base = move_toward(base, base_goal, 22);
        update_grant(&limits, previous_arm > arm ? previous_arm : arm, &arm_goal);
        previous_arm = arm;
        if (limits.ready) {
            unsigned ceiling = pulse(limits.cap);
            arm = move_toward(arm, arm_goal < ceiling ? arm_goal : ceiling, 22);
        }
        claw = move_toward(claw, claw_goal, 22);
        REG(TIM4 + 0x34) = base;
        REG(TIM4 + 0x3C) = arm;
        REG(TIM4 + 0x40) = claw;
#else
        if (adc_ready) {
            int dy = axis_direction(&y, adc_read(2));
            if (y.manual) goal = joystick_goal(small, dy, 8, pulse(0), pulse(180));
        }
        small = move_toward(small, goal, 8);
        REG(TIM4 + 0x38) = small;
#endif
    }
}
