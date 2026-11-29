/* Board-to-board replies are complete lines. Only legacy SMALL OK is forwarded
 * to the PC; automation traffic must not look like a Bluetooth command reply. */
typedef struct { char text[16]; unsigned length, discard; } ReplyLine;

static int link_line(ReplyLine *line)
{
    unsigned status = REG(UART3);
    if (!(status & 0x2fu)) return 0;
    char byte = (char)REG(UART3 + 4);
    if (status & 15u) line->discard = 1;
    if (byte == '\r') return 0;
    if (byte == '\n') {
        int valid = !line->discard && line->length;
        line->text[line->length] = 0;
        line->length = line->discard = 0;
        return valid;
    }
    if (line->length + 1 < sizeof(line->text)) line->text[line->length++] = byte;
    else line->discard = 1;
    return 0;
}

/* Three stable samples per edge; require a release after reset and between presses. */
static int button_edge(unsigned level, unsigned *history, unsigned *enabled)
{
    *history = ((*history << 1) | level) & 7u;
    if (*history == 7) *enabled = 1;
    if (*history || !*enabled) return 0;
    *enabled = 0;
    return 1;
}

/* Viewed from the rear: increasing B turns left, A extends forward,
 * S raises the arm and C opens the claw. Targets are commanded angles. */
enum {
    BASE_HOME = 90, ARM_HOME = 90, SMALL_HOME = 150, CLAW_HOME = 10,
    BASE_RIGHT = 0, BASE_LEFT = 180, ARM_EXTENDED = 110, SMALL_LOW = 131,
    CLAW_OPEN = 120, CLAW_CLOSED = 10
};

/* One board owns the upper A limit, the other enforces the corresponding S
 * floor. A may grow only after S confirms that it has installed this floor. */
enum { GAP_US = 223, LINK_TIMEOUT = 30 };
typedef struct {
    unsigned cap, requested, small_us, age, interval;
    int ready, waiting, tag;
} ArmLink;

static unsigned ceiling_angle(unsigned us)
{
    unsigned n = ((us - 500u) * 180u + 1000u) / 2000u;
    return pulse(n) < us ? n + 1u : n;
}

static unsigned available_arm(const ArmLink *l)
{
    if (!l->ready || l->age >= LINK_TIMEOUT) return pulse(l->cap);
    return l->small_us - GAP_US;
}

static int digits(const char *p, unsigned n, unsigned *out)
{
    unsigned val = 0, i;
    for (i = 0; i < n; ++i) {
        if (p[i] < '0' || p[i] > '9') return 0;
        val = val * 10u + (unsigned)(p[i] - '0');
    }
    *out = val;
    return 1;
}

static void grant_reply(ArmLink *l, const char *s, unsigned *arm, unsigned *goal)
{
    unsigned cap, us;
    if (!l->waiting || s[0] != (l->tag ? 'g' : 'f') ||
        !digits(s+1,3,&cap) || s[4] != ',' || !digits(s+5,4,&us) || s[9] ||
        cap < 20 || cap > 150 || us > 2500 || us < pulse(cap) + GAP_US) return;
    l->cap = cap < l->requested ? cap : l->requested;
    l->small_us = us;
    if (!l->ready) {
        if (*arm > pulse(l->cap)) *arm = pulse(l->cap);
        REG(TIM4 + 0x3C) = *arm;
        REG(TIM4 + 0x14) = 1u; /* Latch the safe CCR before enabling PB8. */
        REG(TIM4 + 0x20) |= 1u << 8;
    }
    if (cap < l->requested && *goal > pulse(l->cap)) *goal = pulse(l->cap);
    l->ready = 1;
    l->age = 0;
    l->waiting = 0;
}

static void update_grant(ArmLink *l, unsigned arm, unsigned *goal)
{
    unsigned want;
    if (l->age < LINK_TIMEOUT && ++l->age == LINK_TIMEOUT) *goal = arm;
    if (++l->interval < 4u) return;
    l->interval = 0;
    if (!l->waiting) {
        want = ceiling_angle(*goal > arm ? *goal : arm);
        if (want > 150) want = 150;
        if (l->ready && want < l->cap) l->cap = want;
        l->requested = want;
        l->tag = !l->tag;
        l->waiting = 1;
    }
    small_angle(l->tag ? 'G' : 'F', l->requested);
}

typedef enum { HOME_ARMS, BASE, ARM, SMALL, CLAW, DISPLAY_FRONT } AxisStep;
typedef struct { AxisStep axis; unsigned angle; } Move;
static const Move path[] = {
    {HOME_ARMS, SMALL_HOME}, {BASE, BASE_HOME}, {CLAW, CLAW_HOME},
    {BASE, BASE_RIGHT}, {ARM, ARM_EXTENDED}, {SMALL, SMALL_LOW},
    {CLAW, CLAW_OPEN}, {CLAW, CLAW_CLOSED},
    {SMALL, SMALL_HOME}, {ARM, ARM_HOME}, {BASE, BASE_HOME},
    {BASE, BASE_LEFT}, {ARM, ARM_EXTENDED}, {SMALL, SMALL_LOW},
    {CLAW, CLAW_OPEN}, {SMALL, SMALL_HOME}, {ARM, ARM_HOME}, {BASE, BASE_HOME},
    {CLAW, CLAW_CLOSED}
};
static const Move display_path[] = {
    {HOME_ARMS, SMALL_HOME}, {BASE, BASE_HOME}, {CLAW, CLAW_HOME},
    {BASE, BASE_LEFT}, {CLAW, CLAW_OPEN}, {ARM, ARM_EXTENDED}, {SMALL, SMALL_LOW},
    {CLAW, CLAW_CLOSED}, {SMALL, SMALL_HOME}, {ARM, ARM_HOME}, {DISPLAY_FRONT, BASE_HOME},
    {BASE, BASE_RIGHT}, {ARM, ARM_EXTENDED}, {SMALL, SMALL_LOW},
    {CLAW, CLAW_OPEN}, {SMALL, SMALL_HOME}, {ARM, ARM_HOME}, {BASE, BASE_HOME},
    {CLAW, CLAW_CLOSED}
};
typedef struct {
    const Move *route;
    unsigned count;
    unsigned active, phase, accepted, small_done, elapsed, settled, silence, heartbeat, need_small;
} ButtonTask;

static void enter_step(ButtonTask *job)
{
    const Move *step = &job->route[job->phase];
    job->settled = job->elapsed = 0;
    if (step->axis == SMALL || step->axis == HOME_ARMS) {
        job->accepted = job->small_done = 0;
        job->need_small = 1;
    }
}

static int path_keeps_axes_apart(const Move *route, unsigned count)
{
    /* After homing, each segment changes a single axis monotonically. */
    unsigned i, arm = ARM_HOME, small = SMALL_HOME;
    for (i = 0; i < count; ++i) {
        if (route[i].axis == ARM) arm = route[i].angle;
        if (route[i].axis == SMALL) small = route[i].angle;
        if (pulse(small) < pulse(arm) + GAP_US) return 0;
    }
    return 1;
}

static void start_job(ButtonTask *job, const Move *route, unsigned count)
{
    job->route = route;
    job->count = count;
    job->phase = job->silence = job->heartbeat = 0;
    job->active = 1;
    enter_step(job);
}

static void stop_job(ButtonTask *job, unsigned b, unsigned a, unsigned c,
                     unsigned *bg, unsigned *ag, unsigned *cg)
{
    if (!job->active) return;
    job->active = 0;
    *bg = b; *ag = a; *cg = c;
    send(UART3, "H\n");
}

static void run_job(ButtonTask *job, const ArmLink *link, unsigned b, unsigned a, unsigned c,
                    unsigned *bg, unsigned *ag, unsigned *cg)
{
    const Move *step = &job->route[job->phase];
    if (link->age >= LINK_TIMEOUT || (!job->need_small && ++job->silence >= 35) || ++job->elapsed >= 500) {
        stop_job(job, b, a, c, bg, ag, cg);
        return;
    }
    if (job->phase == 0 && a > pulse(ARM_HOME)) *ag = pulse(ARM_HOME);
    if (job->need_small && !link->waiting && pulse(step->angle) >= pulse(link->cap) + GAP_US) {
        small_angle('P', step->angle);
        job->need_small = 0;
        job->silence = 0;
    }
    if (++job->heartbeat >= 10) {
        send(UART3, "K\n");
        job->heartbeat = 0;
    }
    if (!job->accepted) return;
    switch (step->axis) {
    case HOME_ARMS: *ag = pulse(ARM_HOME); break;
    case BASE: case DISPLAY_FRONT: *bg = pulse(step->angle); break;
    case ARM: *ag = pulse(step->angle); break;
    case CLAW: *cg = pulse(step->angle); break;
    case SMALL: break;
    }
    /* PWM arrival, followed by a half-second dwell; no position sensor. */
    if (!job->small_done || a != *ag || b != *bg || c != *cg) {
        job->settled = 0;
        return;
    }
    if (++job->settled < (step->axis == DISPLAY_FRONT ? 100u : 25u)) return;
    if (++job->phase == job->count) {
        stop_job(job, b, a, c, bg, ag, cg);
        return;
    }
    enter_step(job);
}
