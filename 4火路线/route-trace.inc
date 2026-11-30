/* TX-only diagnostic output on P3.1. Send during the PWM frame wait. */
static __idata unsigned char trace_queue[64];
static unsigned char trace_head, trace_tail, trace_leg;

static void trace_poll(void)
{
    if (TI && trace_tail != trace_head) {
        TI = 0;
        SBUF = trace_queue[trace_tail];
        trace_tail = (trace_tail + 1U) & 63U;
    }
}

static void trace_char(unsigned char value)
{
    trace_queue[trace_head] = value;
    trace_head = (trace_head + 1U) & 63U;
}

static void trace_number(int value)
{
    unsigned int magnitude = (unsigned int)value;
    unsigned char digits[5], count = 0;
    trace_char(' ');
    if (value < 0) {
        trace_char('-');
        magnitude = 0U - magnitude;
    }
    do {
        digits[count++] = '0' + magnitude % 10U;
        magnitude /= 10U;
    } while (magnitude);
    while (count) trace_char(digits[--count]);
}

static void trace_event(unsigned char tag, int a, int b, int c)
{
    /* Leave room for a complete record, including three signed values. */
    unsigned char queued = (trace_head - trace_tail) & 63U;
    if (queued > 39U || (queued > 24U && (tag == 'D' || tag == 'M'))) return;
    trace_char(tag);
    trace_number(a);
    trace_number(b);
    trace_number(c);
    trace_char('\r');
    trace_char('\n');
}

static void trace_init(void)
{
    P3_1 = 1;
    TMOD = 0x21;
    PCON &= 0x7f;
    TH1 = 0xfd;
    TL1 = 0xfd;
    SCON = 0x40;
    TR1 = 1;
    TI = 1;
    trace_event('B', 0, 0, 0);
}

#define TRACE(tag, a, b, c) trace_event(tag, a, b, c)
#define TRACE_LEG(heading, goal) trace_event('L', ++trace_leg, heading, goal)
