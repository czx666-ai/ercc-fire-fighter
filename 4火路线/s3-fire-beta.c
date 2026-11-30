#include <at89x52.h>
#include <mcs51/compiler.h>

#define MPU_SDA P0_5
#define MPU_SCL P0_6
#define MPU_AD0 P0_7
#define FAN_A P2_6
#define FAN_B P2_7

#define STOP_L 1410U
#define STOP_R 1377U
#define PARK_L 1408U
#define DRIVE_L 1506U
#define DRIVE_R 1269U
#define LEFT_L 1328U
#define LEFT_R 1324U
#define RIGHT_L 1448U
#define RIGHT_R 1459U
#define LEFT_90_FRAMES 50U
#define RIGHT_90_FRAMES 50U
#define FRAME_TICKS 18432U
#define YAW_PER_DEGREE 6550L
#define TURN_TOLERANCE (2L * YAW_PER_DEGREE)

/* Distances are measured from the turning axis. Tune these four offsets
 * to the centers of the actual ultrasonic transducers, in centimetres. */
#define FRONT_OFFSET 10U
#define LEFT_OFFSET 8U
#define RIGHT_OFFSET 8U
#define REAR_OFFSET 10U
#define DRIVE_FRAMES_PER_CM 4U
#define SIDE_CLEARANCE_CM 7U
#define LEG9_LEFT_CLEARANCE_CM 11U
#define SIDE_STEER_LIMIT 11
#define LEFT_STEER_LIMIT 13
#define DRIVE_STEER_LIMIT 18
#define S3_FRONT_CLEARANCE_CM 14U
#define LEG13_RIGHT_TREND_SAMPLES 4U
#define LEG13_LEFT_BOOST_TICKS 6U

#define FIRE_1 0x01U
#define FIRE_9 0x02U
#define FIRE_3 0x04U
#define FIRE_2 0x08U
#define ALL_ROUTE_FIRES (FIRE_1 | FIRE_9 | FIRE_3 | FIRE_2)
#ifndef S3_FIRE_MASK
#define S3_FIRE_MASK ALL_ROUTE_FIRES
#endif
#if !S3_FIRE_MASK || (S3_FIRE_MASK & ~ALL_ROUTE_FIRES)
#error Invalid S3_FIRE_MASK
#endif

enum { FRONT, LEFT, RIGHT, REAR, NO_SONAR, REAR_TO_S3 };
enum { NORTH = 0, WEST = 90, SOUTH = 180, EAST = -90 };
enum { FLAME_MIDDLE = 14 };
enum { DRIVE_NORMAL, TURN_AFTER_FIRE, TRACK_RIGHT_GAP };

#include "dage-drivers.inc"

#ifdef ROUTE_TRACE
#include "route-trace.inc"
#else
#define TRACE(tag, a, b, c) ((void)0)
#define TRACE_LEG(heading, goal) ((void)0)
#define trace_init() ((void)0)
#define trace_poll() ((void)0)
#endif

static unsigned int left_pwm = STOP_L, right_pwm = STOP_R;
static unsigned int frame_start;
static int gyro_bias;
static long yaw;
static __bit gyro_ready;
static __bit gyro_sample;
static __bit wheel_output_enabled;
#ifndef ROUTE_ONLY
enum { FIRE_SCAN_IDLE, FIRE_SCAN_TURNING, FIRE_SCAN_CENTERED };
static unsigned char fire_scan;
static unsigned char flames(void);
static unsigned char put_out(int heading, int resume_heading, unsigned char drive_mode,
                             signed char fire_trim);
#endif

unsigned char __sdcc_external_startup(void) __nonbanked __naked
{
    __asm
    clr _P2_7
    clr _P2_6
    clr _P0_2
    clr _P1_4
    mov dpl,#0
    ret
    __endasm;
}

static unsigned int echo_time(unsigned char channel) __naked
{
    /* Wait for a fresh rising edge, then time it with Timer0. The
     * same timer covers both waits, keeping them within one PWM frame. */
    channel;
    __asm
    ; The C caller can keep the sonar channel in R7 across this call.
    push ar6
    push ar7
    clr _TR0
    clr _TF0
    mov _TH0,#0xcf
    mov _TL0,#0x00
    mov a,dpl
    jz sonar_front$
    dec a
    jz sonar_left$
    dec a
    jz sonar_right$

    jb _P2_4,sonar_empty$
    setb _P2_5
    lcall sonar_trigger_delay$
    clr _P2_5
    setb _TR0
sonar_rear_rise$:
    jb _TF0,sonar_empty$
    jnb _P2_4,sonar_rear_rise$
    lcall sonar_start$
sonar_rear_fall$:
    jb _TF0,sonar_empty$
    jb _P2_4,sonar_rear_fall$
    sjmp sonar_width$

sonar_front$:
    jb _P3_5,sonar_empty$
    setb _P3_6
    lcall sonar_trigger_delay$
    clr _P3_6
    setb _TR0
sonar_front_rise$:
    jb _TF0,sonar_empty$
    jnb _P3_5,sonar_front_rise$
    lcall sonar_start$
sonar_front_fall$:
    jb _TF0,sonar_empty$
    jb _P3_5,sonar_front_fall$
    sjmp sonar_width$

sonar_left$:
    jb _P3_3,sonar_empty$
    setb _P3_4
    lcall sonar_trigger_delay$
    clr _P3_4
    setb _TR0
sonar_left_rise$:
    jb _TF0,sonar_empty$
    jnb _P3_3,sonar_left_rise$
    lcall sonar_start$
sonar_left_fall$:
    jb _TF0,sonar_empty$
    jb _P3_3,sonar_left_fall$
    sjmp sonar_width$

sonar_right$:
    jb _P0_1,sonar_empty$
    setb _P0_0
    lcall sonar_trigger_delay$
    clr _P0_0
    setb _TR0
sonar_right_rise$:
    jb _TF0,sonar_empty$
    jnb _P0_1,sonar_right_rise$
    lcall sonar_start$
sonar_right_fall$:
    jb _TF0,sonar_empty$
    jb _P0_1,sonar_right_fall$

sonar_width$:
    clr _TR0
    mov a,_TL0
    clr c
    subb a,r6
    mov dpl,a
    mov a,_TH0
    subb a,r7
    mov dph,a
    sjmp sonar_return$

sonar_empty$:
    clr _TR0
    mov dptr,#0
sonar_return$:
    pop ar7
    pop ar6
    ret

sonar_start$:
    mov r7,_TH0
    mov r6,_TL0
    mov a,_TH0
    cjne a,ar7,sonar_start$
    ret

sonar_trigger_delay$:
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    ret
    __endasm;
}

static unsigned char range_cm(unsigned char channel)
{
    static const __code unsigned char offset[] = {
        FRONT_OFFSET, LEFT_OFFSET, RIGHT_OFFSET, REAR_OFFSET
    };
    unsigned int ticks = echo_time(channel);
    /* A short front pulse can be a wall inside the normal measuring range.
     * Pass it to the stationary confirmation, keeping zero for no echo. */
    if (ticks < 100U) return channel == FRONT && ticks ? FRONT_OFFSET : 0;
    return (unsigned char)((ticks + 27U) / 54U) + offset[channel];
}

static unsigned char gyro_read(int *raw)
{
    unsigned char bytes[2];
    if (mpu_read_regs(0x47, bytes, sizeof bytes)) return 0;
    *raw = (int)(((unsigned int)bytes[0] << 8) | bytes[1]);
    return 1;
}

static long wrap_yaw(long position)
{
    if (position > 180L * YAW_PER_DEGREE) position -= 360L * YAW_PER_DEGREE;
    if (position < -180L * YAW_PER_DEGREE) position += 360L * YAW_PER_DEGREE;
    return position;
}

static unsigned char frame(unsigned char sonar)
{
    unsigned char distance = 0;
    int raw = 0;
    while ((unsigned int)(timer_read() - frame_start) < FRAME_TICKS) trace_poll();
    frame_start = timer_read();
#ifndef ROUTE_ONLY
    if (fire_scan == FIRE_SCAN_TURNING && (flames() & FLAME_MIDDLE) == FLAME_MIDDLE) {
        left_pwm = STOP_L;
        right_pwm = STOP_R;
        fire_scan = FIRE_SCAN_CENTERED;
    }
#endif
    if (wheel_output_enabled) {
        pulse_l(0U - left_pwm);
        pulse_r(0U - right_pwm);
    }
    gyro_sample = gyro_ready && gyro_read(&raw);
    if (gyro_sample) yaw = wrap_yaw(yaw + (long)raw - gyro_bias);
    if (sonar != NO_SONAR) distance = range_cm(sonar);
    return distance;
}

static void hold(unsigned char frames)
{
    left_pwm = STOP_L;
    right_pwm = STOP_R;
    while (frames--) frame(NO_SONAR);
}

static void park_at_s3(void)
{
    /* Keep a fixed 20 ms cadence like the servo calibration firmware.
     * Navigation has ended, so there is no sensor traffic between pulses. */
    TRACE('P', PARK_L, STOP_R, 0);
    for (;;) {
        while ((unsigned int)(timer_read() - frame_start) < FRAME_TICKS) trace_poll();
        frame_start += FRAME_TICKS;
        pulse_l(0U - PARK_L);
        pulse_r(0U - STOP_R);
    }
}

static void gyro_start(void)
{
    unsigned char i, count = 0;
    int raw;
    long total = 0;
    MPU_SDA = 1;
    MPU_SCL = 1;
    MPU_AD0 = 0;
    hold(10);
    if (mpu_write_reg(0x6b, 0x01) || mpu_write_reg(0x1b, 0x00) ||
        mpu_write_reg(0x1a, 0x03)) {
        TRACE('G', 0, 0, 0);
        return;
    }
    hold(10);
    for (i = 0; i < 48; ++i) {
        frame(NO_SONAR);
        if (gyro_read(&raw)) {
            total += raw;
            ++count;
        }
    }
    if (count) {
        gyro_bias = (int)(total / count);
        gyro_ready = 1;
    }
    TRACE('G', gyro_ready, count, gyro_bias);
}

static int heading_error(int heading)
{
    return (int)(wrap_yaw((long)heading * YAW_PER_DEGREE - yaw) / YAW_PER_DEGREE);
}

static void turn_to_yaw(long target)
{
    long initial_error = wrap_yaw(target - yaw);
    long initial_yaw = yaw;
    long travel;
    unsigned char left = initial_error > 0;
    long required = left ? initial_error : -initial_error;
    unsigned int angle = (unsigned int)(required / YAW_PER_DEGREE);
    unsigned int nominal = (angle * (left ? LEFT_90_FRAMES : RIGHT_90_FRAMES) + 45U) / 90U;
    unsigned int frames;
    unsigned char samples = 0;
    unsigned int limit = nominal + nominal / 2U + 12U;
    if (required <= TURN_TOLERANCE) return;

    TRACE('T', (int)(target / YAW_PER_DEGREE), (int)(yaw / YAW_PER_DEGREE), left ? 1 : -1);
    left_pwm = left ? LEFT_L : RIGHT_L;
    right_pwm = left ? LEFT_R : RIGHT_R;
    for (frames = 0; frames < limit; ++frames) {
        frame(NO_SONAR);
#ifndef ROUTE_ONLY
        if (fire_scan == FIRE_SCAN_CENTERED) {
            /* Keep the partial turn for the return heading if gyro feedback was lost. */
            if (samples * 2U < frames) {
                travel = required * (frames < nominal ? frames : nominal) / nominal;
                yaw = wrap_yaw(left ? initial_yaw + travel : initial_yaw - travel);
            }
            break;
        }
#endif
        if (gyro_sample) ++samples;
        travel = left ? wrap_yaw(yaw - initial_yaw) : wrap_yaw(initial_yaw - yaw);
        if (gyro_sample && travel >= required - TURN_TOLERANCE) break;
        if (frames + 1U >= nominal && (samples < (frames + 1U) / 2U ||
            (travel < 5L * YAW_PER_DEGREE && travel > -5L * YAW_PER_DEGREE))) {
            TRACE('Y', (int)(target / YAW_PER_DEGREE), samples, frames + 1U);
            yaw = target;
            break;
        }
    }
    hold(6);
}

static void turn_to(int heading)
{
    turn_to_yaw((long)heading * YAW_PER_DEGREE);
}

static int side_error_cm(unsigned char distance, unsigned char trigger)
{
    if (!distance || distance >= trigger) return 0;
    return (int)trigger - distance;
}

static int drive_steer(int heading, unsigned char left_cm, unsigned char right_cm,
                       unsigned char left_clearance)
{
    int left = side_error_cm(left_cm, LEFT_OFFSET + left_clearance);
    int right = side_error_cm(right_cm, RIGHT_OFFSET + SIDE_CLEARANCE_CM);
    /* If both sides are close, compare the physical gaps even when the
     * two thresholds differ. */
    int limit = SIDE_STEER_LIMIT;
    int steer = -3 * right;
    if (left && right) {
        int left_gap = (int)left_cm - (int)LEFT_OFFSET;
        int right_gap = (int)right_cm - (int)RIGHT_OFFSET;
        steer = 3 * (right_gap - left_gap);
    } else if (left) {
        steer = 4 * left;
        limit = LEFT_STEER_LIMIT;
    } else if (!right) {
        steer = -2 * heading_error(heading);
        limit = DRIVE_STEER_LIMIT;
    }
    if (steer > limit) return limit;
    if (steer < -limit) return -limit;
    return steer;
}

/* The nominal length bounds the maneuver and estimates travel without echoes.
 * Return the nominal distance skipped if a fire stop ends the leg early. */
static unsigned char drive_with_left_clearance(int heading, unsigned char end, unsigned char goal,
                                               unsigned char length, unsigned char left_clearance,
                                               unsigned char fire_before_end, int fire_heading,
                                               unsigned char drive_mode, signed char fire_trim)
{
    unsigned int age = 0, frame_no, echo_deadline = (unsigned int)length * DRIVE_FRAMES_PER_CM;
    unsigned int limit = (unsigned int)length * 13U + 35U;
    unsigned char schedule = 0, sonar, distance;
    unsigned char left_cm, right_cm;
    unsigned char reached = 0;
    unsigned char front_near = FRONT_OFFSET + (end == REAR_TO_S3 ? S3_FRONT_CLEARANCE_CM : 7U);
    unsigned char last_front = 0;
    unsigned char right_reference, right_samples = 0, right_gap_growing = 0;
    int steer;
#ifndef ROUTE_ONLY
    unsigned char fire_reached = 0;
#else
    (void)fire_before_end;
    (void)fire_heading;
    (void)fire_trim;
#endif
    if (end == REAR_TO_S3) end = REAR;
    if (end == FRONT && goal < front_near) front_near = goal;
    TRACE_LEG(heading, goal);
    turn_to(heading);
    left_cm = frame(LEFT);
    right_cm = frame(RIGHT);
    right_reference = right_cm;
    TRACE('S', left_cm, right_cm, left_clearance);
    for (frame_no = 0; frame_no < limit; ++frame_no) {
        steer = drive_steer(heading, left_cm, right_cm, left_clearance);
        left_pwm = DRIVE_L + steer;
        right_pwm = DRIVE_R + steer;
        /* When steering away from the left wall, give the outer wheel
         * two extra ticks for every three ticks of obstacle correction. */
        if (steer > 0 && side_error_cm(left_cm, LEFT_OFFSET + left_clearance)) {
            left_pwm += steer * 2 / 3;
        }
        if (right_gap_growing && right_cm >= RIGHT_OFFSET + SIDE_CLEARANCE_CM &&
                !side_error_cm(left_cm, LEFT_OFFSET + left_clearance)) {
            left_pwm += LEG13_LEFT_BOOST_TICKS;
        }
#ifdef ROUTE_TRACE
        if ((frame_no & 31U) == 0U) TRACE('M', left_pwm, right_pwm, heading_error(heading));
#endif
        switch (schedule) {
        case 0: sonar = end; break;
        case 1: sonar = LEFT; break;
        case 2: sonar = RIGHT; break;
        default: sonar = end == REAR ? FRONT : NO_SONAR; break;
        }
        schedule = (schedule + 1U) & 3U;
        distance = frame(sonar);
#ifdef ROUTE_TRACE
        if (sonar != NO_SONAR && (frame_no < 12U || (frame_no & 31U) < 4U))
            TRACE('D', sonar, distance, steer);
#endif
        ++age;
        if (sonar == LEFT) left_cm = distance;
        if (sonar == RIGHT) {
            if (drive_mode == TRACK_RIGHT_GAP) {
                if (!right_reference || !distance || distance < right_cm) {
                    right_reference = distance;
                    right_samples = 0;
                    right_gap_growing = 0;
                } else if (++right_samples >= LEG13_RIGHT_TREND_SAMPLES) {
                    right_gap_growing = distance > right_reference;
                    right_reference = distance;
                    right_samples = 0;
                }
            }
            right_cm = distance;
        }
        if (sonar == FRONT) {
            unsigned char was_near = last_front && last_front <= front_near + 3U;
            if ((distance && distance <= front_near) || (!distance && was_near)) {
                if (end != FRONT || !reached || !distance) {
                    hold(2);
                    distance = frame(FRONT);
                    TRACE('Q', distance, front_near, frame_no + 1U);
                }
                if (distance && distance <= front_near) {
                    TRACE('X', 1, distance, frame_no + 1U);
                    break;
                }
                if (!distance && was_near) {
                    /* The wall was already close before the echo vanished. */
                    TRACE('X', 5, last_front, frame_no + 1U);
                    break;
                }
            }
            if (distance) last_front = distance;
        }
        if (sonar == end && distance) {
            age = 0;
            if ((end == REAR && distance >= goal) || (end == FRONT && distance <= goal)) {
                if (++reached >= 2U) {
                    TRACE('X', 2, distance, frame_no + 1U);
                    break;
                }
            } else {
                reached = 0;
                echo_deadline = frame_no + (unsigned int)(end == REAR ? goal - distance : distance - goal)
                    * DRIVE_FRAMES_PER_CM;
            }
        }
#ifndef ROUTE_ONLY
        if (fire_before_end) {
            if (sonar == end && distance) {
                if (distance <= goal + fire_before_end) ++fire_reached;
                else fire_reached = 0;
            }
            if (fire_reached >= 2U || (age >= 12U &&
                    frame_no + fire_before_end * DRIVE_FRAMES_PER_CM >= echo_deadline)) {
                hold(5);
                if (put_out(fire_heading, heading, drive_mode, fire_trim) && drive_mode == TURN_AFTER_FIRE) {
                    TRACE('X', 6, sonar == end ? distance : 0, frame_no + 1U);
                    return fire_before_end;
                }
                fire_before_end = 0;
                left_cm = frame(LEFT);
                right_cm = frame(RIGHT);
                right_reference = right_cm;
                right_samples = 0;
                right_gap_growing = 0;
                reached = 0;
            }
        }
#endif
        if (age >= 12U && frame_no >= echo_deadline) {
            TRACE('X', 3, 0, frame_no + 1U);
            break;
        }
    }
#ifdef ROUTE_TRACE
    if (frame_no == limit) TRACE('X', 4, 0, frame_no);
#endif
    hold(5);
#ifndef ROUTE_ONLY
    if (fire_before_end && reached >= 2U) put_out(fire_heading, heading, drive_mode, fire_trim);
#endif
    return 0;
}

static void drive(int heading, unsigned char end, unsigned char goal, unsigned char length)
{
    drive_with_left_clearance(heading, end, goal, length, SIDE_CLEARANCE_CM, 0, 0, DRIVE_NORMAL, 0);
}

#ifndef ROUTE_ONLY
#define FIRE_BLOW_FRAMES 200U

static unsigned char flames(void)
{
    unsigned char mask = 0;
    if (!P3_0) mask |= 1U;
    if (!P2_0) mask |= 2U;
    if (!P1_7) mask |= 4U;
    if (!P1_0) mask |= 8U;
    if (!P0_3) mask |= 16U;
    return mask;
}

enum { NO_FLAME, FLAME_SEEN, FLAME_CENTERED };

static unsigned char flame_at_stop(void)
{
    unsigned char checks, mask;
    unsigned char seen = NO_FLAME;
    for (checks = 0; checks < 3U; ++checks) {
        frame(NO_SONAR);
        mask = flames();
        if ((mask & FLAME_MIDDLE) == FLAME_MIDDLE) return FLAME_CENTERED;
        if (mask) seen = FLAME_SEEN;
    }
    return seen;
}

static unsigned char put_out(int heading, int resume_heading, unsigned char drive_mode,
                             signed char fire_trim)
{
    unsigned char attempt, elapsed, clear;
    unsigned char fire = flame_at_stop();
    unsigned char turned = fire == FLAME_SEEN;
    if (turned) {
        fire_scan = FIRE_SCAN_TURNING;
        turn_to(heading);
        fire_scan = FIRE_SCAN_IDLE;
        fire = flame_at_stop();
    }
    if (fire == FLAME_CENTERED && fire_trim) {
        /* Keep the confirmed flame through this fixed turn, outside the scan. */
        turn_to_yaw(wrap_yaw(yaw + fire_trim * YAW_PER_DEGREE));
        turned = 1;
    }
    for (attempt = 0; fire == FLAME_CENTERED && attempt < 2U; ++attempt) {
        if (attempt && flame_at_stop() != FLAME_CENTERED) break;
        FAN_A = 1;
        frame_start = timer_read();
        clear = 0;
        for (elapsed = 0; elapsed < FIRE_BLOW_FRAMES; ++elapsed) {
            frame(NO_SONAR);
            if (flames() & FLAME_MIDDLE) clear = 0;
            else if (clear < 16U) ++clear;
        }
        FAN_A = 0;
        hold(12);
        if (clear >= 16U && !(flames() & FLAME_MIDDLE)) break;
    }
    if (turned && (drive_mode != TURN_AFTER_FIRE || fire != FLAME_CENTERED)) {
        turn_to(resume_heading);
    }
    return fire == FLAME_CENTERED;
}
#endif

/* See Figure 1. Coordinates are centimetres from the upper-left inside
 * corner. Cardinal headings match the drawing with the car starting north. */
static void run_upper_route(void)
{
#if S3_FIRE_MASK & (FIRE_9 | FIRE_2)
    unsigned char skipped;
#endif

#if S3_FIRE_MASK & FIRE_1
    drive_with_left_clearance(NORTH, FRONT, FRONT_OFFSET + 10U, 92, SIDE_CLEARANCE_CM,
                              10, -35, DRIVE_NORMAL, -15); /* fire 1 */
#else
    drive(NORTH, FRONT, FRONT_OFFSET + 10U, 92);
#endif

#if S3_FIRE_MASK & FIRE_9
    drive(WEST, FRONT, FRONT_OFFSET + 53U, 83);      /* above room 1 door */
    drive(SOUTH, FRONT, 20, 88);     /* (143,105), inside room 1 */
    skipped = drive_with_left_clearance(EAST, FRONT, 23, 42, SIDE_CLEARANCE_CM,
                                        10, -120, TURN_AFTER_FIRE, -15); /* fire 9 */
    drive(WEST, FRONT, 18, 42 - skipped); /* back to door axis */
    drive(NORTH, FRONT, 18, 85);    /* clear room 1 north door before turning */
#endif

#if S3_FIRE_MASK & (FIRE_3 | FIRE_2)
#if S3_FIRE_MASK & FIRE_9
    drive(WEST, FRONT, 20, 39);      /* door axis to the gap between rooms */
#else
    drive(WEST, FRONT, 20, 128);     /* cross the top corridor in one leg */
#endif
    drive(SOUTH, REAR, 99, 81);      /* (104,99), between rooms 1 and 2 */
#if S3_FIRE_MASK & FIRE_3
    drive_with_left_clearance(WEST, FRONT, FRONT_OFFSET + 14U, 80, LEG9_LEFT_CLEARANCE_CM,
                              5, 130, DRIVE_NORMAL, 15); /* fire 3 */
#else
    drive_with_left_clearance(WEST, FRONT, FRONT_OFFSET + 14U, 80, LEG9_LEFT_CLEARANCE_CM,
                              0, 0, DRIVE_NORMAL, 0);
#endif

#if S3_FIRE_MASK & FIRE_2
    drive(NORTH, FRONT, 24, 75);     /* enter room 2 west of its bottom wall */
    skipped = drive_with_left_clearance(EAST, FRONT, FRONT_OFFSET + 14U, 42, SIDE_CLEARANCE_CM,
                                        5, -65, TURN_AFTER_FIRE, 15); /* fire 2 */
    drive(WEST, FRONT, FRONT_OFFSET + 8U, 45 - skipped); /* back to left wall */
#if S3_FIRE_MASK & FIRE_3
    drive_with_left_clearance(SOUTH, FRONT, 20, 86, SIDE_CLEARANCE_CM,
                              5, 150, TRACK_RIGHT_GAP, -15); /* recheck fire 3 */
#else
    drive_with_left_clearance(SOUTH, FRONT, 20, 86, SIDE_CLEARANCE_CM,
                              0, 0, TRACK_RIGHT_GAP, 0);
#endif
    drive(EAST, FRONT, 18, 92);      /* (107,105) */
#else
    drive(EAST, FRONT, 18, 83);      /* return from fire 3 along the lower corridor */
#endif
    drive(NORTH, FRONT, 20, 85);     /* (107,20) */
    drive(EAST, FRONT, FRONT_OFFSET + 13U, 120); /* upper return before the candle base */
#elif S3_FIRE_MASK & FIRE_9
    drive(EAST, FRONT, FRONT_OFFSET + 13U, 84); /* return from the room 1 door axis */
#endif
    drive(SOUTH, REAR_TO_S3, REAR_OFFSET + 96U, 86); /* return to S3 */
}

void main(void)
{
    FAN_A = 0;
    FAN_B = 0;
    P3_6 = P3_4 = P0_0 = P2_5 = 0;
    /* Release each ECHO input independently of the other pin levels. */
    P3_5 = 1;
    P3_3 = 1;
    P0_1 = 1;
    P2_4 = 1;
#ifndef ROUTE_ONLY
    /* Release each DO input without reading another pin's startup level. */
    P3_0 = 1;
    P2_0 = 1;
    P1_7 = 1;
    P1_0 = 1;
    P0_3 = 1;
#endif
    TMOD = 0x01;
    T2CON = 0;
    TH2 = 0;
    TL2 = 0;
    TR2 = 1;
    trace_init();
    frame_start = timer_read();
    gyro_start();
    wheel_output_enabled = 1;
    run_upper_route();
    park_at_s3();
}
