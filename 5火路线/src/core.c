#include <at89x52.h>
#include <mcs51/compiler.h>
#include "calibration.h"

/* 二哥 pin assignments from nb3fire-fire-mpu-90. */
#define MPU_SDA P2_6
#define MPU_SCL P2_7
#define HIGH_FAN_A P1_2
#define HIGH_FAN_B P1_3
#define LOW_FAN_A P0_3
#define LOW_FAN_B P0_4
#define TRIG_F P0_0
#define ECHO_F P0_1
#define TRIG_L P2_0
#define ECHO_L P2_1
#define TRIG_R P0_6
#define ECHO_R P0_7
#define TRIG_B P3_3
#define ECHO_B P3_4
#define FLAME_L P3_2
#define FLAME_CL P3_7
#define FLAME_C P1_7
#define FLAME_CR P2_2
#define FLAME_R P1_0

#define FRAME_TICKS 18432U
#define LEFT_90_FRAMES 50U
#define RIGHT_90_FRAMES 50U
#define YAW_PER_DEGREE 6550L
#define TURN_TOLERANCE (2L * YAW_PER_DEGREE)
#define DRIVE_FRAMES_PER_CM 4U
#define SIDE_CLEARANCE_CM 7U
#define SIDE_STEER_LIMIT 8
#define LEFT_STEER_LIMIT 10
#define DRIVE_STEER_LIMIT 18
#define POST_TURN_BOOST_FRAMES 40U
#define DRIVE_BOOST_TICKS 3U
#define WALL_ASSIST_MIN_CM 14U
#define WALL_ASSIST_MAX_CM 40U
#define WALL_ASSIST_BOOST_PER_CM 4U
#define WALL_ASSIST_BOOST_LIMIT 40U
#define WALL_ASSIST_FRONT_END_MM 450U
#define FRONT_NEAR_MM 70U
#define FRONT_ECHO_LOSS_MARGIN_MM 30U
#define REAR_DELTA_FRONT_NEAR_MM 179U
#define FIRE_CHECK_FRAMES 15U
#define FIRE_AIM_SETTLE_FRAMES 3U
#define FIRE_AIM_CHECK_FRAMES 40U
#define FIRE_FINE_TURN_FRAMES 30U
#define FIRE_BLOW_MIN_FRAMES 200U
#define FIRE_BLOW_MAX_FRAMES 300U
#define LOW_FIRE_WAIT_FRAMES 40U
#define LOW_FIRE_NEAR_MM 120U
#define LOW_FIRE_ADVANCE_MM 50U
#define LOW_FIRE_ADVANCE_FRAMES 40U
#define LOW_FIRE_FORWARD_L (CAL_STOP_L + (CAL_FORWARD_L - CAL_STOP_L) / 2)
#define LOW_FIRE_FORWARD_R (CAL_STOP_R + (CAL_FORWARD_R - CAL_STOP_R) / 2)

enum { FRONT, LEFT, RIGHT, REAR, NO_SONAR, REAR_DELTA };
enum { NORTH = 0, WEST = 90, SOUTH = 180, EAST = -90 };
enum {
    FLAME_BIT_CL = 2, FLAME_BIT_C = 4, FLAME_BIT_CR = 8,
    FLAME_LEFT_PAIR = FLAME_BIT_CL | FLAME_BIT_C,
    FLAME_RIGHT_PAIR = FLAME_BIT_C | FLAME_BIT_CR,
    FLAME_MIDDLE = FLAME_LEFT_PAIR | FLAME_RIGHT_PAIR
};
enum { DRIVE_BLOCKED, DRIVE_ARRIVED, DRIVE_FIRE_CENTERED };
enum { TURN_PLAIN, TURN_AIM, TURN_CHECK };
enum { TURN_BOOST_OFF, TURN_BOOST_RIGHT, TURN_BOOST_LEFT, TURN_LEGACY, TURN_LEGACY_LEFT_TRIM };

enum { WALL_ASSIST_OFF, WALL_ASSIST_LEFT };

struct route_step {
    int heading;
    unsigned char end;
    unsigned int goal_mm;
    unsigned char length_cm, fire;
    int aim;
    unsigned char wall_assist;
    signed char fire_turn;
    unsigned char turn_profile;
};

#include "route.inc"
#include "drivers.inc"

static unsigned int left_pwm = CAL_STOP_L, right_pwm = CAL_STOP_R;
static unsigned int frame_start;
static int gyro_bias;
static long yaw, fire_match_yaw;
static __bit gyro_ready;
static __bit gyro_sample;
static __bit watch_aim_flame;

unsigned char __sdcc_external_startup(void) __nonbanked __naked
{
    __asm
    anl _P0,#0xe3
    clr _P1_4
    anl _P1,#0xf3
    mov dpl,#0
    ret
    __endasm;
}

static unsigned char son_echo(unsigned char channel)
{
    if (channel == FRONT) return ECHO_F;
    if (channel == LEFT) return ECHO_L;
    if (channel == RIGHT) return ECHO_R;
    return ECHO_B;
}

static void son_trig(unsigned char channel, unsigned char level)
{
    if (channel == FRONT) TRIG_F = level;
    else if (channel == LEFT) TRIG_L = level;
    else if (channel == RIGHT) TRIG_R = level;
    else TRIG_B = level;
}

/* nb3fire echo sampling with a deadline at the end of this PWM frame. */
static unsigned int range_mm(unsigned char channel)
{
    unsigned int start = timer_read();
    unsigned int elapsed = start - frame_start;
    unsigned int reload;
    if (elapsed >= FRAME_TICKS) return 0;
    reload = elapsed - FRAME_TICKS;
    TR0 = 0;
    TF0 = 0;
    TH0 = reload >> 8;
    TL0 = reload;
    TR0 = 1;

    while (son_echo(channel)) {
        if (TF0 || (unsigned int)(timer_read() - start) > 3000U) return 0;
    }
    son_trig(channel, 1U);
    start = timer_read();
    while ((unsigned int)(timer_read() - start) < 12U) {}
    son_trig(channel, 0U);

    start = timer_read();
    while (!son_echo(channel)) {
        if (TF0 || (unsigned int)(timer_read() - start) > 3000U) return 0;
    }
    start = timer_read();
    while (son_echo(channel)) {
        if (TF0 || (unsigned int)(timer_read() - start) > 12000U) return 0;
    }
    elapsed = timer_read() - start;
    elapsed = (unsigned int)((unsigned long)elapsed * 10UL / 53UL);
    return elapsed >= 20U && elapsed <= 2500U ? elapsed : 0U;
}

static unsigned char gyro_read(int *raw)
{
    unsigned char bytes[2];
    if (mpu_read_regs(0x47, bytes, sizeof bytes)) return 0;
    *raw = (int)(((unsigned int)bytes[0] << 8) | bytes[1]);
    return 1;
}

static void wait_frame(void)
{
    while ((unsigned int)(timer_read() - frame_start) < FRAME_TICKS) {}
    frame_start = timer_read();
}

static long wrap_yaw(long position)
{
    if (position > 180L * YAW_PER_DEGREE) position -= 360L * YAW_PER_DEGREE;
    if (position < -180L * YAW_PER_DEGREE) position += 360L * YAW_PER_DEGREE;
    return position;
}

static unsigned char flame_centered(void);

static void brake_fire_turn(void)
{
    if (watch_aim_flame && flame_centered()) {
        left_pwm = CAL_STOP_L;
        right_pwm = CAL_STOP_R;
    }
}

static unsigned int frame(unsigned char sonar)
{
    int raw = 0;
    wait_frame();
    brake_fire_turn();
    pulse_l(0U - left_pwm);
    pulse_r(0U - right_pwm);
    gyro_sample = gyro_ready && gyro_read(&raw);
    if (gyro_sample) yaw = wrap_yaw(yaw + (long)raw - gyro_bias);
    return sonar == NO_SONAR ? 0U : range_mm(sonar);
}

static void hold(unsigned char frames)
{
    left_pwm = CAL_STOP_L;
    right_pwm = CAL_STOP_R;
    while (frames--) frame(NO_SONAR);
}

static void park(void)
{
    for (;;) {
        while ((unsigned int)(timer_read() - frame_start) < FRAME_TICKS) {}
        frame_start += FRAME_TICKS;
        pulse_l(0U - CAL_STOP_L);
        pulse_r(0U - CAL_STOP_R);
    }
}

static void wait_startup_frames(unsigned char frames)
{
    /* Both servo pins remain low from the reset hook until route startup. */
    while (frames--) wait_frame();
}

static void gyro_start(void)
{
    unsigned char i, count = 0;
    int raw;
    long total = 0;
    MPU_SDA = MPU_SCL = 1;
    wait_startup_frames(10);
    if (mpu_write_reg(0x6b, 0x01)) {
        sensor_addr = 0x69;
        if (mpu_write_reg(0x6b, 0x01)) return;
    }
    if (mpu_write_reg(0x1b, 0x00) || mpu_write_reg(0x1a, 0x03)) return;
    wait_startup_frames(10);
    for (i = 0; i < 48; ++i) {
        wait_frame();
        if (gyro_read(&raw)) {
            total += raw;
            ++count;
        }
    }
    if (count) {
        gyro_bias = (int)(total / count);
        gyro_ready = 1;
    }
}

/* s3-fire heading control, with 二哥's PWM and nominal frame counts. */
static int heading_error(int heading)
{
    return (int)(wrap_yaw((long)heading * YAW_PER_DEGREE - yaw) / YAW_PER_DEGREE);
}

static unsigned char flames(void);
static unsigned char finish_fire_aim(void);

static unsigned char flame_centered(void)
{
    return (flames() & FLAME_MIDDLE) == FLAME_MIDDLE;
}

static unsigned char aim_frame(void)
{
    watch_aim_flame = 1;
    frame(NO_SONAR);
    watch_aim_flame = 0;
    return left_pwm != CAL_STOP_L;
}

/* Watch the live inputs through braking and settling. Each accepted sample
 * still requires all three middle inputs to be active together. */
static unsigned char hold_fire(unsigned char frames)
{
    unsigned char centered = flame_centered();
    if (centered) fire_match_yaw = yaw;
    while (frames--) {
        hold(1U);
        if (!centered && flame_centered()) {
            fire_match_yaw = yaw;
            centered = 1U;
        }
    }
    return centered;
}

static unsigned char settle_fire_match(void)
{
    fire_match_yaw = yaw;
    hold(FIRE_AIM_SETTLE_FRAMES);
    return 1U;
}

/* Both flame-guided turns stop on alignment. Only TURN_AIM fine-scans at its limit. */
static unsigned char turn_to_yaw(long target, unsigned char mode,
                                 int tolerance)
{
    long initial_error = wrap_yaw(target - yaw);
    long initial_yaw = yaw;
    long travel;
    unsigned char left = initial_error > 0;
    long required = left ? initial_error : -initial_error;
    unsigned int quarter_turn_frames = left ? LEFT_90_FRAMES : RIGHT_90_FRAMES;
    unsigned int angle = (unsigned int)(required / YAW_PER_DEGREE);
    unsigned int nominal = (angle * quarter_turn_frames + 45U) / 90U;
    unsigned int frames;
    unsigned char samples = 0;
    unsigned int limit = nominal + nominal / 2U + 12U;
    if (required <= tolerance) return mode == TURN_AIM ? finish_fire_aim()
                                                       : mode == TURN_CHECK && hold_fire(0U);

    left_pwm = left ? CAL_LEFT_L : CAL_RIGHT_L;
    right_pwm = left ? CAL_LEFT_R : CAL_RIGHT_R;
    for (frames = 0; frames < limit; ++frames) {
        unsigned char moved = 1U;
        if (mode != TURN_PLAIN) moved = aim_frame();
        else frame(NO_SONAR);
        if (gyro_sample && moved) ++samples;
        if (mode != TURN_PLAIN && (!moved || flame_centered())) {
            /* Latch the three-probe overlap before more motion can lose it. */
            unsigned int moving_frames = frames + moved;
            if (samples * 2U < moving_frames) {
                long estimate = required * (moving_frames < nominal ? moving_frames : nominal) / nominal;
                yaw = wrap_yaw(initial_yaw + (left ? estimate : -estimate));
            }
            return settle_fire_match();
        }
        travel = left ? wrap_yaw(yaw - initial_yaw) : wrap_yaw(initial_yaw - yaw);
        /* A half-turn can cross the yaw wrap in a single gyro sample. */
        if (gyro_sample && (travel >= required - tolerance ||
            (required >= 175L * YAW_PER_DEGREE && travel < -175L * YAW_PER_DEGREE))) break;
        if (frames + 1U >= nominal && (samples < (frames + 1U) / 2U ||
            (travel < 5L * YAW_PER_DEGREE && travel > -5L * YAW_PER_DEGREE))) {
            yaw = target;
            break;
        }
    }
    if (mode == TURN_AIM) return finish_fire_aim();
    if (mode == TURN_CHECK) return hold_fire(6U);
    hold(6);
    return 1U;
}

static unsigned char turn_to(int heading, unsigned char watch_flame)
{
    return turn_to_yaw((long)heading * YAW_PER_DEGREE, watch_flame, TURN_TOLERANCE);
}

static unsigned char side_error_cm(unsigned char distance)
{
    if (!distance || distance >= SIDE_CLEARANCE_CM) return 0;
    return SIDE_CLEARANCE_CM - distance;
}

static signed char drive_steer(int heading, unsigned char left_cm, unsigned char right_cm,
                               unsigned char legacy)
{
    int left = side_error_cm(left_cm);
    int right = side_error_cm(right_cm);
    int limit = SIDE_STEER_LIMIT;
    int steer = 2 * (left - right);
    if (!legacy && left && !right) {
        steer = 3 * left;
        limit = LEFT_STEER_LIMIT;
    } else if (!left && !right) {
        steer = -2 * heading_error(heading);
        limit = DRIVE_STEER_LIMIT;
    }
    if (steer > limit) return limit;
    if (steer < -limit) return -limit;
    return steer;
}

static unsigned char side_cm(unsigned int mm)
{
    return (unsigned char)((mm + 5U) / 10U);
}

/* s3-fire sampling, arrival confirmation and echo-loss distance estimate. */
static unsigned char drive(int heading, unsigned char end, unsigned int goal,
                           unsigned char length, unsigned char check_fire,
                           unsigned char wall_assist, unsigned char turn_profile)
{
    unsigned int age = 0, frame_no, echo_deadline = (unsigned int)length * DRIVE_FRAMES_PER_CM;
    unsigned int limit = (unsigned int)length * 13U + 35U;
    unsigned char schedule = 0, sonar, left_cm, right_cm;
    unsigned char reached = 0;
    unsigned char wall_visible = 0, previous_wall_cm = 0, wall_boost = 0;
    unsigned char legacy = turn_profile >= TURN_LEGACY;
    unsigned char turned;
    unsigned int distance, front_near = FRONT_NEAR_MM, last_front = 0;
    signed char steer;

    turned = turn_to(heading, TURN_PLAIN);
    left_cm = side_cm(frame(LEFT));
    right_cm = side_cm(frame(RIGHT));
    if (end == REAR_DELTA) {
        unsigned char attempt;
        /* Segment 9 needs a stationary origin to measure the increase. */
        for (attempt = 0; attempt < 3U; ++attempt) {
            distance = frame(REAR);
            if (distance) break;
            hold(3);
        }
        if (!distance) return DRIVE_BLOCKED;
        goal += distance;
        end = REAR;
        front_near = REAR_DELTA_FRONT_NEAR_MM;
    } else if (end == FRONT && goal < front_near) {
        front_near = goal;
    }

    for (frame_no = 0; frame_no < limit; ++frame_no) {
        if (wall_boost && !side_error_cm(right_cm)) {
            left_pwm = CAL_FORWARD_L;
            right_pwm = CAL_FORWARD_R - wall_boost;
        } else {
            steer = drive_steer(heading, left_cm, right_cm, legacy);
            left_pwm = CAL_FORWARD_L + steer;
            right_pwm = CAL_FORWARD_R + steer;
            if (turn_profile == TURN_LEGACY_LEFT_TRIM &&
                left_cm >= SIDE_CLEARANCE_CM && right_cm >= SIDE_CLEARANCE_CM)
                left_pwm += DRIVE_BOOST_TICKS;
        }
        if (!legacy && turn_profile && turned && frame_no < POST_TURN_BOOST_FRAMES) {
            /* A shorter pulse speeds up the mirrored right wheel. */
            if (turn_profile == TURN_BOOST_RIGHT) right_pwm -= DRIVE_BOOST_TICKS;
            else if (turn_profile == TURN_BOOST_LEFT) left_pwm += DRIVE_BOOST_TICKS;
        }
        switch (schedule) {
        case 0: sonar = end; break;
        case 1: sonar = LEFT; break;
        case 2: sonar = RIGHT; break;
        default: sonar = end == REAR ? FRONT : NO_SONAR; break;
        }
        schedule = (schedule + 1U) & 3U;
        distance = frame(sonar);
        ++age;
        if (sonar == LEFT || sonar == RIGHT) {
            unsigned char wall_cm = side_cm(distance);
            if (sonar == LEFT) left_cm = wall_cm;
            else right_cm = wall_cm;
            if (sonar == LEFT) {
                wall_boost = 0;
                /* Boost only while consecutive valid readings show the wall gap growing. */
                if (wall_visible && wall_cm > WALL_ASSIST_MIN_CM && wall_cm <= WALL_ASSIST_MAX_CM) {
                    if (previous_wall_cm && wall_cm > previous_wall_cm) {
                        wall_boost = (wall_cm - WALL_ASSIST_MIN_CM) * WALL_ASSIST_BOOST_PER_CM;
                        if (wall_boost > WALL_ASSIST_BOOST_LIMIT)
                            wall_boost = WALL_ASSIST_BOOST_LIMIT;
                    }
                    previous_wall_cm = wall_cm;
                } else {
                    previous_wall_cm = 0;
                }
            }
        }
        if (sonar == FRONT) {
            unsigned char was_near = !legacy && last_front && last_front <= front_near + FRONT_ECHO_LOSS_MARGIN_MM;
            /* Drop the wall reference before the wall opens into the passage. */
            wall_visible = wall_assist != WALL_ASSIST_OFF && distance > WALL_ASSIST_FRONT_END_MM;
            if (!wall_visible) previous_wall_cm = wall_boost = 0;
            if ((distance && distance <= front_near) || (!distance && was_near)) {
                if (end != FRONT || !reached || !distance) {
                    hold(2);
                    distance = frame(FRONT);
                }
                if ((distance && distance <= front_near) || (!distance && was_near)) break;
            }
            if (distance) last_front = distance;
        }
        if (sonar == end && distance) {
            age = 0;
            if ((end == REAR && distance >= goal) || (end == FRONT && distance <= goal)) {
                if (++reached >= 2U) break;
            } else {
                unsigned int remaining = end == REAR ? goal - distance : distance - goal;
                reached = 0;
                echo_deadline = frame_no + remaining * DRIVE_FRAMES_PER_CM / 10U;
            }
        }
        if (age >= 12U && frame_no >= echo_deadline) break;
    }
    if (check_fire) return hold_fire(5U) ? DRIVE_FIRE_CENTERED : DRIVE_ARRIVED;
    hold(5);
    return DRIVE_ARRIVED;
}

static unsigned char flames(void)
{
    unsigned char mask = 0;
    if (!FLAME_L) mask |= 1U;
    if (!FLAME_CL) mask |= FLAME_BIT_CL;
    if (!FLAME_C) mask |= FLAME_BIT_C;
    if (!FLAME_CR) mask |= FLAME_BIT_CR;
    if (!FLAME_R) mask |= 16U;
    return mask;
}

static void fan_apply(unsigned char id)
{
    HIGH_FAN_A = 0;
    LOW_FAN_B = 0;
    if (id == 4U || id == 6U || id == 8U) {
        LOW_FAN_A = 0;
        HIGH_FAN_B = 0;
        HIGH_FAN_A = 1;
    } else {
        HIGH_FAN_B = 0;
        LOW_FAN_A = id != 0U;
    }
}

enum { NO_FLAME, FLAME_SEEN, FLAME_CENTERED };

static unsigned char flame_at_stop(unsigned char wait_frames)
{
    unsigned char checks, mask;
    unsigned char seen = NO_FLAME;
    for (checks = 0; checks <= wait_frames; ++checks) {
        mask = flames();
        if ((mask & FLAME_MIDDLE) == FLAME_MIDDLE) {
            fire_match_yaw = yaw;
            return FLAME_CENTERED;
        }
        if (mask) seen = FLAME_SEEN;
        if (checks < wait_frames) frame(NO_SONAR);
    }
    return seen;
}

static unsigned char finish_fire_aim(void)
{
    unsigned char checks, turn_frames = 0;
    for (checks = 0; checks < FIRE_AIM_CHECK_FRAMES; ++checks) {
        unsigned char middle = flames() & FLAME_MIDDLE;
        unsigned char left = middle == FLAME_LEFT_PAIR;
        if (middle == FLAME_MIDDLE) return settle_fire_match();
        if (left || middle == FLAME_RIGHT_PAIR) {
            if (turn_frames == FIRE_FINE_TURN_FRAMES) break;
            left_pwm = left ? CAL_LEFT_L : CAL_RIGHT_L;
            right_pwm = left ? CAL_LEFT_R : CAL_RIGHT_R;
            if (!aim_frame()) return settle_fire_match();
            ++turn_frames;
            if (!gyro_sample) {
                long step = left ? 90L * YAW_PER_DEGREE / LEFT_90_FRAMES
                                 : -90L * YAW_PER_DEGREE / RIGHT_90_FRAMES;
                yaw = wrap_yaw(yaw + step);
            }
        } else {
            hold(1U);
        }
    }
    return hold_fire(FIRE_AIM_SETTLE_FRAMES);
}

static void blow_fire(unsigned char id)
{
    unsigned int elapsed;
    unsigned char clear = 0;
    /* Match nb3fire: keep the selected fan on through one blow phase. */
    for (elapsed = 0; elapsed < FIRE_BLOW_MAX_FRAMES &&
                      (elapsed < FIRE_BLOW_MIN_FRAMES || clear < 16U); ++elapsed) {
        fan_apply(id);
        frame(NO_SONAR);
        if (flames() & FLAME_MIDDLE) clear = 0;
        else if (clear < 16U) ++clear;
    }
    fan_apply(0);
    hold(id == 5U || id == 7U ? LOW_FIRE_WAIT_FRAMES : 12U);
}

/* Measure while stopped, then refresh the front reading every slow step. */
static unsigned char low_fire_advance(void)
{
    unsigned char elapsed, moved = 0U, valid = 1U;
    unsigned int distance = frame(FRONT);
    unsigned int target;
    if (!distance || distance <= LOW_FIRE_NEAR_MM) return 0U;
    target = distance > LOW_FIRE_NEAR_MM + LOW_FIRE_ADVANCE_MM
             ? distance - LOW_FIRE_ADVANCE_MM : LOW_FIRE_NEAR_MM;
    for (elapsed = 0U; elapsed < LOW_FIRE_ADVANCE_FRAMES; ++elapsed) {
        if (!flame_centered()) break;
        left_pwm = LOW_FIRE_FORWARD_L;
        right_pwm = LOW_FIRE_FORWARD_R;
        distance = frame(FRONT);
        moved = 1U;
        if (!distance) { valid = 0U; break; }
        if (distance <= target) break;
    }
    hold(3U);
    return moved && valid && flame_centered();
}

static unsigned char right_fire_turn_clear(void)
{
    unsigned int mm = frame(RIGHT);
    return !mm || mm > SIDE_CLEARANCE_CM * 10U;
}

static void put_out(unsigned char id, int heading, signed char fire_turn,
                    unsigned char centered_at_arrival, unsigned char legacy)
{
    long entry_yaw = yaw;
    long turn = fire_turn * YAW_PER_DEGREE;
    unsigned char fire, aimed;
    unsigned char guard_right_turn = id == 7U && fire_turn < 0;
    unsigned char blocked = guard_right_turn && !right_fire_turn_clear();
    if (!legacy && !centered_at_arrival && !blocked && fire_turn &&
        turn_to_yaw(wrap_yaw(yaw + turn), TURN_CHECK, 0))
        centered_at_arrival = 1U;
    fire = centered_at_arrival ? FLAME_CENTERED : flame_at_stop(FIRE_CHECK_FRAMES);
    aimed = fire == FLAME_SEEN && !blocked &&
            (!guard_right_turn || right_fire_turn_clear());
    if (aimed) {
        if (turn_to(heading, 1U)) fire = FLAME_CENTERED;
    }
    if (fire == FLAME_CENTERED) {
        /* Apply the offset from the detected heading, even if the probes stay active. */
        if (fire_turn && !blocked && (!guard_right_turn || right_fire_turn_clear()))
            turn_to_yaw(wrap_yaw(fire_match_yaw + turn), TURN_PLAIN, 0);
        blow_fire(id);
        if ((id == 5U || id == 7U) && flame_centered() && low_fire_advance())
            blow_fire(id);
    }
    if (!blocked && ((!legacy && fire_turn) || aimed || fire == FLAME_CENTERED))
        turn_to_yaw(entry_yaw, TURN_PLAIN, TURN_TOLERANCE);
}

static void run_route(void)
{
    unsigned char i;
    const __code struct route_step *step;
    for (i = 0; i < sizeof route / sizeof route[0]; ++i) {
        step = &route[i];
        unsigned char arrival = drive(step->heading, step->end, step->goal_mm,
                                      step->length_cm, step->fire != 0U, step->wall_assist,
                                      step->turn_profile);
        if (arrival == DRIVE_BLOCKED) return;
        if (step->fire) put_out(step->fire, step->aim, step->fire_turn,
                               arrival == DRIVE_FIRE_CENTERED, step->turn_profile >= TURN_LEGACY);
    }
}

#ifdef FIRE_INPUT_TEST
static void run_fire_input_test(void)
{
    unsigned char id = 6U;
    for (;;) {
        do { hold(1U); } while (!flame_centered());
        blow_fire(id);
        /* Switch fans only for a fresh exposure, after all three LEDs go off. */
        while (flames() & FLAME_MIDDLE) hold(1U);
        id = id == 6U ? 5U : 6U;
    }
}
#endif

void main(void)
{
    fan_apply(0);
    TRIG_F = TRIG_L = TRIG_R = TRIG_B = 0;
    ECHO_F = ECHO_L = ECHO_R = ECHO_B = 1;
    /* Release each input independently. A chained SFR assignment can
     * read a pin held low by a sensor and drive the next input low. */
    FLAME_L = 1;
    FLAME_CL = 1;
    FLAME_C = 1;
    FLAME_CR = 1;
    FLAME_R = 1;
    TMOD = 0x01;
    T2CON = 0;
    TH2 = TL2 = 0;
    TR2 = 1;
    frame_start = timer_read();
#ifdef FIRE_INPUT_TEST
    run_fire_input_test();
#else
    yaw = (long)WEST * YAW_PER_DEGREE;
    gyro_start();
    run_route();
    park();
#endif
}
