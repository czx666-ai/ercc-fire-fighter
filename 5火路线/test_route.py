from itertools import combinations
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parent
BUILD = ROOT / 'build'
SOURCE = (ROOT / 'src/core.c').read_text(encoding='utf-8')

from route import FIRE_IDS, ROUTE, RECORD, read_records, render_route


def check_generated_profiles():
    selected = {int(fields[4]) for _, fields, _ in read_records(ROUTE)} - {0}
    assert ROUTE.read_text(encoding='utf-8') == render_route(selected)
    for count in range(1, len(FIRE_IDS) + 1):
        for combination in combinations(sorted(FIRE_IDS), count):
            profile = render_route(set(combination))
            records = [(int(leg), [field.strip() for field in fields.split(',')])
                       for fields, leg, _ in RECORD.findall(profile)]
            actual = [int(fields[4]) for _, fields in records if fields[4] != '0']
            assert len(actual) == len(set(actual)) and set(actual) == set(combination)
            assert all(int(fields[7]) for _, fields in records if fields[4] != '0')
            assert sorted({leg for leg, _ in records}) == list(range(1, (15 if 7 in combination else 12) + 1))
            assert records[-1][1][2] == '445'
            assert records[-1][1][-1] == 'TURN_LEGACY'
            if 7 not in combination:
                assert records[-4][1][2] == '245'
                assert records[-3][1][-1] == 'TURN_LEGACY_LEFT_TRIM'


def section(first, last):
    start = SOURCE.index(first)
    return SOURCE[start:SOURCE.index(last, start)]


DECLARATIONS = r'''
#include <assert.h>
#include "calibration.h"
#define __code
static unsigned int left_pwm, right_pwm;
static unsigned char gyro_sample;
static unsigned char watch_aim_flame;
static long yaw, fire_match_yaw;
static unsigned char FLAME_L, FLAME_CL, FLAME_C, FLAME_CR, FLAME_R;
static unsigned char HIGH_FAN_B, HIGH_FAN_A, LOW_FAN_A, LOW_FAN_B;
'''

MODELS = r'''
static int gyro_degrees, scan_direction, coast_after_flash;
static unsigned int frame_no, flash_at_turn, flash_at_frame, late_center;
static unsigned char partial_flash, fan_running;
static unsigned int left_frames, right_frames, straight_frames, fan_frames;
static unsigned int high_frames, low_frames, fan_starts;
static unsigned int first_blow_left, first_blow_right;
static unsigned int first_left, first_right;
static unsigned int last_left, positive_steer_frames, first_positive_steer, first_positive_pwm;
static unsigned int max_left, first_positive_right_pwm;
static unsigned int right_boost_frames, last_right_boost, left_turn_boost_frames;
static unsigned int front_reads, rear_reads, front_mm, left_mm, right_mm, rear_mm;
static unsigned int rear_initial, front_first, front_far_reads;
static unsigned int left_reads, left_first_moving_mm, wall_right_boost_frames;
static unsigned int right_reads, right_drop_read, right_first_moving_mm;
static unsigned int slow_frames, slow_step_mm, echo_fail_after;
static unsigned int off_frames, first_slow_off_frames, second_blow_off_frames;
static unsigned char clear_after_first;

static void clear_flame(void)
{
    FLAME_L = FLAME_CL = FLAME_C = FLAME_CR = FLAME_R = 1;
}

static void center_flame(void)
{
    FLAME_CL = FLAME_C = FLAME_CR = 0;
}

static unsigned int frame(unsigned char sonar)
{
    unsigned char turning = 0;
    ++frame_no;
    brake_fire_turn();
    gyro_sample = gyro_degrees != 0;
    if (left_pwm == CAL_LEFT_L && right_pwm == CAL_LEFT_R) {
        turning = 1;
        ++left_frames;
        yaw = wrap_yaw(yaw + gyro_degrees * YAW_PER_DEGREE);
    } else if (left_pwm == CAL_RIGHT_L && right_pwm == CAL_RIGHT_R) {
        turning = 1;
        ++right_frames;
        yaw = wrap_yaw(yaw - gyro_degrees * YAW_PER_DEGREE);
    } else if (left_pwm != CAL_STOP_L || right_pwm != CAL_STOP_R) {
        if (!straight_frames) {
            first_left = left_pwm;
            first_right = right_pwm;
        }
        ++straight_frames;
        if (left_pwm == CAL_FORWARD_L && right_pwm == CAL_FORWARD_R - 3) {
            ++right_boost_frames;
            last_right_boost = straight_frames;
        }
        if (left_pwm == CAL_FORWARD_L + 3 && right_pwm == CAL_FORWARD_R)
            ++left_turn_boost_frames;
        if (left_pwm == CAL_FORWARD_L && right_pwm == CAL_FORWARD_R - 24)
            ++wall_right_boost_frames;
        last_left = left_pwm;
        if (left_pwm > max_left) max_left = left_pwm;
        if (left_pwm > CAL_FORWARD_L) {
            if (!positive_steer_frames) {
                first_positive_steer = straight_frames;
                first_positive_pwm = left_pwm;
                first_positive_right_pwm = right_pwm;
            }
            ++positive_steer_frames;
        }
    }
    if (coast_after_flash && !turning && flash_at_turn &&
        left_frames + right_frames == flash_at_turn && !FLAME_C) {
        yaw = wrap_yaw(yaw + coast_after_flash * YAW_PER_DEGREE);
    }
    if (flash_at_turn) {
        FLAME_CL = FLAME_C = FLAME_CR = 1;
        if (turning && left_frames + right_frames == flash_at_turn) {
            center_flame();
            if (partial_flash) FLAME_CR = 1;
        }
    }
    if (flash_at_frame) {
        FLAME_CL = FLAME_C = FLAME_CR = 1;
        if (frame_no == flash_at_frame) center_flame();
    }
    if (frame_no == late_center) center_flame();
    if (clear_after_first && fan_frames >= FIRE_BLOW_MAX_FRAMES &&
        !HIGH_FAN_A && !LOW_FAN_A) clear_flame();
    if (scan_direction > 0 && left_frames >= 28 && !right_frames) {
        FLAME_L = 1;
        FLAME_CL = FLAME_C = 0;
        FLAME_CR = left_frames < 36;
    } else if (scan_direction < 0 && right_frames >= 28 && !left_frames) {
        FLAME_R = 1;
        FLAME_CR = FLAME_C = 0;
        FLAME_CL = right_frames < 36;
    }
    if (HIGH_FAN_A || LOW_FAN_A) {
        assert(!(HIGH_FAN_A && LOW_FAN_A));
        assert(left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R);
        if (!fan_running) {
            ++fan_starts;
            if (fan_starts == 2) second_blow_off_frames = off_frames;
            first_blow_left = left_frames;
            first_blow_right = right_frames;
        }
        ++fan_frames;
        high_frames += HIGH_FAN_A;
        low_frames += LOW_FAN_A;
    }
    if (fan_frames && !HIGH_FAN_A && !LOW_FAN_A) ++off_frames;
    fan_running = HIGH_FAN_A || LOW_FAN_A;
    if (left_pwm == LOW_FIRE_FORWARD_L && right_pwm == LOW_FIRE_FORWARD_R) {
        assert(!HIGH_FAN_A && !LOW_FAN_A);
        if (!slow_frames) first_slow_off_frames = off_frames;
        ++slow_frames;
        yaw = wrap_yaw(yaw + gyro_degrees * YAW_PER_DEGREE);
        if (front_mm > slow_step_mm) front_mm -= slow_step_mm;
        if (echo_fail_after && slow_frames >= echo_fail_after) front_mm = 0;
    }
    if (sonar == FRONT) {
        ++front_reads;
        return front_reads <= front_far_reads && front_first ? front_first : front_mm;
    }
    if (sonar == LEFT) {
        ++left_reads;
        if (left_reads == 2 && left_first_moving_mm) return left_first_moving_mm;
        return left_mm;
    }
    if (sonar == RIGHT) {
        ++right_reads;
        if (right_reads == right_drop_read) return 0;
        if (right_reads == 2 && right_first_moving_mm) return right_first_moving_mm;
        return right_mm;
    }
    if (sonar == REAR) {
        ++rear_reads;
        return rear_reads == 1 && rear_initial ? rear_initial : rear_mm;
    }
    return 0;
}

static void reset(void)
{
    yaw = 0;
    left_pwm = CAL_STOP_L;
    right_pwm = CAL_STOP_R;
    watch_aim_flame = 0;
    gyro_degrees = scan_direction = coast_after_flash = 0;
    frame_no = flash_at_turn = flash_at_frame = late_center = partial_flash = fan_running = 0;
    HIGH_FAN_B = HIGH_FAN_A = LOW_FAN_A = LOW_FAN_B = 0;
    left_frames = right_frames = straight_frames = fan_frames = 0;
    high_frames = low_frames = fan_starts = 0;
    first_blow_left = first_blow_right = 0;
    first_left = first_right = front_reads = rear_reads = 0;
    last_left = positive_steer_frames = first_positive_steer = first_positive_pwm = 0;
    max_left = first_positive_right_pwm = 0;
    right_boost_frames = last_right_boost = left_turn_boost_frames = 0;
    left_reads = left_first_moving_mm = wall_right_boost_frames = 0;
    right_reads = right_drop_read = right_first_moving_mm = 0;
    front_far_reads = 1;
    front_mm = left_mm = right_mm = rear_mm = rear_initial = front_first = 0;
    slow_frames = slow_step_mm = echo_fail_after = off_frames = 0;
    first_slow_off_frames = second_blow_off_frames = clear_after_first = 0;
    clear_flame();
}
'''

CASES = r'''
static void check_post_turn_boost(void)
{
    reset();
    assert(drive(WEST, FRONT, 135, 15, 0, 0, 1));
    assert(left_frames == 50 && straight_frames > 40);
    assert(first_right == CAL_FORWARD_R - 3 && right_boost_frames == 40 && last_right_boost == 40);
    reset();yaw = (long)WEST * YAW_PER_DEGREE;
    assert(drive(NORTH, FRONT, 135, 15, 0, WALL_ASSIST_OFF, TURN_BOOST_RIGHT));
    assert(right_frames == 50 && right_boost_frames == 40 && last_right_boost == 40);
    reset();
    assert(drive(NORTH, FRONT, 135, 15, 0, 0, 1));
    assert(straight_frames > 40 && !right_boost_frames);
    reset();
    assert(drive(WEST, FRONT, 135, 15, 0, WALL_ASSIST_OFF, TURN_BOOST_LEFT));
    assert(left_frames == 50 && straight_frames > 40 && !right_boost_frames);
    assert(first_left == CAL_FORWARD_L + 3 && first_right == CAL_FORWARD_R);
    assert(left_turn_boost_frames == 40 && last_left == CAL_FORWARD_L);
    reset();front_mm = 135;
    assert(drive(WEST, FRONT, 135, 15, 0, 0, 1));
    assert(straight_frames == 5 && right_boost_frames == 5 && right_pwm == CAL_STOP_R);

    /* A fire return can restore an entry yaw that is off the planned heading. */
    reset();gyro_degrees = 3;yaw = (long)(SOUTH + 12) * YAW_PER_DEGREE;
    FLAME_L = 0;flash_at_turn = 6;
    put_out(route[1].fire, route[1].aim, 0, 0, 0);
    assert(fan_starts == 1 && left_frames == 6 && right_frames == 6 && !right_boost_frames);
    assert(drive(route[2].heading, route[2].end, route[2].goal_mm,
                 route[2].length_cm, 0, route[2].wall_assist, route[2].turn_profile));
    assert(right_frames > 6 && straight_frames > 0 && !right_boost_frames);
}

int main(void)
{
    check_post_turn_boost();
    reset();
    assert(drive_steer(NORTH, 6, 30, 0) == 3);
    assert(drive_steer(NORTH, 30, 6, 0) == -2);
    assert(drive_steer(NORTH, 1, 30, 0) == 10);
    assert(drive_steer(NORTH, 30, 1, 0) == -8);
    assert(drive_steer(NORTH, 4, 4, 0) == 0);
    assert(drive_steer(NORTH, 4, 6, 0) == 4);
    yaw = 10L * YAW_PER_DEGREE;
    assert(drive_steer(NORTH, 7, 7, 0) == 18);
    assert(drive_steer(NORTH, 30, 6, 0) == -2);
    yaw = -10L * YAW_PER_DEGREE;
    assert(drive_steer(NORTH, 0, 0, 0) == -18);

    reset();gyro_degrees = 3;turn_to(WEST, 0);
    assert(left_frames == 30 && right_frames == 0);
    assert(heading_error(WEST) == 0 && left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R);
    turn_to(NORTH, 0);assert(right_frames == 30 && heading_error(NORTH) == 0);
    reset();turn_to(EAST, 0);
    assert(right_frames == 50 && left_frames == 0 && heading_error(EAST) == 0);
    turn_to(NORTH, 0);assert(left_frames == 50 && heading_error(NORTH) == 0);
    /* A centered fire in the PWM wait cancels the very next turn pulse. */
    reset();center_flame();gyro_degrees = 3;
    assert(turn_to(WEST, 1));
    assert(!left_frames && !right_frames && yaw == 0);
    assert(left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R && !watch_aim_flame);

    reset();front_mm = 135;left_mm = 50;right_mm = 100;
    assert(drive(NORTH, FRONT, 135, 94, 0, 0, 0));
    assert(front_reads == 2 && straight_frames == 5);
    assert(first_left == CAL_FORWARD_L + 6 && first_right == CAL_FORWARD_R + 6);
    assert(left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R);
    reset();front_first = 65;front_mm = 135;
    assert(drive(NORTH, FRONT, 135, 94, 0, 0, 0));
    assert(front_reads == 3 && straight_frames == 5);
    reset();front_mm = 65;
    assert(drive(NORTH, FRONT, 135, 94, 0, 0, 0));
    assert(front_reads == 2 && straight_frames == 1);
    reset();assert(drive(NORTH, FRONT, 135, 5, 0, 0, 0));
    assert(straight_frames == 21);
    /* A known nearby wall followed by two missing echoes ends this leg. */
    reset();front_first = 100;
    assert(drive(NORTH, FRONT, 135, 5, 0, 0, 0));
    assert(front_reads == 3 && straight_frames == 5);
    /* Just outside the near band, keep the existing distance estimate. */
    reset();front_first = 101;
    assert(drive(NORTH, FRONT, 135, 5, 0, 0, 0));
    assert(straight_frames == 21);
    /* A lone short echo missing on immediate retest does not end the leg. */
    reset();front_first = 65;
    assert(drive(NORTH, FRONT, 135, 5, 0, 0, 0));
    assert(front_reads > 2 && straight_frames == 21);

    reset();rear_initial = 200;rear_mm = 600;
    assert(drive(NORTH, REAR_DELTA, 400, 40, 0, 0, 0));
    assert(rear_reads == 3 && straight_frames == 5);
    reset();rear_initial = 200;rear_mm = 400;front_mm = 179;
    assert(drive(NORTH, REAR_DELTA, 400, 40, 0, 0, 0));
    assert(front_reads == 2 && straight_frames == 4);
    reset();assert(!drive(NORTH, REAR_DELTA, 400, 40, 0, 0, 0));
    assert(straight_frames == 0 && rear_reads == 3);
    reset();rear_initial = 900;rear_mm = 901;
    assert(drive(NORTH, REAR, 901, 40, 0, 0, 0));
    assert(rear_reads == 3 && straight_frames == 9);

    const unsigned char expected_fires[] = {6, 5, 4, 7, 8};
    const unsigned int expected_stops[] = {
        135, 225, 175, 210, 155, 235, 150, 130, 542, 400, 185, 275, 225, 185, 145, 901, 445
    };
    const int expected_headings[] = {
        WEST, SOUTH, SOUTH, WEST, NORTH, EAST, SOUTH, EAST, NORTH,
        EAST, SOUTH, EAST, EAST, NORTH, WEST, NORTH, EAST
    };
    unsigned int fire_index = 0, boosted_route_turns = 0;
    assert(sizeof route / sizeof route[0] == 17);
    for (unsigned int i = 0; i < sizeof route / sizeof route[0]; ++i) {
        assert(route[i].goal_mm == expected_stops[i] && route[i].heading == expected_headings[i]);
        assert(route[i].wall_assist == (i == 3 ? WALL_ASSIST_LEFT : WALL_ASSIST_OFF));
        if (i >= 6) assert(route[i].turn_profile == TURN_LEGACY);
        else assert(route[i].turn_profile == (i == 0 || i == 2 ? TURN_BOOST_OFF : TURN_BOOST_RIGHT));
        boosted_route_turns += route[i].turn_profile == TURN_BOOST_LEFT || route[i].turn_profile == TURN_BOOST_RIGHT;
        if (route[i].fire) {
            assert(fire_index < sizeof expected_fires);
            assert(route[i].fire == expected_fires[fire_index++]);
        }
    }
    assert(fire_index == sizeof expected_fires);
    assert(boosted_route_turns == 4);
    assert(route[1].fire_turn == 25 && route[3].fire_turn == 20 && route[11].fire_turn == -20);
    assert(route[13].fire_turn == -15);
    assert(route[5].fire == 4 && route[5].fire_turn == 15);
    reset();gyro_degrees = 1;yaw = (long)EAST * YAW_PER_DEGREE;
    center_flame();
    put_out(route[5].fire, route[5].aim, route[5].fire_turn, hold_fire(0U), 0);
    assert(high_frames == 300 && first_blow_left == 15 && !first_blow_right);

    /* A half-turn can cross the gyro's 180-degree wrap between readings. */
    reset();gyro_degrees = 7;yaw = (long)EAST * YAW_PER_DEGREE;
    front_mm = 145;left_mm = 200;right_mm = 200;
    assert(drive(WEST, FRONT, 145, 115, 0, WALL_ASSIST_OFF, TURN_LEGACY_LEFT_TRIM));
    assert(left_frames == 26 && !right_frames && heading_error(WEST) == -2);

    const unsigned char fixed_checkpoints[] = {1, 3};
    for (unsigned int i = 0; i < sizeof fixed_checkpoints; ++i) {
        const struct route_step *step = &route[fixed_checkpoints[i]];
        unsigned int frames = step->fire_turn < 0 ? -step->fire_turn : step->fire_turn;
        unsigned char turns_right = i >= 2;
        reset();gyro_degrees = 1;yaw = step->heading * YAW_PER_DEGREE;
        put_out(step->fire, step->aim, step->fire_turn, 0, 0);
        assert(!fan_frames);
        assert(left_frames == (turns_right ? frames - 2 : frames));
        assert(right_frames == (turns_right ? frames : frames - 2));
        assert(heading_error(step->heading) <= 2 && heading_error(step->heading) >= -2);
        reset();gyro_degrees = 1;yaw = step->heading * YAW_PER_DEGREE;
        if (i == 3) right_mm = 65;
        center_flame();
        put_out(step->fire, step->aim, step->fire_turn, hold_fire(0U), 0);
        assert(fan_starts == 1);
        assert(first_blow_left == (turns_right ? 0 : frames));
        assert(first_blow_right == (turns_right ? frames : 0));
        reset();gyro_degrees = 1;yaw = step->heading * YAW_PER_DEGREE;
        flash_at_turn = 4;
        put_out(step->fire, step->aim, step->fire_turn, 0, 0);
        assert(fan_starts == 1);
        assert(first_blow_left == (turns_right ? 0 : 4 + frames));
        assert(first_blow_right == (turns_right ? 4 + frames : 0));
        assert(heading_error(step->heading) <= 2 && heading_error(step->heading) >= -2);
    }
    /* Finish fire 6 at the original checkpoint, then drive another 50 mm
     * before turning west toward fire 5. The added part never rechecks fire. */
    assert(route[1].aim == -150);
    assert(route[1].fire == 6 && route[2].fire == 0 && route[3].fire == 5);
    assert(route[1].heading == SOUTH && route[2].heading == SOUTH && route[3].heading == WEST);
    assert(route[1].goal_mm - route[2].goal_mm == 50 && route[2].length_cm == 5);
    reset();gyro_degrees=3;yaw=(long)SOUTH*YAW_PER_DEGREE;
    front_mm=225;center_flame();clear_after_first=1;
    unsigned char leg2_arrival=drive(route[1].heading,route[1].end,route[1].goal_mm,
        route[1].length_cm,1,route[1].wall_assist, 0);
    assert(leg2_arrival==DRIVE_FIRE_CENTERED && straight_frames==5);
    put_out(route[1].fire, route[1].aim, route[1].fire_turn, 1, 0);
    assert(fan_starts==1 && high_frames==300 && first_blow_left==9 && !first_blow_right);
    assert(left_frames==9 && right_frames==9 && heading_error(SOUTH)==0);
    front_mm=175;
    assert(drive(route[2].heading,route[2].end,route[2].goal_mm,
        route[2].length_cm,0,route[2].wall_assist, 0));
    assert(straight_frames==10 && fan_starts==1 && left_frames==9 && right_frames==9);
    reset();gyro_degrees=2;yaw=(long)SOUTH*YAW_PER_DEGREE;
    FLAME_L=0;flash_at_turn=4;coast_after_flash=2;
    put_out(route[1].fire, route[1].aim, route[1].fire_turn, 0, 0);
    assert(first_blow_left==16 && !first_blow_right && high_frames==200);
    assert(heading_error(SOUTH) <= 2 && heading_error(SOUTH) >= -2);
    reset();gyro_degrees=2;yaw=(long)SOUTH*YAW_PER_DEGREE;
    FLAME_L=0;late_center=35;
    put_out(route[1].fire, route[1].aim, route[1].fire_turn, 0, 0);
    assert(first_blow_left==27 && !first_blow_right && high_frames==300);
    assert(heading_error(SOUTH) <= 2 && heading_error(SOUTH) >= -2);
    /* Pass the former 220 mm stop before checking fire 5 at 210 mm. */
    reset();gyro_degrees=3;yaw=(long)WEST*YAW_PER_DEGREE;
    front_first=220;front_mm=210;center_flame();clear_after_first=1;
    unsigned char leg3_arrival=drive(route[3].heading,route[3].end,route[3].goal_mm,
        route[3].length_cm,1,route[3].wall_assist, 0);
    assert(route[3].goal_mm==210 && route[3].length_cm==76);
    assert(leg3_arrival==DRIVE_FIRE_CENTERED && front_reads==3 && straight_frames==9);
    put_out(route[3].fire,route[3].aim,0,1, 0);
    assert(low_frames==300 && !high_frames && fan_starts==1);
    assert(!left_frames && !right_frames && heading_error(WEST)==0);
    assert(route[8].end == REAR && route[9].end == REAR_DELTA && route[15].end == REAR);
    assert(route[8].length_cm == 39);
    reset();yaw = (long)WEST * YAW_PER_DEGREE;
    front_first = 600;front_far_reads = 3;front_mm = 210;
    left_first_moving_mm = 190;left_mm = 200;
    assert(drive(WEST, FRONT, 210, 76, 1, route[3].wall_assist, 0) == DRIVE_ARRIVED);
    assert(wall_right_boost_frames == 4 && max_left == CAL_FORWARD_L);
    reset();yaw = (long)WEST * YAW_PER_DEGREE;
    front_first = 450;front_far_reads = 3;front_mm = 210;
    left_first_moving_mm = 190;left_mm = 200;
    assert(drive(WEST, FRONT, 210, 76, 1, route[3].wall_assist, 0) == DRIVE_ARRIVED);
    assert(!wall_right_boost_frames);
    /* The legacy route uses the older symmetric clearance correction. */
    reset();
    assert(drive_steer(NORTH, 6, 30, 1) == 2);
    assert(drive_steer(NORTH, 1, 30, 1) == 8);
    const struct route_step *sixth = &route[6];
    yaw = (long)EAST * YAW_PER_DEGREE;
    front_mm = sixth->goal_mm;
    left_mm = 60;right_mm = 300;
    assert(drive(sixth->heading, sixth->end, sixth->goal_mm,
                 sixth->length_cm, 0, sixth->wall_assist, sixth->turn_profile));
    assert(first_left == CAL_FORWARD_L + 2 && first_right == CAL_FORWARD_R + 2);
    assert(!right_boost_frames && !left_turn_boost_frames);
    /* The isolated lost echo no longer stops a legacy leg. */
    reset();front_first = 100;
    assert(drive(NORTH, FRONT, 135, 5, 0, WALL_ASSIST_OFF, TURN_LEGACY));
    assert(straight_frames == 21);
    reset();yaw = (long)SOUTH * YAW_PER_DEGREE;
    const struct route_step *tenth = &route[10];
    front_first = 205;front_mm = 185;
    assert(drive(tenth->heading, tenth->end, tenth->goal_mm, tenth->length_cm,
                 0, tenth->wall_assist, tenth->turn_profile));
    assert(straight_frames == 9 && front_reads == 3);

    /* Pass the old checkpoints before applying the fire offsets. */
    assert(route[11].goal_mm - route[12].goal_mm == 50 && !route[12].fire);
    assert(route[13].length_cm == 30 && route[14].heading == WEST);
    const unsigned char fire_steps[] = {11, 13};
    for (unsigned int i = 0; i < sizeof fire_steps; ++i) {
        const struct route_step *step = &route[fire_steps[i]];
        reset();gyro_degrees = 1;yaw = step->heading * YAW_PER_DEGREE;
        put_out(step->fire, step->aim, step->fire_turn, 0, 1);
        assert(!fan_frames && !left_frames && !right_frames);
        front_first = i == 0 ? 325 : 285;front_mm = step->goal_mm;
        center_flame();clear_after_first = 1;
        unsigned char arrival = drive(step->heading, step->end, step->goal_mm,
                                      step->length_cm, 1, step->wall_assist, step->turn_profile);
        assert(arrival == DRIVE_FIRE_CENTERED && straight_frames == 9 && front_reads == 3);
        put_out(step->fire, step->aim, step->fire_turn, 1, 1);
        assert(fan_starts == 1 && !first_blow_left && first_blow_right == (i == 0 ? 20U : 15U));
        assert((i == 0 ? low_frames : high_frames) == 300);
        if (i == 0) {
            const struct route_step *finish = step + 1;
            front_mm = finish->goal_mm;
            assert(drive(finish->heading, finish->end, finish->goal_mm, finish->length_cm,
                         0, finish->wall_assist, finish->turn_profile));
            assert(fan_starts == 1);
        }
    }
    reset();gyro_degrees = 1;yaw = (long)EAST * YAW_PER_DEGREE;
    right_mm = 70;center_flame();
    put_out(route[11].fire, route[11].aim, route[11].fire_turn, hold_fire(0U), 1);
    assert(!left_frames && !right_frames && low_frames == 300);
    for (unsigned int i = 0; i < sizeof expected_fires; ++i) {
        unsigned char fire = expected_fires[i];
        unsigned char high = fire == 4 || fire == 6 || fire == 8;
        fan_apply(fire);
        assert(HIGH_FAN_A == high && LOW_FAN_A == !high);
        assert(!HIGH_FAN_B && !LOW_FAN_B);
    }
    fan_apply(0);assert(!HIGH_FAN_A && !LOW_FAN_A);
    reset();put_out(6, WEST, 0, 0, 0);
    assert(fan_frames == 0 && left_frames == 0 && right_frames == 0);
    reset();center_flame();put_out(5, WEST, 0, 0, 0);
    assert(fan_frames == 300 && fan_starts == 1 && !HIGH_FAN_A && !LOW_FAN_A);
    reset();FLAME_L = 0;put_out(6, WEST, 0, 0, 0);
    assert(fan_frames == 0 && left_frames == 50 && right_frames == 50);
    /* Extend the stopped check so later three-probe overlap can blow directly. */
    reset();late_center = 10;put_out(6, WEST, 0, 0, 0);
    assert(high_frames == 300 && !low_frames && !left_frames && !right_frames);
    /* The overlap falls in the braking pause before put_out starts. */
    reset();front_mm = 135;flash_at_frame = 9;
    unsigned char arrival = drive(NORTH, FRONT, 135, 94, 1, 0, 0);
    assert(arrival == DRIVE_FIRE_CENTERED && FLAME_C);
    put_out(6, WEST, 0, arrival == DRIVE_FIRE_CENTERED, 0);
    assert(high_frames == 200 && !low_frames && !left_frames && !right_frames);
    /* The overlap falls inside the old six-frame pause after the aim turn. */
    reset();gyro_degrees = 3;FLAME_L = 0;flash_at_frame = 48;
    put_out(6, WEST, 0, 0, 0);
    assert(high_frames == 200 && !low_frames && left_frames == 30 && right_frames == 30);
    /* Only reaches three lights after the previous aimed check had ended. */
    reset();gyro_degrees = 3;FLAME_L = 0;late_center = 80;put_out(6, WEST, 0, 0, 0);
    assert(high_frames == 300 && !low_frames && left_frames == 30 && right_frames == 30);
    /* Catch a single moving frame for each fire position. The lights are
     * already dark again during the settling pause and entire fan run. */
    for (unsigned int i = 0; i < sizeof route / sizeof route[0]; ++i) {
        if (!route[i].fire) continue;
        reset();gyro_degrees = 3;FLAME_L = 0;flash_at_turn = 6;
        yaw = route[i].heading * YAW_PER_DEGREE;
        put_out(route[i].fire, route[i].aim, 0, 0, 0);
        unsigned char high = route[i].fire == 4 || route[i].fire == 6 || route[i].fire == 8;
        assert(fan_frames == 200 && fan_starts == 1 && high_frames == (high ? 200U : 0U));
        assert(low_frames == (high ? 0U : 200U));
        assert(left_frames == 6 && right_frames == 6);
        assert(heading_error(route[i].heading) == 0 && !HIGH_FAN_A && !LOW_FAN_A);
    }
    /* Preserve the three-input gate and the return with missing gyro data. */
    reset();gyro_degrees = 3;FLAME_R = 0;flash_at_turn = 6;partial_flash = 1;
    put_out(6, EAST, 0, 0, 0);
    assert(!fan_frames && left_frames == 30 && right_frames == 30);
    reset();FLAME_R = 0;flash_at_turn = 10;put_out(7, EAST, 0, 0, 0);
    assert(low_frames == 200 && !high_frames && left_frames == 10 && right_frames == 10);
    assert(heading_error(NORTH) == 0 && !HIGH_FAN_A && !LOW_FAN_A);
    /* The flame lies beyond the planned angle. Follow the two live middle
     * inputs until all three are active, on either side. */
    reset();gyro_degrees = 3;scan_direction = 1;FLAME_L = 0;
    put_out(6, WEST, 0, 0, 0);
    assert(high_frames == 300 && !low_frames && first_blow_left == 36 && first_blow_right == 0);
    assert(left_frames == 36 && right_frames == 36 && heading_error(NORTH) == 0);
    reset();gyro_degrees = 3;scan_direction = -1;FLAME_R = 0;
    put_out(7, EAST, 0, 0, 0);
    assert(low_frames == 300 && !high_frames && first_blow_right == 36 && first_blow_left == 0);
    assert(left_frames == 36 && right_frames == 36 && heading_error(NORTH) == 0);
    /* A persistent pair must not blow, and the extra turn is bounded even
     * when the gyro is unavailable. */
    reset();FLAME_CL = FLAME_C = 0;
    put_out(6, NORTH, 0, 0, 0);
    assert(!fan_frames && left_frames == FIRE_FINE_TURN_FRAMES &&
           right_frames == FIRE_FINE_TURN_FRAMES && heading_error(NORTH) == 0);
    /* A persistent low flame retries once after the full 0.8 s pause. */
    reset();center_flame();front_mm = 260;slow_step_mm = 5;
    put_out(5, WEST, 0, 0, 0);
    assert(fan_starts == 2 && low_frames == 600 && !high_frames);
    assert(slow_frames == 10 && front_mm == 210);
    assert(first_slow_off_frames >= LOW_FIRE_WAIT_FRAMES);
    assert(second_blow_off_frames >= LOW_FIRE_WAIT_FRAMES + 1 + 10 + 3);
    assert(left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R);
    /* Enough initial room for only one 5 mm step: stop at the near line,
     * blow once more, then leave even if all lights remain on. */
    reset();center_flame();front_mm = 125;slow_step_mm = 5;
    put_out(7, NORTH, 0, 0, 0);
    assert(fan_starts == 2 && slow_frames == 1 && front_mm == LOW_FIRE_NEAR_MM);
    /* Already near or no echo: no approach and no second blow. */
    const unsigned int blocked[] = {0, 50, 120};
    for(unsigned int i=0;i<sizeof(blocked)/sizeof(blocked[0]);++i) {
        reset();center_flame();front_mm = blocked[i];put_out(5, NORTH, 0, 0, 0);
        assert(fan_starts == 1 && !slow_frames && low_frames == 300);
    }
    /* Loss of echo during approach stops and abandons the retry. */
    reset();center_flame();front_mm = 260;echo_fail_after = 2;
    put_out(5, NORTH, 0, 0, 0);
    assert(slow_frames == 2 && fan_starts == 1 && left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R);
    /* Extinguished during the 0.8 s wait does not move the vehicle. */
    reset();center_flame();front_mm = 260;clear_after_first = 1;
    put_out(7, NORTH, 0, 0, 0);
    assert(fan_starts == 1 && !slow_frames && off_frames >= LOW_FIRE_WAIT_FRAMES);
    /* A valid but unchanging echo cannot cause unlimited forward movement. */
    reset();center_flame();front_mm = 500;
    put_out(5, NORTH, 0, 0, 0);
    assert(slow_frames == LOW_FIRE_ADVANCE_FRAMES && fan_starts == 2);
    /* Restore the actual entry yaw, including drift while approaching. */
    reset();center_flame();gyro_degrees = 3;front_mm = 260;slow_step_mm = 5;
    long entry = 13L * YAW_PER_DEGREE + YAW_PER_DEGREE / 4;
    yaw = entry;put_out(7, NORTH, 0, 0, 0);
    assert(slow_frames == 10 && fan_starts == 2 && right_frames == 10 && !left_frames);
    assert(wrap_yaw(yaw-entry) >= -TURN_TOLERANCE && wrap_yaw(yaw-entry) <= TURN_TOLERANCE);
    /* High fire has a single blow and never uses the approach. */
    reset();center_flame();front_mm = 260;slow_step_mm = 5;
    put_out(6, NORTH, 0, 0, 0);
    assert(fan_starts == 1 && !slow_frames && high_frames == 300 && !low_frames);
    reset();gyro_degrees = 3;yaw = (long)WEST * YAW_PER_DEGREE;
    front_mm = 100;rear_mm = 1000;
    run_route();
    assert(heading_error(EAST) <= 2 && heading_error(EAST) >= -2);
    assert(left_pwm == CAL_STOP_L && right_pwm == CAL_STOP_R);
    return 0;
}
'''

check_generated_profiles()
BUILD.mkdir(exist_ok=True)
source = BUILD / 'test_route.c'
binary = BUILD / 'test_route.exe'
source.write_text(
    DECLARATIONS + section('#define FRAME_TICKS', '#include "drivers.inc"').replace(
        '#include "route.inc"', '#include "full.inc"') +
    section('static long wrap_yaw', 'static unsigned int frame') + MODELS +
    section('static void hold', 'static void park') +
    section('static int heading_error', '#ifdef FIRE_INPUT_TEST') + CASES,
    encoding='utf-8',
)
subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-Isrc', '-I' + str(ROOT / 'routes'),
                'build/test_route.c', '-o', 'build/test_route.exe'], cwd=ROOT, check=True)
subprocess.run([str(binary)], check=True)
print('PASS: route and scan, low-fire retry/pause/near cutoff/echo loss/one retry limit, high fan, exact entry heading restoration.')
