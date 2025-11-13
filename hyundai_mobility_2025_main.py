from hub import port, light
import color
import runloop
import motor_pair, color_sensor, distance_sensor
import time

# ===== PARAMETERS =====
GAIN = 2
VELOCITY = 500
TARGET = 50
PARK_FORWARD = 600

RED_ID = 9
BLUE_ID = 3
YELLOW_ID = 7

STATE_START_STABILIZE = 0
STATE_RED_PHASE = 1
STATE_GREEN_PHASE = 2
STATE_PARKING_PHASE = 3
STATE_RETURN_HOME = 4

START_IGNORE_MS = 1000  # Ignore red color at start for 1 second (ms)
TURNING = False

# Ultrasonic sensor (pillar detection)
US_PORT = port.C
PILLAR_DETECT_THRESH_MM = 120  # Distance threshold for pillar detection (mm)

# Turning calibration
PIVOT_DEG = 370
SPIN_DEG = 200

# Intersection (yellow detection)
CROSS_MIN_MS = 50

# Global variables
start_ignore_done = False
start_ignore_until = 0

# ===== BASIC CONTROL =====
def setup():
    motor_pair.pair(motor_pair.PAIR_1, port.E, port.F)

def line_follow_step():
    if TURNING:
        return
    ref = color_sensor.reflection(port.A)
    steer = int((ref - TARGET) * GAIN)
    motor_pair.move(motor_pair.PAIR_1, steer, velocity=VELOCITY)

def stop():
    motor_pair.stop(motor_pair.PAIR_1)

def delay_ms(ms):
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        line_follow_step()

def in_start_ignore():
    """Calculate if still within red-ignore period at the start"""
    if start_ignore_done:
        return False
    return time.ticks_diff(time.ticks_ms(), start_ignore_until) < 0

# ===== TURNING =====
async def pivot_left_90():
    global TURNING
    TURNING = True
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, PIVOT_DEG, 0, 360)
    TURNING = False

async def pivot_right_90():
    global TURNING
    TURNING = True
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, PIVOT_DEG, 360, 0)
    TURNING = False

async def spin_left_90():
    global TURNING
    TURNING = True
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, SPIN_DEG, 360, -360)
    TURNING = False

async def spin_right_90():
    global TURNING
    TURNING = True
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, -SPIN_DEG, -360, 360)
    TURNING = False

# ===== INTERSECTION DETECTION =====
def detect_crossing_b():
    if TURNING or in_start_ignore():
        return False
    col = color_sensor.color(port.B)
    if col in (RED_ID, BLUE_ID):
        return False
    if col == YELLOW_ID:
        t0 = time.ticks_ms()
        while color_sensor.color(port.B) == YELLOW_ID:
            if TURNING or in_start_ignore():
                return False
            line_follow_step()
            if time.ticks_diff(time.ticks_ms(), t0) >= CROSS_MIN_MS:
                return True
    return False

async def enter_nth_crossing(nth, direction, mode='spin'):
    count, cooldown = 0, False
    while True:
        line_follow_step()
        if (not cooldown) and detect_crossing_b():
            count += 1
            cooldown = True
            if count == nth:
                if mode == 'pivot':
                    if direction == 'right':
                        await pivot_right_90()
                    else:
                        await pivot_left_90()
                else:
                    if direction == 'right':
                        await spin_right_90()
                    else:
                        await spin_left_90()
                delay_ms(250)
                return
        if cooldown and color_sensor.color(port.B) != YELLOW_ID:
            cooldown = False

# ===== HUSKYLENS ID READING =====
def husky_read_id():
    try:
        return color_sensor.reflection(port.D)
    except:
        return 0

async def wait_traffic_green():
    while color_sensor.color(port.B) != BLUE_ID:
        line_follow_step()
        await runloop.sleep_ms(20)

    stop()
    stable_id = 0
    hold_start = 0
    HOLD_MS = 80

    while True:
        hid = husky_read_id()
        now = time.ticks_ms()
        if hid == stable_id:
            pass
        else:
            stable_id = hid
            hold_start = now

        if time.ticks_diff(now, hold_start) >= HOLD_MS:
            if stable_id == 2:  # Green light
                delay_ms(300)
                return
            elif stable_id == 1:  # Red light
                stop()
        await runloop.sleep_ms(20)

# ===== PARALLEL PARKING (optimized degrees) =====
async def do_parallel_parking_in():
    print("▶ park in")
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 300, -360, 0)
    time.sleep(0.5)
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 280, -360, -360)
    time.sleep(0.5)
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 300, 0, -360)
    time.sleep(0.5)
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 185, 360, 360)
    time.sleep(1.5)
    print("▶ park in complete")

async def do_parallel_parking_out():
    print("▶ park out")
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 185, -360, -360)
    time.sleep(0.5)
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 300, 0, 360)
    time.sleep(0.5)
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 280, 360, 360)
    time.sleep(0.5)
    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, 300, 360, 0)
    time.sleep(1)
    print("▶ park out complete")

# ===== LED SEQUENCE (Red → Yellow → Green, hold on green) =====
def blink_lights():
    print("LED: RED")
    light.color(light.POWER, color.RED)
    time.sleep(1)
    print("LED: YELLOW")
    light.color(light.POWER, color.YELLOW)
    time.sleep(1)
    print("LED: GREEN (hold)")
    light.color(light.POWER, color.GREEN)  # Keep green light on

# ===== PILLAR DETECTION =====
def detect_pillar_simple():
    d = distance_sensor.distance(US_PORT)
    if d is None or d == -1:
        return False
    if d <= PILLAR_DETECT_THRESH_MM:
        return True
    return False

# ===== RED COLOR DETECTION (immediate stop after ignore period) =====
def detect_finish_red_anytime():
    """Ignore red during START_IGNORE_MS, stop immediately after that"""
    if in_start_ignore():  # Ignore red color at the start
        return False
    if color_sensor.color(port.B) == RED_ID:
        t0 = time.ticks_ms()
        while color_sensor.color(port.B) == RED_ID:
            line_follow_step()
            if time.ticks_diff(time.ticks_ms(), t0) >= 100:  # Confirmed if red lasts over 100ms
                stop()
                print("=== Red detected: STOP ===")
                return True
    return False

# ===== MAIN LOOP =====
async def main():
    global start_ignore_done, start_ignore_until
    setup()

    start_ignore_until = time.ticks_add(time.ticks_ms(), START_IGNORE_MS)
    start_ignore_done = False

    state = STATE_START_STABILIZE

    # Timer for 5-second delay after passing traffic light
    pillar_detection_enabled = False
    pillar_enable_at = None
    parking_done = False

    while True:
        # Red detection enabled after ignore period
        if detect_finish_red_anytime():
            return

        line_follow_step()

        # Check if START_IGNORE period has passed
        if (not start_ignore_done) and (not in_start_ignore()):
            start_ignore_done = True

        if state == STATE_START_STABILIZE:
            if start_ignore_done:
                delay_ms(500)
                state = STATE_RED_PHASE

        elif state == STATE_RED_PHASE:
            await enter_nth_crossing(3, 'right', 'spin')
            await enter_nth_crossing(1, 'right', 'spin')
            await enter_nth_crossing(2, 'right', 'spin')
            await enter_nth_crossing(1, 'right', 'spin')
            await enter_nth_crossing(1, 'right', 'spin')
            state = STATE_GREEN_PHASE

        elif state == STATE_GREEN_PHASE:
            await enter_nth_crossing(1, 'right', 'spin')
            await enter_nth_crossing(1, 'right', 'spin')
            await enter_nth_crossing(2, 'right', 'spin')
            await enter_nth_crossing(1, 'left', 'pivot')
            await enter_nth_crossing(1, 'right', 'spin')
            await wait_traffic_green()
            # After passing the traffic light: enable pillar detection after 5 seconds
            pillar_detection_enabled = False
            pillar_enable_at = time.ticks_add(time.ticks_ms(), 5000)  # +5s
            state = STATE_PARKING_PHASE
            print("=== Passed traffic light: pillar detection starts in 5 seconds ===")

        elif state == STATE_PARKING_PHASE:
            # Check if 5-second timer passed and enable pillar detection
            if (not pillar_detection_enabled) and (pillar_enable_at is not None):
                if time.ticks_diff(time.ticks_ms(), pillar_enable_at) >= 0:
                    pillar_detection_enabled = True
                    print("=== Pillar detection enabled ===")

            if pillar_detection_enabled and (not parking_done):
                if detect_pillar_simple():  # Use first detected pillar
                    stop()
                    print("=== First pillar detected: move forward 420° and start parking ===")
                    # Adjust position before parking: move forward 420°
                    await motor_pair.move_tank_for_degrees(motor_pair.PAIR_1, PARK_FORWARD, 360, 360)
                    time.sleep(0.3)
                    # Parking sequence
                    await do_parallel_parking_in()
                    blink_lights()
                    await do_parallel_parking_out()
                    parking_done = True
                    state = STATE_RETURN_HOME
                    print("=== Parking complete, returning to line tracing ===")
                    delay_ms(500)

        elif state == STATE_RETURN_HOME:
            # During return, red detection always remains active
            pass

        await runloop.sleep_ms(20)

runloop.run(main())
