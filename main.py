import time
from enum import Enum, auto

import cv2
import Jetson.GPIO as GPIO
import numpy as np
from ultralytics import YOLO

# Command class ids from data.yaml
LEFT, RIGHT, DOWN, UP, STOP, SPEED_LIMIT = 0, 1, 2, 3, 4, 5

AIN1 = 15
AIN2 = 7
PWMA = 32

BIN1 = 29
BIN2 = 31
PWMB = 33

PWM_FREQ_HZ = 1000
CRUISE_DUTY = 60.0
LIMIT_DUTY = 35.0
TURN_INNER_RATIO = 0.55
SPEED_LIMIT_HOLD_S = 6.0

FORWARD_IN1 = GPIO.HIGH
FORWARD_IN2 = GPIO.LOW
REVERSE_IN1 = GPIO.LOW
REVERSE_IN2 = GPIO.HIGH
COAST_IN1 = GPIO.LOW
COAST_IN2 = GPIO.LOW

STOP_DISTANCE_M = 0.35
STOP_HOLD_S = 1.5
MIN_KPT_CONF = 0.45

class DriveState(Enum):
    SEARCH = auto()
    DRIVE_NORMAL = auto()
    DRIVE_LIMITED = auto()
    STOP_HOLD = auto()

def build_octagon_object_points(side_m=0.02):
    """Regular octagon keypoints in CCW order on Z=0 plane."""
    radius = side_m / (2.0 * np.sin(np.pi / 8.0))
    points = []
    for i in range(8):
        angle = np.deg2rad(90.0 + i * 45.0)
        points.append([radius * np.cos(angle), radius * np.sin(angle), 0.0])
    return np.array(points, dtype=np.float32)

def build_camera_matrix():
    fx = 
    fy = 
    cx = 
    cy = 
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float32)

def estimate_stop_distance_m(result, obj_points, cam_mtx, dist_coeffs):
    if result.boxes is None or result.keypoints is None:
        return None

    boxes = result.boxes
    kpts_xy = result.keypoints.xy
    kpts_conf = result.keypoints.conf

    best = None
    best_conf = -1.0

    for idx, box in enumerate(boxes):
        cls_id = int(box.cls[0])
        if cls_id != STOP:
            continue

        conf = float(box.conf[0]) if box.conf is not None else 0.0
        img_pts = kpts_xy[idx].cpu().numpy().astype(np.float32)

        if kpts_conf is not None:
            kp_c = kpts_conf[idx].cpu().numpy().astype(np.float32)
            valid_mask = kp_c >= MIN_KPT_CONF
            if np.count_nonzero(valid_mask) < 4:
                continue
            used_obj = obj_points[valid_mask]
            used_img = img_pts[valid_mask]
        else:
            used_obj = obj_points
            used_img = img_pts

        ok, _rvec, tvec = cv2.solvePnP(
            used_obj,
            used_img,
            cam_mtx,
            dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE,
        )
        if not ok:
            continue

        dist_m = float(np.linalg.norm(tvec))
        if conf > best_conf:
            best_conf = conf
            best = dist_m

    return best

def pick_direction_and_speedlimit(result):
    direction = None
    best_dir_conf = -1.0
    speed_limit_seen = False

    if result.boxes is None:
        return direction, speed_limit_seen

    for box in result.boxes:
        cls_id = int(box.cls[0])
        conf = float(box.conf[0]) if box.conf is not None else 0.0

        if cls_id == SPEED_LIMIT:
            speed_limit_seen = True

        if cls_id in (LEFT, RIGHT, DOWN, UP) and conf > best_dir_conf:
            best_dir_conf = conf
            direction = cls_id

    return direction, speed_limit_seen

def set_left_dir(in1, in2):
    GPIO.output(AIN1, in1)
    GPIO.output(AIN2, in2)

def set_right_dir(in1, in2):
    GPIO.output(BIN1, in1)
    GPIO.output(BIN2, in2)

def apply_motion(direction_cmd, base_duty, left_pwm, right_pwm):
    left_duty = 0.0
    right_duty = 0.0
    left_dir = (FORWARD_IN1, FORWARD_IN2)
    right_dir = (FORWARD_IN1, FORWARD_IN2)

    if direction_cmd == LEFT:
        left_duty = base_duty * TURN_INNER_RATIO
        right_duty = base_duty
    elif direction_cmd == RIGHT:
        left_duty = base_duty
        right_duty = base_duty * TURN_INNER_RATIO
    elif direction_cmd == UP:
        left_duty = base_duty
        right_duty = base_duty
    elif direction_cmd == DOWN:
        left_dir = (REVERSE_IN1, REVERSE_IN2)
        right_dir = (REVERSE_IN1, REVERSE_IN2)
        left_duty = base_duty
        right_duty = base_duty

    set_left_dir(*left_dir)
    set_right_dir(*right_dir)

    left_pwm.ChangeDutyCycle(max(0.0, min(100.0, left_duty)))
    right_pwm.ChangeDutyCycle(max(0.0, min(100.0, right_duty)))

def stop_motors(left_pwm, right_pwm):
    set_left_dir(COAST_IN1, COAST_IN2)
    set_right_dir(COAST_IN1, COAST_IN2)
    left_pwm.ChangeDutyCycle(0.0)
    right_pwm.ChangeDutyCycle(0.0)

def display(frame):
    resized = cv2.resize(frame, (640, 480))
    cv2.imshow("Tracking", resized)

GPIO.setmode(GPIO.BOARD)
GPIO.setup([AIN1, AIN2, PWMA, BIN1, BIN2, PWMB], GPIO.OUT, initial=GPIO.LOW)
set_left_dir(COAST_IN1, COAST_IN2)
set_right_dir(COAST_IN1, COAST_IN2)

left_pwm = GPIO.PWM(PWMA, PWM_FREQ_HZ)
right_pwm = GPIO.PWM(PWMB, PWM_FREQ_HZ)
left_pwm.start(0.0)
right_pwm.start(0.0)

model = YOLO("./runs/pose/train/weights/best.engine")
obj_points = build_octagon_object_points(side_m=0.02)
dist_coeffs = np.zeros((4, 1), dtype=np.float32)

cap = cv2.VideoCapture(
    "nvarguscamerasrc ! "
    "video/x-raw(memory:NVMM), width=1920, height=1080, format=NV12, framerate=30/1 ! "
    "nvvidconv ! "
    "video/x-raw ! "
    "videoconvert ! "
    "video/x-raw, format=BGR ! "
    "appsink",
    cv2.CAP_GSTREAMER,
)

state = DriveState.SEARCH
stop_enter_time = None
speed_limit_until = 0.0
camera_matrix = None

try:
    while cap.isOpened():
        success, frame = cap.read()
        if not success:
            break

        if camera_matrix is None:
            h, w = frame.shape[:2]
            camera_matrix = build_camera_matrix()

        results = model.track(frame, persist=True, verbose=False)
        result = results[0]
        annotated_frame = result.plot()

        direction_cmd, speed_limit_seen = pick_direction_and_speedlimit(result)
        if speed_limit_seen:
            speed_limit_until = time.time() + SPEED_LIMIT_HOLD_S

        stop_distance_m = estimate_stop_distance_m(result, obj_points, camera_matrix, dist_coeffs)
        stop_in_range = stop_distance_m is not None and stop_distance_m <= STOP_DISTANCE_M

        now = time.time()
        speed_limited = now < speed_limit_until

        if state == DriveState.STOP_HOLD:
            stop_motors(left_pwm, right_pwm)
            if stop_enter_time is not None and (now - stop_enter_time) >= STOP_HOLD_S:
                state = DriveState.DRIVE_LIMITED if speed_limited else DriveState.DRIVE_NORMAL
                stop_enter_time = None
        else:
            if stop_in_range:
                state = DriveState.STOP_HOLD
                stop_enter_time = now
                stop_motors(left_pwm, right_pwm)
            elif direction_cmd is None:
                state = DriveState.SEARCH
                stop_motors(left_pwm, right_pwm)
            else:
                base_duty = LIMIT_DUTY if speed_limited else CRUISE_DUTY
                state = DriveState.DRIVE_LIMITED if speed_limited else DriveState.DRIVE_NORMAL
                apply_motion(direction_cmd, base_duty, left_pwm, right_pwm)

        if stop_distance_m is not None:
            cv2.putText(
                annotated_frame,
                f"STOP dist: {stop_distance_m:.2f} m",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2,
            )

        cv2.putText(
            annotated_frame,
            f"STATE: {state.name}",
            (20, 75),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2,
        )

        display(annotated_frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    stop_motors(left_pwm, right_pwm)
    left_pwm.stop()
    right_pwm.stop()
    GPIO.cleanup()
    cap.release()
    cv2.destroyAllWindows()