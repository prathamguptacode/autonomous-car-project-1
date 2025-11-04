# autonomous_drive.py
import cv2
import numpy as np
import RPi.GPIO as GPIO
import time

# --- Motor Driver Pins (example for TB6612FNG) ---
# Left Motor Driver
AIN1 = 17
AIN2 = 27
PWMA = 22

# Right Motor Driver
BIN1 = 23
BIN2 = 24
PWMB = 25

GPIO.setmode(GPIO.BCM)
for pin in [AIN1, AIN2, PWMA, BIN1, BIN2, PWMB]:
    GPIO.setup(pin, GPIO.OUT)

# PWM setup
pwm_left = GPIO.PWM(PWMA, 100)
pwm_right = GPIO.PWM(PWMB, 100)
pwm_left.start(0)
pwm_right.start(0)

def set_motor_speed(left_speed, right_speed):
    """Set motor speeds (-100 to 100)."""
    # Left
    if left_speed > 0:
        GPIO.output(AIN1, GPIO.HIGH)
        GPIO.output(AIN2, GPIO.LOW)
    else:
        GPIO.output(AIN1, GPIO.LOW)
        GPIO.output(AIN2, GPIO.HIGH)
    pwm_left.ChangeDutyCycle(abs(left_speed))

    # Right
    if right_speed > 0:
        GPIO.output(BIN1, GPIO.HIGH)
        GPIO.output(BIN2, GPIO.LOW)
    else:
        GPIO.output(BIN1, GPIO.LOW)
        GPIO.output(BIN2, GPIO.HIGH)
    pwm_right.ChangeDutyCycle(abs(right_speed))

# --- Camera Initialization ---
cap = cv2.VideoCapture(0)
time.sleep(2)

# --- PID control setup ---
Kp = 0.4
Kd = 0.2
previous_error = 0

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        # Resize and preprocess
        frame = cv2.resize(frame, (320, 240))
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blur, 50, 150)

        # Focus on lower half (road area)
        roi = edges[120:240, :]

        # Find line centroid
        M = cv2.moments(roi)
        if M['m00'] != 0:
            cx = int(M['m10']/M['m00'])
            cy = int(M['m01']/M['m00'])
        else:
            cx, cy = 160, 120  # default to center

        # PID control
        error = cx - 160  # image center = 160
        derivative = error - previous_error
        control = Kp*error + Kd*derivative
        previous_error = error

        base_speed = 40
        left_speed = base_speed - control
        right_speed = base_speed + control

        # Limit speed range
        left_speed = max(min(left_speed, 100), -100)
        right_speed = max(min(right_speed, 100), -100)

        set_motor_speed(left_speed, right_speed)

        # Debug view (optional)
        cv2.line(frame, (cx, 120), (160, 120), (0, 255, 0), 2)
        cv2.imshow("Camera", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

except KeyboardInterrupt:
    pass

finally:
    cap.release()
    cv2.destroyAllWindows()
    pwm_left.stop()
    pwm_right.stop()
    GPIO.cleanup()
