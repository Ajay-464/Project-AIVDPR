import time
from adafruit_servokit import ServoKit

CHANNEL = 1  # Shoulder (60 kg servo)

# Start conservative (1000-2000 us) before trying wider 500-2500 us
MIN_PW = 1000
MAX_PW = 2000

kit = ServoKit(channels=16)
kit.servo[CHANNEL].set_pulse_width_range(MIN_PW, MAX_PW)


def release():
    kit.servo[CHANNEL].angle = None


def move_step_sweep(step_deg=5, delay=0.05):
    print("1) Smooth sweep: -90 -> +90 -> 0 (mapped to 0 -> 180 -> 90)")
    kit.servo[CHANNEL].angle = 0
    time.sleep(1.0)

    for deg in range(0, 181, step_deg):
        kit.servo[CHANNEL].angle = deg
        time.sleep(delay)

    time.sleep(0.6)
    kit.servo[CHANNEL].angle = 90
    time.sleep(1.2)


def move_direct_jumps():
    print("2) Direct jump test: 90 -> 30 -> 150 -> 90 (checks raw motor speed)")
    for target in (30, 150, 90):
        print(f"   Jumping to {target}°")
        kit.servo[CHANNEL].angle = target
        time.sleep(1.5)


try:
    print(f"Testing ONLY Channel {CHANNEL} (60 kg servo)...")
    move_step_sweep(step_deg=5, delay=0.05)
    move_direct_jumps()
    print("Done. Holding 90° for 2s, then releasing PWM...")
    time.sleep(2.0)

except KeyboardInterrupt:
    print("\nStopped by user.")
finally:
    release()
    print("Channel 1 PWM released.")
