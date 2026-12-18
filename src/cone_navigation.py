"""
Autonomous Cone Navigation for Rosmaster Robot
Uses Rosmaster_Lib, OpenCV (color detection), IMU yaw data, and YDLidar TG30
to locate colored cones in sequence (orange -> yellow), avoid obstacles, and perform encircling maneuvers.
"""

import time
import math
import cv2
import numpy as np

try:
    from Rosmaster_Lib import Rosmaster
except ImportError:
    Rosmaster = None


class AutonomousConeNavigator:
    def __init__(self, car_type=1, com="/dev/myserial"):
        self.bot = Rosmaster(car_type=car_type, com=com) if Rosmaster else None
        self.state = "SEARCH_ORANGE"
        self.initial_yaw = 12.45  # Reference IMU yaw in degrees
        self.safe_distance_m = 0.45
        self.max_speed = 0.35
        self.turn_speed = 0.6

        # HSV color ranges for orange and yellow cones (adjust under your lighting)
        self.color_ranges = {
            "orange": (np.array([5, 120, 100]), np.array([20, 255, 255])),
            "yellow": (np.array([22, 120, 100]), np.array([35, 255, 255])),
        }

    def start(self):
        if self.bot:
            self.bot.create_receive_threading()
            self.initial_yaw = self.bot.get_imu_attitude_data()[2]
        print(f"[INFO] Initialized. Initial Yaw: {self.initial_yaw:.2f} deg")

    def detect_cone(self, frame, color_name):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower, upper = self.color_ranges[color_name]
        mask = cv2.inRange(hsv, lower, upper)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, 0

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < 500:
            return None, 0

        x, y, w, h = cv2.boundingRect(largest)
        cx = x + w / 2.0
        norm_x = (cx - frame.shape[1] / 2.0) / (frame.shape[1] / 2.0)  # [-1.0, 1.0]
        return norm_x, area

    def get_obstacle_distance(self):
        # Replace with live YDLidar TG30 scan processing
        return 0.52

    def set_velocity(self, vx, vy, vz):
        if self.bot:
            self.bot.set_car_motion(vx, vy, vz)

    def encircle_cone(self, duration=4.0):
        print(f"[INFO] Starting encircling maneuver for {duration:.1f}s...")
        start_time = time.time()
        while time.time() - start_time < duration:
            self.set_velocity(0.20, 0.0, 0.75)
            time.sleep(0.05)
        self.set_velocity(0.0, 0.0, 0.0)

    def run_step(self, frame):
        dist = self.get_obstacle_distance()
        target_color = "orange" if self.state == "SEARCH_ORANGE" else "yellow"
        norm_x, area = self.detect_cone(frame, target_color)

        if dist < self.safe_distance_m:
            print(f"[WARN] Obstacle detected at {dist:.2f}m. Avoiding...")
            self.set_velocity(0.0, 0.0, self.turn_speed)
            return

        if norm_x is None:
            print(f"[INFO] Searching for {target_color} cone...")
            self.set_velocity(0.0, 0.0, 0.4)
        else:
            print(f"[INFO] Detected {target_color} cone | norm_x: {norm_x:.2f} | area: {area:.0f}")
            steering = -0.8 * norm_x
            if area > 18000:
                self.encircle_cone()
                if self.state == "SEARCH_ORANGE":
                    self.state = "SEARCH_YELLOW"
                else:
                    self.state = "DONE"
            else:
                self.set_velocity(self.max_speed, 0.0, steering)

    def stop(self):
        self.set_velocity(0.0, 0.0, 0.0)
        print("[INFO] Robot stopped safely.")


if __name__ == "__main__":
    nav = AutonomousConeNavigator()
    nav.start()
    cap = cv2.VideoCapture(0)

    try:
        while nav.state != "DONE":
            ret, frame = cap.read()
            if not ret:
                break
            nav.run_step(frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        nav.stop()
        cap.release()
        cv2.destroyAllWindows()
