# Autonomous Cone Navigation (Rosmaster)

An autonomous mobile robot navigation system built for the **Rosmaster** platform. It integrates **OpenCV** color detection, **IMU** attitude data, and **YDLidar TG30** distance sensing to locate colored cones in sequence (Orange → Yellow), avoid obstacles, and execute encircling maneuvers.

## 🛠️ Hardware & Software Stack
- **Platform:** Rosmaster Robot
- **Sensors:** YDLidar TG30, RGB Camera, Onboard IMU
- **Software:** Python 3, OpenCV, NumPy, `Rosmaster_Lib`

## ⚙️ System Architecture
1. **Perception:** HSV color thresholding with morphological filtering to detect and compute normalized horizontal cone offset (`norm_x`).
2. **State Machine:** Sequential transitions (`SEARCH_ORANGE` → `SEARCH_YELLOW` → `DONE`).
3. **Safety & Obstacle Avoidance:** Continuous distance threshold checks via LiDAR before commanding forward motion.
4. **Control:** Proportional steering toward detected targets followed by timed encircling maneuvers.

## 📂 Project Structure
```text
autonomous-cone-navigation-rosmaster/
├── README.md
├── requirements.txt
├── src/
│   └── cone_navigation.py
└── media/
    └── (Add robot photos or demo GIFs here)
```

## ▶️ How to Run
```bash
pip install -r requirements.txt
python3 src/cone_navigation.py
```
