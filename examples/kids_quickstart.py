"""Kid-Friendly Quick Start — Drive your JIMU robot in 10 lines of plain Python!"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from jimu import JimuRobot

with JimuRobot() as bot:
    print(f"Connected! Battery: {bot.battery_voltage():.1f}V")

    bot.eyes_color("cyan")          # Light up ultrasonic/eye LEDs
    bot.center_servos()             # Center arm/turret to 0°
    bot.forward(speed=70, seconds=1.2)
    bot.turn_right(speed=65, seconds=0.6)
    bot.servo(1, angle=45, speed="slow")
    bot.servo(1, angle=0, speed="fast")

    dist = bot.distance_cm()
    if dist is not None:
        print(f"Obstacle distance: {dist:.1f} cm")

    bot.eyes_color("green")
    bot.stop()
