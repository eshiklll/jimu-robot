"""Play a simple melody (Imperial March) using JIMU servo motor whine speeds."""

import asyncio

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from jimu import JimuClient

# Map note names to servo wheel-mode speeds (higher speed = higher pitch)
NOTE_SPEED = {
    "REST": 0,
    "Eb4": 260,
    "G4": 360,
    "Bb4": 450,
    "C5": 520,
    "D5": 600,
    "Eb5": 660,
    "F#4": 330,
    "G5": 860,
}

# (note, duration_sec) — Imperial March opening phrase
MELODY = [
    ("G4", 0.42),
    ("G4", 0.42),
    ("G4", 0.42),
    ("Eb4", 0.30),
    ("Bb4", 0.14),
    ("G4", 0.42),
    ("Eb4", 0.30),
    ("Bb4", 0.14),
    ("G4", 0.75),
    ("REST", 0.25),
    ("D5", 0.42),
    ("D5", 0.42),
    ("D5", 0.42),
    ("Eb5", 0.30),
    ("Bb4", 0.14),
    ("F#4", 0.42),
    ("Eb4", 0.30),
    ("Bb4", 0.14),
    ("G4", 0.75),
]


async def main() -> None:
    servos = [1, 2]
    async with JimuClient() as bot:
        print(f"Connected to {bot.address} — playing Imperial March on servos {servos}!")
        for note, dur in MELODY:
            speed = NOTE_SPEED[note]
            if speed == 0:
                await bot.rotate_servos(servos, 0)
                await asyncio.sleep(dur)
            else:
                await bot.rotate_servos(servos, speed)
                await asyncio.sleep(max(0.05, dur - 0.05))
                # Short staccato gap between notes
                await bot.rotate_servos(servos, 0)
                await asyncio.sleep(0.05)

        await bot.stop_servos()
        print("Done!")


if __name__ == "__main__":
    asyncio.run(main())
