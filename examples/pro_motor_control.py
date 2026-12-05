"""Pro Robotics Example — Calibrated Motors, Smooth Ramping, Safe Servo Limits & PID."""

import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from jimu import (
    FaultReport,
    JimuClient,
    MotorConfig,
    MotorController,
    PIDController,
    ServoConfig,
    ServoController,
)


def on_robot_fault(fault: FaultReport) -> None:
    print(f"[FAULT ALERT] category={fault.category} protections={fault.protections}")


async def main() -> None:
    async with JimuClient(on_fault=on_robot_fault) as client:
        await client.handshake()
        info = await client.get_board_info()
        print(f"FW={info.firmware_version} Batt={info.battery_voltage:.1f}V Servos={info.servos} Motors={info.motors}")

        # 1. Calibrated DC Motor Controller (compensate right wheel mirror + 5% drift)
        motors = MotorController(client, left_id=1, right_id=2)
        motors.configure(MotorConfig(motor_id=1, scale=1.0, max_speed=140))
        motors.configure(MotorConfig(motor_id=2, inverted=True, scale=0.95, max_speed=140))

        # Smooth acceleration ramp -> hold -> soft braking
        print("Ramping forward...")
        await motors.ramp_to({1: 110, 2: 110}, ramp_sec=0.8, easing="ease_in_out", continuous=True)
        await asyncio.sleep(1.5)
        await motors.stop(brake_ramp_sec=0.5)

        # 2. Safe Servo Controller (wire-safe Pan/Tilt limits + smooth trajectory)
        servos = ServoController(client)
        servos.configure(ServoConfig(servo_id=1, min_deg=-75, max_deg=75, trim_deg=0, name="pan"))
        servos.configure(ServoConfig(servo_id=2, min_deg=-45, max_deg=45, trim_deg=0, name="tilt"))

        print("Running smooth eased servo trajectory...")
        await servos.play_trajectory(
            [
                ({1: 0, 2: 0}, 0.5),
                ({1: 60, 2: 30}, 1.0),
                ({1: -60, 2: -20}, 1.2),
                ({1: 0, 2: 0}, 0.8),
            ],
            easing="smoothstep",
        )
        await servos.stop_all()

        # 3. Example PID loop setup (e.g., hold 30 cm distance using Ultrasonic sensor)
        pid = PIDController(kp=3.5, ki=0.2, kd=0.4, setpoint=30.0, output_limits=(-120, 120))
        print(f"PID ready (target={pid.setpoint} cm).")


if __name__ == "__main__":
    asyncio.run(main())
