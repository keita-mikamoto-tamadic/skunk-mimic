"""Spawn the flywheel robot standing on the floor in Isaac Sim and keep it running (sim_base.SimApp).

It falls over (the wheel is torque driven): this is to check the model and its contacts. Usage: flywheel_sim.md「スクリプト」.
"""

from sim_base import SimApp

from flywheel_sim.robots import FLYWHEEL_CFG


class FlywheelSimApp(SimApp):
    description = "View the flywheel robot."
    camera = ((0.35, 0.35, 0.2), (0.0, 0.0, 0.06))

    def robot_cfg(self):
        return FLYWHEEL_CFG


if __name__ == "__main__":
    FlywheelSimApp().run()
