from controller import create_controller

from botlab import Simulation

sim = Simulation.from_project()
sim.run(create_controller(sim))
