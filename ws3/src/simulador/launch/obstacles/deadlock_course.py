# Curso de obstáculos usado por single_robot_pva_deadlock.launch.py.
# Cada obstáculo referencia un modelo .sdf fijo en models/obstacles/
# y solo define dónde colocarlo.
#
# Cada tupla: (nombre, archivo_sdf, x, y, yaw)

OBSTACLES = [
    ('wall_0', 'wall_obstacle.sdf', 1.0, 2.0, 0.0),
]
