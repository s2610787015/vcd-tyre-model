# Constants
vehicle_mass = 1000

def cal_wheel_load(vehicle_mass):
    gravity = 9.81 # Change that later!!!
    wheel_load = (vehicle_mass * gravity) / 4
    return wheel_load

wheel_load = cal_wheel_load(vehicle_mass)

print(wheel_load)
