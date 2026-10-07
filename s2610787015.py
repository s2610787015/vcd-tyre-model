# Table 2 coefficients for tyre formula -------------------------------
# I refreshed my knowledge of Python dictionaries using: https://www.youtube.com/watch?v=rpsYzPv1HiQ&list=PLXkQphO-Xogs&index=2

Fy_Coefficients = {
    "a1":-22.1,
    "a2":1011,
    "a3":1078,
    "a4":1.82,
    "a5":0.208,
    "a6":0.000,
    "a7":-0.354,
    "a8":0.707
}

Mz_Coefficients = {
    "a1":-2.72,
    "a2":-2.28,
    "a3":-1.86,
    "a4":-2.73,
    "a5":0.110,
    "a6":-0.070,
    "a7":0.643,
    "a8":-4.04
}

Fx_Coefficients = {
    "a1":-21.3,
    "a2":1144,
    "a3":49.6,
    "a4":226,
    "a5":0.069,
    "a6":-0.006,
    "a7":0.056,
    "a8":0.486
}

# Constants --------------------------------------------------------------

vehicle_mass = 1000
gravity = 9.81
C_Side_Force = 1.30
C_Brake_Force = 1.65

# Functions --------------------------------------------------------------
# I refreshed my knowledge of Python functions using: https://www.youtube.com/watch?v=89cGQjB5R4M&list=PLXkQphO-Xogs&index=1 

# Function for wheel load Fz
def cal_wheel_load(vehicle_mass, gravity):
    wheel_load = (vehicle_mass * gravity) / 4
    return wheel_load

wheel_load_N = cal_wheel_load(vehicle_mass, gravity)

wheel_load_kN = wheel_load_N / 1000 # Table 2 expects Fz in kN

# Function for peak factor D
def cal_peak_factor_D(wheel_load_kN, coefficients):
    peak_factor_D = (
    coefficients["a1"] * wheel_load_kN**2
    + coefficients["a2"] * wheel_load_kN
    )
    return peak_factor_D


D_Fy = cal_peak_factor_D(wheel_load_kN, Fy_Coefficients) # Stores the peak factor calculated with Fy coefficients
D_Fx = cal_peak_factor_D(wheel_load_kN, Fx_Coefficients) # Stores the peak factor calculated with Fx coefficients




