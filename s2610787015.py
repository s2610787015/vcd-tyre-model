# Libraries
import math



# Table 2 & 3 coefficients for tyre formula -------------------------------
# I refreshed my knowledge of Python dictionaries using: https://www.youtube.com/watch?v=rpsYzPv1HiQ&list=PLXkQphO-Xogs&index=2

Fy_Coefficients = {
    "a1":-22.1,
    "a2":1011,
    "a3":1078,
    "a4":1.82,
    "a5":0.208,
    "a6":0.000,
    "a7":-0.354,
    "a8":0.707,
    "a9":0.028,
    "a10":0.000,
    "a11":14.8,
    "a12":0.022,
    "a13":0.000
}

Mz_Coefficients = {
    "a1":-2.72,
    "a2":-2.28,
    "a3":-1.86,
    "a4":-2.73,
    "a5":0.110,
    "a6":-0.070,
    "a7":0.643,
    "a8":-4.04,
    "a9":0.015,
    "a10":-0.066,
    "a11":0.945,
    "a12":0.030,
    "a13":0.070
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
kappa = 10 # Have to change that later -> more than just one value!!!
camber_angle_gamma = 0 # in °, have to change that later -> more than just one value!!!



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
    coefficients["a1"] * wheel_load_kN **2
    + coefficients["a2"] * wheel_load_kN
    )
    return peak_factor_D


D_Fy = cal_peak_factor_D(wheel_load_kN, Fy_Coefficients) # Stores the peak factor calculated with Fy coefficients
D_Fx = cal_peak_factor_D(wheel_load_kN, Fx_Coefficients) # Stores the peak factor calculated with Fx coefficients

# Function for stiffness factor B (Fx)
def cal_stiffness_factor_B_Fx(wheel_load_kN, coefficients, C_Brake_Force, D_Fx):
    stiffness_factor_B_Fx = (
        (coefficients["a3"] * wheel_load_kN **2 + coefficients["a4"] * wheel_load_kN)
        / (C_Brake_Force * D_Fx * math.exp(coefficients["a5"] * wheel_load_kN))
    )
    return stiffness_factor_B_Fx

B_Fx = cal_stiffness_factor_B_Fx(wheel_load_kN, Fx_Coefficients, C_Brake_Force, D_Fx)

# Function for stiffness factor B (Fy)
def cal_stiffness_factor_B_Fy(wheel_load_kN, coefficients, C_Side_Force, D_Fy, camber_angle_gamma):
    stiffness_factor_B_Fy = (
        ((coefficients["a3"] * math.sin(coefficients["a4"] * math.atan(coefficients["a5"] * wheel_load_kN)))
        / (C_Side_Force * D_Fy)) * (1 - coefficients["a12"] * abs(camber_angle_gamma))
    )
    return stiffness_factor_B_Fy

B_Fy = cal_stiffness_factor_B_Fy(wheel_load_kN, Fy_Coefficients, C_Side_Force, D_Fy, camber_angle_gamma)

# Function for curvature factor E 
def cal_curvature_factor_E(wheel_load_kN, coefficients):
    curvature_factor_E = (
        coefficients["a6"] * wheel_load_kN **2 + coefficients["a7"] * wheel_load_kN
        + coefficients["a8"]
    )
    return curvature_factor_E

E_Fy = cal_curvature_factor_E(wheel_load_kN, Fy_Coefficients)
E_Fx = cal_curvature_factor_E(wheel_load_kN, Fx_Coefficients)

# Function for phi (Fx)
def cal_phi_Fx(kappa, E_Fx, B_Fx):
    phi_Fx = (
        (1 - E_Fx) * kappa + (E_Fx / B_Fx) * math.atan(B_Fx * kappa)
    )
    return phi_Fx

phi_Fx = cal_phi_Fx(kappa, E_Fx, B_Fx)

# Function for brake force Fx
def cal_brake_force_Fx(D_Fx, C_Brake_Force, B_Fx ,phi_Fx):
    brake_force_Fx = (
        D_Fx * math.sin(C_Brake_Force * math.atan(B_Fx * phi_Fx))
    )
    return brake_force_Fx

brake_force_Fx = cal_brake_force_Fx(D_Fx, C_Brake_Force, B_Fx ,phi_Fx)


print("Fx =", brake_force_Fx)





