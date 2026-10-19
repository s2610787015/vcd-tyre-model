# Libraries

import math
import numpy as np                               # Refreshed knowledge of numby using: https://www.youtube.com/watch?v=vRRifcvGCkA
import matplotlib.pyplot as plt                  # Lecture materials from PRO2 (Bachelor’s degree)
from scipy import constants                      # Refreshed knowledge of numby using: https://www.youtube.com/watch?v=5KdA33S5-pk
import argparse                                  # Lets a user change parameters without editing the Python code!


# Parser-----

#----
# copy code: https://www.youtube.com/watch?v=88pl8TuuKz0

# setup argument parser
parser = argparse.ArgumentParser(
    description="Tyre modelling according to Bakker et al. (1987)"
)

# command line argument for slip angle aplha in degree
parser.add_argument(
    "--slip",
    type=float,                                    # Converts the text to a floating-point number.
    default=2,                                     # If the user doesn't specify anything
    help="Slip angle alpha in degree"
)

# command line argument for vehicle mass in kh
parser.add_argument(
    "--weight",
    type=float,
    default=1500,
    help="Vehicle mass in kg"
)

# command line argument for friction coefficient mu
parser.add_argument(
    "--mu",
    type=float,
    default=0.2,
    help="Friction coefficient"
)

args = parser.parse_args()                           # Reads and stores command line arguments
# end code
#----



# Table 2 & 3 coefficients for tyre formula-----
# Refreshed knowledge of Python dictionaries using: https://www.youtube.com/watch?v=rpsYzPv1HiQ&list=PLXkQphO-Xogs&index=2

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



# Global variables-----

vehicle_mass = args.weight
gravity = constants.g
C_Side_Force = 1.30
C_Brake_Force = 1.65
kappa_values = np.arange(0, 101, 1)                             # (start, stop, step) -> create all κ values in % (0 - 100%)
camber_angle_gamma = 0
slip_angle_alpha = args.slip
mu = args.mu


Fx_values = []                                                  # Create an empty list to plot Fx
Fy_values = []                                                  # Create an empty list to plot Fy


# Functions-----
# I refreshed my knowledge of Python functions using: https://www.youtube.com/watch?v=89cGQjB5R4M&list=PLXkQphO-Xogs&index=1 

# Function for wheel load Fz
def cal_wheel_load(vehicle_mass, gravity):
    wheel_load = (vehicle_mass * gravity) / 4
    return wheel_load

wheel_load_N = cal_wheel_load(vehicle_mass, gravity)

wheel_load_kN = wheel_load_N / 1000                              # Table 2 expects Fz in kN

# Function for peak factor D
def cal_peak_factor_D(wheel_load_kN, coefficients):
    peak_factor_D = (
    coefficients["a1"] * wheel_load_kN **2
    + coefficients["a2"] * wheel_load_kN
    )
    return peak_factor_D


D_Fy = cal_peak_factor_D(wheel_load_kN, Fy_Coefficients)         # Stores the peak factor calculated with Fy coefficients
D_Fx = cal_peak_factor_D(wheel_load_kN, Fx_Coefficients)         # Stores the peak factor calculated with Fx coefficients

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


# Function for brake force Fx
def cal_brake_force_Fx(D_Fx, C_Brake_Force, B_Fx ,phi_Fx):
    brake_force_Fx = (
        D_Fx * math.sin(C_Brake_Force * math.atan(B_Fx * phi_Fx))
    )
    return brake_force_Fx


# Function for horizontal shift delta Sh
def cal_delta_sh(coefficients, camber_angle_gamma):
    delta_sh = (
        coefficients["a9"] * camber_angle_gamma
    )
    return delta_sh

delta_sh = cal_delta_sh(Fy_Coefficients, camber_angle_gamma)

# Function for vertical shift delta Sv
def cal_delta_sv(coefficients, wheel_load_kN, camber_angle_gamma):
    delta_sv = (
        (coefficients["a10"] * wheel_load_kN**2 + coefficients["a11"] * wheel_load_kN)
        * camber_angle_gamma
    )
    return delta_sv

delta_sv = cal_delta_sv(Fy_Coefficients, wheel_load_kN, camber_angle_gamma)

# Function for phi (Fy)
def cal_phi_Fy(E_Fy, slip_angle_alpha, delta_sh, B_Fy):
    phi_Fy = (
        (1 - E_Fy) * (slip_angle_alpha + delta_sh)
        + (E_Fy / B_Fy) * math.atan(B_Fy * (slip_angle_alpha + delta_sh))
    )
    return phi_Fy

phi_Fy = cal_phi_Fy(E_Fy, slip_angle_alpha, delta_sh, B_Fy)

# Function for side force Fy
def cal_side_force_Fy(D_Fy, C_Side_Force, B_Fy, phi_Fy, delta_sv):
    side_force_Fy = (
        D_Fy * math.sin(C_Side_Force * math.atan(B_Fy * phi_Fy)) + delta_sv
    )
    return side_force_Fy

side_force_Fy = cal_side_force_Fy(D_Fy, C_Side_Force, B_Fy, phi_Fy, delta_sv)


for kappa in kappa_values:
    phi_Fx = cal_phi_Fx(kappa, E_Fx, B_Fx) # Calculate phi_Fx
    brake_force_Fx = cal_brake_force_Fx(D_Fx, C_Brake_Force, B_Fx, phi_Fx) # Calculate Fx
    
    #print(f"kappa = {kappa}, Fx = {brake_force_Fx:.2f}")

    Fx_values.append(brake_force_Fx)                                       # Store Fx value in the list
    Fy_values.append(side_force_Fy)                                        # Store Fy value in the list


# matplotlib-----

#----
# copy code
# source: Lecture materials from PRO2 (Bachelor’s degree)
plt.plot(kappa_values, Fx_values, label="Fx")                              # Draws the Fx curve with a legend label
plt.plot(kappa_values, Fy_values, label="Fy")                              # Draws the Fy curve with a legend label

plt.xlabel("Longitudinal Slip Kappa in %")
plt.ylabel("Force in N")

plt.grid(True)                                                             # Helps to read values from the plot
plt.legend()                                                               # Creates a box with legend

plt.show()
# end code
#----






