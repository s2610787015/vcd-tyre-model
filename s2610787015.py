"""
Tyre Modelling for Use in Vehicle Dynamics Studies according
to Bakker, Nyborg and Pacejka (1987).

This program calculates longitudinal brake force Fx
and lateral side force Fy using the Magic Formula tyre
model and plots both forces over longitudinal slip.

Bakker, E., Nyborg, L., & Pacejka, H. B. (1987). Tyre Modelling 
for Use in Vehicle Dynamics Studies. SAE Transactions, 96(2),
190-204. Published by SAE International. Retrieved from: 
https://www.jstor.org/stable/44470677
"""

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

# command line argument for vehicle mass in kg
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

FY_COEFFICIENTS = {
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

MZ_COEFFICIENTS = {                                   # Included for completeness according to Tables 2 and 3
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

FX_COEFFICIENTS = {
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
c_side_force = 1.30
c_brake_force = 1.65
kappa_values = np.arange(0, 101, 1)                             # (start, stop, step) -> create all κ values in % (0 - 100%)
camber_angle_gamma = 0
slip_angle_alpha = args.slip
mu = args.mu                                                    # Required assignment parameter
    
fx_values = []                                                  # Create an empty list to plot Fx
fy_values = []                                                  # Create an empty list to plot Fy


# Functions-----
# I refreshed my knowledge of Python functions using: https://www.youtube.com/watch?v=89cGQjB5R4M&list=PLXkQphO-Xogs&index=1 

# Function for wheel load Fz
def calc_wheel_load(vehicle_mass, gravity):
    """Calculate wheel load for one wheel."""
    wheel_load = (vehicle_mass * gravity) / 4
    return wheel_load

wheel_load_n = calc_wheel_load(vehicle_mass, gravity)

wheel_load_kn = wheel_load_n / 1000                              # Table 2 expects Fz in kN

# Function for peak factor D
def calc_peak_factor_d(wheel_load_kn, coefficients):
    """Calculate peak factor D of the Magic Formula."""
    peak_factor_d = (
    coefficients["a1"] * wheel_load_kn **2
    + coefficients["a2"] * wheel_load_kn
    )
    return peak_factor_d


d_fy = calc_peak_factor_d(wheel_load_kn, FY_COEFFICIENTS)         # Stores the peak factor calculated with Fy coefficients
d_fx = calc_peak_factor_d(wheel_load_kn, FX_COEFFICIENTS)         # Stores the peak factor calculated with Fx coefficients

# Function for stiffness factor B (Fx)
def calc_stiffness_factor_b_fx(wheel_load_kn, coefficients, c_brake_force, d_fx):
    """Calculate stiffness factor B for longitudinal force Fx."""
    stiffness_factor_b_fx = (
        (coefficients["a3"] * wheel_load_kn **2 + coefficients["a4"] * wheel_load_kn)
        / (c_brake_force * d_fx * math.exp(coefficients["a5"] * wheel_load_kn))
    )
    return stiffness_factor_b_fx

b_fx = calc_stiffness_factor_b_fx(wheel_load_kn, FX_COEFFICIENTS, c_brake_force, d_fx)

# Function for stiffness factor B (Fy)
def calc_stiffness_factor_b_fy(wheel_load_kn, coefficients, c_side_force, d_fy, camber_angle_gamma):
    """Calculate stiffness factor B for lateral force Fy."""
    stiffness_factor_b_fy = (
        ((coefficients["a3"] * math.sin(coefficients["a4"] * math.atan(coefficients["a5"] * wheel_load_kn)))
        / (c_side_force * d_fy)) * (1 - coefficients["a12"] * abs(camber_angle_gamma))
    )
    return stiffness_factor_b_fy

b_fy = calc_stiffness_factor_b_fy(wheel_load_kn, FY_COEFFICIENTS, c_side_force, d_fy, camber_angle_gamma)

# Function for curvature factor E 
def calc_curvature_factor_e(wheel_load_kn, coefficients):
    """Calculate curvature factor E of the Magic Formula."""
    curvature_factor_e = (
        coefficients["a6"] * wheel_load_kn **2 + coefficients["a7"] * wheel_load_kn
        + coefficients["a8"]
    )
    return curvature_factor_e

e_fy = calc_curvature_factor_e(wheel_load_kn, FY_COEFFICIENTS)
e_fx = calc_curvature_factor_e(wheel_load_kn, FX_COEFFICIENTS)

# Function for phi (Fx)
def calc_phi_fx(kappa, e_fx, b_fx):
    """Calculate phi for brake force Fx."""
    phi_fx = (
        (1 - e_fx) * kappa + (e_fx / b_fx) * math.atan(b_fx * kappa)
    )
    return phi_fx


# Function for brake force Fx
def calc_brake_force_fx(d_fx, c_brake_force, b_fx ,phi_fx):
    """Calculate longitudinal brake force Fx."""
    brake_force_fx = (
        d_fx * math.sin(c_brake_force * math.atan(b_fx * phi_fx))
    )
    return brake_force_fx


# Function for horizontal shift delta Sh
def calc_delta_sh(coefficients, camber_angle_gamma):
    """Calculate horizontal shift delta Sh."""
    delta_sh = (
        coefficients["a9"] * camber_angle_gamma
    )
    return delta_sh

delta_sh = calc_delta_sh(FY_COEFFICIENTS, camber_angle_gamma)

# Function for vertical shift delta Sv
def calc_delta_sv(coefficients, wheel_load_kn, camber_angle_gamma):
    """Calculate vertical shift delta Sv."""
    delta_sv = (
        (coefficients["a10"] * wheel_load_kn**2 + coefficients["a11"] * wheel_load_kn)
        * camber_angle_gamma
    )
    return delta_sv

delta_sv = calc_delta_sv(FY_COEFFICIENTS, wheel_load_kn, camber_angle_gamma)

# Function for phi (Fy)
def calc_phi_fy(e_fy, slip_angle_alpha, delta_sh, b_fy):
     """Calculate phi for side force Fy."""
     phi_fy = (
        (1 - e_fy) * (slip_angle_alpha + delta_sh)
        + (e_fy / b_fy) * math.atan(b_fy * (slip_angle_alpha + delta_sh))
        )
     return phi_fy

phi_fy = calc_phi_fy(e_fy, slip_angle_alpha, delta_sh, b_fy)

# Function for side force Fy
def calc_side_force_fy(d_fy, c_side_force, b_fy, phi_fy, delta_sv):
    """Calculate lateral side force Fy."""
    side_force_fy = (
        d_fy * math.sin(c_side_force * math.atan(b_fy * phi_fy)) + delta_sv
    )
    return side_force_fy

side_force_fy = calc_side_force_fy(d_fy, c_side_force, b_fy, phi_fy, delta_sv)


for kappa in kappa_values:
    phi_fx = calc_phi_fx(kappa, e_fx, b_fx) # Calculate phi_Fx
    brake_force_fx = calc_brake_force_fx(d_fx, c_brake_force, b_fx, phi_fx) # Calculate Fx
    
    #print(f"kappa = {kappa}, Fx = {brake_force_Fx:.2f}")

    fx_values.append(brake_force_fx)                                       # Store Fx value in the list
    fy_values.append(side_force_fy)                                        # Store Fy value in the list


# matplotlib-----

#----
# copy code
# source: Lecture materials from PRO2 (Bachelor’s degree)
plt.plot(kappa_values, fx_values, label="Fx")                              # Draws the Fx curve with a legend label
plt.plot(kappa_values, fy_values, label="Fy")                              # Draws the Fy curve with a legend label

plt.xlabel("Longitudinal Slip (Kappa) in %")
plt.ylabel("Force in N")

plt.grid(True)                                                             # Helps to read values from the plot
plt.legend()                                                               # Creates a box with legend

plt.savefig("force_plot.png", dpi=300)
plt.show()
# end code
#----






