# vcd-tyre-model

Name: Samuel Christian Grüblbauer
Student ID: s2610787015


Description:
This program calculates longitudinal brake force Fx
and lateral side force Fy using the Magic Formula tyre
model and plots both forces over longitudinal slip.

The forces are calculated using the coefficients provided in 
the assignment and plotted over longitudinal slip κ from 0 % 
to 100 %.

Plot:
The plot is generated using the default parameters:
Slip angle α = 2 °
Vehicle mass = 1500 kg

The lateral force Fy appears as a horizontal line in the plot.
This is expected because, according to the provided Magic Formula
equations, Fy depends only on the slip angle aplha. As alpha is kept
constant during the simulation and kappa does not appear in the Fy
equation, Fy remains constant while Fx changes with kappa.


Call statements - Example Usage:
python s2610787015.py
python s2610787015.py --slip 5
python s2610787015.py --weight 1800
python s2610787015.py --slip 5 --weight 1800 --mu 0.2


Reference:
Bakker, E., Nyborg, L., & Pacejka, H. B. (1987). Tyre Modelling 
for Use in Vehicle Dynamics Studies. SAE Transactions, 96(2),
190-204. Published by SAE International. Retrieved from: 
https://www.jstor.org/stable/44470677
