# u-turn-moving-sofa
Lower Bound for the U-Turn Moving Sofa Problem (Unit Pillar Width d = 1)

Author: Wojciech Wolak
Date: December 2026

1. Problem Formulation
In the classical Moving Sofa Problem (Moser, 1966) and the Ambidextrous Moving Sofa Problem (Romik, 2017), a rigid 2D shape of maximal area A must navigate a corridor of unit width 1.

Here, we introduce a natural unit-scale generalization: The U-Turn Moving Sofa Problem with Pillar Width d = 1. The corridor consists of two parallel unit-width arms connected by a unit-width bridge around a central rectangular pillar of width d = 1 (forming a U-shaped turn of 180 degrees with total outer width 3).

2. Methodology and Trajectory Optimization
Instead of straightening the shape along the middle bridge, we apply a continuous multi-harmonic trajectory ("double-apex" path) that guides a single rigid non-convex shape smoothly over the central pillar:

xc(theta) = 0.5 - 0.992 * cos(theta) + 0.162 * sin(2 * theta) - 0.012 * sin(4 * theta)
yc(theta) = -0.495 + 0.835 * sin(theta) - 0.038 * sin(3 * theta)

for theta from 0 to pi, with orientation angle phi(theta) = pi/2 - theta.

3. Numerical Verification and Result
Using a high-resolution grid carving simulation (1000 x 400 grid points) verified across 720 discrete angular steps with a strict safety clearance margin (eps = 0.001), we obtain a collision-free rigid shape with area:

A >= 2.04607

4. Open Questions
1. What is the exact supremum A_max for the unit-pillar U-turn corridor (d = 1)?
2. How does the optimal area A(d) behave as a continuous function of pillar width d > 0 between the tight hairpin (d = 0) and two independent right-angle turns (approaching Gerver's constant 2.2195)?
