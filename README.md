# Drone Altitude Control Simulation Using High-Order Recurrent Neural Networks (RHONNs)

## Problem Statement

An autonomously flying drone must accurately track a position reference assigned by the user. Several controllers are capable of ensuring flight stabilization; however, their performance may deteriorate in the presence of significant disturbances, such as wind gusts or variable payload weights, which can affect the execution of the planned mission.

An effective controller relies on an accurate mathematical model of the plant, since its equations govern the system dynamics. However, a drone subject to changing operating conditions exhibits time-varying dynamics. Therefore, this project proposes the use of a High-Order Recurrent Neural Network (RHONN), capable of identifying the drone's dynamics online and maintaining robust control under different disturbances (Antonio-Toledo et al., 2018).

## Methodology

The algorithm was implemented in C++. It incorporates the system's mathematical model and applies a neural network to predict the drone's behavior. In general terms, the model is expressed as follows (Mercado-Velázquez et al., 2025):

$ X_{i,k+1} = f_i{X_{i,k} + g_i{X_{i,k}u_{i,k}}} $
$E = mc^2$

Where:

- \(\chi_{i,k}\in\mathbb{R}^{n}\) is the current state vector representing the drone's position.
- \(u_{i,k}\in\mathbb{R}\) is the control action input.
- \(f_i(\cdot)\) and \(g_i(\cdot)\) are the drone functions approximated by the RHONNs.

To estimate the drone's current and future behavior, two neural networks were implemented as follows (Mercado-Velázquez et al., 2025):

\[
\hat{x}_{i,k+1}^{j}
=
W_{i,k}^{j}z_i^{j}(\chi_k,u_k)
+
(W_i^{j})^{T}\psi_i^{j}(\chi_{i,k},u_{i,k})
\]

Where:

- \(W_{i,k}^{j}\) represents the adaptive weights trained at the current time step.
- \((W_i^{j})^{T}\) is the transpose of \(W_i^{j}\).
- \(\psi_i^{j}\) is the vector of linear or nonlinear basis functions of the state and inputs at the given time step.
- \(\hat{x}_{i,k+1}^{j}\) is the predicted state component.
- \(\chi_k\) is the current state of the plant.

The Extended Kalman Filter (EKF) is used to update the synaptic weights, allowing the neurons to adapt as time progresses (Mercado-Velázquez et al., 2025). For each state component, the update equations are:

\[
K_{i,k}^{j}
=
P_{i,k}^{j}H_{i,k}^{j}
\left[
R_{i,k}^{j}
+
(H_{i,k}^{j})^{T}P_{i,k}^{j}H_{i,k}^{j}
\right]^{-1}
\]

\[
w_{i,k+1}^{j}
=
w_{i,k}^{j}
+
\eta_{i,k}^{j}K_{i,k}^{j}e_{i,k}^{j}
\]

\[
P_{i,k+1}^{j}
=
P_{i,k}^{j}
-
K_{i,k}^{j}H_{i,k}^{j}P_{i,k}^{j}
+
Q_{i,k}^{j}
\]

Where:

- \(\eta_{i,k}^{j}\) is the neural network learning rate.
- \(e_{i,k}^{j}\) is the prediction error, given by \(e_{i,k}^{j}=\chi_{i,k}^{j}-\hat{x}_{i,k}^{j}\).
- \(H_{i,k}^{j}=\dfrac{\partial \hat{x}_{i,k}^{j}}{\partial w_{i,k}^{j}}\) is the Jacobian with respect to the weights.
- \(P_{i,k}^{j}\) is the weight covariance matrix.
- \(Q_{i,k}^{j}\) and \(R_{i,k}^{j}\) are the process-noise and measurement-noise covariance matrices, respectively.

This approach was validated through simulation programs in ROS 2, integrated with the PX4 drone computing library in Software-In-The-Loop (SITL) mode and the Gazebo Harmonic simulator. Gazebo is the environment used to simulate unmanned aerial vehicles (UAVs) with ROS (Meyer et al., 2012). This architecture made it possible to reproduce the drone's takeoff and verify—through the periodic recording of synaptic weights, identification error, and estimated altitude—that the RHONN controller actively governs the vehicle's dynamics rather than relying on PX4's internal autopilot.

## General Conclusions

These neural networks make it possible to approximate the dynamics of a system with time-varying behavior while maintaining a low error rate. The algorithm adapts to the drone's behavior without imposing significant computational memory requirements, keeping costs low and reducing the time needed to build an extensive training dataset.

As a result, drone control becomes more effective because the system's behavior is characterized at every time step, regardless of the type of disturbance, provided it remains within the vehicle's physical limits. This makes it easier to apply a classical controller to compensate for the resulting imbalance.

## References

Antonio-Toledo, M. E., Sanchez, E. N., & Alanis, A. Y. (2018). Neural inverse optimal control applied to quadrotor UAV. In *2018 IEEE Latin American Conference on Computational Intelligence (LA-CCI)* (pp. 1–8). IEEE. https://doi.org/10.1109/LA-CCI.2018.8625204.

Mercado-Velázquez, A. J., Becerra, H. M., & Mercado-Ravell, D. A. (2025). Decentralized neural control for individual trajectory tracking in lower limb joints of a bipedal robot. In *2025 22nd International Conference on Electrical Engineering, Computing Science and Automatic Control (CCE)*. IEEE. https://doi.org/10.1109/CCE67728.2025.11271937.

Meyer, J., Sendobry, A., Kohlbrecher, S., Klingauf, U., & von Stryk, O. (2012). Comprehensive simulation of quadrotor UAVs using ROS and Gazebo. In *Simulation, Modeling, and Programming for Autonomous Robots (SIMPAR 2012)*, LNCS vol. 7628 (pp. 400–411). Springer. https://doi.org/10.1007/978-3-642-34327-8_36.
