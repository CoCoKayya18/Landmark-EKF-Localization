# Landmark-Based EKF Localization for a Simulated TurtleBot3

**Mobile Robotics | Probabilistic State Estimation | LiDAR | ROS & C++**

## Project Overview

This project presents a landmark-based localization system using an Extended Kalman Filter (EKF) to estimate the planar position and orientation of a TurtleBot3 mobile robot within a known environment.

The implemented system combines odometry-based motion prediction, LiDAR feature extraction, landmark association and probabilistic measurement correction. Localization performance is evaluated against simulator ground truth provided by Gazebo.

| Category | Details |
| --- | --- |
| Project Type | Academic Robotics Engineering Project |
| Technical Domain | Probabilistic Robotics, Mobile Robot Localization |
| Programming Languages | C++, Python |
| Robotics Framework | ROS 1 |
| Simulation Environment | Gazebo |
| Robot Platform | TurtleBot3 |
| State Estimation | Extended Kalman Filter (EKF) |
| Sensor Inputs | Odometry, 2D LiDAR |
| Feature Extraction | Harris Corner Detection, Geometric Scan Features |
| Data Association | Nearest-Neighbor Search |
| Supporting Libraries | Eigen, OpenCV, PCL |

## Technical Contributions

- Implementation of a planar Extended Kalman Filter in C++ using Eigen.
- Odometry-based motion prediction and covariance propagation.
- Occupancy map processing and landmark extraction using OpenCV.
- Geometric corner extraction from two-dimensional LiDAR scans.
- Spatial landmark association using PCL nearest-neighbor search.
- Range-bearing measurement modeling and probabilistic state correction.
- Integration of the localization pipeline into ROS and Gazebo.
- Development of Python-based trajectory evaluation and error analysis tools.

## Methodology

The localization pipeline combines motion prediction with environmental observations to estimate the robot pose within a previously known occupancy map.

### 1. Map Processing and Landmark Extraction

Environmental landmarks are extracted from the occupancy map through a sequence of image processing operations implemented using OpenCV.

The processing pipeline includes Gaussian smoothing, binary thresholding, Canny edge detection, contour extraction and Harris corner detection.

<p align="center">
  <img src="docs/assets/map_processing.png"
       width="95%"
       alt="Occupancy map processing and landmark extraction stages">
</p>

*Figure 1: Map processing stages and extraction of environmental landmark candidates.*

The detected corner features are converted from image coordinates into spatial map coordinates, providing reference landmarks for subsequent data association and measurement correction.

### 2. LiDAR Feature Extraction and Landmark Association

The TurtleBot3 provides two-dimensional LiDAR measurements describing the surrounding environment.

The implementation converts individual range measurements into Cartesian coordinates and analyzes the geometric relationship between adjacent scan points to identify potential corner features.

Observed features are transformed into the map coordinate system using ROS TF and associated with known landmarks through a PCL nearest-neighbor search.

Associations are accepted subject to a spatial distance threshold, reducing the inclusion of geometrically inconsistent correspondences.

### 3. Extended Kalman Filter Localization

The robot pose is represented by a three-dimensional state vector:

```text
    ⎡ x ⎤
μ = ⎢ y ⎥
    ⎣ θ ⎦
```

The state contains the planar position and heading, while a 3 × 3 covariance matrix represents the associated estimation uncertainty.

The localization process alternates between motion prediction and measurement correction.

#### Motion Prediction

Odometry measurements provide the linear and angular velocity inputs for the nonlinear motion model.

The predicted state and covariance follow the standard EKF formulation:

**μ̄ₜ = g(μₜ₋₁, uₜ)**

**Σ̄ₜ = GₜΣₜ₋₁Gₜᵀ + Rₜ**

Here, Gₜ represents the motion model Jacobian and Rₜ represents the process noise covariance in state space.

#### Measurement Model

Associated environmental landmarks provide range and bearing observations relative to the robot pose.

For a landmark with coordinates mₓ and mᵧ:

**Δx = mₓ − x**

**Δy = mᵧ − y**

**r = √(Δx² + Δy²)**

**φ = atan2(Δy, Δx) − θ**

The expected landmark observation is compared with the corresponding measured observation.

#### Measurement Correction

The Kalman gain determines the influence of the landmark observation on the predicted state.

**Kₜ = Σ̄ₜHₜᵀ(HₜΣ̄ₜHₜᵀ + Qₜ)⁻¹**

**μₜ = μ̄ₜ + Kₜ(zₜ − h(μ̄ₜ))**

**Σₜ = (I − KₜHₜ)Σ̄ₜ**

Here, Hₜ represents the measurement model Jacobian and Qₜ represents the measurement noise covariance.

These equations describe the standard theoretical EKF formulation underlying the localization approach. Implementation-specific limitations are discussed below.

## ROS and Simulation Integration

The localization system was integrated into a ROS 1 simulation environment using Gazebo and the TurtleBot3 mobile robot platform.

| Component | Function |
| --- | --- |
| Gazebo | Robot and environment simulation |
| TurtleBot3 | Mobile robot platform |
| ROS TF | Coordinate-frame transformations |
| Odometry | Motion prediction input |
| 2D LiDAR | Environmental observations |
| AMCL | Map-frame localization transform |
| Custom EKF | Landmark-based state estimation |
| Python Evaluation | Trajectory comparison and error analysis |

The custom localization node processes sensor measurements and publishes estimated poses, trajectories and diagnostic information.

The simulation also includes the ROS Navigation stack and Adaptive Monte Carlo Localization (AMCL). AMCL contributes to the map-frame transformation used during LiDAR scan alignment.

Consequently, the custom EKF operates within an integrated localization architecture rather than as an independent replacement for AMCL.

## Experimental Evaluation

Localization performance was evaluated by comparing estimated robot positions against Gazebo ground truth.

A Python-based evaluation tool generates trajectory comparisons, error distributions and temporal error diagnostics.

### Historical Simulation Results

The historical academic evaluation examined localization behavior during a loop trajectory within the simulated environment.

| Evaluation Metric | Reported Result |
| --- | ---: |
| Root Mean Square Error (RMSE) | 0.08196 m |
| Mean Absolute Error (MAE) | 0.05249 m |

The historical evaluation reported increasing positional error toward the end of the trajectory.

These results describe the integrated simulation configuration, including AMCL-assisted scan alignment.

### Trajectory Comparison

The repository additionally contains a shorter diagnostic experiment comparing the estimated robot trajectory against Gazebo ground truth.

<p align="center">
  <img src="docs/assets/trajectory_comparison_with_landmark.png"
       width="90%"
       alt="EKF estimated trajectory compared with Gazebo ground truth">
</p>

*Figure 2: Comparison of the EKF estimated trajectory, Gazebo ground truth and reference landmark.*

The estimated trajectory closely follows the simulator ground truth throughout the recorded diagnostic experiment.

### Error Distribution and Temporal Analysis

<table>
  <tr>
    <th width="50%">Position Error Distribution</th>
    <th width="50%">Position Error Over Time</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/error_histogram.png"
           width="100%"
           alt="Distribution of robot position estimation errors">
    </td>
    <td align="center">
      <img src="docs/assets/convergence_plot.png"
           width="100%"
           alt="Robot position estimation error over time">
    </td>
  </tr>
</table>

*Figure 3: Position error distribution and temporal error behavior during the shorter diagnostic experiment.*

The diagnostic plots show:

- A maximum observed positional error of approximately 0.0162 m.
- Most nonzero errors concentrated between approximately 0.009 m and 0.016 m.
- Repeated increases and decreases in positional error throughout the recorded experiment.

The temporal error behavior is consistent with accumulating prediction error followed by intermittent measurement corrections, although individual correction events were not independently verified.

The displayed plots originate from a separate experiment and do not correspond to the historical loop RMSE and MAE values reported above.

## Engineering Findings and Limitations

The project demonstrates the integration of probabilistic state estimation, environmental feature extraction, landmark association and ROS-based robot simulation.

The archived implementation has several limitations:

- AMCL contributes to the map-frame transformation used for LiDAR scan alignment.
- The correction implementation mixes map-frame scan coordinates with a robot-relative observation model.
- The independent contribution of the custom EKF was not isolated through a controlled baseline comparison.

Potential extensions include consistent coordinate-frame handling, independent EKF localization, statistical consistency evaluation using NIS and NEES, and controlled comparisons against odometry-only and AMCL localization.

## Repository Structure

| Path | Description |
| --- | --- |
| `src/kayyalakkakam/include/kayyalakkakam/` | EKF implementation, ROS robot adapter and navigation goal sender |
| `src/kayyalakkakam/src/code/main.cpp` | Localization system entry point |
| `src/kayyalakkakam/src/launch/` | Simulation and navigation configuration |
| `src/kayyalakkakam/src/map/` | Occupancy maps and map-processing artifacts |
| `src/kayyalakkakam/src/features/` | Environmental landmark data |
| `src/kayyalakkakam/src/scripts/` | Trajectory evaluation and visualization tools |
| `docs/assets/` | Experimental visualizations |

## Build and Execution

### Dependencies

- ROS 1 and Catkin
- Gazebo
- TurtleBot3 ROS packages
- ROS Navigation Stack
- C++ and Python
- Eigen
- OpenCV
- Point Cloud Library (PCL)

The original implementation uses a ROS Catkin workspace.

From the workspace root:

```bash
catkin_make
source devel/setup.bash
```

The original simulation launch configuration is located at:

```text
src/kayyalakkakam/src/launch/run_turtlebot3.launch
```

Trajectory evaluation is implemented in:

```text
src/kayyalakkakam/src/scripts/EvaluationAndPlotting.py
```

Reproducing the historical experiments requires a compatible ROS 1 and Gazebo environment. Environment-specific paths and package references may require adaptation.

## Academic Context

| Category | Details |
| --- | --- |
| Program | Robotics Engineering |
| Institution | UAS Technikum Wien |
| Location | Vienna, Austria |
| Project Type | Academic Robotics Engineering Project |
| Technical Areas | Probabilistic Robotics, Mobile Robot Localization, State Estimation, Sensor Fusion |

## References

[1] Thrun, S., Burgard, W., and Fox, D. (2005). *Probabilistic Robotics*. MIT Press.

[2] Harris, C., and Stephens, M. (1988). A Combined Corner and Edge Detector. *Proceedings of the Alvey Vision Conference*, 147–151.  
[Publication](https://doi.org/10.5244/C.2.23)

[3] ROS. Adaptive Monte Carlo Localization (AMCL).  
[Documentation](https://wiki.ros.org/amcl)

[4] ROBOTIS. TurtleBot3 Documentation.  
[TurtleBot3 e-Manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/)

[5] OpenCV. Harris Corner Detection.  
[Documentation](https://docs.opencv.org/4.x/dc/d0d/tutorial_py_features_harris.html)

[6] Point Cloud Library. KD-Tree Search.  
[Documentation](https://pointclouds.org/documentation/tutorials/kdtree_search.html)

## Acknowledgements

This project uses the following robotics and scientific computing frameworks:

- [ROS](https://www.ros.org/)
- [Gazebo](https://gazebosim.org/)
- [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3)
- [Eigen](https://eigen.tuxfamily.org/)
- [OpenCV](https://github.com/opencv/opencv)
- [Point Cloud Library](https://pointclouds.org/)

The robot adapter incorporates base code credited to Lucas Muster in the original implementation.

The navigation goal sender adapts the ROS Navigation [Sending Simple Goals](https://wiki.ros.org/navigation/Tutorials/SendingSimpleGoals) tutorial.

The experimental visualizations originate from the academic project.
