# A New Class of Asymptotically Optimal Sampling-Based Motion Planners

We introduce a new class of **asymptotically optimal sampling-based motion planners** based on **lazy bidirectional heuristic search**. The official source code is expected to be released between late March and early May 2027.

## Overview

The framework currently includes two asymptotically optimal planners:

- **Bidirectional Lazy Informed Trees (BLIT\*)**
- **Bidirectional Repaired Informed Trees (BRIT\*)**

Additional implementations, documentation, and experimental results will be added as the project develops.

Watch the video to see how [BLIT* and BRIT*](https://youtu.be/Get9rnM1YSk?si=YzBfPRGKCpogHZrz) grow their motion trees and find solutions.

For more details, please refer to our [paper](https://arxiv.org/abs/2612.18940).

## BLIT\* in This Repository

The BLIT\* implementation provided in this repository is an **optimized standalone version** of the planner.

Compared with the previous GitHub implementation and the OMPL core implementation, this version:

- uses our own optimized data structures, especially for Nearest Neighbor queries and child-detachment operations;
- improves computational efficiency and code organization;
- is intended to provide a clean reference implementation of BLIT\*.
- fixes some bugs.

A separate implementation designed for integration into the **OMPL core** will be released later.

<!-- ## Benchmark Preview: Hard MotionBenchMaker Instances -->
<!-- <img width="3048" height="750" alt="hard_cases_banner" src="https://github.com/user-attachments/assets/d20ec8e5-289b-49f9-97c0-b556d62e1a05" /> -->

<!-- Three challenging MotionBenchMaker instances selected for our evaluation: the 7-DOF Panda and 8-DOF Fetch reaching deep into shelf compartments, and the 14-DOF bimanual Baxter inserting both arms simultaneously. Green indicates the start configuration, red the goal configuration, and orange the end-effector path. -->
## Implementation and Attribution for kinodynamic and nonholonomic robotic systems

The C++ implementations of steering functions, including cost and time computations, for the following dynamical systems were independently developed by Yi Wang through translation, adaptation, and modification for the experimental evaluation and benchmarking in our Journal manuscript:

- 4D double-integrator model
- 10D linearized quadrotor model
- 3D Dubins model

These implementations are compatible with the Open Motion Planning Library (OMPL) and can be used for testing and benchmarking motion planning algorithms.

### Acknowledgments

**Double-Integrator and Quadrotor Models**

The C++ implementations are based on the original MATLAB code developed by Dr. Dongliang Chang:

[Accelerating Kinodynamic RRT* Through Dimensionality Reduction](https://github.com/dongliangCH/Accelerating-Kinodynamic-RRTstar-Through-Dimensionality-Reduction)

**3D Dubins Model**

The C++ implementation is based on Dubins3D.jl from the Computational Robotics Laboratory:

[Dubins3D.jl](https://github.com/comrob/Dubins3D.jl)

We gratefully acknowledge the original authors and developers for making their work publicly available.

### Usage and Citation

If you use or modify these implementations, please acknowledge the original authors, credit the C++ implementation work, and cite the relevant publications.


<--- cmake --build build -j4 && cmake --install build, cmake --build build-2.0 -j4 && cmake --build build-1.7 -j4 && cmake --build build-1.5 -j4
,./build-1.5/demo_VAMPMotionBenchmaker --problem-file hard_one_panda.json --robot panda --problem-name bookshelf_small --planner BLITstar --anytime 0 --timeout 1 --dt 0.05 --collision fcl --batch 100 --stop-first --selfgate --selfgate-margin 0.02-->


