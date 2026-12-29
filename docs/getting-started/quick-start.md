---
description: Steps to print and evaluate the HiveBoard benchmark, collect learning data, or run the tasks in simulation.
---

# Getting started

Build and evaluate the printed board, or load the articulated models in a simulator.

## Build the physical benchmark

1. Review the [printing requirements](/hardware/printing).
2. Print one base cell and one attachment to check the press fit.
3. Print and [assemble the full benchmark](/hardware/assembly).
4. Read [How to perform each task](/benchmark/tasks) for all 13 conditions, including both ball-valve configurations.
5. Follow the [evaluation protocol](/benchmark/protocol).
6. Record five trials per condition with the [Evaluation Runner](/benchmark/evaluation-runner) or [CSV or XLSX template](/benchmark/logging).

## Evaluate an existing board

1. Check every attachment for damage, free motion, and secure seating.
2. Fix the base to a rigid surface and document its orientation.
3. Open [How to perform each task](/benchmark/tasks) and check the initial state, required actions, success criterion, timeout, and reset for each mechanism.
4. Complete familiarization before recording.
5. Run five recorded trials for all 13 conditions. Record every trial with an external camera.
6. Check the trial entries and include the setup photograph, platform description, and recordings with the results.

Go directly to the [evaluation protocol](/benchmark/protocol).

## Collect learning data

Use [DataHive](/guides/datahive) to collect robot states, commands, camera recordings, and task annotations. Configure and validate the recording setup before collection. We encourage labs to record these data during benchmark evaluations; follow the [combined workflow](/guides/datahive#collect-during-a-benchmark-evaluation) to link episodes to the scored trials.

For a dataset contribution, there is no fixed episode count or requirement to cover all conditions. Read the [learning-dataset call](/contribute/evaluations) and contact the organizers before collection.

## Work in simulation

- **Articulated assets:** use the URDF or USD files from the main repository in your own simulator or robotics stack.
- **Isaac Lab environments:** follow the [installation and task reference](/simulation/isaac-lab) to run Spot, Franka FR3, and ANYmal tasks with Newton. The current setup uses Python 3.12 and generated USD assets.
- **ManiSkill environments:** use the [`maniskill-hiveboard`](https://github.com/hiveboard-bench/maniskill-hiveboard) repository to run all 13 conditions with the Franka FR3.
- **Simulation data and policies:** use [Simulation workflows](/simulation/workflows) to edit command sequences, record episodes, and train or evaluate policies.

Read [Simulation assets](/simulation/assets) before selecting the implementation. The physical and simulation parameters should be reported separately because friction, contact, and press-fit behavior vary between printed instances.

## Minimum reporting package

A physical benchmark result should identify:

- the HiveBoard release or commit;
- printer, material, and any post-processing;
- board mounting orientation;
- robot and end-effector;
- control interface or policy;
- the completed trial log; and
- any broken, replaced, or reseated parts.

Include `setup.jpg` and all 65 trial recordings. The runner exports the trial log and platform description, and lists the required video filenames. Incomplete sessions can be saved and resumed; a submission must contain all 65 trials.
