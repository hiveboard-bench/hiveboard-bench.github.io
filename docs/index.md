---
title: HiveBoard Documentation
titleTemplate: false
description: Documentation for HiveBoard, an open 3D-printed manipulation benchmark, covering printing, assembly, evaluation, simulation, and dataset collection.
---

# HiveBoard

HiveBoard is an open, modular, fully 3D-printable benchmark for manipulation of functional mechanisms. Its interchangeable attachments cover rotational, threaded, insertion, linear, and multi-stage tasks. The same board and protocol can be used with robot grippers, dexterous hands, teleoperated systems, and worn prosthetic hands.

The physical validation covers nine platforms: six teleoperated robots, two prosthetic hands, and a hand-held gripper. For the paper, demonstration videos, and per-condition results, see the [HiveBoard project website](https://hiveboard-bench.github.io).

## Documentation

**Running an evaluation?** Start with [How to perform each task](/benchmark/tasks) for initial states, actions, success criteria, timeouts, and resets. For example, see the [shock absorber instructions](/benchmark/tasks#shock-absorber).

- [Benchmark overview](/getting-started/overview)
- [Getting started](/getting-started/quick-start)
- [3D printing](/hardware/printing)
- [Assembly and mounting](/hardware/assembly)
- [Attachment reference](/hardware/modules)
- [Evaluation Runner](/benchmark/evaluation-runner)
- [Evaluation protocol](/benchmark/protocol)
- [Data collection with DataHive](/guides/datahive)
- [Simulation assets](/simulation/assets)

The printable parts, CAD models, articulated assets, protocol, and trial templates are maintained in the [HiveBoard repository](https://github.com/hiveboard-bench/HiveBoard). The [Isaac Lab](https://github.com/hiveboard-bench/isaaclab-hiveboard) and [ManiSkill](https://github.com/hiveboard-bench/maniskill-hiveboard) environments are maintained in separate repositories.

## Open calls for contributions

We invite laboratories and individual researchers to [contribute datasets for learning-based manipulation](/contribute/evaluations), including robot states, actions, camera observations, timestamps, calibration, and task outcomes. There is no fixed episode count; larger collections of demonstrations and rollouts are encouraged.

Use [DataHive](/guides/datahive) to collect, annotate, validate, and upload episodes. We encourage labs running a benchmark evaluation to record learning data during the same trials when their system supports it.

We welcome functional attachments for [activities of daily living](/contribute/adl) and [bimanual manipulation](/contribute/bimanual). Contact the authors before starting a design to check its suitability and avoid duplicating work.

Contributors who deliver at least one accepted, functional attachment with the complete files and validation evidence may be eligible for authorship on future papers that use the contribution. Smaller contributions may be acknowledged. See the [requirements and credit policy](/contribute/requirements).

## Citation

If you use HiveBoard in your research, please cite the project paper:

```bibtex
@article{hiveboard2026,
  title   = {HiveBoard: An Open, Modular, 3D-Printed Benchmark of Industrial
             Mechanisms for Robotic and Prosthetic Manipulation},
  author  = {Godoy, Ricardo V. and
             de Souza, Enzo F. and
             Angarola, Matheus P. and
             Negri, Juliano and
             Aléssio, João H. and
             van Halst, Victor and
             Milazzo, Giuseppe and
             Capezzuto, Gianluca and
             Tommaselli, Felipe and
             Affonso, Francisco and
             Marsicano, João A. and
             de Lange, Rudy De-Xin and
             Elanjimattathil Vijayan, Aravind and
             Ramírez Sánchez, Amy M. and
             Duan, Shifei and
             Baptista, Rafael R. and
             Chowdhary, Girish and
             Bezerra, Ranulfo and
             Lahr, Gustavo J. G. and
             Ferrari Gerez, Lucas and
             Bicchi, Antonio and
             Becker, Marcelo},
  journal = {Under review},
  year    = {2026},
  url     = {https://github.com/hiveboard-bench/HiveBoard}
}
```

The citation metadata may change while the paper is under review. See the [citation page](/reference/citation) before preparing a publication.
