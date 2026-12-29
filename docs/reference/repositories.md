---
description: Overview of the HiveBoard repositories for benchmark assets, simulation, policy learning, and data collection.
---

# Repository map

HiveBoard maintains separate repositories for benchmark assets, simulation, policy learning, data collection, and the website.

| Repository | Role | Use it for |
|---|---|---|
| [`hiveboard-bench/HiveBoard`](https://github.com/hiveboard-bench/HiveBoard) | Benchmark assets | STL, CAD, URDF/USD, protocol, and trial templates |
| [`hiveboard-bench/isaaclab-hiveboard`](https://github.com/hiveboard-bench/isaaclab-hiveboard) | Isaac Lab implementation | Environments, task configuration, scripted controllers, and simulation recording |
| [`hiveboard-bench/maniskill-hiveboard`](https://github.com/hiveboard-bench/maniskill-hiveboard) | ManiSkill implementation | All 13 conditions with the Franka Research 3, success checks, scripted demonstrations, and dataset export |
| [`hiveboard-bench/hiveboard-rl`](https://github.com/hiveboard-bench/hiveboard-rl) | Policy learning | Reinforcement and imitation learning using a pinned Isaac Lab integration submodule |
| [`hiveboard-bench/hiveboard_pi`](https://github.com/hiveboard-bench/hiveboard_pi) | π0.5 fine-tuning | Data preparation and training of a π0.5 policy on DataHive recordings |
| [`hiveboard-bench/DataHive`](https://github.com/hiveboard-bench/DataHive) | Data collection toolkit | Recording integration, local Runner, episode annotation and validation, and Hugging Face upload; start with the [DataHive guide](/guides/datahive) |
| [`hiveboard-bench/fr3_datahive`](https://github.com/hiveboard-bench/fr3_datahive) | Reference integration | Franka Research 3 example integration and Docker environment for DataHive |
| [`hiveboard-bench/hiveboard-bench.github.io`](https://github.com/hiveboard-bench/hiveboard-bench.github.io) | Project website and documentation | Paper presentation, videos, results, interactive viewer, and `docs/` with the documentation and Evaluation Runner |

The earlier [`ricardovgodoy/hiveboard-docs`](https://github.com/ricardovgodoy/hiveboard-docs) prototype has been superseded by `docs/` in the project website repository.

## Source files

To avoid conflicting instructions:

- physical geometry and the trial protocol belong to the main HiveBoard repository;
- executable Isaac Lab details belong to the Isaac Lab repository;
- ManiSkill environments and their scripted demonstrations belong to `maniskill-hiveboard`;
- reinforcement and imitation learning in Isaac Lab, expert banks, and their policy evaluation belong to `hiveboard-rl`;
- π0.5 fine-tuning belongs to `hiveboard_pi`;
- DataHive's episode format, recording API, and collection tools belong to the DataHive repository;
- the Franka Research 3 reference integration belongs to the `fr3_datahive` repository;
- the project website presents the research; and
- this repository contains the documentation and evaluation runner.

The documentation links to the corresponding source files in each repository.

## Version an experiment

Record a release tag when available. Otherwise record a full commit hash for every repository used. A complete experiment identifier may therefore include:

```text
HiveBoard assets: <release or commit>
Isaac Lab integration: <release or commit>
ManiSkill integration (if used): <release or commit>
HiveBoard RL (if used): <release or commit, plus core submodule commit>
HiveBoard π0.5 (if used): <release or commit>
DataHive (if used): <package version or commit>
Documentation: <release or commit>
```

Avoid reporting only `main`, since its content can change after the experiment.
