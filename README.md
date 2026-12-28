<div align="center">

<img src="public/assets/HIVEBOARD_logo.svg" alt="HiveBoard" width="160">

# HiveBoard: An Open, Modular, 3D-Printed Benchmark of Industrial Mechanisms for Robotic and Prosthetic Manipulation

**Ricardo V. Godoy<sup>1</sup> · Enzo F. de Souza<sup>1</sup> · Matheus P. Angarola<sup>1</sup> · Juliano Negri<sup>1</sup> · João H. Aléssio<sup>1</sup> · Victor van Halst<sup>1</sup> · Giuseppe Milazzo<sup>2</sup> · Gianluca Capezzuto<sup>1</sup> · Felipe Tommaselli<sup>1</sup> · Francisco Affonso<sup>3</sup> · João A. Marsicano<sup>1</sup> · Rudy De-Xin de Lange<sup>4</sup> · Aravind Elanjimattathil Vijayan<sup>5</sup> · Amy M. Ramírez Sánchez<sup>6</sup> · Shifei Duan<sup>7</sup> · Rafael R. Baptista<sup>8</sup> · Girish Chowdhary<sup>3</sup> · Ranulfo Bezerra<sup>9</sup> · Gustavo J. G. Lahr<sup>10</sup> · Lucas Ferrari Gerez<sup>4</sup> · Antonio Bicchi<sup>2</sup> · Marcelo Becker<sup>1</sup>**

<sup>1</sup>Mobile Robotics Group, University of São Paulo, Brazil · <sup>2</sup>Istituto Italiano di Tecnologia, Italy · <sup>3</sup>University of Illinois Urbana-Champaign, USA · <sup>4</sup>University of Glasgow, UK · <sup>5</sup>ETH Zurich, Switzerland · <sup>6</sup>Universidad de las Américas Puebla, Mexico · <sup>7</sup>The University of Auckland, New Zealand · <sup>8</sup>Biomedical Engineering Laboratory, University of São Paulo, Brazil · <sup>9</sup>Tohoku University, Japan · <sup>10</sup>Hospital Israelita Albert Einstein, Brazil

🏆 **Best Poster Presentation Award**, [IROS Workshop on Industrial Applications of Robot Learning (IARL), 2026](https://aistairc.github.io/IROS2026-workshop/)

<p align="center">
  <a href="https://hiveboard-bench.github.io"><img src="https://img.shields.io/badge/Project-Page-1f6feb?style=flat-square&labelColor=444444" alt="Project Page"></a>
  <a href="https://hiveboard-bench.github.io/hivedocs/"><img src="https://img.shields.io/badge/Docs-HiveDocs-orange?style=flat-square&labelColor=444444" alt="Docs"></a>
  <a href="https://github.com/hiveboard-bench/HiveBoard"><img src="https://img.shields.io/badge/Code-GitHub-181717?style=flat-square&labelColor=444444" alt="Main Repository"></a>
  <img src="https://img.shields.io/badge/Paper-Soon-red?style=flat-square&labelColor=444444" alt="Paper coming soon">
</p>

</div>

This repository contains the source code for the HiveBoard project website.

## 🌐 Website Purpose

The website is the interactive companion to the HiveBoard benchmark:

- **Interactive 3D & Physics Viewer:** view and simulate the attachments in the browser with [Three.js](https://threejs.org/) and [MuJoCo](https://mujoco.org/) (WebAssembly).
- **Attachment & Task Catalog:** 12 3D-printed attachments evaluated in 13 conditions across three skill categories: *Torque*, *Precision*, and *Composed assembly*.
- **Simulation Compatibility:** digital assets for MuJoCo, Isaac Sim (USD), and URDF.
- **Experimental Results & Media:** results and videos across fixed-base arms, quadruped manipulators, VR-teleoperated robots, and prosthetic hands.
- **Documentation & Evaluation Protocol:** full docs, contribution guides, and the browser-based 65-trial evaluation runner at [`/hivedocs/`](https://hiveboard-bench.github.io/hivedocs/).

## ⚙️ Run Locally

```bash
npm install
npm run dev      # start the dev server
npm run build    # build to dist/
npm run deploy   # publish to GitHub Pages
```

## 📖 Citation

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

## 📄 License

HiveBoard is released under a permissive license. See the [main repository](https://github.com/hiveboard-bench/HiveBoard) for details.
