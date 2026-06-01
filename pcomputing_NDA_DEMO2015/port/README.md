# OpenGL Ubuntu Port

This port keeps the legacy FEM, rigid-body, and collision code, but replaces
the old Coin3D/SoQt viewer and haptic/socket startup path with a GLUT/OpenGL
entry point.

Two executables are built:

- `surgery_sim_gl`: CPU FEM solver, GPU OpenGL/GLSL rendering
- `surgery_sim_gl_cuda`: CUDA/cuSPARSE/cuBLAS sparse CG solver plus GPU
  OpenGL/GLSL rendering

## Build

```sh
cmake -S pcomputing_NDA_DEMO2015/port -B build/surgery_sim_gl
cmake --build build/surgery_sim_gl -j
```

## Run

```sh
./build/surgery_sim_gl/surgery_sim_gl
```

CUDA solver variant:

```sh
./build/surgery_sim_gl/surgery_sim_gl_cuda
```

Keys:

- Hold Space: enable surgical tool translation with left drag
- `p`: pause/resume the simulation
- `w`: toggle wireframe
- `q` or Escape: quit
- Left drag: rotate the viewer
- Shift + left drag, or middle drag: pan the viewer
- Right drag, or mouse wheel: zoom the viewer
- Space + left drag: translate the surgical tool in the current view plane

The spatula is no longer driven by an automatic trajectory. It starts 0.10 m
higher along the world Z axis than the original path and is translated manually
with Space + left mouse drag. Coin3D is not linked.

The brain surface uses `shaders/wet_brain.vert` and `shaders/wet_brain.frag`
for a wet tissue material with stronger clearcoat/specular response,
subsurface-like backscatter, and mild procedural color variation.

The CUDA solver caches up to 64 exact CSR sparsity patterns on the GPU. For a
cached pattern, only matrix values and the right-hand side are copied each
solve; row offsets, column indices, cuSPARSE descriptors, SpMV workspace, and
CG work vectors remain resident on the GPU.
