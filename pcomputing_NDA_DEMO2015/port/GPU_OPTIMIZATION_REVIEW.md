# GPU Optimization Review

This file tracks the high-impact GPU optimization decisions for the OpenGL/CUDA
port.

## Current Implemented Changes

- Rendering is on OpenGL/GLSL.
- FEM sparse linear solve has a CUDA path through `surgery_sim_gl_cuda`.
- Exact CSR sparsity patterns are cached on the GPU, up to 64 structures.
- Cached structures keep row offsets, column indices, cuSPARSE descriptors,
  SpMV scratch memory, and CG work vectors resident on the GPU.
- CSR cache lookup uses a CPU-side 64-bit sparsity hash, then exact comparison
  only on hash candidates, to avoid scanning large index arrays for every cache
  entry.
- The CUDA solver now uses Jacobi-preconditioned conjugate gradient instead of
  plain CG.
- The CUDA solver uses the incoming `solution` vector as the initial guess. In
  this simulator that is the previous/free-node velocity estimate, so the solve
  starts closer to the next time step's solution than zero.
- The CUDA viewer path calls `FEM::UstableDispDynamicGpu()`, a full-system
  formulation that keeps all node DOFs in one stable ordering and enforces
  contact/fixed nodes with diagonal penalty constraints. This avoids rebuilding
  the reduced `Kff` topology every frame.
- The OpenGL viewer displays an FPS counter in the upper-left corner so solver
  and rendering changes can be judged interactively.

## Remaining Main Bottlenecks

- `FEM::UstableDispDynamicGpu()` still builds the full sparse matrix values and
  right-hand side on the CPU every step before copying them to the GPU.
- Contact and fixed constraints are currently enforced with a large penalty.
  This keeps the matrix topology stable but changes the exact dynamics compared
  with the old reduced-system solve.
- Collision detection still runs on CPU/OpenMP and rebuilds voxel membership for
  current surface nodes.
- Rendering still uses immediate-mode OpenGL. Shading is GPU-side, but vertex
  submission and smooth normals are CPU-side.

## Next Algorithmic Step

The largest remaining gain is to keep more of each frame resident on the GPU:

- Prebuild the full-system CSR pattern once, then update only numeric values and
  diagonal penalty terms in-place.
- Move `K * u`, mass/right-hand-side construction, and contact penalty updates
  into CUDA kernels.
- Move collision broad-phase voxel assignment to CUDA.
- Replace immediate-mode rendering with VBOs for the brain/skull/tool meshes.
