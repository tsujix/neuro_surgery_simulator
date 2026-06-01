#ifndef SURGERY_SIM_PORT_CUDA_PCG_KERNELS_CUH_
#define SURGERY_SIM_PORT_CUDA_PCG_KERNELS_CUH_

#include <math_constants.h>

template <typename T>
__device__ T pcgAbs(T value) {
  return value < static_cast<T>(0) ? -value : value;
}

template <typename T>
__global__ void buildInverseDiagonalKernel(int rows, const int *row_offsets,
                                           const int *col_indices, const T *values,
                                           T *inverse_diagonal) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row >= rows) return;

  T diag = static_cast<T>(0);
  for (int jj = row_offsets[row]; jj < row_offsets[row + 1]; ++jj) {
    if (col_indices[jj] == row) {
      diag = values[jj];
      break;
    }
  }

  const T eps = static_cast<T>(1.0e-20);
  inverse_diagonal[row] = pcgAbs(diag) > eps ? static_cast<T>(1) / diag : static_cast<T>(1);
}

template <typename T>
__global__ void applyInverseDiagonalKernel(int rows, const T *inverse_diagonal,
                                           const T *input, T *output) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row >= rows) return;
  output[row] = inverse_diagonal[row] * input[row];
}

#endif
