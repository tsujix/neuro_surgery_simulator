#include "CudaSolver.h"

#include <cublas_v2.h>
#include <cuda_runtime.h>
#include <cusparse.h>

#include "CudaPcgKernels.cuh"

#include <cmath>
#include <algorithm>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

void checkCuda(cudaError_t status, const char *what) {
  if (status != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(status));
  }
}

void checkCublas(cublasStatus_t status, const char *what) {
  if (status != CUBLAS_STATUS_SUCCESS) {
    throw std::runtime_error(std::string(what) + ": cuBLAS error");
  }
}

void checkCusparse(cusparseStatus_t status, const char *what) {
  if (status != CUSPARSE_STATUS_SUCCESS) {
    throw std::runtime_error(std::string(what) + ": cuSPARSE error");
  }
}

template <typename T> cudaDataType cudaType();
template <> cudaDataType cudaType<float>() { return CUDA_R_32F; }
template <> cudaDataType cudaType<double>() { return CUDA_R_64F; }

unsigned long long hashCsrPattern(int rows, int nonzeros, const int *row_offsets,
                                  const int *col_indices) {
  unsigned long long hash = 1469598103934665603ull;
  auto mix = [&hash](int value) {
    hash ^= static_cast<unsigned long long>(value) + 0x9e3779b97f4a7c15ull;
    hash *= 1099511628211ull;
  };

  mix(rows);
  mix(nonzeros);
  for (int i = 0; i < rows + 1; ++i) mix(row_offsets[i]);
  for (int i = 0; i < nonzeros; ++i) mix(col_indices[i]);
  return hash;
}

template <typename T> T dot(cublasHandle_t handle, int n, const T *x, const T *y);
template <> float dot<float>(cublasHandle_t handle, int n, const float *x, const float *y) {
  float result = 0.0f;
  checkCublas(cublasSdot(handle, n, x, 1, y, 1, &result), "cublasSdot");
  return result;
}
template <> double dot<double>(cublasHandle_t handle, int n, const double *x, const double *y) {
  double result = 0.0;
  checkCublas(cublasDdot(handle, n, x, 1, y, 1, &result), "cublasDdot");
  return result;
}

template <typename T> void axpy(cublasHandle_t handle, int n, T alpha, const T *x, T *y);
template <> void axpy<float>(cublasHandle_t handle, int n, float alpha, const float *x, float *y) {
  checkCublas(cublasSaxpy(handle, n, &alpha, x, 1, y, 1), "cublasSaxpy");
}
template <> void axpy<double>(cublasHandle_t handle, int n, double alpha, const double *x, double *y) {
  checkCublas(cublasDaxpy(handle, n, &alpha, x, 1, y, 1), "cublasDaxpy");
}

template <typename T> void scal(cublasHandle_t handle, int n, T alpha, T *x);
template <> void scal<float>(cublasHandle_t handle, int n, float alpha, float *x) {
  checkCublas(cublasSscal(handle, n, &alpha, x, 1), "cublasSscal");
}
template <> void scal<double>(cublasHandle_t handle, int n, double alpha, double *x) {
  checkCublas(cublasDscal(handle, n, &alpha, x, 1), "cublasDscal");
}

template <typename T>
void spmv(cusparseHandle_t handle, cusparseSpMatDescr_t matrix, cusparseDnVecDescr_t x,
          cusparseDnVecDescr_t y, void *buffer) {
  const T one = static_cast<T>(1);
  const T zero = static_cast<T>(0);
  checkCusparse(cusparseSpMV(handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one, matrix, x,
                             &zero, y, cudaType<T>(), CUSPARSE_SPMV_ALG_DEFAULT, buffer),
                "cusparseSpMV");
}

template <typename T>
struct DeviceCgState {
  int rows = 0;
  int nonzeros = 0;
  unsigned long long pattern_hash = 0;
  bool allocated = false;
  std::vector<int> cached_row_offsets;
  std::vector<int> cached_col_indices;
  T *d_values = nullptr;
  int *d_row_offsets = nullptr;
  int *d_col_indices = nullptr;
  T *d_rhs = nullptr;
  T *d_x = nullptr;
  T *d_r = nullptr;
  T *d_z = nullptr;
  T *d_p = nullptr;
  T *d_ap = nullptr;
  T *d_inverse_diagonal = nullptr;
  void *spmv_buffer = nullptr;
  cusparseSpMatDescr_t matrix = nullptr;
  cusparseDnVecDescr_t vec_x = nullptr;
  cusparseDnVecDescr_t vec_p = nullptr;
  cusparseDnVecDescr_t vec_ap = nullptr;
  size_t spmv_buffer_size = 0;

  ~DeviceCgState() { reset(); }

  void reset() {
    if (spmv_buffer) cudaFree(spmv_buffer);
    if (vec_ap) cusparseDestroyDnVec(vec_ap);
    if (vec_p) cusparseDestroyDnVec(vec_p);
    if (vec_x) cusparseDestroyDnVec(vec_x);
    if (matrix) cusparseDestroySpMat(matrix);
    if (d_ap) cudaFree(d_ap);
    if (d_p) cudaFree(d_p);
    if (d_z) cudaFree(d_z);
    if (d_r) cudaFree(d_r);
    if (d_x) cudaFree(d_x);
    if (d_rhs) cudaFree(d_rhs);
    if (d_inverse_diagonal) cudaFree(d_inverse_diagonal);
    if (d_col_indices) cudaFree(d_col_indices);
    if (d_row_offsets) cudaFree(d_row_offsets);
    if (d_values) cudaFree(d_values);

    rows = 0;
    nonzeros = 0;
    pattern_hash = 0;
    allocated = false;
    cached_row_offsets.clear();
    cached_col_indices.clear();
    d_values = nullptr;
    d_row_offsets = nullptr;
    d_col_indices = nullptr;
    d_rhs = nullptr;
    d_x = nullptr;
    d_r = nullptr;
    d_z = nullptr;
    d_p = nullptr;
    d_ap = nullptr;
    d_inverse_diagonal = nullptr;
    spmv_buffer = nullptr;
    matrix = nullptr;
    vec_x = nullptr;
    vec_p = nullptr;
    vec_ap = nullptr;
    spmv_buffer_size = 0;
  }

  bool matches(int candidate_rows, int candidate_nonzeros, unsigned long long candidate_hash,
               const int *row_offsets, const int *col_indices) const {
    return allocated && rows == candidate_rows && nonzeros == candidate_nonzeros &&
           pattern_hash == candidate_hash &&
           std::equal(cached_row_offsets.begin(), cached_row_offsets.end(), row_offsets) &&
           std::equal(cached_col_indices.begin(), cached_col_indices.end(), col_indices);
  }

  void ensure(cusparseHandle_t sparse_handle, int candidate_rows, int candidate_nonzeros,
              unsigned long long candidate_hash, const int *row_offsets, const int *col_indices) {
    if (matches(candidate_rows, candidate_nonzeros, candidate_hash, row_offsets, col_indices)) {
      return;
    }

    reset();
    rows = candidate_rows;
    nonzeros = candidate_nonzeros;
    pattern_hash = candidate_hash;
    cached_row_offsets.assign(row_offsets, row_offsets + rows + 1);
    cached_col_indices.assign(col_indices, col_indices + nonzeros);

    checkCuda(cudaMalloc(&d_values, sizeof(T) * nonzeros), "cudaMalloc values");
    checkCuda(cudaMalloc(&d_row_offsets, sizeof(int) * (rows + 1)), "cudaMalloc row_offsets");
    checkCuda(cudaMalloc(&d_col_indices, sizeof(int) * nonzeros), "cudaMalloc col_indices");
    checkCuda(cudaMalloc(&d_rhs, sizeof(T) * rows), "cudaMalloc rhs");
    checkCuda(cudaMalloc(&d_x, sizeof(T) * rows), "cudaMalloc x");
    checkCuda(cudaMalloc(&d_r, sizeof(T) * rows), "cudaMalloc r");
    checkCuda(cudaMalloc(&d_z, sizeof(T) * rows), "cudaMalloc z");
    checkCuda(cudaMalloc(&d_p, sizeof(T) * rows), "cudaMalloc p");
    checkCuda(cudaMalloc(&d_ap, sizeof(T) * rows), "cudaMalloc ap");
    checkCuda(cudaMalloc(&d_inverse_diagonal, sizeof(T) * rows), "cudaMalloc inverse diagonal");

    checkCuda(cudaMemcpy(d_row_offsets, row_offsets, sizeof(int) * (rows + 1),
                         cudaMemcpyHostToDevice),
              "copy row_offsets");
    checkCuda(cudaMemcpy(d_col_indices, col_indices, sizeof(int) * nonzeros,
                         cudaMemcpyHostToDevice),
              "copy col_indices");

    checkCusparse(cusparseCreateCsr(&matrix, rows, rows, nonzeros, d_row_offsets, d_col_indices,
                                    d_values, CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                                    CUSPARSE_INDEX_BASE_ZERO, cudaType<T>()),
                  "cusparseCreateCsr");
    checkCusparse(cusparseCreateDnVec(&vec_x, rows, d_x, cudaType<T>()),
                  "cusparseCreateDnVec x");
    checkCusparse(cusparseCreateDnVec(&vec_p, rows, d_p, cudaType<T>()),
                  "cusparseCreateDnVec p");
    checkCusparse(cusparseCreateDnVec(&vec_ap, rows, d_ap, cudaType<T>()),
                  "cusparseCreateDnVec ap");

    const T one = static_cast<T>(1);
    const T zero = static_cast<T>(0);
    checkCusparse(cusparseSpMV_bufferSize(sparse_handle, CUSPARSE_OPERATION_NON_TRANSPOSE, &one,
                                          matrix, vec_p, &zero, vec_ap, cudaType<T>(),
                                          CUSPARSE_SPMV_ALG_DEFAULT, &spmv_buffer_size),
                  "cusparseSpMV_bufferSize");
    checkCuda(cudaMalloc(&spmv_buffer, spmv_buffer_size), "cudaMalloc SpMV buffer");
    allocated = true;
  }
};

template <typename T>
struct DeviceCgCache {
  std::vector<std::unique_ptr<DeviceCgState<T>>> states;
  size_t next_victim = 0;
  unsigned long hits = 0;
  unsigned long misses = 0;
  static const size_t kMaxStates = 64;

  DeviceCgState<T> &select(cusparseHandle_t sparse_handle, int rows, int nonzeros,
                           const int *row_offsets, const int *col_indices) {
    const unsigned long long candidate_hash =
        hashCsrPattern(rows, nonzeros, row_offsets, col_indices);
    for (size_t i = 0; i < states.size(); ++i) {
      if (states[i]->matches(rows, nonzeros, candidate_hash, row_offsets, col_indices)) {
        ++hits;
        return *states[i];
      }
    }

    ++misses;
    if (states.size() < kMaxStates) {
      states.emplace_back(new DeviceCgState<T>());
      states.back()->ensure(sparse_handle, rows, nonzeros, candidate_hash, row_offsets,
                            col_indices);
      return *states.back();
    }

    DeviceCgState<T> &victim = *states[next_victim];
    next_victim = (next_victim + 1) % states.size();
    victim.ensure(sparse_handle, rows, nonzeros, candidate_hash, row_offsets, col_indices);
    return victim;
  }
};

template <typename T>
void solveCg(cusparseHandle_t sparse_handle, cublasHandle_t blas_handle,
             DeviceCgCache<T> &cache, T *values, int *row_offsets, int *col_indices,
             int rows, int nonzeros, T *rhs, T *solution) {
  if (rows <= 0) return;

  DeviceCgState<T> &state = cache.select(sparse_handle, rows, nonzeros, row_offsets, col_indices);
  checkCuda(cudaMemcpy(state.d_values, values, sizeof(T) * nonzeros, cudaMemcpyHostToDevice),
            "copy values");
  checkCuda(cudaMemcpy(state.d_rhs, rhs, sizeof(T) * rows, cudaMemcpyHostToDevice), "copy rhs");
  checkCuda(cudaMemcpy(state.d_x, solution, sizeof(T) * rows, cudaMemcpyHostToDevice),
            "copy initial guess");
  checkCuda(cudaMemcpy(state.d_r, state.d_rhs, sizeof(T) * rows, cudaMemcpyDeviceToDevice),
            "r = rhs");

  const int block_size = 256;
  const int grid_size = (rows + block_size - 1) / block_size;
  buildInverseDiagonalKernel<T><<<grid_size, block_size>>>(
      rows, state.d_row_offsets, state.d_col_indices, state.d_values, state.d_inverse_diagonal);
  checkCuda(cudaGetLastError(), "build inverse diagonal");

  spmv<T>(sparse_handle, state.matrix, state.vec_x, state.vec_ap, state.spmv_buffer);
  axpy<T>(blas_handle, rows, static_cast<T>(-1), state.d_ap, state.d_r);

  applyInverseDiagonalKernel<T><<<grid_size, block_size>>>(
      rows, state.d_inverse_diagonal, state.d_r, state.d_z);
  checkCuda(cudaGetLastError(), "apply inverse diagonal");
  checkCuda(cudaMemcpy(state.d_p, state.d_z, sizeof(T) * rows, cudaMemcpyDeviceToDevice),
            "p = z");

  T rzold = dot<T>(blas_handle, rows, state.d_r, state.d_z);
  const T initial = std::sqrt(std::max(rzold, static_cast<T>(0)));
  const T tolerance = std::max(static_cast<T>(1.0e-8), initial * static_cast<T>(1.0e-6));
  const int max_iterations = 1000;
  if (initial < tolerance) {
    checkCuda(cudaMemcpy(solution, state.d_x, sizeof(T) * rows, cudaMemcpyDeviceToHost),
              "copy solution");
    return;
  }

  for (int iter = 0; iter < max_iterations; ++iter) {
    spmv<T>(sparse_handle, state.matrix, state.vec_p, state.vec_ap, state.spmv_buffer);
    const T denom = dot<T>(blas_handle, rows, state.d_p, state.d_ap);
    if (std::abs(denom) <= static_cast<T>(1.0e-30)) break;

    const T alpha = rzold / denom;
    axpy<T>(blas_handle, rows, alpha, state.d_p, state.d_x);
    axpy<T>(blas_handle, rows, -alpha, state.d_ap, state.d_r);

    applyInverseDiagonalKernel<T><<<grid_size, block_size>>>(
        rows, state.d_inverse_diagonal, state.d_r, state.d_z);
    checkCuda(cudaGetLastError(), "apply inverse diagonal");

    const T rznew = dot<T>(blas_handle, rows, state.d_r, state.d_z);
    if (std::sqrt(std::max(rznew, static_cast<T>(0))) < tolerance) break;

    const T beta = rznew / rzold;
    scal<T>(blas_handle, rows, beta, state.d_p);
    axpy<T>(blas_handle, rows, static_cast<T>(1), state.d_z, state.d_p);
    rzold = rznew;
  }

  checkCuda(cudaMemcpy(solution, state.d_x, sizeof(T) * rows, cudaMemcpyDeviceToHost),
            "copy solution");
}

}  // namespace

struct CudaSolver::Impl {
  int device_id = 0;
  bool initialized = false;
  cusparseHandle_t sparse_handle = nullptr;
  cublasHandle_t blas_handle = nullptr;
  DeviceCgCache<double> double_cache;
  DeviceCgCache<float> float_cache;
};

CudaSolver::CudaSolver() : impl_(new Impl) {}

CudaSolver::~CudaSolver() {
  if (impl_) {
    if (impl_->blas_handle) cublasDestroy(impl_->blas_handle);
    if (impl_->sparse_handle) cusparseDestroy(impl_->sparse_handle);
    delete impl_;
  }
}

void CudaSolver::CudaInit(int device_id) {
  impl_->device_id = device_id;
  checkCuda(cudaSetDevice(device_id), "cudaSetDevice");
  if (!impl_->sparse_handle) checkCusparse(cusparseCreate(&impl_->sparse_handle), "cusparseCreate");
  if (!impl_->blas_handle) checkCublas(cublasCreate(&impl_->blas_handle), "cublasCreate");
  impl_->initialized = true;
  std::cout << "CUDA sparse CG solver initialized on device " << device_id << std::endl;
}

void CudaSolver::Solve(double *values, int *row_offsets, int *col_indices, int rows,
                       int nonzeros, double *rhs, double *solution) {
  if (!impl_->initialized) CudaInit(impl_->device_id);
  static bool logged = false;
  if (!logged) {
    std::cout << "CUDA sparse CG solve: rows=" << rows << " nnz=" << nonzeros << std::endl;
    logged = true;
  }
  solveCg<double>(impl_->sparse_handle, impl_->blas_handle, impl_->double_cache, values,
                  row_offsets, col_indices, rows, nonzeros, rhs, solution);
}

void CudaSolver::Solve(float *values, int *row_offsets, int *col_indices, int rows,
                      int nonzeros, float *rhs, float *solution) {
  if (!impl_->initialized) CudaInit(impl_->device_id);
  static bool logged = false;
  if (!logged) {
    std::cout << "CUDA sparse CG solve: rows=" << rows << " nnz=" << nonzeros << std::endl;
    logged = true;
  }
  solveCg<float>(impl_->sparse_handle, impl_->blas_handle, impl_->float_cache, values,
                 row_offsets, col_indices, rows, nonzeros, rhs, solution);
}
