#ifndef SURGERY_SIM_PORT_CUDASOLVER_H_
#define SURGERY_SIM_PORT_CUDASOLVER_H_

class CudaSolver {
public:
  CudaSolver();
  ~CudaSolver();

  void CudaInit(int device_id);
  void Solve(double *values, int *row_offsets, int *col_indices, int rows,
             int nonzeros, double *rhs, double *solution);
  void Solve(float *values, int *row_offsets, int *col_indices, int rows,
             int nonzeros, float *rhs, float *solution);

private:
  struct Impl;
  Impl *impl_;
};

#endif
