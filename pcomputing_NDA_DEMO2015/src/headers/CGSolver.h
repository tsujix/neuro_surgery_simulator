/*
 * CGSolver.h
 *
 *  Created on: Jun 26, 2013
 *      Author: tsujita
 */

#ifndef CGSOLVER_H_
#define CGSOLVER_H_



#include "define.h"
class CGSolver {
public:
	CGSolver();
	~CGSolver();
	void compute(t_SparseMatrix_f);
	t_VectorX_f solve(t_VectorX_f );
	t_VectorX_f solveWithGuess(t_VectorX_f,t_VectorX_f);
	int info();
private:
	t_SparseMatrix_f A;
	t_VectorX_f y;

};


#endif /* CGSOLVER_H_ */
