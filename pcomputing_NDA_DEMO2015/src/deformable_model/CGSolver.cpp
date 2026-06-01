/*! \file CGSolver.cpp
  \brief CGSolver.cpp

  \date  Created on: 2012/11/20
  \author tsujita
 */

#include"CGSolver.h"
#include "Log.h"
#include "GetTimeofDay.h"


CGSolver::CGSolver(){

}

CGSolver::~CGSolver(){

}

void CGSolver::compute(t_SparseMatrix_f A_tmp){
	A=A_tmp;
}

t_VectorX_f CGSolver::solve(t_VectorX_f y_tmp){
	y=y_tmp;
	t_VectorX_f x, Ax,dr,dp;

	t_f r1,r0,a,b,na,dot;
	x.resize(y.rows());
	x << t_VectorX_f::Zero(y.rows());
	Ax=A*x;
	dr=y;
	dr=-Ax+dr;
	r1=dr.dot(dr);
	r0=0.;

    const t_f tol=tol_e;

    int k=1;
    while (r1 > tol*tol && k <= max_iter)
    {
        if (k > 1){
        	b = r1 / r0;
        	dp=b*dp;
        	dp=dr+dp;
        }
        else{
        	dp=dr;
        }

        Ax=A*dp;
        dot=dp.dot(Ax);
        a = r1 / dot;
        x=a*dp+x;
        na = -a;
        dr=na*Ax+dr;
        r0 = r1;
        r1=dr.dot(dr);
        k++;
    }
    //cout << "k=" << k << endl;
    if(k==max_iter) cout << "ERROR: Reaches maximum iteration" << endl;;

	return x;
}

t_VectorX_f CGSolver::solveWithGuess(t_VectorX_f y,t_VectorX_f x){

	t_VectorX_f Ax,dr,dp;
	t_f r1,r0,a,b,na,dot;

	Ax=A*x;
	dr=y;
	dr=-Ax+dr;
	r1=dr.dot(dr);
	r0=0.;

    const t_f tol=tol_e;

    int k=1;
    while (r1 > tol*tol && k <= max_iter)
    {
        if (k > 1){
        	b = r1 / r0;
        	dp=b*dp;
        	dp=dr+dp;
        }
        else{
        	dp=dr;
        }
        Ax=A*dp;
        dot=dp.dot(Ax);
        a = r1 / dot;
        x=a*dp+x;
        na = -a;
        dr=na*Ax+dr;
        r0 = r1;
        r1=dr.dot(dr);
        k++;
    }
    return x;
}


int CGSolver::info(){
	return Success;
}
