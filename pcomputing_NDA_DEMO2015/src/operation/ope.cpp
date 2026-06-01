/*
 * ope.cpp:自分定義行列演算用クラス
 *
 *  Created on: 2012/07/09
 *      Author: tsujita
 */

#include "ope.h"
#include "define.h"

ope::ope() {
	// TODO 自動生成されたコンストラクター・スタブ

}

ope::~ope() {
	// TODO Auto-generated destructor stub
}

t_f ope::determinant3x3(t_Matrix3_f mat){
	t_f det;

	det=mat(0,0)*mat(1,1)*mat(2,2)+
			mat(0,2)*mat(1,0)*mat(2,1)+
			mat(2,0)*mat(0,1)*mat(1,2)-
			mat(0,2)*mat(1,1)*mat(2,0)-
			mat(0,0)*mat(1,2)*mat(2,1)-
			mat(2,2)*mat(0,1)*mat(1,0);

	return(det);
}





