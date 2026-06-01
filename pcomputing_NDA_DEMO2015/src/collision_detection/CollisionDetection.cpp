/*
 * CollisionDetection.cpp
 *
 *  Created on: 2013/07/03
 *      Author: sase
 */


#include "CollisionDetection.h"
#include "define.h"


using namespace Eigen;
using namespace std;

CollisionDetection::CollisionDetection(FEM* target_fem, Knife* target_knife)
:fem(target_fem), knife(target_knife){
	// 行列の初期化
	lineSeg.resize(0,2);
	Vector2i lineSegTmp;
	bool dupFlag;
	// 線分の抽出 すべての表面三角についてループをまわし、重複がないように線分を抽出する
	for(int i=0; i<fem->SurNum; i++){
		for(int j=0; j<3; j++){
			lineSegTmp(0)=fem->Surface(i,j);
			lineSegTmp(1)=fem->Surface(i,(j+1)%3);
			// 着目する線分が重複していないか調べる
			dupFlag = false;
			for(int k=0; k<lineSeg.rows(); k++){
				if(lineSegTmp(0)==lineSeg(k,0) && lineSegTmp(1)==lineSeg(k,1)){
					dupFlag = true;
					break;
				}
				if(lineSegTmp(0)==lineSeg(k,1) && lineSegTmp(1)==lineSeg(k,0)){
					dupFlag = true;
					break;
				}
			}
			if(!dupFlag){
				int size = (int)lineSeg.rows();
				t_MatrixX_i matTemp = lineSeg;
				lineSeg.resize(size+1,2);
				lineSeg.block(0,0,size,2) = matTemp;
				lineSeg.row(size) = lineSegTmp.transpose();
			}
		}
	}
	// 行列の初期化
	disp.resize(lineSeg.rows(), 3);
	disp = t_MatrixX_f ::Zero(disp.rows(), disp.cols());
	collideFlag.resize(lineSeg.rows());
	collideFlag = VectorXi::Zero(collideFlag.rows());
}


CollisionDetection::CollisionDetection(const CollisionDetection& cd){
	fem = cd.fem;
	knife = cd.knife;
	lineSeg = cd.lineSeg;
	disp = cd.disp;
	collideFlag = cd.collideFlag;
}


CollisionDetection::~CollisionDetection(){
	;
}

void CollisionDetection::detect(){
	t_Vector3_f  Pn1, Pn2;	// 線分の端点の位置ベクトル
	t_f dn1, dn2;		// 線分の端点の平面からの距離
	t_f dforced;		// 食い込み量
	t_f dfmax=0;			// 食い込み量比較用バッファ
	int		lmax=-1;			// dfmaxに対応する線分
	t_Vector3_f  Pcon;		// 線分と平面の交点の位置ベクトル
	disp = t_MatrixX_f ::Zero(disp.rows(),disp.cols());	// 食い込み量をゼロに初期化
	for(int i=0; i<lineSeg.rows(); i++){
		Pn1 = fem->InitPos.row((int)lineSeg(i,0)).transpose();
		Pn2 = fem->InitPos.row((int)lineSeg(i,1)).transpose();
		dn1 = (Pn1-knife->Ptip).dot(knife->Nray);
		dn2 = (Pn2-knife->Ptip).dot(knife->Nray);
		// 交差フラグを0にしておき、すべての判定をクリアしないと
		// そのまま次のループにいく
		collideFlag(i) = 0;
		// 線分と平面の交差判定
		if(dn1 * dn2 > 0)	continue;
		// 交点の計算
		Pcon = Pn1 + fabs(dn1)/(fabs(dn1)+fabs(dn2))*(Pn2-Pn1);
		// 刃の後ろ側かどうかを判定
		dforced = -(Pcon-knife->Ptip).dot(knife->Vcut);
		if(dforced<=0)continue;
		// 刃先の内側かどうかを判定
		if((Pcon-knife->Ptip).dot(knife->Pbase-knife->Ptip)<0)continue;
		// 刃元の内側かどうかを判定
		if((Pcon-knife->Pbase).dot(knife->Ptip-knife->Pbase)<0)continue;
		// これまででdforcedが最大の線分よりさらに遠くに位置するかを判定
		if(dfmax>dforced)continue;
		// これまでの線分の接触フラグをはずす
		if(lmax!=-1){
			collideFlag(lmax)=0;
			disp.row(lmax)=t_VectorX_f::Zero(disp.cols()).transpose();
		}
		lmax=i;
		dfmax=dforced;
		// 最後までこれたら接触とする
		collideFlag(i)=1;
		disp.row(i) = dforced * knife->Vcut.transpose();
	}
}

void CollisionDetection::displacement(){
	int	cNum=0;	// 接触ノード数
	VectorXi baketsu = VectorXi::Zero(fem->PosNum) ;		// バケツソート用のバケツ 初期値は0
	t_MatrixX_f  bakeDisp = t_MatrixX_f ::Zero(fem->PosNum, 3);	// 強制変位の平均値を入れるバケツ
	// バケツソート 接触線分リストから接触ノード番号を抽出する。重複を取り除く。
	for(int i=0; i<lineSeg.rows(); i++){
		if(collideFlag(i)!=1)continue;
		for(int j=0; j<2; j++){
			if(baketsu(lineSeg(i,j))==0)++cNum;
			++baketsu(lineSeg(i,j));
			bakeDisp.row((int)lineSeg(i,j)) *= (t_f)baketsu(lineSeg(i,j))-1;
			bakeDisp.row((int)lineSeg(i,j)) += disp.row(i);
			bakeDisp.row((int)lineSeg(i,j)) /= (t_f)baketsu(lineSeg(i,j));
		}
	}
	// ソート結果をFEMクラスのContactNodeListに入れる
	// 各ノードに対する変位量の計算
	VectorXi contactNodes(cNum);
	t_MatrixX_f  contactDisps(contactNodes.rows(),3);
	int count=0;
	for(int i=0; i<fem->PosNum; i++){
		if(baketsu(i)==0)continue;
		contactNodes(count)=i;
		contactDisps.row(count)=bakeDisp.row(i);
		++count;
	}
	fem->UcontactDisplacement(contactNodes, contactDisps);
}

void CollisionDetection::update(){
	pthread_mutex_lock(&mutex);
	cout << "-CollisionDetection::update" << endl;
	// 行列の初期化
	lineSeg.resize(0,2);
	Vector2i lineSegTmp;
	bool dupFlag;
	// 線分の抽出 すべての表面三角についてループをまわし、重複がないように線分を抽出する
	for(int i=0; i<fem->SurNum; i++){
		for(int j=0; j<3; j++){
			lineSegTmp(0)=fem->Surface(i,j);
			lineSegTmp(1)=fem->Surface(i,(j+1)%3);
			// 着目する線分が重複していないか調べる
			dupFlag = false;
			for(int k=0; k<lineSeg.rows(); k++){
				if(lineSegTmp(0)==lineSeg(k,0) && lineSegTmp(1)==lineSeg(k,1)){
					dupFlag = true;
					break;
				}
				if(lineSegTmp(0)==lineSeg(k,1) && lineSegTmp(1)==lineSeg(k,0)){
					dupFlag = true;
					break;
				}
			}
			if(!dupFlag){
				int size = (int)lineSeg.rows();
				t_MatrixX_i matTemp = lineSeg;
				lineSeg.resize(size+1,2);
				lineSeg.block(0,0,size,2) = matTemp;
				lineSeg.row(size) = lineSegTmp.transpose();
			}
		}
	}
	// 行列の初期化
	disp.resize(lineSeg.rows(), 3);
	disp = t_MatrixX_f ::Zero(disp.rows(), disp.cols());
	collideFlag.resize(lineSeg.rows());
	collideFlag = VectorXi::Zero(collideFlag.rows());
	cout << "end of update" << endl;
	pthread_mutex_unlock(&mutex);
}

t_MatrixX_i&	CollisionDetection::getLineSeg(){
	cout << "getLineSeg()" << endl;
	return lineSeg;
}

Eigen::VectorXi&	CollisionDetection::getCollideFlag(){
	cout << "getCollideFlag" << endl;
	return collideFlag;
}


