/*
 * FEM.h
 *
 *  Created on: 2012/07/04
 *      Author: tsujita
 */

#ifndef CALCKMATRIX_H_
#define CALCKMATRIX_H_


#include <boost/numeric/ublas/matrix.hpp>
#include <boost/numeric/ublas/io.hpp>
#include <list>
#include <queue>
#include <pthread.h>
#include "DeformableModel.h"
#include "ope.h"

#include "Eigen/SparseCore"

#ifdef EIGEN_USE_MKL_ALL
#include "Eigen/PardisoSupport"
#include "Eigen/IterativeLinearSolvers"
#else
#include "Eigen/SparseCholesky"
#include "Eigen/IterativeLinearSolvers"
#endif

#ifdef GPGPU
#include "CudaSolver.h"
#endif


#include "GetTimeofDay.h"
#include "define.h"



struct Material{
	t_f young;		///< ヤング率
	t_f poisson;	///< ポアソン比
	t_f density;	///< 密度 [kg/m3]
};

struct DrawData{
	t_MatrixX_f vertex;
	t_MatrixX_i face;
	VectorXi surToTet;
	t_VectorX_f sigma;
};

typedef struct{
	int num_collision;
	VectorXi Status;
	t_MatrixX3_f U;
	t_MatrixX3_f Pos;
}DetectedCollisions;

/*!
 * \class FEM
 * \brief Class for computing deformation based on Finite Element Method
 */

class FEM:public DeformableModel, public ope
{
public:
	FEM(const char*);
	FEM(const char* ,const t_Vector3_f& , const t_Quaternion_f&,t_f);
	FEM(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz, const char* dummy);
	~FEM();
	int 	CalcKMatrix();
	int		CalcMMatrix();

	void	UcontactDisplacement(const t_Vector3_f&);
	void	UcontactDisplacement(const VectorXi& contactNodes, const t_MatrixX_f& contactDisps);
	int		UfreeDisplacement();
	int 	UfreeDispDynamic(t_f dt);
#ifdef GPGPU
	int 	UstableDispDynamicGpu(t_f dt);
#endif
	void	ContactForce(t_Vector3_f&);
	void	ContactForce();
	void	CalcPrincipalStress();
	int		RemoveElement();
	int		CollisionDetection(const t_Vector3_f& toolPos, t_Vector3_f& toolForce); // 趣味 by SASE
	void	updateDrawData();
	void CalcPos(const t_Vector3_f& , const t_Quaternion_f );

	unsigned int 	ContactNodes;		//接触（強制変位）ノード数
	unsigned int 	SurfaceNodes;		//表面ノード数
	unsigned int 	InternalNodes;		//内部ノード数
	unsigned int 	FixedNodes; 		//固定ノード数
	unsigned int 	DupNodes;			//表面と固定ノードの重複数
	t_VectorX_f u;						//変位（ソート前順序）
	t_VectorX_f u_contact;				//強制接点変位（ソート後順序）
	t_VectorX_f u_free;					//自由接点変位（ソート後順序）
	t_VectorX_f f_contact;				//強制変位点力（ソート後順序）
	t_VectorX_f f_free;					//強制変位点以外の外力（ソート後順序）
	t_VectorX_f v;						// 速度
	t_VectorX_f v_free;					// 自由ノードの速度
	VectorXi USort;					//変位行列を上から接触、表面、内部、固定ノードに並べるための行列
	VectorXi InvUSort;				//上記の逆写像

	t_VectorX_f Sigma;					//各テトラの最大主応力
	VectorXi RemTetFlag;				//各テトラの存在or削除フラグ
	enum {AsIs, Removed};			//存在or削除　列挙体
	queue<int> RemTetQue;			//削除テトラキュー
	vector<int> FloatNodeList;		//浮遊ノードリスト

	SparseMatrix<t_f> K;			//全体剛性行列(ソート前)
	SparseMatrix<t_f> Kcc;		//全体剛性行列のうち接触ノード・接触ノードに関する部分行列
	SparseMatrix<t_f> Kcf;		//全体剛性行列のうち接触ノード・自由ノードに関する部分行列
	SparseMatrix<t_f> Kfc;		//全体剛性行列のうち自由ノード・接触ノードに関する部分行列
	SparseMatrix<t_f> Kff;		//全体剛性行列のうち自由ノード・自由ノードに関する部分行列

	VectorXi FixedNodeList;
	VectorXi ContactNodeList;

	Material *material;				///< 材料特性を入れる構造体
	VectorXi materialID;				///< 要素ごとの材料ID
	t_f alpha;						///< レイリー減衰パラメータ
	t_f beta;						///< レイリー減衰パラメータ

	DrawData drawData;				///< 描画用データ，幾何情報の更新で生じたセグメントエラーへの対処

	DetectedCollisions Collision[MaxCollisionPairs];	///<接触判定から，どのノード接触し，強制変位をいかに与えるかを示す．
	int RegisteredCollisionPair; 	///<このクラスに登録された接触判定シーケンスの数

	t_Vector3_f	Trans;		///< 平行移動量
	t_Quaternion_f	Rot;		///< 回転



#ifdef GPGPU
#define devID 0
	CudaSolver gpu;
#endif

//protected:
	void	init();			///< 共通の初期化処理
	void	MakeCuboidModelA(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz);
	void	MakeCuboidModelB(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz);
	int 	CalcBeMatrix(unsigned int *, t_f, t_Matrix6_12_f&);
	int 	CalcDeMatrix(t_f,t_f, t_MatrixX_f &);
	t_f	CalcTetraVolume(unsigned int *);
	t_Matrix6_12_f	*DeBe;			//DeBe(Dマトリックス＊Bマトリックス)で変位から効力を求める。
	t_Matrix12_f		*Ke;	 		//要素剛性マトリックス
	int		DivideKMatrix();
#ifdef GPGPU
	void	UpdateStableGpuContactState(t_VectorX_f&);
#endif
	int		UpdateGeometry(int remTet); // 要素削除後のSurface, SurToTet, TetToSurの更新
	bool	Compare3i(const Vector3i& a, const Vector3i& b); 	// 3要素のうち一致する組み合わせがあるか
	int		Node3ToTet(int i, int j, int k);						// ノードi, j, k を共有するテトラ番号を返す（なければ-1）

	std::string MeshFilePath;
	t_VectorX_f mass;	///< 節点の等価質量 [kg]
	t_f zcontact;
	t_f zfixed;
	void ReadConfig(const char*);

	t_Vector3_f	TransWorld;	//< ワールド座標系に対する平行移動
	t_Quaternion_f	RotWorld;	//< ワールド座標系に対する回転

};



#endif /* CALCKMATRIX_H_ */


