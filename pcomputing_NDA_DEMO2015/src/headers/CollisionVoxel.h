/*
 * CollisionVoxel.h
 *
 *  Created on: Jan 13, 2014
 *      Author: tsujita
 */

#ifndef COLLISIONVOXEL_H_
#define COLLISIONVOXEL_H_
#include <pthread.h>
#include "define.h"
#include "Skull.h"
#include "Spatula.h"
#include "DeformableModel.h"
#include "StiffnessWarpingFEM.h"
#include "FEM.h"


typedef struct{
	int num_collision;
	t_Matrix3_f Pos;
	t_Matrix3_f U;
	VectorXi Status;
}ColState;

namespace std {
using namespace Eigen;

class CollisionVoxel {
public:
	CollisionVoxel(Skull*,Spatula*,int);
	CollisionVoxel(FEM *,Spatula*,int);
	virtual ~CollisionVoxel();
	void RigidToSkull4();
	void RigidToSoft();

	void Challenge(int ,int, int *,t_Vector3_f ,t_Vector3_f,t_Vector3_f,t_Matrix3_f,t_Vector3_f,t_Vector3_f,t_Vector3_f,t_Vector3_f,t_Vector3_f);
	void RayTriangle(t_Vector3_f , t_Vector3_f ,t_Vector3_f , t_Vector3_f , t_Vector3_f ,t_f *, t_f *, t_f *);
	void Expanding(int , int ,int *);
protected:
	void CalcNormal();

	//void DivVoxelNode(int , t_f);
	void DivVoxelSur(int, t_f);

	void DivVoxel();

	t_MatrixX3_f normal;
	t_MatrixX3_f normal_prev;

	t_MatrixX3_f *ToolSurPos;
	t_MatrixX3_i *ToolSurface;
	int ToolSurNum; 	///<術具の表面メッシュ数
	int ToolSurPosNum;	//<術具の表面ノード数
	bool *ToolInFlag; //術具のめり込みフラグ
	VectorXi ToolInFlags;
	int InSurface;    //Surface Mesh number which a tool collides
	t_Vector3_f *ToolInPoint; //術具のめり込み開始位置
	t_MatrixX3_f ToolInPoints;
	t_Vector3_f *ToolRigidContactForce;
	t_MatrixX3_f *SubSurPos;
	t_MatrixX3_i *SubSurface;


	t_MatrixX3_f PrevPos;
	t_MatrixX3_f PrevToolSurPos;
	t_MatrixX3_f NowToolSurPos;


	int SubSurNum;
	int SubSurPosNum;
	t_MatrixX_i Voxel; ///<列：VoxelID,行：そのVoxelに属する表面ノード or Surface番号の列挙
	VectorXi Voxel_num; ///<列:VoxelID,行：そのVoxelに属する表面ノード or Surfaceの数

	t_Vector3_f	Trans;			///< 術具の平行移動量
	t_Matrix3_f	Rot; 		///<術具の回転移動量
	t_Vector3_f	Trans_prev;		///< 術具の平行移動量
	t_Matrix3_f	Rot_prev;	///<術具の回転移動量


	t_Vector3_f	*ToolTrans;			///< 術具の平行移動量へのポインタ
	t_Quaternion_f *ToolRot;		//< 術具の回転移動量へのポインタ

	VectorXi	*SubStatus;///<接触判定対象のStatusベクター
	VectorXi	SubStatusFEM;


	t_VectorX_f	*u;
	unsigned int *ContactNodes;
	unsigned int *SurfaceNodes;
	int *PosNum;
	t_MatrixX3_f *Pos;
	t_MatrixX3_f *InitPos;
	VectorXi *InvUSort;
	VectorXi *USort;
	DetectedCollisions *Collision;
	t_VectorX_f *f_contact;


	int data_num;	///<接触判定データを書き込む場所

	unsigned long long int loop;
	unsigned int total_collision;

	t_MatrixX_i ConnectedNodes; ///<行番号はノード番号（サーフェースのノードのみ）に対応し，行方向にそのノードが接続しているサーフェスノードを示している
	t_MatrixX_i ConnectedNodesNum; ///<上記の行列の各行の列数


	int div;

	VectorXi CollisionStatus; 		///<脳のノードが接触している術具サーフェースの番号（非接触時は-1）
	VectorXi CollisionStatus_prev;	///<CollisionStatusの１ステップ前のデータ
	t_MatrixX_i Grid;;

	// for debug display
	t_MatrixX_f *disp;

	pthread_mutex_t *ToolMutex;




};

} /* namespace std */

#endif /* COLLISIONVOXEL_H_ */
