//ユーザ設定情報を記載する
//辻田

#define SNDBUF_SIZE		65534

//Log関連
#define LOG_PRECISION	15 //logファイルに記載値する精度（桁数表示）

//Viewer関連
#define sampletime		(0.01) //画面の更新周期
#define ForceScale		(0.005)	//力の矢印の長さを決める
#define ForceMax  		(0.01)  //矢印が赤色になる力
#define MaxStress			(500000) //最大主応力（＝赤色）(Pa)
#define GridStep			(0.05)	///<Gridの刻み　[m]
#define GridSize			(0.1)	///<Gridの正方向・負方向長さ　[m]
#define MaxObj			(10) ///<ビューワに読み込む最大オブジェクト数
#define MaxAspirator	(4) ///<吸引管の最大数
#define MaxSpatula	(4) ///<吸引管の最大数
#define ForcedNum (100)				///<強制変位点表示の最大数


//Socket関連
#define SocketPhantomPortR 12344
#define SocketPhantomPortL 12345
#define SimulinkPort		12347

//Simulink関連
#define MaxTimes (10)

//CGsolver関連
#define max_iter	1000 	///< Maximum iteration of the CG solver
#define tol_e		(1e-5f) ///< Maximum error of the CG solver

//FEM関連
//#define MaterialFile	"../../LoadData/shima2/shima2.material"
#define MaterialFile	"../../LoadData/brain/brain.material"

//接触判定関連
#define MaxCollisionPairs (10) ///<接触判定ペアの最大値
#define div_alpha (3)	///<対象とするノード周辺のP1(三角形を構成する対象とするノード以外の点１)方向探索数 >=0
#define div_beta (3)	///<対象とするノードの周辺のP2(三角形を構成する対象とするノード以外の点２)方向探索数 >=0

//VoxelBaseCollisionDetection
//#ifdef EIGEN_USE_MKL_ALL
///KRONOS
//#define VoxelSize	(0.0025)		///<Voxelの一変の長さ[m]
//#define Num_Voxel  (80)			///<1軸正方向のVoxelの数．（全Voxelの数は(2*Num_Voxel)^3)
//#define Num_Div	    (1) ///<Contiunous Collisionの精度 >=1
//#define	 MaxContain (100)		///<一つのVoxelが持てる最大の点数
//#else
///Whistle@CMU
#define VoxelSize_FEM2RID (0.005)		///<Voxelの一変の長さ[m]
#define Num_Voxel_FEM2RID  (50)			///<1軸正方向のVoxelの数．（全Voxelの数は(2*Num_Voxel)^3)
#define Num_Div			    (1) ///<Contiunous Collisionの精度 >=1
#define	MaxContain_FEM2RID (100)		///<一つのVoxelが持てる最大の点

#define VoxelSize_RID2RID (0.01)		///<Voxelの一変の長さ[m]
#define Num_Voxel_RID2RID  (25)			///<1軸正方向のVoxelの数．（全Voxelの数は(2*Num_Voxel)^3)
#define	MaxContain_RID2RID (100)		///<一つのVoxelが持てる最大の点

//pthread
#define SkullToolCDPeriod	(10000) //[us]
#define HapticPeriod		(10000) //[us]
#define FEMPeriod			(30000) //[us]
#define M2SEC				(1./1000.)
#define U2SEC 				(1./1000.*M2SEC)
#define U2NSEC				(1000.)
#define SEC2M				(1000.)
#define SEC2U 				(1000.*SEC2M)
#define SEC2N 			    (1000.*SEC2U) /* The number of nsecs per sec. */

//#endif



//数値計算の精度の定義
#include "Eigen/Dense"
#include "Eigen/SparseCore"
using namespace std;
using namespace Eigen;

#ifdef FLOAT
typedef float t_f;
typedef VectorXf t_VectorX_f;
typedef Vector3f t_Vector3_f;
typedef Quaternionf t_Quaternion_f;
#define glVertex3_f(a,b,c)(glVertex3f(a,b,c))
#define AngleAxis_f(a,b)(AngleAxisf(a,b))
#define glTranslate_f(a,b,c)(glTranslatef(a,b,c))
#define glRotate_f(a,b,c,d)(glRotatef(a,b,c,d))
#else
typedef double t_f;
typedef VectorXd t_VectorX_f;
typedef Vector3d t_Vector3_f;
typedef Quaterniond t_Quaternion_f;
#define glVertex3_f(a,b,c)(glVertex3d(a,b,c))
#define AngleAxis_f(a,b)(AngleAxisd(a,b))
#define glTranslate_f(a,b,c)(glTranslated(a,b,c))
#define glRotate_f(a,b,c,d)(glRotated(a,b,c,d))
#endif

typedef Matrix<t_f,Dynamic,Dynamic,RowMajor> t_MatrixX_f;
typedef Matrix<t_f,4,4,RowMajor> t_Matrix4_f;
typedef Matrix<t_f,3,3,RowMajor> t_Matrix3_f;
typedef Matrix<t_f,Dynamic,3,RowMajor> t_MatrixX3_f;
typedef Matrix<t_f,Dynamic,4,RowMajor> t_MatrixX4_f;
typedef Matrix<int,Dynamic,Dynamic,RowMajor> t_MatrixX_i;
typedef Matrix<int,Dynamic,2,RowMajor> t_MatrixX2_i;
typedef Matrix<int,Dynamic,3,RowMajor> t_MatrixX3_i;
typedef Matrix<int,Dynamic,4,RowMajor> t_MatrixX4_i;


typedef Matrix<t_f, 6,  6> t_Matrix6_f;
typedef Matrix<t_f, 6, 12> t_Matrix6_12_f;
typedef Matrix<t_f, 12,12> t_Matrix12_f;
typedef Eigen::Triplet<t_f> T;

// RowMajor format is better for both CPU and GPU.
typedef SparseMatrix<t_f, RowMajor> t_SparseMatrix_f;
typedef SparseMatrix<int, RowMajor> t_SparseMatrix_int;





