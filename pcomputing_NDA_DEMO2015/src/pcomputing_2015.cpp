/*! \file pcomputing.cpp
  \brief A main file of a neurosurgery simulator

  The program options are changed by this file.


  \version   3.0
  \author Teppei Tsujita
  \date   Created:　Nov. 21, 2012

  \author Kazuya Sase
  \date   Created:

  \author Akira Fukuhara
  \date   Created:

  <B>Supervisor:</B>  \n
  Atsushi  Konno\n
  <B>Location:</B>  \n
  Hokkaid University  \n
  <B>Supervisor:</B>  \n
  Masaru Uchiyama\n
  <B>Location:</B>  \n
  Tohoku University \n
 */
#include "define.h"
#include <stdio.h>
#include <iostream>
#include <stdlib.h>
#include <pthread.h>
#include "FEM.h"
#include "StiffnessWarpingFEM.h"
#include "GetTimeofDay.h"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pthread.h>
#include <sys/wait.h>
#include "Log.h"
#include "CoinDf.h"
#include "HapticDevice.h"
#include "Skull.h"
#include "Aspirator.h"
#include "Spatula.h"
#include "CollisionManager.h"
#include "GetTime.h"


using namespace std;
using namespace Eigen;

FEM *brain1;
Aspirator *rightTool;
Spatula *leftTool;
CollisionManager CM,CM2;
GetTime GT(MaxTimes);


#ifdef HAPTIC
//術具モデルの宣言 位置・姿勢の指定
bool button1 = false;
bool button2 = false;
t_Vector3_f toolPos;
double th = 0./180.*M_PI;
t_Quaternion_f toolRot(cos(th/2.0),-sin(th/2.0),0.,0.); //X軸回転


void* SocketThread(void *param) {

	t_Vector3_f ComForce;
	CoinDf *viewer=(CoinDf *)param;
	HapticDevice phantom(SocketPhantomPortR); // ソケット通信のサーバを立てクライアントのアクセスを待つ(Listen)
	int msg;
	while(1){
#ifdef MAGLEV
		phantom.getMsg(&msg);//Waiting Maglev Initialization
		cout << "Message From Maglev= " << msg<<endl;

		switch(msg){
		case TakeOff:
		{
			viewer->SetWaitHaptic();
			break;
		}
		case Ready:
		{
			viewer->SetStart();
			break;
		}
		default:
		{
			break;
		}
		}
		if(msg==Ready) break;
#endif

		// 接続が切れるまでループ


#ifdef MAGLEV
		while (phantom.state() == HapticDevice::Online){
			int toHaptic,fromHaptic;
			if(viewer->GetSimState()==STOP)toHaptic=1;
			else toHaptic=0;
			phantom.getPosRot(toolPos, toolRot, button1, button2,fromHaptic);	// ファントム手先位置受信(read)
			ComForce=leftTool->Force+leftTool->RigidContactForce;
			phantom.setForce(ComForce,toHaptic);		// ファントム目標反力送信(write)
			if(fromHaptic!=Ready){
				viewer->Exit();
				return NULL;
			}
			leftTool->CalcPos(toolPos, toolRot);
			CM2.detect();
		}
#else
		phantom.getPosRot(toolPos, toolRot);	// ファントム手先位置受信(read)
		//ComForce=leftTool->Force+leftTool->RigidContactForce;
		//ComForce(0)=0.;
		//ComForce(1)=0.;
		//ComForce(2)=0.;
		ComForce=leftTool->Force;
		phantom.setForce(ComForce);		// ファントム目標反力送信(write)

		t_Quaternion_f trans1,trans2,trans3,RotOffset;
		trans1=t_Quaternion_f(cos(M_PI),0,0.,-sin(M_PI));
		trans2=t_Quaternion_f(cos(M_PI/2),sin(M_PI/2),0,0);
		trans3=t_Quaternion_f(cos(M_PI/2),0,sin(M_PI/2),0);

		RotOffset=t_Quaternion_f(cos(-M_PI/4/2),0,-sin(-M_PI/4/2),0.);
		toolPos(0)=toolPos(0)+0.05;
		toolPos(1)=toolPos(1)+0.03;
		toolPos(2)=toolPos(2)+0.06;
		toolRot.w()=0.;
		toolRot.x()=-0.081;
		toolRot.y()=0.;
		toolRot.z()=0.99;
		leftTool->CalcPos(toolPos, trans1*trans3*trans2*RotOffset*toolRot);
		CM2.detect();
		usleep(2000);
		if(viewer->GetSimState()==STOP) {
			cout << "Socket End" << endl;
			return NULL;
		}
#endif
		//cout << toolPos << endl;


	}
#endif


}




void* ComputeThread(void *param) {

	// 剛性マトリクスの計算
	brain1->CalcKMatrix();
	brain1->CalcMMatrix();

	unsigned long int loop = 100000;

	ViewerMessage* VM;
	VM=(ViewerMessage *)param;

	for (int i = 0; i < loop; i++) {

		int state_check=true;
		while(state_check){
			cout <<"SimState>" <<VM->SimState << endl;
			switch(VM->SimState){
			case START:
				state_check=false;
				break;
			case PAUSE:
				sleep(1);
				break;
			case WAIT_HAPTIC:
				sleep(1);
				break;
			case STOP:

				return NULL;
			default:
				break;
			}
		}

		GT.get(i);

#ifdef HAPTIC

		//leftTool->CalcPos(toolPos, toolRot);
#else
		//術具の位置姿勢の更新（ファントムを使わない場合向け）
		t_f theta;
		t_f x,y,z;
		theta=0;
		x=-0.02;
		y=0.015;
		z=-0.04*sin(i*1./180*M_PI);
		leftTool->CalcPos(t_Vector3_f(x,y,z), t_Quaternion_f(cos(theta/2),0.,-sin(theta/2),0.));
#endif
		GT.get(i);//1

		//接触判定
		CM.detect();
		GT.get(i);//2
		// 要素の剛体回転成分抽出と全体剛性マトリクス作成
		//brain1->UpdateRotAndK(true);
		GT.get(i);//3
		// 境界条件の設定
		//brain1->UcontactDisplacement(rightTool->button, rightTool->Trans);
		brain1->UcontactDisplacement(leftTool->Trans);
		GT.get(i);//4
		// 変形計算
		brain1->UfreeDispDynamic(0.1);
		//brain1->UfreeDisplacement();
		GT.get(i);//5
		// 主応力計算
		//brain1->CalcPrincipalStress();
		GT.get(i);//6
		// 破壊処理
		//while(brain1->RemoveElement()){;};
		GT.get(i);//7
		//強制変位点の力の計算
		brain1->ContactForce(leftTool->Force);
		GT.get(i);//8
		// 描画用データの更新
		brain1->updateDrawData();
		GT.get(i);//9

		VM->loop=i;

		//cout << "TotalTime =" << GT.StartToNow() << endl;




	}
	return NULL;
}

int main(int argc, char **argv) {



	Eigen::initParallel();
	CoinDf viewer;
	pthread_t ptCom,ptSock;
#ifdef HAPTIC
	pthread_create(&ptSock, NULL, SocketThread, (void*)&viewer);
#endif



	brain1 = new FEM("../conf/BrainFFSW01_7375.conf",t_Vector3_f(0.005,0.0,0.01), t_Quaternion_f(cos(M_PI/2./2),0,0,-sin(M_PI/2./2)),0.9);
	//brain1 = new FEM("../conf/vessel.conf",t_Vector3_f(1.6,0.06,0.1), t_Quaternion_f(cos(M_PI/2./2),0,0,-sin(M_PI/2.)),1.);
	//brain1 = new FEM("../conf/vessel.conf",t_Vector3_f(-0.05,1.6,0.), t_Quaternion_f(cos(M_PI/2/2),0,-sin(M_PI/2/2),0.),1.);
	double th = M_PI/3.0;
	rightTool = new Aspirator("../Model/hakurishi.msh", t_Vector3_f(0, 0, 1.), t_Quaternion_f(cos(0/2),-sin(0/2),0,0));
	leftTool = new Spatula("../Model/spatula_L.msh",	"../Model/spatula_L_collision_detection2.msh",
			t_Vector3_f(0.03, 0.0, 0.10), t_Quaternion_f(cos(-M_PI/4/2),0,-sin(-M_PI/4/2),0.));//左脳上部
	Skull skull("../Model/skulMRI03_Small.msh", t_Vector3_f(0.002, -0.025, 0.039), t_Quaternion_f(cos(M_PI/2),0,0.,-sin(M_PI/2)));

	pthread_create(&ptCom, NULL, ComputeThread, (void*)&viewer.VM);

	//接触判定ペアの指定
	//CM2.add(&skull,leftTool);
	CM.add(brain1,leftTool);

	// ビューワの設定・起動
	// 描画する対象を加える
	viewer.add(brain1);
	viewer.add(&skull);
	//viewer.add(rightTool);
	viewer.add(leftTool);
	viewer.add(&CM);
	//viewer.add(&CM2);




	viewer.VM.SimState=PAUSE;
	viewer.InitViewr(argc,argv);

	////////////ビューワが終わるまで待つ///////////////
	//pthread_join(ptCom, NULL);
#ifdef HAPTIC
	//pthread_join(ptSock, NULL);
	//int status;
	//waitpid(pid,&status,0);
#endif
	cout << "Main End" << endl;


	return EXIT_SUCCESS;


}

/*! \mainpage　NeurosurgerySimulator Project
 * \~English
 * \~Japanese
 * \section 注意事項
 * \subsection 最低限のルール
 * - 自分の作成した関数・クラス・変数にコメントを入れる．
 * - マジックナンバーをできる限り排除する．
 * - 成果をみんなで共有しやすいように，他者に思いやりをもってコードを書く．
 * \subsection 変数定義
 * プリプロセッサ定義で計算精度を単精度か倍精度に切り替えれるようにするために，double, float, MatrixXdなどを直接コード内で指定しない．
 * 以下に型宣言の例を示す．これらの宣言はdefine.hに含まれている．
 * - t_f: double or float;
 * - t_MatrixX_f: MatrixXf or MatrixXd
 * - t_Matrix4_f: Matrix4f or Matrix4d
 * - t_VectorX_f: VectorXf or VectlsorXd
 * - t_Matrix3_f: Matrix3f or Matrix3d]
 * これらの値はすべて，RowMajorで格納することとしている．（EigenのデフォルトはColumMajorなので注意）
 * キャッシュヒットを増やすために，メモリアクセスが連続的になるようにアクセスすることが重要である．
 * \subsection スパース行列格納方式
 * cusparseでは，CSR形式が標準であるため，GPUを用いたスパースソルバを使用する場合はRowMajorで行列を格納する必要がある．プリプロセッサ定義GPGPUで自動的に切り替わるように下記型を定義している．
 * これらの宣言はdefine.hに含まれている．
 * - t_SparseMatrix_f: SparseMatrix<t_f>　or SparseMatrix<t_f, RowMajor>
 * - t_SparseMatrix_int: SparseMatrix<int> or SparseMatrix<int, RowMajor>

 *
 * \section depend 必要ライブラリ等
 * - 算術：Eigen 3.1.4 (本パッケージはpcomputingのソース内に含まれています）
 * - 可視化：GL, GLU, glut, SoQT, Coin, glew
 * - スパースソルバ：cuda_solver(辻田作成), cuda, cublas, cusparse
 *
 * \section coption コンパイラオプション
 * \subsection プリプロセッサ定義
 * - USE_HT: ハイパースレッディングを使う                                                                |
 * - FLOAT:計算を単精度で行う
 * - GPGPU：スパースソルバにCUDAを使用する
 * - EIGEN_NO_DEBUG:Eigenのassertionを無効にする（少し高速化するらしい）
 * - EIGEN_PERMANENTLY_DISABLE_STUPID_WARNINGS:
 * - EIGEN_USE_MKL_ALL:eigenのバックエンドとしてIntel MKLを使用する
 * - HAPTIC: ハプティックインタフェースを使う
 *
 * \section date 更新履歴
 * \date Ver.2.5 :Aug. 28, 2012
 * - Initial release of a Neurosurgery simulator based on sparse matrices.
 * \date Ver.2.9.5 :Jul. 2, 2013
 * - Adding sparse solver using GPU
 */

