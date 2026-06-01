/*
 * CoinDf.cpp
 *
 *  Created on: 2012/08/25
 *      Author: tsujita
 */
#include <stdio.h>
#include <iostream>
#include <stdlib.h>
#include <math.h>
#include "CoinDf.h"
#include "CalcData.h"
#include "VRData.h"
#include "define.h"


using namespace std;



/**
 * @brief スカラー値(最小値0.0-最大値1.0)をRGB色に変換する
 * @param value スケールされた値 ( 0 - 1 )
 * @param color[4] 色の配列出力先
 */
void colorEquation(float value, GLfloat color[4]);

/**
 * @brief カメラの回転クオータニオンを生成する
 *
 * Coin用のlookAt関数。SoPerspectiveCameraクラスはPointAtメソッドを持っているが、
 * このメソッドが動作しなかったため自作した。vupは正規化する必要はない。
 * vupが視点方向と平行になる場合の動作は保証しないので、
 * 使用者はそのような状況が起きないように配慮すること。
 * 生成されたクオータニオンは次の用にSoPerspectiveCameaクラスのメンバorientationのメソッドsetValueに与えて使用する。
 * camera->orientation.setValue(q.x(), q.y(),	q.z(), q.w());
 *
 * @param Pcamera カメラの位置
 * @param Ptarget カメラの視点
 * @param vup カメラの上方向
 */
t_Quaternion_f lookAtRot(t_Vector3_f& Pcamera, t_Vector3_f& Ptarget, t_Vector3_f& vup);


CoinDf::CoinDf():Mode(Normal) {
	VM.SimState=PAUSE;
	VM.loop=0;
	VS.grid=false;
	num_obj=0;
	num_ref_obj=0;
	num_aspirator=0;
	num_spatula=0;
}

CoinDf::~CoinDf() {

}

void CoinDf::InitViewr(int argc, char ** argv) {
	glutInit(&argc, argv);

	/****** Initialize Inventor and Qt *****/
	mainWin=SoQt::init(argc, argv, argv[0]);
	if (mainWin == NULL) {
		printf("SoQt init error.\n");
		exit(1);
	}
	/* 描画設定の開始 */
	root = new SoSeparator;
	root->ref(); // 参照番号を+1する


	/* ********************** カメラと視点 *********************** */
	/* カメラの設定 */
	camera = new SoPerspectiveCamera;
	t_Vector3_f cPos(0.2, 0.0, 0.2);
	t_Vector3_f cTar(0.0, 0.0, 0.0);
	t_Vector3_f vup(0,0,1);
	camera->position.setValue((float)cPos(0),(float)cPos(1),(float)cPos(2));	// カメラの位置の設定
	camera->focalDistance.setValue((double)(cTar-cPos).norm());	// カメラの焦点距離 (マウスドラッグによる回転の中心)
	camera->nearDistance.setValue(0.001);	// カメラから視体積の手前側面までの距離の設定
	camera->farDistance.setValue(100.0);	// カメラから視体積の奥側面までの距離の設定
	cam_q = lookAtRot(cPos, cTar, vup);
	camera->orientation.setValue(cam_q.x(), cam_q.y(), cam_q.z(), cam_q.w());
	root->addChild(camera);

	//For Smooth Shading
	light = new SoLightModel;
	light->model.setValue(SoLightModel::PHONG);
	root->addChild(light);
	hints = new SoShapeHints;
	hints->creaseAngle.setValue(pi); // pi : smooth shading, 0.5: default
	root->addChild(hints);

#ifdef Shader

	////For GLSL
	// Initialize and set the vertex shader
	SoVertexShader* VertexShader = new SoVertexShader;
	// Initialize and set the fragment shader
	SoFragmentShader* FragmentShader = new SoFragmentShader;
	// Specify the vertex and fragment shaders
	VertexShader->sourceProgram.setValue("../src/shader/PixelLightingVtx.glsl");
	FragmentShader->sourceProgram.setValue("../src/shader/PixelLightingFrag.glsl");
	// Initialize and set the shader program
	shaderProgram = new SoShaderProgram;
	shaderProgram->shaderObject.set1Value(0, VertexShader);
	shaderProgram->shaderObject.set1Value(1, FragmentShader);
#endif



	/* ********************** parts 作成 ************************* */
	// objectの追加

	if(num_obj>MaxObj){
		cout << "Error: Object added to the viewer is too many." << endl;
		exit(1);
	}
	for(volatile int i=0;i<num_obj;++i)mem_fun(addobj[i])(this);


	// 透明な球
	// OpenGLで描画したオブジェクトが勝手にクリッピングされることを防ぐ
	// シーンのすべてを見えるようにするビューワのボタンが使えなくなるので注意
	// OpenGLを使っていないときは消すべき
	SoSphere *sphere = new SoSphere;
	sphere->radius.setValue(1);
	SoMaterial *toumei = new SoMaterial;
	toumei->transparency.setValue(1.0);
	root->addChild(toumei);
	root->addChild(sphere);

	// Gridの作成
	gridObject = new SoSeparator;
	root->addChild(gridObject);

	// 強制変位点の描画
	FnodeObject = (SoSeparator **)malloc(sizeof(SoSeparator*) * ForcedNum);
	FnodeMaterial = (SoMaterial **)malloc(sizeof(SoMaterial*) * ForcedNum);
	FnodePos = (SoTransform **)malloc(sizeof(SoTransform*) * ForcedNum);
	FnodeSphere = (SoSphere **)malloc(sizeof(SoSphere*) * ForcedNum);
	MakeForcedNodes();
	for(int i=0;i<ForcedNum;++i)root->addChild(FnodeObject[i]);


	/******************* アイドルコールバックの設定 *********************/
	SoCallback *my_callback = new SoCallback;
	my_callback->setCallback(ShowDataDf, this); // 暇な時に回すコールバック関数を指定
	root->addChild(my_callback);

	/********************** Timer Sensor *************************/
	SoTimerSensor *moving_sensor = new SoTimerSensor(ShowBrainDf, this); // 一定の時間間隔で回すコールバック関数を指定
	moving_sensor->setInterval(sampletime); // 呼び出す時間間隔を設定
	moving_sensor->schedule();

	/******************* キーボードイベント **********************/
	SoEventCallback *my_event_cb = new SoEventCallback;
	my_event_cb->addEventCallback(SoKeyboardEvent::getClassTypeId(),
			MyKeyPressCBDf, this); // キーボード入力があったときに呼び出すコールバック関数を指定
	root->addChild(my_event_cb);

	/******************* Message **********************/
	SoFont *myFont = new SoFont;
	myFont->name.setValue("Arial");
	myFont->size.setValue(24.0);
	root->addChild(myFont);

	const char *str[]={"Do not touch the handle"};
	MakeMsg(str,sizeof(str));

	/************* 高機能ビューワ・オブジェクトの生成 ************/
	viewer = new SoQtExaminerViewer(mainWin);
	viewer->setSceneGraph(root);	// シーングラフを設定
	viewer->setTitle("Brain Surgery Simulation");	//ウィンドウのタイトルを設定
	viewer->setViewing(0);
	viewer->setFeedbackVisibility(1);	// 座標変換前の座標系を描画
	viewer->setBackgroundColor(SbColor(0, 0, 0));	// 背景の色を設定
	//viewer->setWireframeOverlayColor(SbColor(1,1,1));
	//viewer->setDrawStyle(SoQtExaminerViewer::STILL,SoQtExaminerViewer::VIEW_WIREFRAME_OVERLAY);

	SbVec2s size(1000, 1000);
	viewer->setSize(size);
	viewer->show();



	SoQt::show(mainWin);
	SoQt::mainLoop();



	//delete viewer;
	free(FnodeObject);
	free(FnodeMaterial);
	free(FnodePos);
	free(FnodeSphere);


	root->unref(); // 参照番号を-1
	SoQt::done();
	this->VM.SimState=STOP;



}

/*!
 * \brief ビューワに脳モデルを追加する
 * \author tsujita
 * \date Ver. 1 :Jan. 13, 2014
 * \~Japanese
 * ビューワに脳モデルを追加する．
 * @param obj StiffnessWarpingFEMクラスのインスタンス
 */
void CoinDf::add(StiffnessWarpingFEM* obj){
	brain=obj;
	addobj[num_obj]=&CoinDf::MakeBrain;
	refobj[num_ref_obj]=&CoinDf::RefreshBrain;
	++num_obj;
	++num_ref_obj;
}

/*!
 * \brief ビューワに脳モデルを追加する
 * \author tsujita
 * \date Ver. 1 :Jan. 22, 2014
 * \~Japanese
 * ビューワに脳モデルを追加する．
 * @param obj FEMクラスのインスタンス
 */
void CoinDf::add(FEM* obj){
	brain=obj;
	addobj[num_obj]=&CoinDf::MakeBrain;
	refobj[num_ref_obj]=&CoinDf::RefreshBrain;
	++num_obj;
	++num_ref_obj;
}

/*!
 * \brief ビューワに頭蓋骨モデルを追加する．
 * \author tsujita
 * \date Ver. 1 :Jan. 13, 2014
 * \~Japanese
 * ビューワに頭蓋骨モデルを追加する．
 * @param obj Skullクラスのインスタンス
 */
void CoinDf::add(Skull* obj){
	skull=obj;
	addobj[num_obj]=&CoinDf::MakeSkull;
	++num_obj;
}

/*!
 * \brief ビューワに吸引管モデルを追加する．
 * \author tsujita
 * \date Ver. 1 :Jan. 13, 2014
 * \~Japanese
 * ビューワに吸引管モデルを追加する．
 * @param obj Skullクラスのインスタンス
 */
void CoinDf::add(Aspirator* obj){
	aspirator[num_aspirator]=obj;
	addobj[num_obj]=&CoinDf::MakeAspirator;
	refobj[num_ref_obj]=&CoinDf::RefreshAspirator;
	++num_obj;
	++num_aspirator;
	++num_ref_obj;
}

/*!
 * \brief ビューワに脳ベラモデルを追加する．
 * \author tsujita
 * \date Ver. 1 :Jan. 13, 2014
 * \~Japanese
 * ビューワに脳ベラモデルを追加する．
 * @param obj Skullクラスのインスタンス
 */
void CoinDf::add(Spatula* obj){
	spatula[num_spatula]=obj;
	addobj[num_obj]=&CoinDf::MakeSpatula;
	refobj[num_ref_obj]=&CoinDf::RefreshSpatula;
	++num_obj;
	++num_spatula;
	++num_ref_obj;
}

/*!
 * \brief ビューワにコリジョンマネージャの情報を追加する
 * \author tsujita
 * \date Ver. 1 :Jan. 13, 2014
 * \~Japanese
 * ビューワにコリジョンマネージャの情報を追加する
 * @param obj CollisionManagerクラスのインスタンス
 */
void CoinDf::add(CollisionManager* obj){
	CM=obj;
}



/*!
 * \brief 脳モデルを作る
 * \date Ver. 1 :Jan. 13, 2014　辻田改変：SetTriangle関数を使うように変更
 */
void CoinDf::MakeBrain(){

	/* 生体組織モデル */
	VoBrain.Object = new SoSeparator;
	SoComplexity *complexity = new SoComplexity;
	VoBrain.Material= new SoMaterial;
	VoBrain.Coords = new SoCoordinate3;
	VoBrain.Faceset = new SoFaceSet;
	complexity->value = 1.0;
	VoBrain.Material->ambientColor.setValue(0, 0, 0);
	VoBrain.Material->diffuseColor.setValue(0.8, 0.5, 0.5);
	VoBrain.Material->transparency.setValue(0);
	VoBrain.Material->specularColor.setValue(0.6,0.6, 0.6);
	VoBrain.Material->shininess.setValue(1);

	pthread_mutex_lock(&brain->mutex);
	SetTriangle(brain->SurNum, brain->Surface.data(),brain->Pos.data(),
			VoBrain.Coords, VoBrain.Faceset);
	pthread_mutex_unlock(&brain->mutex);

	// ワイヤーフレームの描画はViewerの右クリックで設定する．

	// 面の描画
	SoDrawStyle *filledStyle;
	filledStyle = new SoDrawStyle;
	filledStyle->style = SoDrawStyle::FILLED;
	VoBrain.Object->addChild(filledStyle);
	VoBrain.Object->addChild(VoBrain.Material);
	VoBrain.Object->addChild(VoBrain.Coords);
	VoBrain.Object->addChild(complexity);
	VoBrain.Object->addChild(VoBrain.Faceset);
#ifdef Shader
	VoBrain.Object->insertChild(shaderProgram, 0);
#endif
	root->addChild(VoBrain.Object);
}

/*!
 * \brief 吸引管モデルを作る
 * \date Ver. 1 :Jan. 13, 2014
 * \author 辻田
 *
 * 吸引管モデルを作成する．この関数上でSetTriangleをすると，画面が更新されずに残ってしまう．
 */
void CoinDf::MakeAspirator(){
	SoDrawStyle *filledStyle[num_aspirator];
	SoComplexity *complexity[num_aspirator];


	//先端の球
	SoMaterial*redPlastic[num_aspirator];
	SoSphere *tipSphere[num_aspirator];



	for(int idx=0;idx<num_aspirator;++idx){
		VoAspirator[idx].Object = new SoSeparator;
		VoAspirator[idx].Coords = new SoCoordinate3;
		VoAspirator[idx].Faceset = new SoFaceSet;
		VoAspirator[idx].Material = new SoMaterial;
		VoAspirator[idx].Material->ambientColor.setValue(0.8,  0.8,  0.8);
		VoAspirator[idx].Material->diffuseColor.setValue(1,  1,  1);
		VoAspirator[idx].Material->transparency.setValue(0);
		VoAspirator[idx].Material->specularColor.setValue(1, 1, 1);
		VoAspirator[idx].Material->shininess.setValue(0.5);
		filledStyle[idx] = new SoDrawStyle;
		filledStyle[idx]->style = SoDrawStyle::FILLED;
		complexity[idx] = new SoComplexity;
		complexity[idx]->value = 1.0;
		//先端の球
		redPlastic[idx]= new SoMaterial;
		redPlastic[idx]->diffuseColor.setValue(1,0,0);
		tipSphere[idx]= new SoSphere;
		tipSphere[idx]->radius.setValue(0.001);

//		pthread_mutex_lock(&aspirator[idx]->mutex);
//		SetTriangle(aspirator[idx]->SurNum,	aspirator[idx]->Surface.data(),aspirator[idx]->Pos.data(),
//				VoAspirator[idx].Coords, VoAspirator[idx].Faceset);
//		pthread_mutex_unlock(&aspirator[idx]->mutex);

		// 面の描画
		VoAspirator[idx].Object->addChild(filledStyle[idx]);
		VoAspirator[idx].Object->addChild(VoAspirator[idx].Material);
		VoAspirator[idx].Object->addChild(VoAspirator[idx].Coords);
		VoAspirator[idx].Object->addChild(complexity[idx]);
		VoAspirator[idx].Object->addChild(VoAspirator[idx].Faceset);

		// 先端の球

		VoAspirator[idx].TipPos = new SoTransform;
		//VoAspirator[idx].TipPos->translation.setValue(aspirator[idx]->Trans(0),aspirator[idx]->Trans(1),aspirator[idx]->Trans(2));

		VoAspirator[idx].Object->addChild(VoAspirator[idx].TipPos);
		VoAspirator[idx].Object->addChild(redPlastic[idx]);
		VoAspirator[idx].Object->addChild(tipSphere[idx]);
#ifdef Shader
		VoAspirator[idx].Object->insertChild(shaderProgram, 0);
#endif
		root->addChild(VoAspirator[idx].Object);
	}

}


/*!
 * \brief 脳ベラモデルを作る
 * \date Ver. 1 :Jan. 13, 2014
 * \author 辻田
 *
 * 脳ベラモデルを作成する．この関数上でSetTriangleをすると，画面が更新されずに残ってしまう．
 */
void CoinDf::MakeSpatula(){
	SoDrawStyle *filledStyle[num_spatula];
	SoComplexity *complexity[num_spatula];

	//先端の球
	SoMaterial*redPlastic[num_spatula];
	SoSphere *tipSphere[num_spatula];


	for(int idx=0;idx<num_spatula;++idx){
		VoSpatula[idx].Object = new SoSeparator;
		VoSpatula[idx].Coords = new SoCoordinate3;
		VoSpatula[idx].Faceset = new SoFaceSet;
		VoSpatula[idx].Material = new SoMaterial;
		VoSpatula[idx].Pos = new SoTransform;
		VoSpatula[idx].Material->ambientColor.setValue(0.2,  0.2,  0.2);
		VoSpatula[idx].Material->diffuseColor.setValue(0.5,  0.5,  0.5);
		VoSpatula[idx].Material->transparency.setValue(0.5);
		VoSpatula[idx].Material->specularColor.setValue(1, 1, 1);
		VoSpatula[idx].Material->shininess.setValue(1);



		filledStyle[idx] = new SoDrawStyle;
		filledStyle[idx]->style = SoDrawStyle::FILLED;
		complexity[idx] = new SoComplexity;
		complexity[idx]->value = 1.0;
		//先端の球
		redPlastic[idx]= new SoMaterial;
		redPlastic[idx]->diffuseColor.setValue(1,0,0);
		redPlastic[idx]->transparency.setValue(1);
		tipSphere[idx]= new SoSphere;
		tipSphere[idx]->radius.setValue(0.001);


////		VoSpatula[idx].Pos->translation.setValue(0.,0.,0.);
////		VoSpatula[idx].Pos->translation.setValue(spatula[idx]->Pos(0),spatula[idx]->Pos(1),spatula[idx]->Pos(2));
////		VoSpatula[idx].Pos->rotation.setValue(spatula[idx]->Rot.w(),spatula[idx]->Rot.x(),spatula[idx]->Rot.y(),spatula[idx]->Rot.z());
////		VoSpatula[idx].Pos->rotation.setValue(cam_q.w(),cam_q.x(),cam_q.y(),cam_q.z());
////		VoSpatula[idx].Pos->rotation.setValue(1.,0.,0.,0.);
//		t_MatrixX3_f InitPosRot;
//		InitPosRot.resize(3,spatula[idx]->InitPos.rows());
//		t_Quaternion_f InitPosQ, PosQ;
//		t_Quaternion_f rigid_q1(cos(M_PI/2),-sin(M_PI/2),0.,0.);
//		t_Quaternion_f rigid_q2(cos(-M_PI/4/2),0,-sin(-M_PI/4/2),0.);
//		for(int i=0;i<spatula[idx]->InitPos.rows();i++){
//			//InitPosQ = t_Quaternion_f(0, spatula[idx]->InitPos(i,0), spatula[idx]->InitPos(i,1), spatula[idx]->InitPos(i,2));
//			InitPosQ = t_Quaternion_f(0, spatula[idx]->InitPos(i,0), spatula[idx]->InitPos(i,1), spatula[idx]->InitPos(i,2));
//			PosQ = rigid_q1.inverse() * InitPosQ * rigid_q1;
////			PosQ = rigid_q2.inverse() * PosQ * rigid_q2;
//			InitPosRot.row(i) = PosQ.vec().transpose();
//		}
////		pthread_mutex_lock(&spatula[idx]->mutex);
//		//SetTriangle(spatula[idx]->SurNum,	spatula[idx]->Surface.data(),spatula[idx]->InitPos.data(),
//			//	VoSpatula[idx].Coords, VoSpatula[idx].Faceset);
//		SetTriangle(spatula[idx]->SurNum,	spatula[idx]->Surface.data(),InitPosRot.data(),
//						VoSpatula[idx].Coords, VoSpatula[idx].Faceset);
////		pthread_mutex_unlock(&spatula[idx]->mutex);



		// 面の描画
		VoSpatula[idx].Object->addChild(VoSpatula[idx].Pos);
		VoSpatula[idx].Object->addChild(filledStyle[idx]);
		VoSpatula[idx].Object->addChild(VoSpatula[idx].Material);
		VoSpatula[idx].Object->addChild(VoSpatula[idx].Coords);
		VoSpatula[idx].Object->addChild(complexity[idx]);
		VoSpatula[idx].Object->addChild(VoSpatula[idx].Faceset);

		// 先端の球
		VoSpatula[idx].TipPos = new SoTransform;

		VoSpatula[idx].Object->addChild(VoSpatula[idx].TipPos);
		VoSpatula[idx].Object->addChild(redPlastic[idx]);
		VoSpatula[idx].Object->addChild(tipSphere[idx]);
#ifdef Shader
		VoSpatula[idx].Object->insertChild(shaderProgram, 0);
#endif
		root->addChild(VoSpatula[idx].Object);
	}

}


/*!
 * \brief 三角形メッシュを登録する
 *
 * @param SurNum 表面メッシュの数
 * @param Surface 表面メッシュのノード番号配列へのポインタ
 * @param Pos ノードの位置情報配列へのポインタ
 * @param Coords 登録したいSoCoordinate3へのポインタ
 * @param Faceset 登録したSoFaceSetへのポインタ
 *
 * 三角形メッシュをSoCoordinate3とSoFaceSetに登録する．
 *
 * \sa SetTriangle(int SurNum, int PosNum,SoCoordinate3 *Coords, SoFaceSet *Faceset,int SurNumMax)
 *
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
 */
void CoinDf::SetTriangle(
		int SurNum,
		int *Surface,t_f *Pos,
		SoCoordinate3 *Coords, SoFaceSet *Faceset){
	SetTriangle(SurNum,Surface,Pos,Coords,Faceset,SurNum);

}

/*!
 * \brief 三角形メッシュを登録する
 *
 * @param SurNum 表面メッシュの数
 * @param Surface 表面メッシュのノード番号配列へのポインタ
 * @param Pos ノードの位置情報配列へのポインタ
 * @param Coords 登録したいSoCoordinate3へのポインタ
 * @param Faceset 登録したSoFaceSetへのポインタ
 * @param SurNumMax 表面メッシュの最大数
 *
 * 三角形メッシュをSoCoordinate3とSoFaceSetに登録する．
 *
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
  */
void CoinDf::SetTriangle(
		int SurNum,
		int *Surface, t_f *Pos,
		SoCoordinate3 *Coords, SoFaceSet *Faceset,
		int SurNumMax){

	int* numvertices = new int[SurNumMax];
	for (int i = 0; i < SurNumMax; i++)
		numvertices[i] = 3;
	float pos[3];
	for(int i=0;i<SurNumMax;i++){
		for(int j=0;j<3;j++){
			if(i<SurNum){
				for(int k=0;k<3;k++)
					//pos[k]=(float)Pos[Surface[i+j*SurNum]+k*PosNum]; // 列指向
					pos[k]=(float)Pos[Surface[i*3+j]*3+k]; // 行指向
			}else{
				for(int k=0;k<3;k++)
					pos[k]=0.;
			}
			Coords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
		}
	}
	Faceset->numVertices.setValues(0, SurNumMax, numvertices);
	delete[] numvertices;
}

/*!
 * \brief 頭蓋骨を作成する
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
 */
void CoinDf::MakeSkull(){

	VoSkull.Material = new SoMaterial;
	VoSkull.Material->ambientColor.setValue(0.55,  0.55,  0.5);
	VoSkull.Material->diffuseColor.setValue(0.85,  0.85,  0.8);
	VoSkull.Material->transparency.setValue(0);
	//VoSkullMaterial->specularColor.setValue(.95, 0.95, 0.9);
	//VoSkullMaterial->shininess.setValue(1);
	VoSkull.Object = new SoSeparator;
	SoComplexity *complexity = new SoComplexity;
	VoSkull.Coords = new SoCoordinate3;
	VoSkull.Faceset = new SoFaceSet;
	complexity->value = 1.0;

	SoDrawStyle *filledStyle;
	filledStyle = new SoDrawStyle;
	filledStyle->style = SoDrawStyle::FILLED;

	pthread_mutex_lock(&skull->mutex);
	SetTriangle(skull->SurNum, skull->Surface.data(),skull->Pos.data(),
			VoSkull.Coords, VoSkull.Faceset);
	pthread_mutex_unlock(&skull->mutex);

	// 面の描画
	VoSkull.Object->addChild(filledStyle);
	VoSkull.Object->addChild(VoSkull.Material);
	VoSkull.Object->addChild(VoSkull.Coords);
	VoSkull.Object->addChild(complexity);
	VoSkull.Object->addChild(VoSkull.Faceset);

	root->addChild(VoSkull.Object);

}



void CoinDf::MakeForcedNodes(){

	for(int idx=0;idx<ForcedNum;++idx){

		//球
		FnodeObject[idx] =new SoSeparator;
		FnodeMaterial[idx]=new SoMaterial;
		FnodePos[idx]= new SoTransform;
		FnodeSphere[idx] = new SoSphere;

		FnodeMaterial[idx]->ambientColor.setValue(0.,0.,1.);
		FnodePos[idx]->translation.setValue(0.,0.,0);
		FnodeSphere[idx]->radius.setValue(0.003);
		FnodeObject[idx]->addChild(FnodeMaterial[idx]);
		FnodeObject[idx]->addChild(FnodePos[idx]);
		FnodeObject[idx]->addChild(FnodeSphere[idx]);

	}

}



/*!
 * \brief 脳の描画を更新
 * \date Ver. 1 :Jan. 13, 2014 : 辻田更新：SetTriangleを使うように変更
 */
void CoinDf::RefreshBrain(){

//	double scaling;
//	int linewidth;
//	scaling=0.03;
//	linewidth=3;

	//if(GetSimState()!=START)return;
	if(pthread_mutex_trylock(&brain->mutex)!=EBUSY){
//		// brainCoords の値の更新
//		// ただし、前のループより表面メッシュ数が減少する場合のbrainCoords のサイズを変える方法がわからず、
//		// 0でうめることで対応している
		static int SurNumMax;
		if(brain->SurNum > SurNumMax)SurNumMax=brain->SurNum;
		SetTriangle(brain->SurNum,	brain->Surface.data(),brain->Pos.data(),
				VoBrain.Coords, VoBrain.Faceset, SurNumMax);
		pthread_mutex_unlock(&brain->mutex);
	}
}


/*!
 * \brief 吸引管の描画を更新
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
 *
 *  VanishToolsが選択されているときは，表面メッシュ数を0にして表示されないようにしている．
 */
void CoinDf::RefreshAspirator(){

	for(int idx=0;idx<num_aspirator;++idx){
			if(Mode==VanishTools)
				SetTriangle(0,	aspirator[idx]->Surface.data(),aspirator[idx]->Pos.data(),
						VoAspirator[idx].Coords, VoAspirator[idx].Faceset, aspirator[idx]->SurNum);
			else
				SetTriangle(aspirator[idx]->SurNum,	aspirator[idx]->Surface.data(),aspirator[idx]->Pos.data(),
						VoAspirator[idx].Coords, VoAspirator[idx].Faceset, aspirator[idx]->SurNum);

			VoAspirator[idx].TipPos->translation.setValue((float)aspirator[idx]->Trans(0), (float)aspirator[idx]->Trans(1), (float)aspirator[idx]->Trans(2));
	}
}

/*!
 * \brief 脳ベラの描画を更新
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
 *
 *  VanishToolsが選択されているときは，表面メッシュ数を0にして表示されないようにしている．
 */
void CoinDf::RefreshSpatula(){

	for(int idx=0;idx<num_spatula;++idx){
		if(pthread_mutex_trylock(&spatula[idx]->mutex)!=EBUSY){
			if(Mode==VanishTools)
				SetTriangle(0,	spatula[idx]->Surface.data(),spatula[idx]->Pos.data(),
						VoSpatula[idx].Coords, VoSpatula[idx].Faceset, spatula[idx]->SurNum);
			else
				SetTriangle(spatula[idx]->SurNum,	spatula[idx]->Surface.data(),spatula[idx]->Pos.data(),
						VoSpatula[idx].Coords, VoSpatula[idx].Faceset, spatula[idx]->SurNum);

			pthread_mutex_unlock(&spatula[idx]->mutex);
		}
		VoSpatula[idx].TipPos->translation.setValue((float)spatula[idx]->Trans(0), (float)spatula[idx]->Trans(1), (float)spatula[idx]->Trans(2));
	}
	//	t_Quaternion_f q;
	//	//t_Quaternion_f rigid_q1(cos(M_PI/2/2),-sin(M_PI/2/2),0.,0.);
	//	//t_Quaternion_f rigid_q2(cos(-M_PI/2/2),0,-sin(-M_PI/2/2),0.);
//	for(int idx=0;idx<num_spatula;++idx){
//		q=spatula[idx]->Rot;
//		q=q.inverse();
//		//q=rigid_q2*q;
//		//q=q*rigid_q2;
//		VoSpatula[idx].Pos->translation.setValue(spatula[idx]->Trans(0),spatula[idx]->Trans(1),spatula[idx]->Trans(2));
//		//VoSpatula[idx].Pos->rotation.setValue(spatula[idx]->Rot.w(),spatula[idx]->Rot.x(),spatula[idx]->Rot.y(),spatula[idx]->Rot.z());
//		VoSpatula[idx].Pos->rotation.setValue(q.w(),-q.z(),q.y(),q.x());
//	}
}


void CoinDf::RefreshForcedNodes(){

	int idx=0;


//	for(int i=0;i<brain->Collision[0].num_collision;++i){
//		//int node=brain->Collision[0].ContactNodes(i);
//		if(idx<ForcedNum){
//			FnodePos[idx]->translation.setValue(
//					brain->Collision[0].ContactPos(i,0),
//					brain->Collision[0].ContactPos(i,1),
//					brain->Collision[0].ContactPos(i,2));
//			++idx;
//		}
//	}
//	for(int i=0;i<brain->PosNum && idx<ForcedNum;i++){
//		if(brain->Collision[0].Status(i)==ContactFlag){
//			FnodePos[idx]->translation.setValue(
//					brain->Collision[0].Pos(i,0),
//					brain->Collision[0].Pos(i,1),
//					brain->Collision[0].Pos(i,2));
//			++idx;
//		}
//	}
	for(int i=idx;i<ForcedNum;++i)FnodePos[i]->translation.setValue(0,0,0);
}






void CoinDf::DrawNodes(){
	if(brain->Status.rows()>0){
//		if(pthread_mutex_trylock(&brain->mutex)!=EBUSY){
			int NodePosNum = brain->PosNum;
			t_MatrixX_f NodePos(NodePosNum,3);
			NodePos = brain->Pos;
			VectorXi NodeStatus(NodePosNum);
			NodeStatus = brain->Status;
//			pthread_mutex_unlock(&brain->mutex);
			t_f position[3]={0,0,0};
			float size=0.002;
			for(int i=0; i<NodePosNum; i++){
				if(NodeStatus(i) == FixedFlag){
					for(int j=0; j<3; j++)
						position[j] = NodePos(i,j);
					GlBlue();
					GlSphere(position, size) ;
				}
				if(NodeStatus(i) == InternalFlag){
					for(int j=0; j<3; j++)
						position[j] = NodePos(i,j);
					GlRed();
					GlSphere(position, size) ;
				}
				if(NodeStatus(i) == SurfaceFlag){
					for(int j=0; j<3; j++)
						position[j] = NodePos(i,j);
					GlYellow();
					GlSphere(position, size) ;
				}
				if(NodeStatus(i) == ContactFlag){
					for(int j=0; j<3; j++)
						position[j] = NodePos(i,j);
					GlCyan();
					GlSphere(position, size) ;
				}
			}
//		}
	}
}


void CoinDf::DrawNodeIndex(){
//		pthread_mutex_lock(&brain->mutex);
		if (brain->Pos.rows() > 0) {
			void *font = GLUT_BITMAP_HELVETICA_18;
			char str[100];
			glColor3ub(0,0,255);
			for (int i = 0; i < brain->Pos.rows(); i++) {
				sprintf(str, "%d", i);
				DrawString(str, font, (float) brain->Pos(i, 0),
						(float) brain->Pos(i, 1),
						(float) brain->Pos(i, 2));
			}
		}
//		pthread_mutex_unlock(&brain->mutex);
}

void CoinDf::DrawSurfaceIndex(){
//	if (pthread_mutex_trylock(&brain->mutex) != EBUSY) {
	brain->CalcSurfaceCenter();
		if (brain->SurCenter.rows() > 0) {
			void *font = GLUT_BITMAP_HELVETICA_18;
			char str[100];
			glColor3ub(0,255,0);
			for (int i = 0; i < brain->SurCenter.rows(); i++) {
				sprintf(str, "%d", brain->SurToTet(i));
				DrawString(str, font, (float) brain->SurCenter(i, 0),
						(float) brain->SurCenter(i, 1),
						(float) brain->SurCenter(i, 2));
			}
		}
//		pthread_mutex_unlock(&brain->mutex);
//	}
}

void CoinDf::DrawTetraIndex(){
//	if (pthread_mutex_trylock(&brain->mutex) != EBUSY) {
	brain->CalcTetraCenter();
		if (brain->TetCenter.rows() > 0) {
			void *font = GLUT_BITMAP_HELVETICA_18;
			char str[100];
			glColor3ub(255,0,0);
			for (int i = 0; i < brain->TetCenter.rows(); i++) {
				sprintf(str, "%d", i);
				DrawString(str, font, (float) brain->TetCenter(i, 0),
						(float) brain->TetCenter(i, 1),
						(float) brain->TetCenter(i, 2));
			}
		}
//		pthread_mutex_unlock(&brain->mutex);
//	}
}




/*!
 * \brief グリッドの表示
 *
 * グリッドの間隔・長さ等は，define.h内のGridSize, GridStepで指定
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
 */
void CoinDf::DrawGrid(){

	// grid
	if(VS.grid==true){

		int num;
		num=((int)(GridSize/GridStep))*2;
		int num3=num*num*num;
		gridPos = (SoTransform **)malloc(sizeof(SoTransform*) * num3);
		gridMaterial = (SoMaterial **)malloc(sizeof(SoMaterial*) * num3);
		gridCube = (SoCube **)malloc(sizeof(SoCube*) * num3);

		for(int i=0;i<num3;i++){
			gridPos[i] = new SoTransform;
			gridMaterial[i] = new SoMaterial;
			gridCube[i] = new SoCube;
		}

		int lab_num;
		lab_num=(num+1)*(num+1)*(num+1);
		labelPos = (SoTransform **)malloc(sizeof(SoTransform*) * lab_num);
		labelMaterial = (SoMaterial **)malloc(sizeof(SoMaterial*) * lab_num);
		labelText = (SoText2 **)malloc(sizeof(SoText2*) * lab_num);

		for(int i=0;i<lab_num;i++){
			labelPos[i] = new SoTransform;
			labelMaterial[i] = new SoMaterial;
			labelText[i] = new SoText2;
		}


		// Grid
		SoDrawStyle *wireStyle;
		wireStyle = new SoDrawStyle;
		wireStyle->style = SoDrawStyle::LINES;
		wireStyle->lineWidth.setValue(1.0);
		gridObject->addChild(wireStyle);

		// 原点の球
		origMaterial = new SoMaterial;
		origMaterial->ambientColor.setValue(1,0,0);
		origMaterial->diffuseColor.setValue(1,0,0);
		origMaterial->specularColor.setValue(1,0,0);
		origMaterial->emissiveColor.setValue(1,0,0);
		gridObject->addChild(origMaterial);

		origPos = new SoTransform;
		origPos->translation.setValue(0,0,0);
		gridObject->addChild(origPos);

		origSphere = new SoSphere;
		origSphere->radius.setValue(GridStep/2);
		gridObject->addChild(origSphere);

		//Grid線
		float T[3];
		T[0]=-GridStep*(num/2-1)-GridStep/2;T[1]=T[0];T[2]=T[0];
		DrawCube(0,T);
		for(int k=0;k<num;k++){
			for(int j=0;j<num;j++){
				for(int i=1;i<num;i++){
					T[0]=0.;T[1]=GridStep;T[2]=0.;
					DrawCube(k*num*num+j*num+i,T);
				}
				if(j<num-1){
					T[0]=GridStep;T[1]=-GridStep*(num-1);T[2]=0.;
					DrawCube(k*num*num+(j+1)*num,T);
				}
			}
			if(k<num-1){
				T[0]=-GridStep*(num-1);T[1]=-GridStep*(num-1);T[2]=GridStep;
				DrawCube((k+1)*num*num,T);
			}
		}

		//Label描画
		T[0]=-GridStep*(num-1)-GridStep/2;T[1]=T[0];T[2]=T[0];
		char text[100];
		float label[3];
		label[0]=-GridStep*num/2;label[1]=label[0];label[2]=label[0];
		sprintf(text,"%d,%d,%d",(int)(label[0]*1000),(int)(label[1]*1000),(int)(label[2]*1000));
		DrawLabel(0,T,text);
		for(int k=0;k<num+1;k++){
			for(int j=0;j<num+1;j++){
				for(int i=1;i<num+1;i++){
					T[0]=0.;T[1]=GridStep;T[2]=0.;
					for(int ii=0;ii<3;ii++)
						label[ii]+=T[ii];
					sprintf(text,"%d,%d,%d",(int)(label[0]*1000),(int)(label[1]*1000),(int)(label[2]*1000));
					DrawLabel(k*(num+1)*(num+1)+j*(num+1)+i,T,text);
				}
				if(j<num){
					T[0]=GridStep;T[1]=-GridStep*num;T[2]=0.;
					for(int ii=0;ii<3;ii++)
						label[ii]+=T[ii];
					sprintf(text,"%d,%d,%d",(int)(label[0]*1000),(int)(label[1]*1000),(int)(label[2]*1000));
					DrawLabel(k*(num+1)*(num+1)+(j+1)*(num+1),T,text);
				}
			}
			if(k<num){
				T[0]=-GridStep*num;T[1]=-GridStep*num;T[2]=GridStep;
				for(int ii=0;ii<3;ii++)
					label[ii]+=T[ii];
				sprintf(text,"%d,%d,%d",(int)(label[0]*1000),(int)(label[1]*1000),(int)(label[2]*1000));
				DrawLabel((k+1)*(num+1)*(num+1),T,text);
			}
		}


	}else{
		int num;
		num=((int)(GridSize/GridStep))*2;
		int num3=num*num*num;
		for(int i=0;i<num3;i++){
			gridObject->removeChild(gridCube[i]);
			gridObject->removeChild(gridPos[i]);
			gridObject->removeChild(gridMaterial[i]);
		}
		free(gridPos);
		free(gridMaterial);
		free(gridCube);

		int lab_num;
		lab_num=(num+1)*(num+1)*(num+1);
		for(int i=0;i<lab_num;i++){
			gridObject->removeChild(labelText[i]);
			gridObject->removeChild(labelPos[i]);
			gridObject->removeChild(labelMaterial[i]);
		}

		free(labelPos);
		free(labelMaterial);
		free(labelText);

		gridObject->removeChild(origSphere);
		gridObject->removeChild(origPos);
		gridObject->removeChild(origMaterial);
	}


}

void CoinDf::DrawCube(int i,float *T){
	gridMaterial[i]->emissiveColor.setValue(0,1,0);
	gridMaterial[i]->ambientColor.setValue(0,1,0);
	gridMaterial[i]->diffuseColor.setValue(0,1,0);
	gridMaterial[i]->specularColor.setValue(0,1,0);
	gridMaterial[i]->transparency.setValue(0);
	gridPos[i]->translation.setValue(T[0],T[1],T[2]);
	gridCube[i]->height.setValue(GridStep);
	gridCube[i]->width.setValue(GridStep);
	gridCube[i]->depth.setValue(GridStep);
	gridObject->addChild(gridPos[i]);
	gridObject->addChild(gridMaterial[i]);
	gridObject->addChild(gridCube[i]);
}

void CoinDf::DrawLabel(int i,float *T,char *text){

	labelMaterial[i]->emissiveColor.setValue(1,1,1);
	labelMaterial[i]->ambientColor.setValue(1,1,1);
	labelMaterial[i]->diffuseColor.setValue(1,1,1);
	labelMaterial[i]->specularColor.setValue(1,1,1);

	labelPos[i]->translation.setValue(T[0],T[1],T[2]);
	labelText[i]->string = text;
	gridObject->addChild(labelPos[i]);
	gridObject->addChild(labelMaterial[i]);
	gridObject->addChild(labelText[i]);
}

void CoinDf::MakeMsg(const char *str[], int sizestr){


	  txt=new SoSeparator;
	  SoOrthographicCamera *ocam = new SoOrthographicCamera;
	  //ocam->position.setValue(10,100,10);
	  txt->addChild(ocam);
	  SbViewVolume vv=ocam->getViewVolume();
	  SbVec3f pt = vv.getPlanePoint(0.0f, SbVec2f(0.0f, 0.95f));


	  text = new SoText2;
	  //const char *str[]={"Press 'Esc' to change camera view manually","", "Press 'i' to disable impact force","", "Press 'p' to quit"};
	  //const char * str2[3] = {str[0],str[1],str[2]};
	  text->string.setValues(0, sizestr/sizeof(char*), str);
	  text->justification = SoText2::LEFT;


	  SoTransform *texttrans = new SoTransform;
	  texttrans->translation.setValue(pt[0],pt[1],0.);
	  //printf("this pt0 %f\n", pt[0]);
	  txt->addChild(texttrans);
	  txt->addChild(text);

	  root->addChild(txt);



}


/*!
 * \brief ComputeThreadのStart/Pauseの切り替え
 * \date Ver. 1 :Jan. 13, 2014 : 辻田
 */
void CoinDf::UnlockComp(CoinDf *prt){
	if(prt->VM.SimState==PAUSE)
		prt->VM.SimState=START;
	else
		prt->VM.SimState=PAUSE;

}

void CoinDf::Exit(){
	SoQt::exitMainLoop();
}


void CoinDf::SetWaitHaptic(){
	VM.SimState=WAIT_HAPTIC;
}

void CoinDf::SetStart(){
	VM.SimState=START;
}

SimulationState CoinDf::GetSimState(){
	return VM.SimState;
}


void CoinDf::RefreshMsg(const char *str[], int sizestr){

	text->string.setValues(0, sizestr/sizeof(char*), str);

}


/*!
 * \brief キーイベント
 * \date Ver. 1 :Jan. 13, 2014 : 辻田改変 s,gを追加
 */
void MyKeyPressCBDf( void *data, SoEventCallback *eventCB )
{
	CoinDf *prt;
	prt=(CoinDf *)data;
	const SoEvent *event = eventCB->getEvent();
	if (SO_KEY_PRESS_EVENT(event, D))
		prt->Mode = CoinDf::FDrawNodes;
	else if (SO_KEY_PRESS_EVENT(event, W))
		prt->Mode = CoinDf::FDrawNodeIndex;
	else if (SO_KEY_PRESS_EVENT(event, E))
		prt->Mode = CoinDf::FDrawSurfaceIndex;
	else if (SO_KEY_PRESS_EVENT(event, R))
		prt->Mode = CoinDf::FDrawTetraIndex;
	else if (SO_KEY_PRESS_EVENT(event, T))
		prt->Mode = CoinDf::FDrawCollisionField;
	else if (SO_KEY_PRESS_EVENT(event, Y))
		prt->Mode = CoinDf::VanishTools;
	else if (SO_KEY_PRESS_EVENT(event, G)){
		prt->VS.grid^=true;
		prt->DrawGrid();
	}
	else if (SO_KEY_PRESS_EVENT(event, U))
		prt->Mode = CoinDf::Normal;
	else if (SO_KEY_PRESS_EVENT(event, I))
		prt->Mode = CoinDf::Normal;
	else if (SO_KEY_PRESS_EVENT(event, S)) //Sキー：シミュレーションSTART/PAUSEの切り替え
		prt->UnlockComp(prt);
	else if (SO_KEY_PRESS_EVENT(event, Q)){
		prt->VM.SimState=STOP;
	}

}


void ShowBrainDf(void *data, SoSensor *){
	CoinDf *prt;
	prt=(CoinDf *)data;
	if(prt->num_ref_obj>MaxObj){
		cout << "Error: Too many refreshing." << endl;
		exit(1);
	}
	for(volatile int i=0;i<prt->num_ref_obj;++i)mem_fun(prt->refobj[i])(prt);


	// カメラの回転
//	static double th = 0;
//	t_Vector3_f cPos(0.35*cos(th), 0.35*sin(th), 0.25);
//	t_Vector3_f cTar(0,0,0.1);
//	t_Vector3_f vup(0,0,1);
//	prt->camera->position.setValue((float)cPos(0),(float)cPos(1),(float)cPos(2));	// カメラの位置の設定
//	prt->camera->focalDistance.setValue((cTar-cPos).norm());	// カメラの焦点距離 (マウスドラッグによる回転の中心)
//	prt->camera->nearDistance.setValue(0.001);	// カメラから視体積の手前側面までの距離の設定
//	prt->camera->farDistance.setValue(100.0);	// カメラから視体積の奥側面までの距離の設定
//	t_Quaternion_f q = lookAtRot(cPos, cTar, vup);
//	prt->camera->orientation.setValue(q.x(), q.y(), q.z(), q.w());
//	th -= 0.001;

}

/*!
 * \brief 表示更新
 * \date Ver. 1 :Jan. 13, 2014 : 辻田改変 オーバーレイテキストを追加
 */
void ShowDataDf(void *data, SoAction*){
	CoinDf *prt;
	prt=(CoinDf *)data;
	switch(prt->Mode){
	case CoinDf::FDrawNodes:
		prt->DrawNodes();
		break;
	case CoinDf::FDrawNodeIndex:
		prt->DrawNodeIndex();
		break;
	case CoinDf::FDrawSurfaceIndex:
		prt->DrawSurfaceIndex();
		break;
	case CoinDf::FDrawTetraIndex:
		prt->DrawTetraIndex();
		break;
	default:
		break;
	}
	switch(prt->GetSimState()){
	case WAIT_HAPTIC:
	{
		const char *str[]={"Hold handle and push left handle button"};
		prt->RefreshMsg(str, sizeof(str));
		break;
	}
	case START:
	{
		const char *str[]={"Press 'q' to quit"};
		prt->RefreshMsg(str, sizeof(str));
		break;
	}
	default:
	{
		break;
	}
	}


	// 応力場の描画
//	pthread_mutex_lock(&prt->brain->mutex);
//	const GLfloat color[4][4] = {
//			{ 255./255., 204./255., 153./255., 1.0 },
//			{ 0.90, 0.00, 0.20, 1.0 },
//			{ 0.30, 0.30, 0.30, 1.0 },
//			{ 0.40, 0.60, 0.20, 1.0 }
//	};
//	t_MatrixX_f vertex; // 血管モデルの節点
//	t_MatrixX_i face; // 三角形要素を構成する節点の組み合わせ
//	t_MatrixX_f normal; // 三角形要素の法線ベクトル
//	t_MatrixX_i tetra;	//
//	t_VectorX_f sigma;	// 最大主応力
//	VectorXi surToTet;
//	VectorXi materialID;
//	GLfloat triColor[4];
//	double val;
//	int tet;
//
//	vertex = prt->brain->drawData.vertex;
//	face = prt->brain->drawData.face;
//	sigma = prt->brain->drawData.sigma;
//	surToTet = prt->brain->drawData.surToTet;
//	materialID = prt->brain->materialID;
//
//	// 法線ベクトルの準備
//	normal = t_MatrixX_f::Zero((int)face.rows(),3);
//	for(int i=0; i<normal.rows(); i++){
//		t_Vector3_f vab, vac;
//		vab = vertex.row((int)face(i,1)).transpose() - vertex.row((int)face(i,0)).transpose();
//		vac = vertex.row((int)face(i,2)).transpose() - vertex.row((int)face(i,0)).transpose();
//		normal.row(i).transpose() = vab.cross(vac);
//		normal.row(i).transpose().normalize();
//	}
//
//
//	if(sigma.rows()>0){
//		for(int i=0; i<face.rows(); i++){
////			double max = 0.5*prt->brain->material[(int)materialID(surToTet(i))].young;
////			tet = surToTet(i);
////			val = sigma(tet) / max;
////			colorEquation(val, triColor);
////			glColor4fv(triColor);
//			glColor4fv(color[(int)materialID(surToTet(i))]);
//			glNormal3f((float)normal(i,0), (float)normal(i,1), (float)normal(i,2));
//			glBegin(GL_TRIANGLES);
//			glVertex3f((float)vertex((int)face(i,0),0),
//					(float)vertex((int)face(i,0),1),
//					(float)vertex((int)face(i,0),2));
//			glVertex3f((float)vertex((int)face(i,1),0),
//					(float)vertex((int)face(i,1),1),
//					(float)vertex((int)face(i,1),2));
//			glVertex3f((float)vertex((int)face(i,2),0),
//					(float)vertex((int)face(i,2),1),
//					(float)vertex((int)face(i,2),2));
//			glEnd();
//		}
//	}
//	pthread_mutex_unlock(&prt->brain->mutex);

	prt->RefreshForcedNodes();

#ifdef Shader
	if(prt->VM.loop==0){
		GLenum err = glewInit();
		if (GLEW_OK != err)
		{
			fprintf(stderr, "Error %s\n", glewGetErrorString(err));
			exit(1);
		}
	}
#endif

#ifdef Shader
	//Overlay Text
	GlWhite();
	char str[100];
	sprintf(str,"Loop:\t\t%d",prt->VM.loop);
	DrawString(str,GLUT_BITMAP_HELVETICA_12,10,58);
	if(prt->VM.loop>0){
		sprintf(str,"FPS:\t\t%4.1f\t(%4.0f [ms] )",1/prt->VM.SimTime,prt->VM.SimTime*1000);
		DrawString(str,GLUT_BITMAP_HELVETICA_12,10,46);}
	DrawString("------------------",GLUT_BITMAP_HELVETICA_12,10,34);
	DrawString("s: Start/Pause ",GLUT_BITMAP_HELVETICA_12,10,22);
	DrawString("g: Grid ",GLUT_BITMAP_HELVETICA_12,10,10);

#endif




	/*
	GLfloat tipColorOn[] = {1,0,0,1};
	GLfloat tipColorOff[] = {0,0,1,1};
	if(prt->rightTool->button){
		glColor4fv(tipColorOn);
		glMaterialfv(GL_FRONT, GL_DIFFUSE, tipColorOn);
	}else{
		glColor4fv(tipColorOff);
		glMaterialfv(GL_FRONT, GL_DIFFUSE, tipColorOff);
	}
	glPushMatrix();
	glTranslatef((GLdouble)prt->rightTool->Trans(0),(GLdouble)prt->rightTool->Trans(1),(GLdouble)prt->rightTool->Trans(2));
	glutSolidSphere((GLdouble)prt->rightTool->tipRad, 10, 10);
	glPopMatrix();
	*/

}

void colorEquation(float value,GLfloat color[4]){
	float valueBlue, valueGreen, valueRed;
	if (value < 0.5) {
		valueRed = 0;
		valueGreen = 2.0 * value;
		valueBlue = -2.0 * value + 1.0;
	} else {
		valueRed = 2.0 * value - 1.0;
		valueGreen = -2.0 * value + 2.0;
		valueBlue = 0;
	}
	color[0]=valueRed;
	color[1]=valueGreen;
	color[2]=valueBlue;
	color[3]=1.0;
}

t_Quaternion_f lookAtRot(t_Vector3_f& Pcamera, t_Vector3_f& Ptarget, t_Vector3_f& vup){
	t_Quaternion_f q0,q1,q2;
	// デフォルトカメラ座標系をワールド座標系に戻す回転
	q0 = AngleAxis_f(M_PI, t_Vector3_f(0,1,0));
	// 視点を合わせる回転
	q1.setFromTwoVectors(t_Vector3_f(0,0,1), Ptarget-Pcamera);
	// 上方向を合わせる回転
	t_Vector3_f k2 = q1._transformVector(t_Vector3_f(0,0,1));
	t_Vector3_f i2 = q1._transformVector(t_Vector3_f(1,0,0));
	t_Vector3_f i3 = vup.cross(k2);
	// 上方向ベクトルと視点方向ベクトルが同じ向きの時は、
	// 上方向に合わせる回転を行わない（無回転のクオータニオンを設定）
	if(i3!=t_Vector3_f::Zero())
		q2.setFromTwoVectors( i2, i3 );
	else
		q2 = AngleAxis_f(0, t_Vector3_f(1,0,0));
	// 回転の合成
	return q2*q1*q0;
}




