/*
 * coin.cpp
 *
 *  Created on: 2012/08/25
 *      Author: tsujita
 */
#include <stdio.h>
#include <iostream>
#include <stdlib.h>
#include <math.h>

#include "coin.h"
#include "CalcData.h"
#include "VRData.h"
#include "define.h"

using namespace std;

coin::coin(int argc, char ** argv,FEM* brain, Rigid* rTool) {
	fem=brain;
	rightTool=rTool;
	InitViewr(argc,argv);
}
coin::coin(int argc, char ** argv,Rigid* rTool, SpringMass* sp) {
	rightTool=rTool;
	springmass=sp;
	InitViewr(argc,argv);
}
//coin::coin(int argc, char ** argv, FileIO* brain, FileIO* rTool, FileIO* brainSP){
//	rightTool=rTool;
//	springmass=brainSP;
//	InitViewr(argc,argv);
//}

coin::~coin() {

}

void coin::InitViewr(int argc, char ** argv){
	glutInit(&argc, argv);

		/****** Initialize Inventor and Qt *****/
		QWidget *mainWin = SoQt::init(argc, argv, argv[0]);
		//QWidget *mainWin = SoQt::init(argc, NULL);
		if (mainWin == NULL) {
			printf("SoQt init error.\n");
			exit(1);
		}


		/* 描画設定の開始 */
		SoSeparator *root = new SoSeparator;
		root->ref(); // 参照番号を+1する

		/* ********************** カメラと視点 *********************** */
		/* カメラの設定 */
		SoPerspectiveCamera *camera;
		camera = new SoPerspectiveCamera;
		camera->position.setValue(0.2, 0, 0.005); // カメラの位置の設定
		// カメラの姿勢をクオータニオンで表す
		quaternion qz,qy,q;
		qz = MakeRotationalQuaternion(M_PI/2., 0, 0, 1); // z軸まわりに90度回転
		qy = MakeRotationalQuaternion(M_PI/2., 0, 1, 0); // y軸まわりに90度回転
		q = Kakezan(qy,qz);
		camera->orientation.setValue((float)q.t, (float)q.x, (float)q.y, (float)q.z);
		camera->nearDistance.setValue(18.); // カメラから視体積の手前側面までの距離の設定
		camera->farDistance.setValue(21.5); // カメラから視体積の奥側面までの距離の設定
		root->addChild(camera);

		/* ********************** 光源の指定 ************************* */
		//自分で光源を設定したいときはコメントアウトを外す

//		SoSpotLight * my_light = new SoSpotLight;
//		my_light->location.setValue(0,0,.5);
//		my_light->direction.setValue(0, 0, -1.0); // ライトの方向ベクトルの設定
//		my_light->cutOffAngle.setValue(M_PI/6.); // ライトのステラジアン
//		my_light->dropOffRate.setValue(0.8); // ライトの強度が弱くなる比率
//		my_light->color.setValue(1.0, 1.0, 1.0); // ライトの色RGB設定
//		root->addChild(my_light);
//
//		SoDirectionalLight * my_light2 = new SoDirectionalLight;
//		my_light2->direction.setValue(0.5, -1.0, 0.0); // ライトの方向ベクトルの設定
//		my_light2->color.setValue(1.0, 1.0, 1.0); // ライトの色RGB設定
//		root->addChild(my_light2);
//
//		SoSpotLight * my_light3 = new SoSpotLight;
//		my_light3->location.setValue(0.0, 0.0, 0.10); // ライトの位置の設定
//		my_light3->direction.setValue(0.0, 0.0, -1.0); // ライトの方向ベクトルの設定
//		my_light3->color.setValue(1.0, 1.0, 1.0); // ライトの色RGB設定
//		root->addChild(my_light3);


		/* ********************** parts 作成 ************************* */
		//mkparts Parts(&Sock);
		/* 生体組織モデル */
//		brainObject = new SoSeparator;
//		MakeBrain();
//		root->addChild(brainObject);

		/* 手術器械モデル */
		rightToolObject = new SoSeparator;
		MakeTool();
//		root->addChild(rightToolObject);

		/* バネマス生体組織モデル */
		SpringMassObject = new SoSeparator;
		MakeSpringMass();
		root->addChild(SpringMassObject);

		/******************* アイドルコールバックの設定 *********************/
		SoCallback *my_callback = new SoCallback;
		my_callback->setCallback(ShowData,this); // 暇な時に回すコールバック関数を指定
		root->addChild(my_callback);

	//	/* ********************* Timer Sensor ************************ */
		SoTimerSensor *moving_sensor = new SoTimerSensor(ShowBrain,this); // 一定の時間間隔で回すコールバック関数を指定
		moving_sensor->setInterval(sampletime); // 呼び出す時間間隔を設定
		moving_sensor->schedule();

		/* ****************** キーボードイベント ********************* */
		SoEventCallback *my_event_cb = new SoEventCallback;
		//my_event_cb->addEventCallback(SoKeyboardEvent::getClassTypeId(),
		//		MyKeyPressCB, &mutex2); // キーボード入力があったときに呼び出すコールバック関数を指定
		root->addChild(my_event_cb);

		/* 視体積確保用オブジェクト描画（カメラの設定で変えるべき） */
		//MakeBigSphere(root);


		/* ************ 高機能ビューワ・オブジェクトの生成 *********** */
		SoQtExaminerViewer *viewer = new SoQtExaminerViewer(mainWin);
		viewer->setSceneGraph(root); // シーングラフを設定
		viewer->setTitle("Soft Tissue Simulation"); //ウィンドウのタイトルを設定
		viewer->setViewing(0);
		viewer->setFeedbackVisibility(1); // 座標変換前の座標系を描画
		viewer->setBackgroundColor(SbColor(0.8,0.8,0.8)); // 背景の色を設定
		SbVec2s size(900,1200);
		viewer->setSize(size);

		viewer->show();
		SoQt::show(mainWin);
		SoQt::mainLoop();

		delete viewer;
		root->unref(); // 参照番号を-1
		SoQt::done();
		cout << "end of coin" << endl;
}


void coin::MakeBigSphere(SoSeparator *root) {
	SoSeparator *BigSphere = new SoSeparator;
	SoTransform *xf1 = new SoTransform;
	xf1->translation.setValue(0, 0, 0);
	xf1->scaleFactor.setValue(.1, .1, .1);

	SoMaterial *silver = new SoMaterial;
	silver->ambientColor.setValue(1, 1, 1);
	silver->diffuseColor.setValue(1, 1, 1);
	silver->specularColor.setValue(1, 1, 1);
	silver->transparency = 1;
	silver->shininess = 0;

	SoSphere *headSphere1 = new SoSphere;

	BigSphere->addChild(xf1);
	BigSphere->addChild(silver);
	BigSphere->addChild(headSphere1);

	root->addChild(BigSphere);

}


void coin::MakeBrain(){
	int* numvertices;

	surnum = fem->SurNum;

	numvertices = new int[fem->SurNum];

	SoComplexity *complexity = new SoComplexity;

	brainTransform = new SoTransform;

	brainMaterial= new SoMaterial;
	brainMaterialLine= new SoMaterial;
	brainCoords = new SoCoordinate3;
	brainFaceset = new SoFaceSet;

	for (int i = 0; i < fem->SurNum; i++) {
		numvertices[i] = 3;
	}

	complexity->value = 1.0;
	//  brainObject->addChild(soft_object_texture);
	//  soft_object_texture->filename = "../../LoadData/texture/Rouge_Lucent.jpg";
	brainMaterial->ambientColor.setValue(0, 0, 0);
	brainMaterial->diffuseColor.setValue(0.9, 0.6, 0.6);
	brainMaterial->transparency.setValue(0);
	//brainMaterial->specularColor.setValue(0.9, 0.9, 0.9);
	//brainMaterial->shininess.setValue(.2);

	brainMaterialLine->ambientColor.setValue(0, 0, 0);
	brainMaterialLine->diffuseColor.setValue( 1, 0, 0);
	brainMaterialLine->transparency.setValue(0);

	pthread_mutex_lock(&fem->mutex);
	float pos[3];
	for(int i=0;i<fem->SurNum;i++){
		for(int j=0;j<3;j++){
			for(int k=0;k<3;k++){
				pos[k]=(float)fem->Pos(fem->Surface(i,j),k);
			}
			brainCoords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
		}
	}
	brainFaceset->numVertices.setValues(0, fem->SurNum, numvertices);
	brainTransform->scaleFactor.setValue(1.0,1.0,1.0);
	pthread_mutex_unlock(&fem->mutex);

	SoDrawStyle *wireStyle;
	wireStyle = new SoDrawStyle;
	wireStyle->style = SoDrawStyle::LINES;
	SoDrawStyle *filledStyle;
	filledStyle = new SoDrawStyle;
	filledStyle->style = SoDrawStyle::FILLED;


	// ワイヤーフレームの描画
//	brainObject->addChild(wireStyle);
//	brainObject->addChild(brainMaterialLine);
//	brainObject->addChild(brainTransform);
//	brainObject->addChild(brainCoords);
//	brainObject->addChild(complexity);
//	brainObject->addChild(brainFaceset);

	// 面の描画
	brainObject->addChild(filledStyle);
	brainObject->addChild(brainMaterial);
	brainObject->addChild(brainTransform);
	brainObject->addChild(brainCoords);
	brainObject->addChild(complexity);
	brainObject->addChild(brainFaceset);

	delete[] numvertices;
}

void coin::MakeTool(){

	int* numvertices;
	surnum = rightTool->SurNum;
	numvertices = new int[rightTool->SurNum];
	SoComplexity *complexity = new SoComplexity;
	rightToolTransform = new SoTransform;
	rightToolMaterial= new SoMaterial;
	rightToolMaterialLine= new SoMaterial;
	rightToolCoords = new SoCoordinate3;
	rightToolFaceset = new SoFaceSet;

	for (int i = 0; i < rightTool->SurNum; i++) {
		numvertices[i] = 3;
	}

	complexity->value = 1.0;
	//  rightToolObject->addChild(soft_object_texture);
	//  soft_object_texture->filename = "../../LoadData/texture/Rouge_Lucent.jpg";
	rightToolMaterial->ambientColor.setValue(0, 0, 0);
	rightToolMaterial->diffuseColor.setValue(0.3, 0.3, 0.3);
	rightToolMaterial->transparency.setValue(0);
	//rightToolMaterial->specularColor.setValue(0.9, 0.9, 0.9);
	//rightToolMaterial->shininess.setValue(.2);

	rightToolMaterialLine->ambientColor.setValue(0, 0, 0);
	rightToolMaterialLine->diffuseColor.setValue( 1, 0, 0);
	rightToolMaterialLine->transparency.setValue(0);

	pthread_mutex_lock(&rightTool->mutex);
	float pos[3];
	for(int i=0;i<rightTool->SurNum;i++){
		for(int j=0;j<3;j++){
			for(int k=0;k<3;k++){
				pos[k]=(float)rightTool->Pos(rightTool->Surface(i,j),k);
			}
			rightToolCoords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
		}
	}
	rightToolFaceset->numVertices.setValues(0, rightTool->SurNum, numvertices);
	rightToolTransform->scaleFactor.setValue(1.0,1.0,1.0);
	pthread_mutex_unlock(&rightTool->mutex);

	SoDrawStyle *wireStyle;
	wireStyle = new SoDrawStyle;
	wireStyle->style = SoDrawStyle::LINES;
	SoDrawStyle *filledStyle;
	filledStyle = new SoDrawStyle;
	filledStyle->style = SoDrawStyle::FILLED;

	// 面の描画
	rightToolObject->addChild(filledStyle);
	rightToolObject->addChild(rightToolMaterial);
	rightToolObject->addChild(rightToolTransform);
	rightToolObject->addChild(rightToolCoords);
	rightToolObject->addChild(complexity);
	rightToolObject->addChild(rightToolFaceset);

	delete[] numvertices;

	SoMaterial* redPlastic = new SoMaterial;
	redPlastic->ambientColor.setValue(1,0,0);
	redPlastic->diffuseColor.setValue(1,0,0);
	redPlastic->specularColor.setValue(0.5,0.5,0.5);
	redPlastic->shininess = 0.5;
	rightToolObject->addChild(redPlastic);

	rightToolTipPos = new SoTransform;
	rightToolTipPos->translation.setValue(0,0,0);
	rightToolObject->addChild(rightToolTipPos);

	SoSphere *tipSphere = new SoSphere;
	tipSphere->radius.setValue(0.001);
	rightToolObject->addChild(tipSphere);
}


void coin::MakeSpringMass(){
	int* numvertices;
	surnum = springmass->SurNum;
	numvertices = new int[springmass->SurNum];
	SoComplexity *complexity = new SoComplexity;
	SpringMassTransform = new SoTransform;
	SpringMassMaterial= new SoMaterial;
	SpringMassMaterialLine= new SoMaterial;
	SpringMassCoords = new SoCoordinate3;
	SpringMassFaceset = new SoFaceSet;

	for (int i = 0; i < springmass->SurNum; i++) {
		numvertices[i] = 3;
	}

	complexity->value = 1.0;
	//  SpringMassObject->addChild(soft_object_texture);
	//  soft_object_texture->filename = "../../LoadData/texture/Rouge_Lucent.jpg";
	SpringMassMaterial->ambientColor.setValue(0, 0, 0);
	SpringMassMaterial->diffuseColor.setValue(0.9, 0.6, 0.6);
	SpringMassMaterial->transparency.setValue(0);
	//SpringMassMaterial->specularColor.setValue(0.9, 0.9, 0.9);
	//SpringMassMaterial->shininess.setValue(.2);

	SpringMassMaterialLine->ambientColor.setValue(0, 0, 0);
	SpringMassMaterialLine->diffuseColor.setValue( 1, 0, 0);
	SpringMassMaterialLine->transparency.setValue(0);

	pthread_mutex_lock(&springmass->mutex);
	float pos[3];
	for(int i=0;i<springmass->SurNum;i++){
		for(int j=0;j<3;j++){
			for(int k=0;k<3;k++){
				pos[k]=(float)springmass->Pos(springmass->Surface(i,j),k);
			}
			SpringMassCoords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
		}
	}
	SpringMassFaceset->numVertices.setValues(0, springmass->SurNum, numvertices);
	SpringMassTransform->scaleFactor.setValue(1.0,1.0,1.0);
	pthread_mutex_unlock(&springmass->mutex);

	SoDrawStyle *wireStyle;
	wireStyle = new SoDrawStyle;
	wireStyle->style = SoDrawStyle::LINES;
	SoDrawStyle *filledStyle;
	filledStyle = new SoDrawStyle;
	filledStyle->style = SoDrawStyle::FILLED;

	// 面の描画
	SpringMassObject->addChild(filledStyle);
	SpringMassObject->addChild(SpringMassMaterial);
	SpringMassObject->addChild(SpringMassTransform);
	SpringMassObject->addChild(SpringMassCoords);
	SpringMassObject->addChild(complexity);
	SpringMassObject->addChild(SpringMassFaceset);

	delete[] numvertices;
}

void coin::RefleshBrain(){
	if(fem==NULL)return;
	float contact_pos[3],contact_force[3];
	t_f scaling;
	int linewidth;
	scaling=0.03;
	linewidth=3;
	if(pthread_mutex_trylock(&fem->mutex)!=EBUSY){
		// brainCoords の値の更新
		// ただし、前のループより表面メッシュ数が減少する場合のbrainCoords のサイズを変える方法がわからず、
		// 0でうめることで対応している
		static int SurNumMax;
		if(fem->SurNum > SurNumMax)SurNumMax=fem->SurNum;
		for(int i=0;i<SurNumMax;i++){
			float pos[3];
			for(int j=0;j<3;j++){
				if(i<fem->SurNum){
					pos[0]=(float)fem->Pos(fem->Surface(i,j),0);
					pos[1]=(float)fem->Pos(fem->Surface(i,j),1);
					pos[2]=(float)fem->Pos(fem->Surface(i,j),2);
				}else{
					pos[0]=0;
					pos[1]=0;
					pos[2]=0;
				}
				brainCoords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
			}
		}
		int *numvertices;
		numvertices = new int[SurNumMax];
		for (int i = 0; i < SurNumMax; i++) {
			numvertices[i] = 3;
		}
		brainFaceset->numVertices.setValues(0, SurNumMax, numvertices);
		//brainTransform->scaleFactor.setValue(0.1,0.1,0.1);
		pthread_mutex_unlock(&fem->mutex);
	}
}

void coin::RefleshTool(){
	if(rightTool==NULL)return;
	float contact_pos[3],contact_force[3];
	t_f scaling;
	int linewidth;
	scaling=0.03;
	linewidth=3;
//	if(pthread_mutex_trylock(&rightTool->mutex)!=EBUSY){
		// rightToolCoords の値の更新
		// ただし、前のループより表面メッシュ数が減少する場合のrightToolCoords のサイズを変える方法がわからず、
		// 0でうめることで対応している
		static int SurNumMax;
		if(rightTool->SurNum > SurNumMax)SurNumMax=rightTool->SurNum;
		for(int i=0;i<SurNumMax;i++){
			float pos[3];
			for(int j=0;j<3;j++){
				if(i<rightTool->SurNum){
					pos[0]=(float)rightTool->Pos(rightTool->Surface(i,j),0);
					pos[1]=(float)rightTool->Pos(rightTool->Surface(i,j),1);
					pos[2]=(float)rightTool->Pos(rightTool->Surface(i,j),2);
				}else{
					pos[0]=0;
					pos[1]=0;
					pos[2]=0;
				}
				rightToolCoords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
			}
		}
		int *numvertices;
		numvertices = new int[SurNumMax];
		for (int i = 0; i < SurNumMax; i++) {
			numvertices[i] = 3;
		}
		rightToolFaceset->numVertices.setValues(0, SurNumMax, numvertices);
		//rightToolTransform->scaleFactor.setValue(0.1,0.1,0.1);
		rightToolTipPos->translation.setValue((float)rightTool->Trans(0),(float)rightTool->Trans(1),(float)rightTool->Trans(2));
//		pthread_mutex_unlock(&rightTool->mutex);
//	}
}

void coin::RefleshSpringMass(){
	if(springmass==NULL)return;
	float contact_pos[3],contact_force[3];
	t_f scaling;
	int linewidth;
	scaling=0.03;
	linewidth=3;
//	if(pthread_mutex_trylock(&springmass->mutex)!=EBUSY){
		// SpringMassCoords の値の更新
		// ただし、前のループより表面メッシュ数が減少する場合のSpringMassCoords のサイズを変える方法がわからず、
		// 0でうめることで対応している
		static int SurNumMax;
		if(springmass->SurNum > SurNumMax)SurNumMax=springmass->SurNum;
		for(int i=0;i<SurNumMax;i++){
			float pos[3];
			for(int j=0;j<3;j++){
				if(i<springmass->SurNum){
					pos[0]=(float)springmass->Pos(springmass->Surface(i,j),0);
					pos[1]=(float)springmass->Pos(springmass->Surface(i,j),1);
					pos[2]=(float)springmass->Pos(springmass->Surface(i,j),2);
				}else{
					pos[0]=0;
					pos[1]=0;
					pos[2]=0;
				}
				SpringMassCoords->point.set1Value(i*3+j,pos[0],pos[1],pos[2]);
			}
		}
		int *numvertices;
		numvertices = new int[SurNumMax];
		for (int i = 0; i < SurNumMax; i++) {
			numvertices[i] = 3;
		}
		SpringMassFaceset->numVertices.setValues(0, SurNumMax, numvertices);
		//SpringMassTransform->scaleFactor.setValue(0.1,0.1,0.1);
//		pthread_mutex_unlock(&springmass->mutex);
//	}
}

void coin::DrawNodes(){
	if(fem->Status.rows()>0){
		if(pthread_mutex_trylock(&fem->mutex)!=EBUSY){
			int NodePosNum = fem->PosNum;
			t_MatrixX_f NodePos(NodePosNum,3);
			NodePos = fem->Pos;
			VectorXi NodeStatus(NodePosNum);
			NodeStatus = fem->Status;
			pthread_mutex_unlock(&fem->mutex);
			t_f position[3]={0,0,0};
			for(int i=0; i<NodePosNum; i++){
				if(NodeStatus(i) == FixedFlag){
					for(int j=0; j<3; j++)
						position[j] = NodePos(i,j);
					GlBlue();
					GlSphere(position, 0.0005) ;
				}
				if(NodeStatus(i) == InternalFlag){
					for(int j=0; j<3; j++)
						position[j] = NodePos(i,j);
					GlYellow();
					GlSphere(position, 0.0005) ;
				}
			}
		}
	}
//	if(springmass->Status.rows()>0){
//		if(pthread_mutex_trylock(&springmass->mutex)!=EBUSY){
//			int NodePosNum = springmass->PosNum;
//			t_MatrixX_f NodePos(NodePosNum,3);
//			NodePos = springmass->Pos;
//			VectorXi NodeStatus(NodePosNum);
//			NodeStatus = springmass->Status;
//			pthread_mutex_unlock(&springmass->mutex);
//			t_f position[3]={0,0,0};
//			for(int i=0; i<NodePosNum; i++){
//				if(NodeStatus(i) == SpringMass::Fixed){
//					for(int j=0; j<3; j++)
//						position[j] = NodePos(i,j);
//					GlBlue();
//					GlSphere(position, 0.0005) ;
//				}
//				if(NodeStatus(i) == SpringMass::Free){
//					for(int j=0; j<3; j++)
//						position[j] = NodePos(i,j);
//					GlYellow();
//					GlSphere(position, 0.0005) ;
//				}
//				if(NodeStatus(i) == SpringMass::Contact){
//					for(int j=0; j<3; j++)
//						position[j] = NodePos(i,j);
//					GlGreen();
//					GlSphere(position, 0.0005) ;
//				}
//			}
//		}
//	}
}


void coin::DrawForce(){
	t_f contact_pos[3],contact_force[3],line_end[3];
	Vector3d force;
	t_f max_force,red_value;
	t_f fn;
	max_force=ForceMax;

	if(fem->f_contact.rows()>0){
		for(int i=0;i<fem->ContactNodes;i++){
			for(int j=0;j<3;j++){
				contact_pos[j]=fem->Pos(fem->InvUSort(i),j);
			}
			for(int j=0;j<3;j++){
				force(j)=fem->f_contact(i*3+j);
			}
			for(int j=0;j<3;j++)
				line_end[j]=contact_pos[j]+ForceScale*force(j);
			fn=force.norm();
			for(int j=0;j<3;j++)
				line_end[j]=contact_pos[j]+ForceScale*force(j);
			red_value=fn/max_force;
			if (red_value>1) red_value=1;
			glColor3f(red_value, 0, 1-red_value);
			GlLine(contact_pos,line_end);
		}
	}
}

void coin::DrawStress(){
	t_f P1[3],P2[3],P3[3];
	int red_value;
	if(fem->Sigma.rows()>0){
		for (int i = 0; i < fem->SurNum; i++) {
			for(int j=0;j<3;j++){
				P1[j]=fem->Pos(fem->Surface(i,0),j);
				P2[j]=fem->Pos(fem->Surface(i,1),j);
				P3[j]=fem->Pos(fem->Surface(i,2),j);
			}
			GlStressColoring((t_f)fem->Sigma(i),MaxStress);
			GlTriangles(P1,P2,P3);
		}
	}
}

void coin::DrawCollisionField(){
	if(pthread_mutex_trylock(&fem->mutex)!=EBUSY){
		if(fem->SurCenter.rows()>0){
			for(int i=0; i<fem->SurCenter.rows(); i++){
				t_f pos[3];
				for(int j=0; j<3; j++){
					pos[j]=fem->SurCenter(i,j);
				}
				t_f r;
				r = fem->SurRad(i);
				glColor3ub(0,100,0);
				GlSphere(pos,r);
			}
		}
		pthread_mutex_unlock(&fem->mutex);
	}
}

void coin::DrawNodeIndex(){
		pthread_mutex_lock(&fem->mutex);
		if (fem->Pos.rows() > 0) {
			void *font = GLUT_BITMAP_HELVETICA_18;
			char str[100];
			glColor3ub(0,0,255);
			for (int i = 0; i < fem->Pos.rows(); i++) {
				sprintf(str, "%d", i);
				DrawString(str, font, (float) fem->Pos(i, 0),
						(float) fem->Pos(i, 1),
						(float) fem->Pos(i, 2));
			}
		}
		pthread_mutex_unlock(&fem->mutex);


}

void coin::DrawSurfaceIndex(){
	if (pthread_mutex_trylock(&fem->mutex) != EBUSY) {
		if (fem->SurCenter.rows() > 0) {
			void *font = GLUT_BITMAP_HELVETICA_18;
			char str[100];
			glColor3ub(0,255,0);
			for (int i = 0; i < fem->SurCenter.rows(); i++) {
				sprintf(str, "%d", i);
				DrawString(str, font, (float) fem->SurCenter(i, 0),
						(float) fem->SurCenter(i, 1),
						(float) fem->SurCenter(i, 2));
			}
		}
		pthread_mutex_unlock(&fem->mutex);
	}
}

void coin::DrawTetraIndex(){
	if (pthread_mutex_trylock(&fem->mutex) != EBUSY) {
		if (fem->TetCenter.rows() > 0) {
			void *font = GLUT_BITMAP_HELVETICA_18;
			char str[100];
			glColor3ub(255,0,0);
			for (int i = 0; i < fem->TetCenter.rows(); i++) {
				if(fem->RemTetFlag(i)==FEM::AsIs){
					sprintf(str, "%d", i);
					DrawString(str, font, (float) fem->TetCenter(i, 0),
							(float) fem->TetCenter(i, 1),
							(float) fem->TetCenter(i, 2));
				}
			}
		}
		pthread_mutex_unlock(&fem->mutex);
	}
}


/****************** 応力のカラー表示 ***********************/
void coin::GlStressColoring(t_f stress, t_f stress_max) {
	int R, G, B;
	int C1, C2, C3;
	int RGB; //unsigned char
	//  t_f stress_max;

	//  stress_max = 1500.0;//2000.0;

	if (stress > stress_max)
		stress = stress_max;
	RGB = (int) (stress * 255 / stress_max);
	C1 = 64;
	C2 = 128;
	C3 = 192;

	//応力の大きさによる色の変更
	if (RGB == 0) {
		R = 0;
		G = 0;
		B = 0;
	} else if (0 < RGB && RGB < C1) {
		R = 0;
		G = RGB * 255 / C1;
		B = 255;
	} else if (C1 <= RGB && RGB < C2) {
		R = 0;
		G = 255;
		B = 255 - (RGB - (C2 - C1)) * 255 / 64;
	} else if (C2 <= RGB && RGB < C3) {
		R = (RGB - C2) * 255 / (C3 - C2);
		G = 255;
		B = 0;
	} else if (C3 <= RGB && RGB < 256) {
		R = 255;
		G = 255 - (RGB - C3) * 255 / (255 - C3);
		B = 0;
	} else {
		R = 0;
		G = 0;
		B = 0;
	}
	glColor3ub(R, G, B);
}

void ShowBrain(void *data, SoSensor *){
	coin *prt;
	prt=(coin *)data;
//	prt->RefleshBrain();
	prt->RefleshTool();
	prt->RefleshSpringMass();
}


//
void ShowData(void *data, SoAction*){
	coin *prt;
	prt=(coin *)data;
//	prt->DrawForce();
//	prt->DrawNodes();
//	prt->DrawNodeIndex();
//	prt->DrawSurfaceIndex();
//	prt->DrawTetraIndex();
//	prt->DrawCollisionField();
	//prt->DrawStress();
	//prt->RefleshBrain();
}



