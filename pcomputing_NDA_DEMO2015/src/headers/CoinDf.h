/*
 * coin.h
 *
 *  Created on: 2012/08/25
 *      Author: tsujita
 */

#ifndef COINDF_H_

#define COINDF_H_

#include <Inventor/SoDB.h>
#include <Inventor/Qt/SoQt.h>
#include <Inventor/Qt/viewers/SoQtExaminerViewer.h>
#include <Inventor/events/SoEvents.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/sensors/SoTimerSensor.h>
#include <Inventor/nodes/SoDrawStyle.h>
#include <Inventor/nodes/SoSwitch.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/nodes/SoSphere.h>
#include <Inventor/nodes/SoTranslation.h>
#include <Inventor/nodes/SoPerspectiveCamera.h>
#include <Inventor/nodes/SoDirectionalLight.h>
#include <Inventor/nodes/SoSpotLight.h>
#include <Inventor/nodes/SoFont.h>
#include <Inventor/nodes/SoText2.h>
#include <Inventor/nodes/SoSpotLight.h>
#include <Inventor/nodes/SoPointLight.h>
#include <Inventor/nodes/SoEventCallback.h>
#include <Inventor/nodes/SoCallback.h>
#include <Inventor/nodes/SoTransform.h>
#include <Inventor/nodes/SoCoordinate3.h>
#include <Inventor/nodes/SoFaceSet.h>
#include <Inventor/nodes/SoMaterial.h>
#include <Inventor/SbImage.h>
#include <Inventor/Qt/SoQtRenderArea.h>
#include <Inventor/nodes/SoComplexity.h>
#include <Inventor/nodes/SoLightModel.h>
#include <Inventor/nodes/SoShapeHints.h>
#include <Inventor/nodes/SoCube.h>
#include <Inventor/nodes/SoOrthographicCamera.h>


#ifdef Shader
#include <GL/glew.h>
#include <Inventor/nodes/SoVertexShader.h>
#include <Inventor/nodes/SoFragmentShader.h>
#include <Inventor/nodes/SoShaderProgram.h>
#endif


#include <GL/gl.h>
#include <GL/glut.h>
#include <pthread.h>
#include "DeformableModel.h"
#include "Rigid.h"
#include "StiffnessWarpingFEM.h"
#include "Aspirator.h"
#include "FEM.h"
#include "Skull.h"
#include "Spatula.h"
#include "CollisionManager.h"


void ShowBrainDf(void *, SoSensor *);
void ShowDataDf(void *, SoAction *);
void MyKeyPressCBDf( void *data, SoEventCallback *eventCB );


enum SimulationState{START,STOP,PAUSE,WAIT_HAPTIC};

typedef struct{
	SimulationState SimState;
	double SimTime;
	unsigned int loop;
}ViewerMessage;

typedef struct{
	bool grid;
}ViewerState;

typedef struct{
	SoSeparator *Object;
	SoCoordinate3 *Coords;
	SoFaceSet *Faceset;
	SoMaterial *Material;
	SoTransform *Pos;
	SoTransform *TipPos;

}ViewerObject;


class CoinDf {
public:
	CoinDf();
	virtual ~CoinDf();
	void MakeBrain();
	void MakeRightTool();
	void MakeLeftTool();
	void MakeSkull();
	void MakeAspirator();
	void MakeSpatula();
	void MakeForcedNodes();
	void MakeMsg(const char *str[], int sizestr);
	void RefreshBrain();
	void RefreshRightTool();
	void RefreshLeftTool();
	void RefreshAspirator();
	void RefreshSpatula();
	void RefreshForcedNodes();
	void RefreshMsg(const char *str[], int sizestr);
	void DrawNodes();
	void DrawCollisionField();
	void DrawNodeIndex();
	void DrawSurfaceIndex();
	void DrawTetraIndex();
	void DrawGrid();
	void DrawCube(int,float*);
	void DrawLabel(int,float*,char*);
	void UnlockComp(CoinDf *);
	void Exit();
	void SetWaitHaptic();
	void SetStart();
	SimulationState GetSimState();
	void SetTriangle(int , int *, t_f *,SoCoordinate3 *, SoFaceSet *, int);
	void SetTriangle(int , int *, t_f *,SoCoordinate3 *, SoFaceSet *);
	void add(StiffnessWarpingFEM *);
	void add(FEM *);
	void add(Skull *);
	void add(Aspirator *);
	void add(Spatula *);
	void add(CollisionManager *);
	void (CoinDf::*addobj[MaxObj])(); ///<オブジェクトを追加するコールバック関数
	void (CoinDf::*refobj[MaxObj])(); ///<オブジェクトを更新するコールバック関数



	enum ViewMode{Normal, FDrawNodes, FDrawNodeIndex, FDrawSurfaceIndex, FDrawTetraIndex, FDrawCollisionField, VanishTools};
	ViewMode Mode;


	void InitViewr(int, char **);
	//protected:
	QWidget *mainWin;
	SoQtExaminerViewer *viewer;
	SoSeparator *root;
	SoPerspectiveCamera *camera;
	SoLightModel *light;
	SoShapeHints *hints;

	int	num_obj;
	int num_ref_obj;
	FEM *brain;
	ViewerObject VoBrain;
	Skull *skull;
	ViewerObject VoSkull;

	int	num_aspirator;
	Aspirator *aspirator[MaxAspirator];
	ViewerObject VoAspirator[MaxAspirator];

	int	num_spatula;
	Spatula *spatula[MaxSpatula];
	ViewerObject VoSpatula[MaxSpatula];


	SoSeparator 	*gridObject;
	SoCube 			**gridCube;
	SoMaterial 		**gridMaterial;
	SoTransform 	**gridPos;
	SoSphere 		*origSphere;
	SoMaterial 		*origMaterial;
	SoTransform 	*origPos;
	SoText2 		**labelText;
	SoMaterial 		**labelMaterial;
	SoTransform 	**labelPos;

#ifdef Shader
	SoShaderProgram	*shaderProgram;
#endif


//	SoSeparator		*FnodeObject[ForcedNum];
//	SoMaterial		*FnodeMaterial[ForcedNum];
//	SoTransform		*FnodePos[ForcedNum];
//	SoSphere		*FnodeSphere[ForcedNum];

	SoSeparator		**FnodeObject;
	SoMaterial		**FnodeMaterial;
	SoTransform		**FnodePos;
	SoSphere		**FnodeSphere;


	ViewerMessage VM;
	ViewerState VS;

	CollisionManager *CM;

	t_Quaternion_f cam_q; ///<カメラの姿勢

	SoSeparator *txt;
	SoText2 *text;



};


#endif /* COINDF_H_ */
