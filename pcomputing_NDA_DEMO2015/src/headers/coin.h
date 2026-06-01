/*
 * coin.h
 *
 *  Created on: 2012/08/25
 *      Author: tsujita
 */

#ifndef COIN_H_
#define COIN_H_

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
#include <GL/gl.h>
#include <GL/glut.h>
#include <pthread.h>
#include "FileIO.h"
#include "FEM.h"
#include "Rigid.h"
#include "SpringMass.h"

void ShowBrain(void *, SoSensor *);
void ShowData(void *, SoAction *);

class coin {
public:
	coin(int , char ** ,FEM*,Rigid*);
	coin(int , char ** ,Rigid*,SpringMass*);
//	coin::coin(int, char **, FileIO* brain, FileIO* rTool, FileIO* brainSP);
	virtual ~coin();
	void MakeBrain();
	void MakeTool();
	void MakeSpringMass();
	void RefleshBrain();
	void RefleshTool();
	void RefleshSpringMass();
	void DrawNodes();
	void DrawCollisionField();
	void DrawForce();
	void DrawStress();
	void DrawNodeIndex();
	void DrawSurfaceIndex();
	void DrawTetraIndex();
	void MakeBigSphere(SoSeparator *);

protected:
	void InitViewr(int, char **);
	void GlStressColoring(t_f , t_f);
	SoQtExaminerViewer *viewer;
	SoSeparator *root;

	FEM *fem;
//	FileIO *fem;
	SoSeparator *brainObject;
	SoCoordinate3 *brainCoords;
	SoFaceSet *brainFaceset;
	SoMaterial *brainMaterial;
	SoMaterial *brainMaterialLine;
	SoTransform *brainTransform;

	Rigid *rightTool;
//	FileIO *rightTool;
	SoSeparator *rightToolObject;
	SoCoordinate3 *rightToolCoords;
	SoFaceSet *rightToolFaceset;
	SoMaterial *rightToolMaterial;
	SoMaterial *rightToolMaterialLine;
	SoTransform *rightToolTransform;
	SoTransform *rightToolTipPos;
	Vector3d* toolPos;

	SpringMass *springmass;
//	FileIO *springmass;
	SoSeparator *SpringMassObject;
	SoCoordinate3 *SpringMassCoords;
	SoFaceSet *SpringMassFaceset;
	SoMaterial *SpringMassMaterial;
	SoMaterial *SpringMassMaterialLine;
	SoTransform *SpringMassTransform;

	int surnum;
};

#endif /* COIN_H_ */
