/* ========================================================== */
/*
 VRData.h
 Time-stamp: <2009-07-10 19:39:50 masano>
 */
/* ========================================================== */

/* ************************** VRData.h ************************ */
#include <Inventor/nodes/SoEventCallback.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/sensors/SoSensor.h>

#include "define.h"


#define  pi      M_PI

#define  r2d     180.0 / pi
#define  d2r     pi / 180.0
//#define  DAEMON  666
//#define  scale   1.0



typedef struct {
	t_f rot[3];
	t_f focus;
	t_f pos[3];
	t_f ori[4];
	float fix[3];
} CAMVIEW;

typedef struct {
	t_f p[3];
	t_f q[4];
	int onum;
} VRINFO;

typedef struct {
	t_f pos[3];
	t_f rot[3];
} VRGRIP;

void MkCameraMat(); /* camera.cpp       */
void ViewSet(); /* camera.cpp       */
//void InitSetParam();                            /* vrmotion.cpp     */
void MyKeyPressCB(void *, SoEventCallback *); /* keyevent.cpp     */

void FakeInit(); /* paramset.cpp     */

/* making parts */
void MakeNode(SoSeparator *);
void MakeSoftObject(SoSeparator *);
void MakeDetailSoftObject(SoSeparator *);
void MakeSphere(SoSeparator *);
void MakeBase(SoSeparator *);
void MakeSkull(SoSeparator *);
void MakeFace(SoSeparator *);
void MakeBrain(SoSeparator *);
void MakeVessel(SoSeparator *);
void MyCallbackRoutine(void *, SoAction *);
void MovingCallback(void *date, SoSensor *);
void MakeScalpel(SoSeparator *);
void MakeInstrument(SoSeparator *);
void MakeFloor(SoSeparator *vr_floor);
void MakeSkull(SoSeparator *);
void MakeRightBrain(SoSeparator *);
void MakeRasorium(SoSeparator *);
void MakeSpatula(SoSeparator *);
void MakeBigSphere(SoSeparator *root);
