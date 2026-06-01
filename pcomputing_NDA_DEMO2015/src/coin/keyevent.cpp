#include <stdio.h>
#include <math.h>
#include <Inventor/events/SoEvents.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>
#include <iostream>
using namespace std;
//extern bool SocketThreadFlag;
/*****************************************************************/
/************** キーボードによるカメラの移動 *********************/
void MyKeyPressCB( void *user_data, SoEventCallback *eventCB )
{
  const SoEvent *event = eventCB->getEvent();

  /**** もーど切り替え ****/
  //ソケット起動
  if (SO_KEY_PRESS_EVENT(event, S)) {
    cout << "Viewr start" << endl;
	pthread_mutex_t *mutex;
	mutex=(pthread_mutex_t *)user_data;
	pthread_mutex_unlock(mutex);
  }
  //ソケット終了
  if (SO_KEY_PRESS_EVENT(event, E)) {
    cout << "Viewr End" << endl;
	pthread_mutex_t *mutex;
	mutex=(pthread_mutex_t *)user_data;
	pthread_mutex_unlock(mutex);
	//SocketThreadFlag=false;
  }



}





