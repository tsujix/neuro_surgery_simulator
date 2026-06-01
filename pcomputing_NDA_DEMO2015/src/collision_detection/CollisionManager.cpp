/*
 * CollisionManager.cpp
 *
 *  Created on: Jan 13, 2014
 *      Author: tsujita
 */

#include "CollisionManager.h"

namespace std {

CollisionManager::CollisionManager() {
	num_cv=0;

}

CollisionManager::~CollisionManager() {
	// TODO Auto-generated destructor stub
}

void CollisionManager::add(Skull* skull, Spatula* spatula){
	CV[num_cv]=new CollisionVoxel(skull,spatula,skull->RegisteredCollisionPair);
	detect_cv[num_cv]=&CollisionVoxel::RigidToSkull4;
	++num_cv;
	++skull->RegisteredCollisionPair;
}

void CollisionManager::add(StiffnessWarpingFEM* brain, Spatula* spatula){
	CV[num_cv]=new CollisionVoxel(brain,spatula,brain->RegisteredCollisionPair);
	detect_cv[num_cv]=&CollisionVoxel::RigidToSoft;
	++num_cv;
	++brain->RegisteredCollisionPair;
}

void CollisionManager::add(FEM* brain, Spatula* spatula){
	CV[num_cv]=new CollisionVoxel(brain,spatula,brain->RegisteredCollisionPair);
	detect_cv[num_cv]=&CollisionVoxel::RigidToSoft;
	++num_cv;
	++brain->RegisteredCollisionPair;
}

void CollisionManager::detect(){

#pragma omp parallel for
	for(int i=0;i<num_cv;++i)mem_fun(detect_cv[i])(CV[i]);
}


} /* namespace std */
