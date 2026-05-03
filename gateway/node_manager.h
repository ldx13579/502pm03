#ifndef NODE_MANAGER_H
#define NODE_MANAGER_H

#include <stdint.h>
#include "config.h"
#include "types.h"

void NodeManager_Init(void);
void NodeManager_UpdateNode(LoRaPacket* packet);
uint8_t NodeManager_GetActiveNodeCount(void);
NodeInfo* NodeManager_GetNodeInfo(uint8_t node_id);
void NodeManager_PrintAllNodes(void);
uint8_t NodeManager_IsNodeActive(uint8_t node_id);

#endif
