#include "node_manager.h"
#include <stdio.h>
#include <string.h>
#include <time.h>

static NodeInfo nodes[NODE_COUNT];

void NodeManager_Init(void) {
    memset(nodes, 0, sizeof(nodes));
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        nodes[i].node_id = i + 1;
        nodes[i].slot_id = i;
        nodes[i].is_active = 0;
    }
}

void NodeManager_UpdateNode(LoRaPacket* packet) {
    if (packet->node_id >= 1 && packet->node_id <= NODE_COUNT) {
        uint8_t index = packet->node_id - 1;
        nodes[index].is_active = 1;
        nodes[index].last_data.node_id = packet->node_id;
        nodes[index].last_data.moisture[DEPTH_10CM] = packet->moisture_10cm;
        nodes[index].last_data.moisture[DEPTH_30CM] = packet->moisture_30cm;
        nodes[index].last_data.moisture[DEPTH_50CM] = packet->moisture_50cm;
        nodes[index].last_data.temperature = packet->temperature;
        nodes[index].last_data.timestamp = (uint32_t)time(NULL);
    }
}

uint8_t NodeManager_GetActiveNodeCount(void) {
    uint8_t count = 0;
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        if (nodes[i].is_active) {
            count++;
        }
    }
    return count;
}

NodeInfo* NodeManager_GetNodeInfo(uint8_t node_id) {
    if (node_id >= 1 && node_id <= NODE_COUNT) {
        return &nodes[node_id - 1];
    }
    return NULL;
}

void NodeManager_PrintAllNodes(void) {
    printf("\n=== Node Status ===\n");
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        printf("Node %d: %s\n", nodes[i].node_id, nodes[i].is_active ? "Active" : "Inactive");
        if (nodes[i].is_active) {
            printf("  Slot ID: %d\n", nodes[i].slot_id);
            printf("  Moisture 10cm: %.2f%%\n", nodes[i].last_data.moisture[DEPTH_10CM]);
            printf("  Moisture 30cm: %.2f%%\n", nodes[i].last_data.moisture[DEPTH_30CM]);
            printf("  Moisture 50cm: %.2f%%\n", nodes[i].last_data.moisture[DEPTH_50CM]);
            printf("  Temperature: %.2f°C\n", nodes[i].last_data.temperature);
            printf("  Timestamp: %u\n\n", nodes[i].last_data.timestamp);
        }
    }
}

uint8_t NodeManager_IsNodeActive(uint8_t node_id) {
    if (node_id >= 1 && node_id <= NODE_COUNT) {
        return nodes[node_id - 1].is_active;
    }
    return 0;
}
