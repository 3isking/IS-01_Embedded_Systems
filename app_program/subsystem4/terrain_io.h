#ifndef TERRAIN_IO_H
#define TERRAIN_IO_H
#include "terrain.h"
/* Terrain-task-only: publish status and queue one serial result on completion.
 * No console printing or blocking network calls in acquisition context. */
void terrain_write_telemetry(const TerrainTelemetry *data);
#endif
