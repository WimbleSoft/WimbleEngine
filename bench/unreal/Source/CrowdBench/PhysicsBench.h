#pragma once

#include "CoreMinimal.h"

// Runs Wimble's scene file in Chaos and writes the result in the same record format. Method:
// bench/physics_comparison.cpp
//   -bench=physics -scene=<file> -out=<record> -threads=7 -iterations=8 -velocity=2 -projection=1 -partition=0
//   -rounds=5 -pace=0|60 [-ccd=1|2] [-macd] [-switches=p.Chaos.A=1+p.Chaos.B=1]
// Measurements that do not go into the record and the error text are written to <record>.json: the shipping build has
// no log. The threads must have been placed before the call. The returned value is the exit code of the process.
int32 RunPhysicsBench(int32 Threads);
