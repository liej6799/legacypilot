#pragma once

#include "runmodel.h"
#ifndef USE_PC_THNEED
#include "snpemodel.h"
#else
#ifndef USE_GPU_RUNTIME
#define USE_GPU_RUNTIME 1
#endif
#endif

#if defined(USE_THNEED)
#include "thneedmodel.h"
#elif defined(USE_ONNX_MODEL)
#include "onnxmodel.h"
#endif
