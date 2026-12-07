#include "selfdrive/hybrid_modeld/runners/thneedmodel.h"

#include <cassert>
#include <vector>

ThneedModel::ThneedModel(const char *path, float *loutput, size_t loutput_size, int runtime, bool luse_extra, cl_context context) {
#ifdef USE_PC_THNEED
  thneed = new Thneed(true, context);
  thneed->record = 0;
  thneed->load(path);
  thneed->clexec();
#else
  (void)context;
  thneed = new Thneed(true);
  thneed->record = 0;
  thneed->load(path);
  thneed->clexec();
  thneed->find_inputs_outputs();
#endif

  recorded = false;
  output = loutput;
  use_extra = luse_extra;
  input = nullptr;
  extra = nullptr;
  recurrent = nullptr;
  trafficConvention = nullptr;
  drivingStyle = nullptr;
  desire = nullptr;
  navFeatures = nullptr;
}

void ThneedModel::addRecurrent(float *state, int state_size) {
  recurrent = state;
}

void ThneedModel::addTrafficConvention(float *state, int state_size) {
  trafficConvention = state;
}

void ThneedModel::addDesire(float *state, int state_size) {
  desire = state;
}

void ThneedModel::addDrivingStyle(float *state, int state_size) {
  drivingStyle = state;
}

void ThneedModel::addNavFeatures(float *state, int state_size) {
  navFeatures = state;
}

void ThneedModel::addImage(float *image_input_buf, int buf_size) {
  input = image_input_buf;
}

void ThneedModel::addExtra(float *extra_input_buf, int buf_size) {
  extra = extra_input_buf;
}

void* ThneedModel::getInputBuf() {
#ifdef USE_PC_THNEED
  for (size_t i = 0; i < thneed->input_names.size(); i++) {
    if (thneed->input_names[i] == "input_imgs") return &(thneed->input_clmem[i]);
  }
  return nullptr;
#else
  if (use_extra && thneed->input_clmem.size() > 4) return &(thneed->input_clmem[4]);
  else if (!use_extra && thneed->input_clmem.size() > 3) return &(thneed->input_clmem[3]);
  else return nullptr;
#endif
}

void* ThneedModel::getExtraBuf() {
#ifdef USE_PC_THNEED
  for (size_t i = 0; i < thneed->input_names.size(); i++) {
    if (thneed->input_names[i] == "big_input_imgs") return &(thneed->input_clmem[i]);
  }
  return nullptr;
#else
  if (thneed->input_clmem.size() > 3) return &(thneed->input_clmem[3]);
  else return nullptr;
#endif
}

void ThneedModel::execute() {
#ifdef USE_PC_THNEED
  std::vector<float *> finputs(thneed->input_names.size(), nullptr);
  for (size_t i = 0; i < thneed->input_names.size(); i++) {
    const std::string &nm = thneed->input_names[i];
    if (nm == "input_imgs") finputs[i] = input;
    else if (nm == "big_input_imgs") finputs[i] = extra;
    else if (nm == "desire" || nm == "desire_pulse") finputs[i] = desire;
    else if (nm == "traffic_convention") finputs[i] = trafficConvention;
    else if (nm == "initial_state" || nm == "feature_buffer") finputs[i] = recurrent;
    else if (nm == "driving_style") finputs[i] = drivingStyle;
    else if (nm == "nav_features") finputs[i] = navFeatures;
  }
  thneed->execute(finputs.data(), output);
#else
  if (!recorded) {
    thneed->record = true;
    if (use_extra) {
      float *inputs[5] = {recurrent, trafficConvention, desire, extra, input};
      thneed->copy_inputs(inputs);
    } else {
      float *inputs[4] = {recurrent, trafficConvention, desire, input};
      thneed->copy_inputs(inputs);
    }
    thneed->clexec();
    thneed->copy_output(output);
    thneed->stop();

    recorded = true;
  } else {
    if (use_extra) {
      float *inputs[5] = {recurrent, trafficConvention, desire, extra, input};
      thneed->execute(inputs, output);
    } else {
      float *inputs[4] = {recurrent, trafficConvention, desire, input};
      thneed->execute(inputs, output);
    }
  }
#endif
}

