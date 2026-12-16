#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>

namespace lp {

inline constexpr int kTrajectorySize = 33;
inline constexpr float kMinDrawDistance = 10.0f;
inline constexpr float kMaxDrawDistance = 100.0f;

inline constexpr int kDesireLen = 8;
inline constexpr int kDesirePredLen = 4;
inline constexpr int kTrafficConventionLen = 2;
inline constexpr int kModelFreq = 20;

inline constexpr int kDisengageLen = 5;
inline constexpr int kBlinkerLen = 6;
inline constexpr int kPlanMhpN = 5;
inline constexpr int kLeadMhpN = 2;
inline constexpr int kLeadTrajLen = 6;
inline constexpr int kLeadMhpSelection = 3;

template <typename T, size_t N>
consteval std::array<T, N> build_idxs(double max_val) {
  std::array<T, N> res{};
  for (size_t i = 0; i < N; ++i) {
    const double frac = static_cast<double>(i) / static_cast<double>(N - 1);
    res[i] = static_cast<T>(max_val * frac * frac);
  }
  return res;
}

inline constexpr auto kTIdxsFloat = build_idxs<float, kTrajectorySize>(10.0);
inline constexpr auto kXIdxsFloat = build_idxs<float, kTrajectorySize>(192.0);

inline float sigmoidf(float x) noexcept {
  return 1.0f / (1.0f + std::exp(-x));
}

inline void softmaxf(const float* in, float* out, size_t n) noexcept {
  float max_v = in[0];
  for (size_t i = 1; i < n; ++i) max_v = std::max(max_v, in[i]);
  float sum = 0.0f;
  for (size_t i = 0; i < n; ++i) {
    out[i] = std::exp(in[i] - max_v);
    sum += out[i];
  }
  const float inv = (sum > 0.0f) ? (1.0f / sum) : 0.0f;
  for (size_t i = 0; i < n; ++i) out[i] *= inv;
}

// ---------------------------------------------------------------------------
// Exact binary layout matching stock selfdrive/legacy_modeld/models/driving.h
// ---------------------------------------------------------------------------

struct ModelOutputXYZ {
  float x;
  float y;
  float z;
};
static_assert(sizeof(ModelOutputXYZ) == sizeof(float) * 3);

struct ModelOutputYZ {
  float y;
  float z;
};
static_assert(sizeof(ModelOutputYZ) == sizeof(float) * 2);

struct ModelOutputPlanElement {
  ModelOutputXYZ position;
  ModelOutputXYZ velocity;
  ModelOutputXYZ acceleration;
  ModelOutputXYZ rotation;
  ModelOutputXYZ rotation_rate;
};
static_assert(sizeof(ModelOutputPlanElement) == sizeof(ModelOutputXYZ) * 5);

struct ModelOutputPlanPrediction {
  std::array<ModelOutputPlanElement, kTrajectorySize> mean;
  std::array<ModelOutputPlanElement, kTrajectorySize> std;
  float prob;
};
static_assert(sizeof(ModelOutputPlanPrediction) ==
              (sizeof(ModelOutputPlanElement) * kTrajectorySize * 2) + sizeof(float));

struct ModelOutputPlans {
  std::array<ModelOutputPlanPrediction, kPlanMhpN> prediction;

  constexpr const ModelOutputPlanPrediction& get_best_prediction() const noexcept {
    size_t max_idx = 0;
    for (size_t i = 1; i < prediction.size(); ++i) {
      if (prediction[i].prob > prediction[max_idx].prob) {
        max_idx = i;
      }
    }
    return prediction[max_idx];
  }
};
static_assert(sizeof(ModelOutputPlans) == sizeof(ModelOutputPlanPrediction) * kPlanMhpN);

struct ModelOutputLinesXY {
  std::array<ModelOutputYZ, kTrajectorySize> left_far;
  std::array<ModelOutputYZ, kTrajectorySize> left_near;
  std::array<ModelOutputYZ, kTrajectorySize> right_near;
  std::array<ModelOutputYZ, kTrajectorySize> right_far;
};
static_assert(sizeof(ModelOutputLinesXY) == sizeof(ModelOutputYZ) * kTrajectorySize * 4);

struct ModelOutputLineProbVal {
  float val_deprecated;
  float val;
};
static_assert(sizeof(ModelOutputLineProbVal) == sizeof(float) * 2);

struct ModelOutputLinesProb {
  ModelOutputLineProbVal left_far;
  ModelOutputLineProbVal left_near;
  ModelOutputLineProbVal right_near;
  ModelOutputLineProbVal right_far;
};
static_assert(sizeof(ModelOutputLinesProb) == sizeof(ModelOutputLineProbVal) * 4);

struct ModelOutputLaneLines {
  ModelOutputLinesXY mean;
  ModelOutputLinesXY std;
  ModelOutputLinesProb prob;
};
static_assert(sizeof(ModelOutputLaneLines) ==
              (sizeof(ModelOutputLinesXY) * 2) + sizeof(ModelOutputLinesProb));

struct ModelOutputEdgesXY {
  std::array<ModelOutputYZ, kTrajectorySize> left;
  std::array<ModelOutputYZ, kTrajectorySize> right;
};
static_assert(sizeof(ModelOutputEdgesXY) == sizeof(ModelOutputYZ) * kTrajectorySize * 2);

struct ModelOutputRoadEdges {
  ModelOutputEdgesXY mean;
  ModelOutputEdgesXY std;
};
static_assert(sizeof(ModelOutputRoadEdges) == sizeof(ModelOutputEdgesXY) * 2);

struct ModelOutputLeadElement {
  float x;
  float y;
  float velocity;
  float acceleration;
};
static_assert(sizeof(ModelOutputLeadElement) == sizeof(float) * 4);

struct ModelOutputLeadPrediction {
  std::array<ModelOutputLeadElement, kLeadTrajLen> mean;
  std::array<ModelOutputLeadElement, kLeadTrajLen> std;
  std::array<float, kLeadMhpSelection> prob;
};
static_assert(sizeof(ModelOutputLeadPrediction) ==
              (sizeof(ModelOutputLeadElement) * kLeadTrajLen * 2) + (sizeof(float) * kLeadMhpSelection));

struct ModelOutputLeads {
  std::array<ModelOutputLeadPrediction, kLeadMhpN> prediction;
  std::array<float, kLeadMhpSelection> prob;

  constexpr const ModelOutputLeadPrediction& get_best_prediction(int t_idx) const noexcept {
    size_t max_idx = 0;
    for (size_t i = 1; i < prediction.size(); ++i) {
      if (prediction[i].prob[t_idx] > prediction[max_idx].prob[t_idx]) {
        max_idx = i;
      }
    }
    return prediction[max_idx];
  }
};
static_assert(sizeof(ModelOutputLeads) ==
              (sizeof(ModelOutputLeadPrediction) * kLeadMhpN) + (sizeof(float) * kLeadMhpSelection));

struct ModelOutputPose {
  ModelOutputXYZ velocity_mean;
  ModelOutputXYZ rotation_mean;
  ModelOutputXYZ velocity_std;
  ModelOutputXYZ rotation_std;
};
static_assert(sizeof(ModelOutputPose) == sizeof(ModelOutputXYZ) * 4);

struct ModelOutputDisengageProb {
  float gas_disengage;
  float brake_disengage;
  float steer_override;
  float brake_3ms2;
  float brake_4ms2;
  float brake_5ms2;
  float gas_pressed;
};
static_assert(sizeof(ModelOutputDisengageProb) == sizeof(float) * 7);

struct ModelOutputBlinkerProb {
  float left;
  float right;
};
static_assert(sizeof(ModelOutputBlinkerProb) == sizeof(float) * 2);

struct ModelOutputDesireProb {
  std::array<float, kDesireLen> array;
};
static_assert(sizeof(ModelOutputDesireProb) == sizeof(float) * kDesireLen);

struct ModelOutputMeta {
  ModelOutputDesireProb desire_state_prob;
  float engaged_prob;
  std::array<ModelOutputDisengageProb, kDisengageLen> disengage_prob;
  std::array<ModelOutputBlinkerProb, kBlinkerLen> blinker_prob;
  std::array<ModelOutputDesireProb, kDesirePredLen> desire_pred_prob;
};
static_assert(sizeof(ModelOutputMeta) ==
              sizeof(ModelOutputDesireProb) + sizeof(float) +
              (sizeof(ModelOutputDisengageProb) * kDisengageLen) +
              (sizeof(ModelOutputBlinkerProb) * kBlinkerLen) +
              (sizeof(ModelOutputDesireProb) * kDesirePredLen));

struct ModelOutput {
  ModelOutputPlans plans;
  ModelOutputLaneLines lane_lines;
  ModelOutputRoadEdges road_edges;
  ModelOutputLeads leads;
  ModelOutputMeta meta;
  ModelOutputPose pose;
};

inline constexpr size_t kOutputSize = sizeof(ModelOutput) / sizeof(float);
inline constexpr size_t kTemporalSize = 512;
inline constexpr size_t kNetOutputSize = kOutputSize + kTemporalSize;

// Stock legacy_modeld/models/supercombo.onnx output tensor is [1, 6472]
static_assert(kOutputSize == 5960, "ModelOutput float count must match stock legacy_modeld");
static_assert(kNetOutputSize == 6472, "NET_OUTPUT_SIZE must match stock legacy_modeld supercombo.onnx");

// ---------------------------------------------------------------------------
// Parsed high-level driving predictions (ready for UI rendering & testing)
// ---------------------------------------------------------------------------

struct ParsedLine3D {
  std::array<float, kTrajectorySize> x{};
  std::array<float, kTrajectorySize> y{};
  std::array<float, kTrajectorySize> z{};
};

struct ParsedLeadV3 {
  float prob = 0.0f;
  float prob_time = 0.0f;
  std::array<float, kLeadTrajLen> x{};
  std::array<float, kLeadTrajLen> y{};
  std::array<float, kLeadTrajLen> v{};
  std::array<float, kLeadTrajLen> a{};
  std::array<float, kLeadTrajLen> x_std{};
  std::array<float, kLeadTrajLen> y_std{};
  std::array<float, kLeadTrajLen> v_std{};
  std::array<float, kLeadTrajLen> a_std{};
};

struct ParsedDrivingOutput {
  std::array<ParsedLine3D, 4> lane_lines{};  // [0]=left_far, [1]=left_near, [2]=right_near, [3]=right_far
  std::array<float, 4> lane_line_probs{};
  std::array<float, 4> lane_line_stds{};

  std::array<ParsedLine3D, 2> road_edges{};  // [0]=left, [1]=right
  std::array<float, 2> road_edge_stds{};

  ParsedLine3D path{};
  ParsedLine3D velocity{};
  ParsedLine3D acceleration{};
  ParsedLine3D orientation{};
  ParsedLine3D orientation_rate{};
  float max_draw_distance = kMaxDrawDistance;

  // Meta (desire state softmax & engaged prob)
  std::array<float, kDesireLen> desire_state{};
  float engaged_prob = 0.0f;

  // Pose / odometry (used by LiveCalibrator & get_speed_error)
  std::array<float, 3> pose_trans{};
  std::array<float, 3> pose_rot{};
  std::array<float, 3> pose_trans_std{};
  std::array<float, 3> pose_rot_std{};

  // Full leadsV3 (t = 0s, 2s) with mean & exp(std)
  std::array<ParsedLeadV3, 2> leads_v3{};

  // Convenience Lead 0 (t = 0s)
  float lead_prob = 0.0f;
  float lead_x = 0.0f;
  float lead_y = 0.0f;
  float lead_v = 0.0f;
};

inline int get_path_length_idx(const ParsedLine3D& line, float path_height) noexcept {
  int max_idx = 0;
  for (int i = 1; i < kTrajectorySize && line.x[i] <= path_height; ++i) {
    max_idx = i;
  }
  return max_idx;
}

inline ParsedDrivingOutput parse_model_output(std::span<const float, kNetOutputSize> raw) noexcept {
  ModelOutput m{};
  std::memcpy(&m, raw.data(), sizeof(ModelOutput));

  ParsedDrivingOutput out{};
  const auto& best_plan = m.plans.get_best_prediction();
  for (int i = 0; i < kTrajectorySize; ++i) {
    out.path.x[i] = best_plan.mean[i].position.x;
    out.path.y[i] = best_plan.mean[i].position.y;
    out.path.z[i] = best_plan.mean[i].position.z;

    out.velocity.x[i] = best_plan.mean[i].velocity.x;
    out.velocity.y[i] = best_plan.mean[i].velocity.y;
    out.velocity.z[i] = best_plan.mean[i].velocity.z;

    out.acceleration.x[i] = best_plan.mean[i].acceleration.x;
    out.acceleration.y[i] = best_plan.mean[i].acceleration.y;
    out.acceleration.z[i] = best_plan.mean[i].acceleration.z;

    out.orientation.x[i] = best_plan.mean[i].rotation.x;
    out.orientation.y[i] = best_plan.mean[i].rotation.y;
    out.orientation.z[i] = best_plan.mean[i].rotation.z;

    out.orientation_rate.x[i] = best_plan.mean[i].rotation_rate.x;
    out.orientation_rate.y[i] = best_plan.mean[i].rotation_rate.y;
    out.orientation_rate.z[i] = best_plan.mean[i].rotation_rate.z;

    out.lane_lines[0].x[i] = kXIdxsFloat[i];
    out.lane_lines[0].y[i] = m.lane_lines.mean.left_far[i].y;
    out.lane_lines[0].z[i] = m.lane_lines.mean.left_far[i].z;

    out.lane_lines[1].x[i] = kXIdxsFloat[i];
    out.lane_lines[1].y[i] = m.lane_lines.mean.left_near[i].y;
    out.lane_lines[1].z[i] = m.lane_lines.mean.left_near[i].z;

    out.lane_lines[2].x[i] = kXIdxsFloat[i];
    out.lane_lines[2].y[i] = m.lane_lines.mean.right_near[i].y;
    out.lane_lines[2].z[i] = m.lane_lines.mean.right_near[i].z;

    out.lane_lines[3].x[i] = kXIdxsFloat[i];
    out.lane_lines[3].y[i] = m.lane_lines.mean.right_far[i].y;
    out.lane_lines[3].z[i] = m.lane_lines.mean.right_far[i].z;

    out.road_edges[0].x[i] = kXIdxsFloat[i];
    out.road_edges[0].y[i] = m.road_edges.mean.left[i].y;
    out.road_edges[0].z[i] = m.road_edges.mean.left[i].z;

    out.road_edges[1].x[i] = kXIdxsFloat[i];
    out.road_edges[1].y[i] = m.road_edges.mean.right[i].y;
    out.road_edges[1].z[i] = m.road_edges.mean.right[i].z;
  }

  out.lane_line_probs = {
      sigmoidf(m.lane_lines.prob.left_far.val),
      sigmoidf(m.lane_lines.prob.left_near.val),
      sigmoidf(m.lane_lines.prob.right_near.val),
      sigmoidf(m.lane_lines.prob.right_far.val),
  };
  out.lane_line_stds = {
      std::exp(m.lane_lines.std.left_far[0].y),
      std::exp(m.lane_lines.std.left_near[0].y),
      std::exp(m.lane_lines.std.right_near[0].y),
      std::exp(m.lane_lines.std.right_far[0].y),
  };
  out.road_edge_stds = {
      std::exp(m.road_edges.std.left[0].y),
      std::exp(m.road_edges.std.right[0].y),
  };

  out.max_draw_distance = std::clamp(out.path.x[kTrajectorySize - 1], kMinDrawDistance, kMaxDrawDistance);

  softmaxf(m.meta.desire_state_prob.array.data(), out.desire_state.data(), kDesireLen);
  out.engaged_prob = sigmoidf(m.meta.engaged_prob);

  out.pose_trans = {m.pose.velocity_mean.x, m.pose.velocity_mean.y, m.pose.velocity_mean.z};
  out.pose_rot = {m.pose.rotation_mean.x, m.pose.rotation_mean.y, m.pose.rotation_mean.z};
  out.pose_trans_std = {std::exp(m.pose.velocity_std.x), std::exp(m.pose.velocity_std.y), std::exp(m.pose.velocity_std.z)};
  out.pose_rot_std = {std::exp(m.pose.rotation_std.x), std::exp(m.pose.rotation_std.y), std::exp(m.pose.rotation_std.z)};

  static constexpr float kLeadProbTimes[2] = {0.0f, 2.0f};
  for (int t_idx = 0; t_idx < 2; ++t_idx) {
    const auto& bp = m.leads.get_best_prediction(t_idx);
    auto& ld = out.leads_v3[t_idx];
    ld.prob = sigmoidf(m.leads.prob[t_idx]);
    ld.prob_time = kLeadProbTimes[t_idx];
    for (int i = 0; i < kLeadTrajLen; ++i) {
      ld.x[i] = bp.mean[i].x;
      ld.y[i] = bp.mean[i].y;
      ld.v[i] = bp.mean[i].velocity;
      ld.a[i] = bp.mean[i].acceleration;
      ld.x_std[i] = std::exp(bp.std[i].x);
      ld.y_std[i] = std::exp(bp.std[i].y);
      ld.v_std[i] = std::exp(bp.std[i].velocity);
      ld.a_std[i] = std::exp(bp.std[i].acceleration);
    }
  }
  out.lead_prob = out.leads_v3[0].prob;
  out.lead_x = out.leads_v3[0].x[0];
  out.lead_y = out.leads_v3[0].y[0];
  out.lead_v = out.leads_v3[0].v[0];

  return out;
}

}  // namespace lp
