// Decoder for a YOLOv8 detection model that ends before the box decoding: per
// stride one int8 tensor [1, g, g, 4*16] (box distributions, DFL) and one
// [1, g, g, classes] (class logits).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace navq95_vision
{

constexpr int kDflBins = 16;

struct QuantTensor
{
  const int8_t * data = nullptr;
  int channels = 0;
  float scale = 1.0f;
  int zero_point = 0;

  float value(size_t i) const {return scale * (static_cast<int>(data[i]) - zero_point);}
};

struct Head
{
  int grid = 0;
  QuantTensor box;
  QuantTensor cls;
};

// Corners in model input pixels.
struct Box
{
  float x1, y1, x2, y2, score;
  int class_id;
};

inline float iou(const Box & a, const Box & b)
{
  const float w = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
  const float h = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
  if (w <= 0.0f || h <= 0.0f) {return 0.0f;}
  const float inter = w * h;
  const float uni = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
  return uni > 0.0f ? inter / uni : 0.0f;
}

inline std::vector<Box> decode(
  const std::array<Head, 3> & heads, int input_size, float conf, float iou_limit, size_t max_det)
{
  std::vector<Box> found;
  conf = std::clamp(conf, 0.001f, 0.999f);
  const float logit_min = std::log(conf / (1.0f - conf));

  for (const Head & head : heads) {
    const float stride = static_cast<float>(input_size) / head.grid;
    const int classes = head.cls.channels;
    // Threshold in the quantized domain, so most cells need no float math.
    const float q_min = logit_min / head.cls.scale + head.cls.zero_point;

    for (int gy = 0; gy < head.grid; ++gy) {
      for (int gx = 0; gx < head.grid; ++gx) {
        const size_t cell = static_cast<size_t>(gy) * head.grid + gx;
        const int8_t * scores = head.cls.data + cell * classes;
        const int8_t * best = std::max_element(scores, scores + classes);
        if (*best < q_min) {continue;}

        // left, top, right, bottom: expected value over the 16 bins.
        float side[4];
        for (int s = 0; s < 4; ++s) {
          const size_t first = cell * head.box.channels + s * kDflBins;
          float sum = 0.0f, weighted = 0.0f;
          for (int b = 0; b < kDflBins; ++b) {
            const float e = std::exp(head.box.value(first + b));
            sum += e;
            weighted += e * b;
          }
          side[s] = weighted / sum;
        }

        const float cx = gx + 0.5f, cy = gy + 0.5f;
        const float limit = static_cast<float>(input_size);
        const float logit = head.cls.scale * (static_cast<int>(*best) - head.cls.zero_point);
        found.push_back(
          {std::clamp((cx - side[0]) * stride, 0.0f, limit),
            std::clamp((cy - side[1]) * stride, 0.0f, limit),
            std::clamp((cx + side[2]) * stride, 0.0f, limit),
            std::clamp((cy + side[3]) * stride, 0.0f, limit),
            1.0f / (1.0f + std::exp(-logit)),
            static_cast<int>(best - scores)});
      }
    }
  }

  // Non-maximum suppression per class, best score first.
  std::sort(
    found.begin(), found.end(), [](const Box & a, const Box & b) {return a.score > b.score;});
  std::vector<Box> kept;
  for (const Box & candidate : found) {
    if (kept.size() >= max_det) {break;}
    const bool covered = std::any_of(
      kept.begin(), kept.end(), [&](const Box & k) {
        return k.class_id == candidate.class_id && iou(k, candidate) > iou_limit;
      });
    if (!covered) {kept.push_back(candidate);}
  }
  return kept;
}

}  // namespace navq95_vision
