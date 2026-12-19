#ifndef AUTO_AIM__YOLO_TRT_HPP
#define AUTO_AIM__YOLO_TRT_HPP

#include <chrono>
#include <list>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/tensorrt/infantry_adapter.hpp"
#include "tasks/auto_aim/tensorrt/trt_runner.hpp"
#include "tasks/auto_aim/yolo.hpp"

namespace auto_aim
{
class YOLOTRT : public YOLOBase
{
public:
  YOLOTRT(const std::string & config_path, bool debug);

  std::list<Armor> detect(const cv::Mat & img, int frame_count) override;

  // Kept only for compatibility with the legacy YOLOBase interface. TensorRT performs
  // preprocessing/inference/postprocessing as one path, so external postprocess is unsupported.
  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) override;

private:
  std::unique_ptr<TensorRT> trt_;
  std::unique_ptr<InfantryAdapter> adapter_;

  bool debug_ = false;
  bool model_bgr_ = false;
  bool use_roi_ = false;
  bool profile_gpu_ = false;
  cv::Rect roi_{};
  int log_interval_ = 0;
  unsigned long long detect_count_ = 0;

  void apply_roi_offset(std::list<Armor> & armors, const cv::Point2f & offset,
                        const cv::Size & full_size) const;
  void draw_debug(const cv::Mat & img, const std::list<Armor> & armors, int frame_count,
                  const GpuTimings & timings) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_TRT_HPP
