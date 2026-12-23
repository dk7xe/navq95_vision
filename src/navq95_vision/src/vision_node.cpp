// Camera -> RTSP (H.264), and in parallel YOLOv8 on the eIQ Neutron
// NPU -> ROS detections plus an annotated RTSP stream and ROS image.
#include <cairo.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <tensorflow/lite/delegates/external/external_delegate.h>
#include <tensorflow/lite/interpreter.h>
#include <tensorflow/lite/kernels/register.h>
#include <tensorflow/lite/model.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "navq95_vision/yolov8_decode.hpp"

using navq95_vision::Box;
using Clock = std::chrono::steady_clock;

namespace
{

// YOLOv8n on the Neutron NPU.
class Model
{
public:
  Model(const std::string & path, const std::string & delegate_path)
  {
    model_ = tflite::FlatBufferModel::BuildFromFile(path.c_str());
    if (!model_) {throw std::runtime_error("cannot load model " + path);}
    tflite::ops::builtin::BuiltinOpResolver resolver;
    if (tflite::InterpreterBuilder(*model_, resolver)(&interpreter_) != kTfLiteOk) {
      throw std::runtime_error("cannot build the interpreter");
    }
    auto options = TfLiteExternalDelegateOptionsDefault(delegate_path.c_str());
    delegate_ = TfLiteExternalDelegateCreate(&options);
    if (!delegate_) {throw std::runtime_error("cannot load delegate " + delegate_path);}
    if (interpreter_->ModifyGraphWithDelegate(delegate_) != kTfLiteOk ||
      interpreter_->AllocateTensors() != kTfLiteOk)
    {
      throw std::runtime_error("the Neutron delegate rejected the model");
    }

    const TfLiteTensor * in = interpreter_->input_tensor(0);
    if (in->type != kTfLiteUInt8 || in->dims->size != 4 || in->dims->data[1] != in->dims->data[2] ||
      in->dims->data[3] != 3)
    {
      throw std::runtime_error("expected a uint8 [1,N,N,3] input");
    }
    size_ = in->dims->data[1];

    // Pair the box and class tensors by their grid size.
    size_t heads = 0;
    for (size_t i = 0; i < interpreter_->outputs().size(); ++i) {
      const TfLiteTensor * t = interpreter_->output_tensor(i);
      if (t->type != kTfLiteInt8 || t->dims->size != 4) {
        throw std::runtime_error("unsupported model output; use the '-smart' YOLOv8 variant");
      }
      const int grid = t->dims->data[1];
      size_t h = 0;
      while (h < heads && heads_[h].grid != grid) {++h;}
      if (h == heads) {
        if (heads == heads_.size()) {throw std::runtime_error("more than three output scales");}
        heads_[heads++].grid = grid;
      }
      const navq95_vision::QuantTensor q{
        t->data.int8, t->dims->data[3], t->params.scale, t->params.zero_point};
      (q.channels == 4 * navq95_vision::kDflBins ? heads_[h].box : heads_[h].cls) = q;
    }
    for (const auto & head : heads_) {
      if (!head.box.data || !head.cls.data) {
        throw std::runtime_error("model output is not a box/class pair per scale");
      }
    }
  }

  ~Model()
  {
    interpreter_.reset();  // the interpreter uses the delegate
    if (delegate_) {TfLiteExternalDelegateDelete(delegate_);}
  }

  int size() const {return size_;}

  std::vector<Box> run(const uint8_t * rgb, float conf, float iou, size_t max_det)
  {
    std::memcpy(
      interpreter_->typed_input_tensor<uint8_t>(0), rgb, static_cast<size_t>(size_) * size_ * 3);
    if (interpreter_->Invoke() != kTfLiteOk) {throw std::runtime_error("inference failed");}
    return navq95_vision::decode(heads_, size_, conf, iou, max_det);
  }

private:
  std::unique_ptr<tflite::FlatBufferModel> model_;
  std::unique_ptr<tflite::Interpreter> interpreter_;
  TfLiteDelegate * delegate_ = nullptr;
  std::array<navq95_vision::Head, 3> heads_{};
  int size_ = 0;
};

class VisionNode : public rclcpp::Node
{
public:
  VisionNode()
  : Node("vision_node")
  {
    width_ = declare_parameter<int>("width", 1920);
    height_ = declare_parameter<int>("height", 1080);
    fps_ = declare_parameter<int>("fps", 30);
    bitrate_ = declare_parameter<int>("bitrate", 6000000);
    jpeg_fps_ = declare_parameter<int>("image_fps", 10);
    source_ = declare_parameter<std::string>("source", "libcamerasrc");
    camera_url_ = declare_parameter<std::string>("camera_url", "rtsp://127.0.0.1:8554/mipi-cam1");
    neutron_url_ = declare_parameter<std::string>("neutron_url", "rtsp://127.0.0.1:8554/neutron");
    frame_id_ = declare_parameter<std::string>("frame_id", "mipi_cam1");
    conf_ = declare_parameter<double>("conf_threshold", 0.4);
    iou_ = declare_parameter<double>("iou_threshold", 0.45);
    max_det_ = declare_parameter<int>("max_detections", 50);
    const auto model = declare_parameter<std::string>("model", "");
    const auto labels = declare_parameter<std::string>("labels", "");
    const auto delegate =
      declare_parameter<std::string>("delegate", "/usr/lib/libneutron_delegate.so");

    std::ifstream file(labels);
    for (std::string line; std::getline(file, line); ) {labels_.push_back(line);}
    if (labels_.empty()) {
      RCLCPP_WARN(get_logger(), "no labels in '%s', using class numbers", labels.c_str());
    }
    model_ = std::make_unique<Model>(model, delegate);

    const auto qos = rclcpp::SensorDataQoS();
    detections_pub_ =
      create_publisher<vision_msgs::msg::Detection2DArray>("neutron/out/detections", 10);
    neutron_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      "neutron/out/image/compressed", qos);

    start_pipeline();
    last_frame_ = Clock::now();
    worker_ = std::thread([this] {inference_loop();});
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {supervise();});
  }

  ~VisionNode() override
  {
    stop_ = true;
    if (worker_.joinable()) {worker_.join();}
    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
      gst_object_unref(pipeline_);
    }
  }

  bool failed() const {return failed_;}

private:
  std::string label(int id) const
  {
    return id >= 0 && id < static_cast<int>(labels_.size()) ? labels_[id] : std::to_string(id);
  }

  std::string encoder(const std::string & url) const
  {
    return "v4l2h264enc extra-controls=controls,video_bitrate=" + std::to_string(bitrate_) +
           " ! video/x-h264,profile=baseline ! h264parse config-interval=-1"
           " ! rtspclientsink location=" + url + " protocols=tcp latency=100 ";
  }

  // ROS image branch: closed by the valve while nobody subscribes.
  std::string jpeg() const
  {
    return "queue leaky=downstream max-size-buffers=1 ! valve name=image_valve drop=true"
           " ! v4l2jpegenc name=image_encoder"
           " ! appsink name=image max-buffers=1 drop=true sync=false async=false emit-signals=true ";
  }

  void start_pipeline()
  {
    const std::string queue = "queue leaky=downstream max-size-buffers=3 ";
    const std::string size = std::to_string(model_->size());
    const std::string description =
      source_ + " ! video/x-raw,format=NV12,width=" + std::to_string(width_) +
      ",height=" + std::to_string(height_) + ",framerate=" + std::to_string(fps_) +
      "/1 ! tee name=cam "
      "cam. ! " + queue + "! " + encoder(camera_url_) +
      "cam. ! queue leaky=downstream max-size-buffers=1 ! imxvideoconvert_g2d"
      " ! video/x-raw,format=RGB,width=" + size + ",height=" + size +
      " ! appsink name=infer max-buffers=1 drop=true sync=false async=false "
      "cam. ! " + queue + "! imxvideoconvert_g2d ! video/x-raw,format=BGRx"
      " ! cairooverlay name=overlay ! imxvideoconvert_g2d ! video/x-raw,format=NV12"
      " ! tee name=annotated "
      "annotated. ! " + queue + "! " + encoder(neutron_url_) +
      "annotated. ! " + jpeg();

    GError * error = nullptr;
    pipeline_ = gst_parse_launch(description.c_str(), &error);
    if (error) {
      const std::string message = error->message;
      g_error_free(error);
      throw std::runtime_error("pipeline: " + message);
    }

    GstElement * overlay = gst_bin_get_by_name(GST_BIN(pipeline_), "overlay");
    g_signal_connect(overlay, "draw", G_CALLBACK(&VisionNode::on_draw), this);
    gst_object_unref(overlay);
    GstElement * image = gst_bin_get_by_name(GST_BIN(pipeline_), "image");
    g_signal_connect(image, "new-sample", G_CALLBACK(&VisionNode::on_jpeg), this);
    gst_object_unref(image);
    limit_rate();

    if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
      throw std::runtime_error("cannot start the pipeline");
    }
  }

  // Passes at most image_fps frames per second to the JPEG encoder. videorate is
  // not used, because it holds buffers back.
  struct RateLimit
  {
    GstClockTime period = 0;
    GstClockTime next = 0;
  };

  void limit_rate()
  {
    RateLimit & limit = image_rate_;
    limit.period = GST_SECOND / std::max(jpeg_fps_, 1);
    GstElement * element = gst_bin_get_by_name(GST_BIN(pipeline_), "image_encoder");
    GstPad * pad = gst_element_get_static_pad(element, "sink");
    gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, &VisionNode::on_rate, &limit, nullptr);
    gst_object_unref(pad);
    gst_object_unref(element);
  }

  static GstPadProbeReturn on_rate(GstPad *, GstPadProbeInfo * info, gpointer data)
  {
    auto * limit = static_cast<RateLimit *>(data);
    const GstClockTime pts = GST_BUFFER_PTS(GST_PAD_PROBE_INFO_BUFFER(info));
    if (!GST_CLOCK_TIME_IS_VALID(pts)) {return GST_PAD_PROBE_OK;}
    // Some tolerance for the jitter of the frame times.
    if (pts + limit->period / 8 < limit->next) {return GST_PAD_PROBE_DROP;}
    limit->next = std::max(limit->next + limit->period, pts);
    return GST_PAD_PROBE_OK;
  }

  static GstFlowReturn on_jpeg(GstElement * sink, VisionNode * self)
  {
    GstSample * sample = gst_app_sink_pull_sample(GST_APP_SINK(sink));
    if (!sample) {return GST_FLOW_OK;}
    GstBuffer * buffer = gst_sample_get_buffer(sample);
    GstMapInfo map;
    if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      sensor_msgs::msg::CompressedImage msg;
      msg.header.stamp = self->now();
      msg.header.frame_id = self->frame_id_;
      msg.format = "jpeg";
      msg.data.assign(map.data, map.data + map.size);
      self->neutron_pub_->publish(msg);
      gst_buffer_unmap(buffer, &map);
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
  }

  void inference_loop()
  {
    GstElement * sink = gst_bin_get_by_name(GST_BIN(pipeline_), "infer");
    const size_t bytes = static_cast<size_t>(model_->size()) * model_->size() * 3;
    // Boxes are given in camera pixels; the model sees the picture stretched.
    const float sx = static_cast<float>(width_) / model_->size();
    const float sy = static_cast<float>(height_) / model_->size();

    while (!stop_) {
      GstSample * sample = gst_app_sink_try_pull_sample(GST_APP_SINK(sink), 100 * GST_MSECOND);
      if (!sample) {continue;}
      const auto stamp = now();
      GstBuffer * buffer = gst_sample_get_buffer(sample);
      GstMapInfo map;
      std::vector<Box> boxes;
      bool ok = false;
      if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
        if (map.size >= bytes) {
          try {
            boxes = model_->run(map.data, conf_, iou_, max_det_);
            ok = true;
          } catch (const std::exception & e) {
            RCLCPP_ERROR(get_logger(), "%s", e.what());
            failed_ = true;
          }
        }
        gst_buffer_unmap(buffer, &map);
      }
      gst_sample_unref(sample);
      if (!ok) {continue;}

      for (Box & box : boxes) {
        box.x1 *= sx;
        box.x2 *= sx;
        box.y1 *= sy;
        box.y2 *= sy;
      }

      vision_msgs::msg::Detection2DArray msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = frame_id_;
      for (const Box & box : boxes) {
        vision_msgs::msg::Detection2D detection;
        detection.header = msg.header;
        detection.bbox.center.position.x = (box.x1 + box.x2) / 2.0;
        detection.bbox.center.position.y = (box.y1 + box.y2) / 2.0;
        detection.bbox.size_x = box.x2 - box.x1;
        detection.bbox.size_y = box.y2 - box.y1;
        vision_msgs::msg::ObjectHypothesisWithPose result;
        result.hypothesis.class_id = label(box.class_id);
        result.hypothesis.score = box.score;
        detection.results.push_back(result);
        msg.detections.push_back(detection);
      }
      detections_pub_->publish(msg);

      std::lock_guard<std::mutex> lock(mutex_);
      boxes_ = std::move(boxes);
      last_frame_ = Clock::now();
      ++frames_;
      ++inferred_;
    }
    gst_object_unref(sink);
  }

  static void on_draw(GstElement *, cairo_t * cr, guint64, guint64, VisionNode * self)
  {
    std::vector<Box> boxes;
    double fps, ips;
    {
      std::lock_guard<std::mutex> lock(self->mutex_);
      // Video frames and inferences of the last second.
      ++self->drawn_;
      const double seconds =
        std::chrono::duration<double>(Clock::now() - self->rate_start_).count();
      if (seconds >= 1.0) {
        self->fps_rate_ = self->drawn_ / seconds;
        self->ips_rate_ = self->inferred_ / seconds;
        self->drawn_ = 0;
        self->inferred_ = 0;
        self->rate_start_ = Clock::now();
      }
      fps = self->fps_rate_;
      ips = self->ips_rate_;
      // Old results are not drawn when the inference stalls.
      if (Clock::now() - self->last_frame_ < std::chrono::milliseconds(500)) {
        boxes = self->boxes_;
      }
    }
    cairo_set_line_width(cr, 3.0);
    cairo_select_font_face(cr, "sans-serif", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
    cairo_set_font_size(cr, 24.0);
    // Rates in the top left corner, on a dark field so they stay readable.
    char rates[64];
    std::snprintf(rates, sizeof(rates), "FPS %4.1f  IPS %4.1f", fps, ips);
    cairo_text_extents_t extents;
    cairo_text_extents(cr, rates, &extents);
    cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, 0.6);
    cairo_rectangle(cr, 0.0, 0.0, extents.x_advance + 24.0, 40.0);
    cairo_fill(cr);
    cairo_set_source_rgb(cr, 1.0, 1.0, 1.0);
    cairo_move_to(cr, 12.0, 28.0);
    cairo_show_text(cr, rates);
    for (const Box & box : boxes) {
      char text[96];
      std::snprintf(
        text, sizeof(text), "%s %.0f%%", self->label(box.class_id).c_str(), box.score * 100.0f);
      cairo_set_source_rgb(cr, 0.1, 1.0, 0.1);
      cairo_rectangle(cr, box.x1, box.y1, box.x2 - box.x1, box.y2 - box.y1);
      cairo_stroke(cr);
      double y = box.y1 > 30.0f ? box.y1 - 8.0 : box.y1 + 28.0;
      // Keep labels out of the field with the rates.
      if (box.x1 < 300.0f && y < 66.0) {y = 66.0;}
      cairo_move_to(cr, box.x1 + 4.0, y);
      cairo_show_text(cr, text);
    }
  }

  // Opens the image branches on demand and ends the node on errors; systemd restarts it.
  void supervise()
  {
    set_valve("image_valve", neutron_pub_->get_subscription_count() == 0);

    GstBus * bus = gst_element_get_bus(pipeline_);
    while (GstMessage * message = gst_bus_pop_filtered(
        bus, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS)))
    {
      if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR) {
        GError * error = nullptr;
        gst_message_parse_error(message, &error, nullptr);
        RCLCPP_ERROR(
          get_logger(), "%s: %s", GST_OBJECT_NAME(message->src), error ? error->message : "?");
        g_clear_error(&error);
      } else {
        RCLCPP_ERROR(get_logger(), "end of stream");
      }
      gst_message_unref(message);
      failed_ = true;
    }
    gst_object_unref(bus);

    std::lock_guard<std::mutex> lock(mutex_);
    if (Clock::now() - last_frame_ > std::chrono::seconds(10)) {
      RCLCPP_ERROR(get_logger(), "no frame for 10 s");
      failed_ = true;
    }
    if (Clock::now() - report_ >= std::chrono::seconds(30)) {
      const double seconds = std::chrono::duration<double>(Clock::now() - report_).count();
      RCLCPP_INFO(
        get_logger(), "%.1f inferences/s, %zu objects", frames_ / seconds, boxes_.size());
      frames_ = 0;
      report_ = Clock::now();
    }
    if (failed_) {rclcpp::shutdown();}
  }

  void set_valve(const char * name, bool closed)
  {
    GstElement * valve = gst_bin_get_by_name(GST_BIN(pipeline_), name);
    g_object_set(valve, "drop", closed ? TRUE : FALSE, nullptr);
    gst_object_unref(valve);
  }

  int width_, height_, fps_, bitrate_, jpeg_fps_, max_det_;
  double conf_, iou_;
  std::string source_, camera_url_, neutron_url_, frame_id_;
  std::vector<std::string> labels_;
  std::unique_ptr<Model> model_;

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr neutron_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  RateLimit image_rate_;
  GstElement * pipeline_ = nullptr;
  std::thread worker_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> failed_{false};

  std::mutex mutex_;  // boxes_, last_frame_, frames_
  std::vector<Box> boxes_;
  Clock::time_point last_frame_{};
  Clock::time_point report_ = Clock::now();
  size_t frames_ = 0;
  size_t drawn_ = 0;
  size_t inferred_ = 0;
  double fps_rate_ = 0.0;
  double ips_rate_ = 0.0;
  Clock::time_point rate_start_ = Clock::now();
};

}  // namespace

int main(int argc, char ** argv)
{
  gst_init(&argc, &argv);
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<VisionNode>();
    rclcpp::spin(node);
    code = node->failed() ? 1 : 0;
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("vision_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
