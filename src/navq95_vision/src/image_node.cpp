// Publishes the annotated RTSP stream of MediaMTX as a ROS JPEG image. It is a
// process of its own, so it cannot slow down or stall camera and inference.
#include <gst/app/gstappsink.h>
#include <gst/gst.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

using Clock = std::chrono::steady_clock;

namespace
{

class ImageNode : public rclcpp::Node
{
public:
  ImageNode()
  : Node("image_node")
  {
    url_ = declare_parameter<std::string>("url", "rtsp://127.0.0.1:8554/neutron");
    frame_id_ = declare_parameter<std::string>("frame_id", "mipi_cam1");
    const int fps = declare_parameter<int>("image_fps", 10);
    period_ = GST_SECOND / std::max(fps, 1);
    publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      "neutron/out/image/compressed", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {supervise();});
  }

  ~ImageNode() override {stop();}

private:
  // The stream is read only while somebody subscribes.
  void supervise()
  {
    if (publisher_->get_subscription_count() == 0) {
      stop();
      return;
    }
    if (!pipeline_) {
      if (Clock::now() >= retry_) {start();}
      return;
    }

    GstBus * bus = gst_element_get_bus(pipeline_);
    bool ended = false;
    while (GstMessage * message = gst_bus_pop_filtered(
        bus, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS)))
    {
      if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR) {
        GError * error = nullptr;
        gst_message_parse_error(message, &error, nullptr);
        RCLCPP_WARN(get_logger(), "%s", error ? error->message : "stream error");
        g_clear_error(&error);
      }
      gst_message_unref(message);
      ended = true;
    }
    gst_object_unref(bus);

    if (ended) {
      // For example while vision_node restarts: connect again later.
      stop();
      retry_ = Clock::now() + std::chrono::seconds(2);
    } else if (Clock::now() - last_frame_.load() > std::chrono::seconds(10)) {
      // A blocked hardware codec can also block the shutdown of the pipeline, so
      // leave the process at once; systemd starts it again.
      RCLCPP_ERROR(get_logger(), "no image for 10 s");
      std::_Exit(1);
    }
  }

  void start()
  {
    const std::string description =
      "rtspsrc location=" + url_ + " protocols=tcp latency=100"
      " ! rtph264depay ! h264parse ! v4l2h264dec ! identity name=rate"
      " ! queue leaky=downstream max-size-buffers=1 ! imxvideoconvert_g2d"
      " ! video/x-raw,format=NV12 ! v4l2jpegenc"
      " ! appsink name=image max-buffers=1 drop=true sync=false emit-signals=true";

    GError * error = nullptr;
    pipeline_ = gst_parse_launch(description.c_str(), &error);
    if (error) {
      RCLCPP_FATAL(get_logger(), "pipeline: %s", error->message);
      std::_Exit(1);
    }

    GstElement * rate = gst_bin_get_by_name(GST_BIN(pipeline_), "rate");
    GstPad * pad = gst_element_get_static_pad(rate, "src");
    next_ = 0;
    gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, &ImageNode::on_rate, this, nullptr);
    gst_object_unref(pad);
    gst_object_unref(rate);

    GstElement * image = gst_bin_get_by_name(GST_BIN(pipeline_), "image");
    g_signal_connect(image, "new-sample", G_CALLBACK(&ImageNode::on_jpeg), this);
    gst_object_unref(image);

    last_frame_ = Clock::now();
    gst_element_set_state(pipeline_, GST_STATE_PLAYING);
  }

  void stop()
  {
    if (!pipeline_) {return;}
    gst_element_set_state(pipeline_, GST_STATE_NULL);
    gst_object_unref(pipeline_);
    pipeline_ = nullptr;
  }

  // Passes at most image_fps decoded frames per second to the JPEG encoder.
  static GstPadProbeReturn on_rate(GstPad *, GstPadProbeInfo * info, gpointer data)
  {
    auto * self = static_cast<ImageNode *>(data);
    const GstClockTime pts = GST_BUFFER_PTS(GST_PAD_PROBE_INFO_BUFFER(info));
    if (!GST_CLOCK_TIME_IS_VALID(pts)) {return GST_PAD_PROBE_OK;}
    // Some tolerance for the jitter of the frame times.
    if (pts + self->period_ / 8 < self->next_) {return GST_PAD_PROBE_DROP;}
    self->next_ = std::max(self->next_ + self->period_, pts);
    return GST_PAD_PROBE_OK;
  }

  static GstFlowReturn on_jpeg(GstElement * sink, ImageNode * self)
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
      self->publisher_->publish(msg);
      self->last_frame_ = Clock::now();
      gst_buffer_unmap(buffer, &map);
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
  }

  std::string url_, frame_id_;
  GstClockTime period_ = 0;
  GstClockTime next_ = 0;
  GstElement * pipeline_ = nullptr;
  std::atomic<Clock::time_point> last_frame_{};
  Clock::time_point retry_{};
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  gst_init(&argc, &argv);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageNode>());
  rclcpp::shutdown();
  return 0;
}
