#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <vector>
#include <stdexcept>
#include <iostream>
#include <array>
#include <limits>
#include <algorithm>

#include <opencv2/opencv.hpp>

#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"

#include "sensor_msgs/msg/image.hpp"
#include "builtin_interfaces/msg/time.hpp"

#include "rosbag2_cpp/readers/sequential_reader.hpp"
#include "rosbag2_cpp/writers/sequential_writer.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_cpp/storage_options.hpp"
#include "rosbag2_cpp/converter_options.hpp"

#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

#include "rcutils/allocator.h"
#include "rcutils/types/uint8_array.h"


// ----------- DEBUG FUNCTIONS -----------
#include <iomanip>
#include <limits>
#include <algorithm>

static std::string iso_utc_from_ns(int64_t ns) {
  std::time_t s = ns / 1000000000LL;
  std::tm tm{}; gmtime_r(&s, &tm);
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
    tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
  return std::string(buf);
}

static int64_t nearest_ns(const std::vector<int64_t>& v, int64_t t) {
  if (v.empty()) return std::numeric_limits<int64_t>::min();
  auto it = std::lower_bound(v.begin(), v.end(), t);
  if (it == v.begin()) return *it;
  if (it == v.end()) return *(it-1);
  return (std::llabs(*it - t) < std::llabs(*(it-1) - t)) ? *it : *(it-1);
}



// ---------- small utils ----------
static std::string trim(const std::string& s) {
  size_t b = s.find_first_not_of(" \t\r\n");
  size_t e = s.find_last_not_of(" \t\r\n");
  if (b == std::string::npos) return "";
  return s.substr(b, e - b + 1);
}

// Run a shell command and capture stdout as string.
static std::string run_cmd(const std::string& cmd) {
  std::array<char, 4096> buf{};
  std::string out;
  FILE* pipe = popen(cmd.c_str(), "r");
  if (!pipe) return out;
  while (fgets(buf.data(), buf.size(), pipe)) { out += buf.data(); }
  pclose(pipe);
  return out;
}

// Parse ffprobe creation_time to UNIX ns (UTC).
// Accepts forms like: 2025-09-03T15:08:45.123456Z  or  ...+05:30 / -04:00
static bool parse_iso8601_to_unix_ns(const std::string& in, int64_t& out_ns) {
  std::string s = trim(in);
  if (s.empty()) return false;

  int tz_minutes = 0;
  bool has_z = false;

  // Handle trailing 'Z'
  if (!s.empty() && s.back() == 'Z') {
    has_z = true;
    s.pop_back();
  } else {
    // Handle +/-HH:MM offset
    size_t pos = s.find_last_of("+-");
    if (pos != std::string::npos && pos > s.find('T')) {
      std::string tz = s.substr(pos);      // e.g. +05:30
      s = s.substr(0, pos);
      std::string tzn = tz;
      tzn.erase(std::remove(tzn.begin(), tzn.end(), ':'), tzn.end()); // +0530
      int sign = (tzn[0] == '-') ? -1 : 1;
      int hh = 0, mm = 0;
      if (tzn.size() >= 3) {
        hh = std::stoi(tzn.substr(1,2));
        if (tzn.size() >= 5) mm = std::stoi(tzn.substr(3,2));
      }
      tz_minutes = sign * (hh * 60 + mm);
    }
  }

  // Split fractional seconds
  int64_t frac_ns = 0;
  size_t dot = s.find('.');
  std::string mainpart = s;
  if (dot != std::string::npos) {
    mainpart = s.substr(0, dot);
    std::string frac = s.substr(dot+1);
    if (frac.size() > 9) frac = frac.substr(0, 9);
    while (frac.size() < 9) frac += "0";
    for (char c : frac) { if (!isdigit(c)) { frac_ns = 0; frac.clear(); break; } }
    if (!frac.empty()) frac_ns = std::stoll(frac);
  }

  int Y=0,M=0,D=0,h=0,m=0,sec=0;
  if (sscanf(mainpart.c_str(), "%d-%d-%dT%d:%d:%d", &Y,&M,&D,&h,&m,&sec) != 6) return false;

  std::tm tm{};
  tm.tm_year = Y - 1900;
  tm.tm_mon  = M - 1;
  tm.tm_mday = D;
  tm.tm_hour = h;
  tm.tm_min  = m;
  tm.tm_sec  = sec;

  // Convert to time_t as UTC
  #ifdef _GNU_SOURCE
  time_t t = timegm(&tm);
  #else
  char* old_tz = getenv("TZ");
  setenv("TZ", "UTC", 1);
  tzset();
  time_t t = mktime(&tm);
  if (old_tz) setenv("TZ", old_tz, 1); else unsetenv("TZ");
  tzset();
  #endif

  if (t == (time_t)-1) return false;
  int64_t ns = static_cast<int64_t>(t) * 1000000000LL + frac_ns;

  if (!has_z && tz_minutes != 0) {
    ns -= static_cast<int64_t>(tz_minutes) * 60LL * 1000000000LL;
  }
  out_ns = ns;
  return true;
}

// Try ffprobe to get creation_time (returns true on success).
static bool video_start_time_from_ffprobe_ns(const std::string& video, int64_t& start_ns) {
  // format.tags first
  {
    std::ostringstream cmd;
    cmd << "ffprobe -v quiet -print_format default=noprint_wrappers=1:nokey=1 "
           "-show_entries format_tags=creation_time "
        << "\"" << video << "\"";
    std::string out = trim(run_cmd(cmd.str()));
    if (!out.empty() && parse_iso8601_to_unix_ns(out, start_ns)) return true;
  }
  // then streams[*].tags
  {
    std::ostringstream cmd;
    cmd << "ffprobe -v quiet -print_format default=noprint_wrappers=1:nokey=1 "
           "-show_entries stream_tags=creation_time "
        << "\"" << video << "\"";
    std::string out = trim(run_cmd(cmd.str()));
    if (!out.empty() && parse_iso8601_to_unix_ns(out, start_ns)) return true;
  }
  return false;
}

// Get FPS using OpenCV, fallback to ffprobe r_frame_rate if needed.
static double get_video_fps_cv_or_ffprobe(const std::string& video) {
  cv::VideoCapture cap(video);
  double fps = cap.isOpened() ? cap.get(cv::CAP_PROP_FPS) : 0.0;
  if (fps > 1e-6) return fps;

  std::ostringstream cmd;
  cmd << "ffprobe -v error -select_streams v:0 "
         "-show_entries stream=r_frame_rate "
         "-of default=noprint_wrappers=1:nokey=1 "
      << "\"" << video << "\"";
  std::string rr = trim(run_cmd(cmd.str()));
  if (rr.find('/') != std::string::npos) {
    int num=0, den=1;
    if (sscanf(rr.c_str(), "%d/%d", &num, &den) == 2 && den != 0) {
      return static_cast<double>(num) / static_cast<double>(den);
    }
  } else if (!rr.empty()) {
    try { return std::stod(rr); } catch (...) {}
  }
  throw std::runtime_error("Unable to determine FPS (cv and ffprobe failed).");
}

// Convert OpenCV frame -> sensor_msgs::msg::Image
static sensor_msgs::msg::Image cv_to_image_msg(
    const cv::Mat& frame_bgr,
    int64_t stamp_ns,
    const std::string& frame_id,
    const std::string& encoding)
{
  cv::Mat data;
  sensor_msgs::msg::Image msg;

  msg.header.frame_id = frame_id;
  msg.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  msg.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);

  if (encoding == "bgr8") {
    if (frame_bgr.channels() == 3) data = frame_bgr;
    else if (frame_bgr.channels() == 1) cv::cvtColor(frame_bgr, data, cv::COLOR_GRAY2BGR);
    else cv::cvtColor(frame_bgr, data, cv::COLOR_BGRA2BGR);
    msg.encoding = "bgr8";
  } else if (encoding == "rgb8") {
    if (frame_bgr.channels() == 3) cv::cvtColor(frame_bgr, data, cv::COLOR_BGR2RGB);
    else if (frame_bgr.channels() == 1) cv::cvtColor(frame_bgr, data, cv::COLOR_GRAY2RGB);
    else cv::cvtColor(frame_bgr, data, cv::COLOR_BGRA2RGB);
    msg.encoding = "rgb8";
  } else if (encoding == "mono8") {
    if (frame_bgr.channels() == 1) data = frame_bgr;
    else cv::cvtColor(frame_bgr, data, cv::COLOR_BGR2GRAY);
    msg.encoding = "mono8";
  } else {
    throw std::runtime_error("Unsupported encoding: " + encoding);
  }

  msg.is_bigendian = 0;
  msg.height = data.rows;
  msg.width  = data.cols;
  msg.step   = data.cols * (data.channels());
  msg.data.assign(data.data, data.data + data.total() * data.elemSize());
  return msg;
}

// Serialize and write Image to rosbag2 (FOXY API: rcutils_uint8_array_t)
static void write_image(
    rosbag2_cpp::Writer& writer,
    const std::string& topic,
    const sensor_msgs::msg::Image& img,
    int64_t stamp_ns)
{
  // 1) serialize to rclcpp::SerializedMessage
  rclcpp::Serialization<sensor_msgs::msg::Image> ser;
  rclcpp::SerializedMessage smsg;
  ser.serialize_message(&img, &smsg);

  const auto& rcl_msg = smsg.get_rcl_serialized_message();
  const size_t sz = rcl_msg.buffer_length;

  // 2) allocate rcutils_uint8_array_t and copy bytes
  auto data = std::shared_ptr<rcutils_uint8_array_t>(
      new rcutils_uint8_array_t,
      [](rcutils_uint8_array_t* p){ if (p) { rcutils_uint8_array_fini(p); delete p; } });

  *data = rcutils_get_zero_initialized_uint8_array();
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (rcutils_uint8_array_init(data.get(), sz, &allocator) != RCUTILS_RET_OK) {
    throw std::runtime_error("rcutils_uint8_array_init failed");
  }
  std::memcpy(data->buffer, rcl_msg.buffer, sz);
  data->buffer_length = sz;

  // 3) wrap in SerializedBagMessage and write
  auto bagmsg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  bagmsg->topic_name = topic;
  bagmsg->time_stamp = stamp_ns;
  bagmsg->serialized_data = data;

  writer.write(bagmsg);
}

int main(int argc, char** argv) {
  // Minimal CLI
  if (argc < 4) {
    std::cerr << "Usage:\n"
              << "  " << argv[0]
              << " --video VIDEO.mp4 --bag-in IN_BAG --bag-out OUT_BAG "
                 "[--image-topic /go_pro/image] [--frame-id camera] "
                 "[--encoding bgr8|rgb8|mono8] [--every-n N] "
                 "[--offset-sec S] [--storage sqlite3|mcap] "
                 "[--start-unix-ns NS] "
                 "[--ref-topic /some/topic] [--print-every N]\n";
    return 1;
  }

  // ---- CLI options ----
  std::string video, bag_in, bag_out;
  std::string image_topic = "/go_pro/image";
  std::string frame_id    = "camera";
  std::string encoding    = "bgr8";
  std::string storage     = "sqlite3";  // Foxy default
  int         every_n     = 1;
  double      offset_sec  = 0.0;        // manual shift applied to video anchor
  int64_t     start_unix_ns_cli = 0;    // override raw camera anchor
  std::string ref_topic   = "";         // e.g. "/livox/lidar"
  int         print_every_images = 60;  // diagnostics cadence

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&](const char* name)->std::string {
      if (i+1 >= argc) throw std::runtime_error(std::string("missing value after ") + name);
      return argv[++i];
    };

    if (a == "--video") video = next("--video");
    else if (a == "--bag-in") bag_in = next("--bag-in");
    else if (a == "--bag-out") bag_out = next("--bag-out");
    else if (a == "--image-topic") image_topic = next("--image-topic");
    else if (a == "--frame-id") frame_id = next("--frame-id");
    else if (a == "--encoding") encoding = next("--encoding");
    else if (a == "--storage") storage = next("--storage");
    else if (a == "--every-n") every_n = std::stoi(next("--every-n"));
    else if (a == "--offset-sec") offset_sec = std::stod(next("--offset-sec"));
    else if (a == "--start-unix-ns") start_unix_ns_cli = std::stoll(next("--start-unix-ns"));
    else if (a == "--ref-topic") ref_topic = next("--ref-topic");
    else if (a == "--print-every") print_every_images = std::stoi(next("--print-every"));
    else { std::cerr << "Unknown arg: " << a << "\n"; return 1; }
  }

  if (video.empty() || bag_in.empty() || bag_out.empty()) {
    std::cerr << "Required: --video, --bag-in, --bag-out\n"; return 1;
  }

  // ---- Open video ----
  cv::VideoCapture cap(video);
  if (!cap.isOpened()) {
    std::cerr << "Failed to open video: " << video << "\n"; return 1;
  }

  // ---- Obtain RAW camera anchor (video_anchor_ns) from MP4 or CLI ----
  int64_t video_anchor_ns = 0;  // raw camera start in epoch ns (from creation_time)
  if (start_unix_ns_cli != 0) {
    video_anchor_ns = start_unix_ns_cli;
  } else {
    if (!video_start_time_from_ffprobe_ns(video, video_anchor_ns)) {
      std::cerr << "MP4 has no 'creation_time'. Provide --start-unix-ns <ns since epoch>.\n";
      return 1;
    }
  }

  // ---- Final timestamp start used for frames (after manual offset) ----
  const int64_t offset_ns = static_cast<int64_t>(std::llround(offset_sec * 1e9));
  const int64_t start_ns  = video_anchor_ns + offset_ns;

  // ---- FPS / period ----
  double fps = 0.0;
  try {
    fps = get_video_fps_cv_or_ffprobe(video);
  } catch (const std::exception& e) {
    std::cerr << "FPS detection failed: " << e.what() << "\n"; return 1;
  }
  if (fps <= 0.0) { std::cerr << "Invalid FPS.\n"; return 1; }
  const long double period_ns = 1e9L / static_cast<long double>(fps);

  // ---- Open bag reader/writer (Foxy requires explicit SequentialReader/Writer) ----
  rosbag2_cpp::Reader reader(std::make_unique<rosbag2_cpp::readers::SequentialReader>());
  {
    rosbag2_cpp::StorageOptions so; so.uri = bag_in; so.storage_id = storage;
    rosbag2_cpp::ConverterOptions co; co.input_serialization_format = "cdr"; co.output_serialization_format = "cdr";
    reader.open(so, co);
  }
  rosbag2_cpp::Writer writer(std::make_unique<rosbag2_cpp::writers::SequentialWriter>());
  {
    rosbag2_cpp::StorageOptions so; so.uri = bag_out; so.storage_id = storage;
    rosbag2_cpp::ConverterOptions co; co.input_serialization_format = "cdr"; co.output_serialization_format = "cdr";
    writer.open(so, co);
  }

  // ---- Recreate existing topics (preserve QoS & serialization) ----
  std::vector<rosbag2_storage::TopicMetadata> in_topics = reader.get_all_topics_and_types();
  for (const auto& t : in_topics) {
    rosbag2_storage::TopicMetadata tm;
    tm.name = t.name;
    tm.type = t.type;
    tm.serialization_format = t.serialization_format.empty() ? std::string("cdr") : t.serialization_format;
    tm.offered_qos_profiles = t.offered_qos_profiles;
    writer.create_topic(tm);
  }

  // ---- Create image topic ----
  {
    rosbag2_storage::TopicMetadata tm;
    tm.name = image_topic;
    tm.type = "sensor_msgs/msg/Image";
    tm.serialization_format = "cdr";
    writer.create_topic(tm);
  }

  // ---- Copy original messages & capture bag time window (+ optional ref topic stamps) ----
  std::cout << "[*] Copying input bag messages...\n";
  std::vector<int64_t> ref_bag_ts;
  int64_t orig_min_ns = std::numeric_limits<int64_t>::max();
  int64_t orig_max_ns = std::numeric_limits<int64_t>::min();
  size_t copied = 0;

  while (reader.has_next()) {
    auto msg = reader.read_next();   // unique_ptr<SerializedBagMessage>
    if (msg->time_stamp < orig_min_ns) orig_min_ns = msg->time_stamp;
    if (msg->time_stamp > orig_max_ns) orig_max_ns = msg->time_stamp;
    if (!ref_topic.empty() && msg->topic_name == ref_topic) {
      ref_bag_ts.push_back(msg->time_stamp);
    }
    writer.write(msg);
    if (++copied % 100000 == 0) {
      std::cout << "  copied " << copied << " messages...\n";
    }
  }

  if (orig_min_ns == std::numeric_limits<int64_t>::max()) {
    throw std::runtime_error("Input bag appears empty; cannot determine time range.");
  }

  std::cout << "[i] Bag range UTC:    " << iso_utc_from_ns(orig_min_ns)
            << " .. " << iso_utc_from_ns(orig_max_ns) << "\n";
  std::cout << "[i] Video anchor UTC: " << iso_utc_from_ns(video_anchor_ns) << " (raw camera start)\n";
  std::cout << "[i] Start (shift) UTC:" << iso_utc_from_ns(start_ns)
            << "  [offset_sec=" << std::fixed << std::setprecision(3) << offset_sec << "]\n";
  if (!ref_topic.empty()) {
    std::cout << "[i] Ref topic: '" << ref_topic << "' messages: " << ref_bag_ts.size() << "\n";
  }

  // ---- Compute clip window AGAINST RAW camera anchor (this drops pre-bag frames) ----
  const int64_t delta_total_ns = orig_min_ns - video_anchor_ns;
  const double  delta_hours    = static_cast<double>(delta_total_ns) / 3600e9;
  const int     tz_hours       = static_cast<int>(std::llround(delta_hours));
  const double  hour_err_min   = std::fabs(delta_hours - tz_hours) * 60.0;

  int64_t tz_fix_ns = 0;
  if (hour_err_min < 10.0) { // within 10 minutes of a whole hour
    tz_fix_ns = static_cast<int64_t>(tz_hours) * 3600LL * 1000000000LL;
    std::cout << "[i] TZ-like offset detected: " << tz_hours
              << " h (err " << hour_err_min << " min). Using it for clipping.\n";
  }
  const int64_t clip_anchor_ns = video_anchor_ns + tz_fix_ns;  // for dropping pre-bag frames
  // start_ns was already computed as video_anchor_ns + offset_ns (for timestamping)

  // --- helper to compute k bounds from an anchor ---
  auto k_bounds = [&](int64_t anchor_ns) {
    long double kmin_ld = std::ceil(
        (static_cast<long double>(orig_min_ns) - static_cast<long double>(anchor_ns)) / period_ns);
    long double kmax_ld = std::floor(
        (static_cast<long double>(orig_max_ns) - static_cast<long double>(anchor_ns)) / period_ns);
    int64_t kmin = static_cast<int64_t>(std::max<long double>(0.0L, kmin_ld));
    int64_t kmax = static_cast<int64_t>(std::max<long double>(-1.0L, kmax_ld));
    return std::pair<int64_t,int64_t>(kmin, kmax);
  };

  auto [kmin_clip, kmax_clip]   = k_bounds(clip_anchor_ns);
  auto [kmin_final, kmax_final] = k_bounds(start_ns);

  // --- intersect the ranges so frames stay inside bag under BOTH anchors ---
  int64_t frame_count = static_cast<int64_t>(cap.get(cv::CAP_PROP_FRAME_COUNT));
  int64_t k_start_clip = std::max({ int64_t(0), kmin_clip, kmin_final });
  int64_t k_end_clip   = std::min({ kmax_clip, kmax_final,
                                    (frame_count > 0 ? frame_count-1 : std::numeric_limits<int64_t>::max()) });

  if (k_end_clip < k_start_clip) {
    std::cerr << "[WARN] No overlap between video and bag after intersection.\n";
    return 0;
  }

  std::cout << "[i] Intersected k=[" << k_start_clip << ", " << k_end_clip << "]"
            << "  (clip_anchor=" << iso_utc_from_ns(clip_anchor_ns)
            << ", start_shift="  << iso_utc_from_ns(start_ns) << ")\n";

  // Seek to first kept frame
  if (k_start_clip > 0) cap.set(cv::CAP_PROP_POS_FRAMES, static_cast<double>(k_start_clip));
  int64_t k = k_start_clip;

  std::cout << "[*] Writing video frames as " << image_topic << " ...\n";
  std::cout << "[i] Clipping video frames to k=[" << k_start_clip << ", " << k_end_clip
            << "] based on RAW camera anchor (pre-bag frames are discarded).\n";

  // ---- Write frames (timestamps use shifted start_ns; clipping used raw anchor) ----
  size_t written = 0;
  cv::Mat frame;
  int64_t last_ts_ns = 0;

  while (true) {
    if (!cap.read(frame)) break;
    if (k_end_clip >= 0 && k > k_end_clip) break;
    if (every_n > 1 && (k % every_n) != 0) { ++k; continue; }

    // Timestamp for frame k (relative to shifted start)
    const long double offs = static_cast<long double>(k) * period_ns;
    const int64_t ts_ns = start_ns + static_cast<int64_t>(std::llround(offs));

    // Safety: should lie inside bag window after clipping
    if (ts_ns < orig_min_ns || ts_ns > orig_max_ns) {
      std::cout << "[WARN] image ts outside bag window: k=" << k
                << " ts=" << ts_ns << " (" << iso_utc_from_ns(ts_ns) << ")\n";
      ++k; continue;
    }

    sensor_msgs::msg::Image img = cv_to_image_msg(frame, ts_ns, frame_id, encoding);
    write_image(writer, image_topic, img, ts_ns);

    last_ts_ns = ts_ns;
    ++written; ++k;

    if (written % std::max(1, print_every_images) == 0) {
      std::cout << "[dbg] image k=" << (k-1)
                << " ts=" << iso_utc_from_ns(ts_ns) << "\n";
    }
  }

  // ---- Summary ----
  std::cout << "[i] Images written: " << written;
  if (written > 0) {
    const int64_t first_ts_ns =
        start_ns + static_cast<int64_t>(std::llround(k_start_clip * period_ns));
    std::cout << "  first_ts=" << iso_utc_from_ns(first_ts_ns)
              << "  last_ts="  << iso_utc_from_ns(last_ts_ns) << "\n";
  } else {
    std::cout << "  (none)\n";
  }

  return 0;
}
