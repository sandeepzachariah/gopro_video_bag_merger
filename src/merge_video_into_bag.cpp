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
#include <algorithm>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <filesystem>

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

namespace fs = std::filesystem;

// ---------- utility ----------
static std::string trim(const std::string& s) {
  size_t b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) return "";
  size_t e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

static std::string run_cmd(const std::string& cmd) {
  std::array<char, 4096> buf{};
  std::string out;
  FILE* pipe = popen(cmd.c_str(), "r");
  if (!pipe) return out;
  while (fgets(buf.data(), buf.size(), pipe)) { out += buf.data(); }
  pclose(pipe);
  return out;
}

static std::string iso_utc_from_ns(int64_t ns) {
  std::time_t s = ns / 1000000000LL;
  std::tm tm{}; gmtime_r(&s, &tm);
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
    tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
  return std::string(buf);
}

static std::vector<std::string> split_csv(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  for (char c: s) {
    if (c == ',') { if (!trim(cur).empty()) out.push_back(trim(cur)); cur.clear(); }
    else cur.push_back(c);
  }
  if (!trim(cur).empty()) out.push_back(trim(cur));
  return out;
}


// ---- ffprobe helpers ----

// Return creation_time string from ffprobe (format.tags then stream.tags). Empty if none.
static std::string ffprobe_creation_time_str(const std::string& video) {
  {
    std::ostringstream cmd;
    cmd << "ffprobe -v quiet -print_format default=noprint_wrappers=1:nokey=1 "
           "-show_entries format_tags=creation_time "
        << "\"" << video << "\"";
    auto out = trim(run_cmd(cmd.str()));
    if (!out.empty()) return out;
  }
  {
    std::ostringstream cmd;
    cmd << "ffprobe -v quiet -print_format default=noprint_wrappers=1:nokey=1 "
           "-show_entries stream_tags=creation_time "
        << "\"" << video << "\"";
    auto out = trim(run_cmd(cmd.str()));
    return out;
  }
}

// Parse ISO-like string as **LOCAL TIME**, ignoring any trailing 'Z' or ±HH:MM.
// Returns epoch ns (UTC).
static bool parse_local_time_to_epoch_ns(std::string s, int64_t& out_ns) {
  s = trim(s);
  if (s.empty()) return false;

  // Strip whitespace.
  // Remove any trailing timezone indicators: 'Z' or ±HH:MM or ±HHMM
  // by cutting at the last 'Z' or '+' or '-' after the date part.
  size_t tpos = s.find('T');
  if (tpos != std::string::npos) {
    // Look for last +/- or Z after 'T'
    size_t pos_z = s.find_last_of("Zz");
    size_t pos_pm = s.find_last_of("+-");
    size_t cut = std::string::npos;
    if (pos_z != std::string::npos && pos_z > tpos) cut = pos_z;
    if (pos_pm != std::string::npos && pos_pm > tpos) cut = (cut == std::string::npos) ? pos_pm : std::min(cut, pos_pm);
    if (cut != std::string::npos) {
      s = s.substr(0, cut); // drop timezone marker and beyond
    }
  }

  // Split fractional seconds
  int64_t frac_ns = 0;
  size_t dot = s.find('.');
  std::string mainpart = s;
  if (dot != std::string::npos) {
    mainpart = s.substr(0, dot);
    std::string frac = s.substr(dot+1);
    // keep up to 9 digits
    if (frac.size() > 9) frac = frac.substr(0, 9);
    while (frac.size() < 9) frac += "0";
    bool ok = !frac.empty();
    for (char c : frac) if (!isdigit(c)) { ok = false; break; }
    if (ok) frac_ns = std::stoll(frac);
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
  tm.tm_isdst = -1;  

  // Interpret as **local time**:
  time_t t = mktime(&tm); // converts local -> epoch seconds (UTC)
  if (t == (time_t)-1) return false;

  out_ns = static_cast<int64_t>(t) * 1000000000LL + frac_ns;
  return true;
}

// FPS: try OpenCV; fallback to ffprobe r_frame_rate (num/den or float)
static double get_fps_cv_or_ffprobe(const std::string& video) {
  cv::VideoCapture cap(video);
  double fps = cap.isOpened() ? cap.get(cv::CAP_PROP_FPS) : 0.0;
  if (fps > 1e-6) return fps;

  std::ostringstream cmd;
  cmd << "ffprobe -v error -select_streams v:0 "
         "-show_entries stream=r_frame_rate "
         "-of default=noprint_wrappers=1:nokey=1 "
      << "\"" << video << "\"";
  auto rr = trim(run_cmd(cmd.str()));
  if (rr.find('/') != std::string::npos) {
    int num=0, den=1;
    if (sscanf(rr.c_str(), "%d/%d", &num, &den) == 2 && den != 0) {
      return static_cast<double>(num) / static_cast<double>(den);
    }
  } else if (!rr.empty()) {
    try { return std::stod(rr); } catch (...) {}
  }
  throw std::runtime_error("Unable to determine FPS via OpenCV/ffprobe");
}

// Frame count: try OpenCV; fallback to ffprobe nb_frames; fallback to duration*fps.
static int64_t get_frame_count(const std::string& video, double fps) {
  cv::VideoCapture cap(video);
  int64_t fc = cap.isOpened() ? static_cast<int64_t>(cap.get(cv::CAP_PROP_FRAME_COUNT)) : 0;
  if (fc > 0) return fc;

  // ffprobe nb_frames
  {
    std::ostringstream cmd;
    cmd << "ffprobe -v error -select_streams v:0 "
           "-show_entries stream=nb_frames "
           "-of default=noprint_wrappers=1:nokey=1 "
        << "\"" << video << "\"";
    auto out = trim(run_cmd(cmd.str()));
    if (!out.empty() && out != "N/A") {
      try { return std::stoll(out); } catch (...) {}
    }
  }
  // ffprobe duration -> approximate frames
  {
    std::ostringstream cmd;
    cmd << "ffprobe -v error -show_entries format=duration "
           "-of default=noprint_wrappers=1:nokey=1 "
        << "\"" << video << "\"";
    auto out = trim(run_cmd(cmd.str()));
    if (!out.empty()) {
      try {
        double dur = std::stod(out);
        if (dur > 0.0 && fps > 0.0) {
          return static_cast<int64_t>(std::llround(dur * fps));
        }
      } catch (...) {}
    }
  }
  return 0; // unknown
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
  } else if (encoding == "rgb8") {
    if (frame_bgr.channels() == 3) cv::cvtColor(frame_bgr, data, cv::COLOR_BGR2RGB);
    else if (frame_bgr.channels() == 1) cv::cvtColor(frame_bgr, data, cv::COLOR_GRAY2RGB);
    else cv::cvtColor(frame_bgr, data, cv::COLOR_BGRA2RGB);
  } else if (encoding == "mono8") {
    if (frame_bgr.channels() == 1) data = frame_bgr;
    else cv::cvtColor(frame_bgr, data, cv::COLOR_BGR2GRAY);
  } else {
    throw std::runtime_error("Unsupported encoding: " + encoding);
  }

  msg.encoding = encoding;
  msg.is_bigendian = 0;
  msg.height = data.rows;
  msg.width  = data.cols;
  msg.step   = data.cols * data.channels();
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
  rclcpp::Serialization<sensor_msgs::msg::Image> ser;
  rclcpp::SerializedMessage smsg;
  ser.serialize_message(&img, &smsg);

  const auto& rcl_msg = smsg.get_rcl_serialized_message();
  const size_t sz = rcl_msg.buffer_length;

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

  auto bagmsg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  bagmsg->topic_name = topic;
  bagmsg->time_stamp = stamp_ns;
  bagmsg->serialized_data = data;

  writer.write(bagmsg);
}

// ----------------- MAIN -----------------
int main(int argc, char** argv) {
  // CLI
  if (argc < 4) {
    std::cerr << "Usage:\n"
              << "  " << argv[0]
              << " --video VIDEO.mp4 --bag-in IN_BAG --bag-out OUT_BAG "
                 "[--image-topic /camera/image_raw] [--frame-id camera] "
                 "[--encoding bgr8|rgb8|mono8] [--every-n N] "
                 "[--storage sqlite3|mcap] [--overwrite]\n";
    return 1;
  }

  std::string video, bag_in, bag_out;
  std::string image_topic = "/camera/image_raw";
  std::string frame_id    = "camera";
  std::string encoding    = "bgr8";
  std::string storage     = "sqlite3";  // Foxy default
  int         every_n     = 1;
  bool        overwrite   = false;
  std::string ref_topics_csv;   // e.g. "/livox/lidar,/imu/data"
  std::string window_mode = "union"; // or "intersection"
  double bias_ms = 0.0;  // +ve = make images LATER, -ve = EARLIER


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
    else if (a == "--overwrite") overwrite = true;
    else if (a == "--ref-topics") ref_topics_csv = next("--ref-topics");
    else if (a == "--window-mode") window_mode = next("--window-mode"); // "union" or "intersection"
    else if (a == "--bias-ms") bias_ms = std::stod(next("--bias-ms"));
    else { std::cerr << "Unknown arg: " << a << "\n"; return 1; }
  }

  if (video.empty() || bag_in.empty() || bag_out.empty()) {
    std::cerr << "Required: --video, --bag-in, --bag-out\n"; return 1;
  }

  // Output dir must be new (or explicitly overwrite)
  if (fs::exists(bag_out)) {
    if (!overwrite) {
      std::cerr << "Bag-out directory exists: " << bag_out << "  (use --overwrite to remove it)\n";
      return 1;
    }
    std::error_code ec; fs::remove_all(bag_out, ec);
    if (ec) { std::cerr << "Failed to remove existing bag-out: " << ec.message() << "\n"; return 1; }
  }

  // Video open
  cv::VideoCapture cap(video);
  if (!cap.isOpened()) {
    std::cerr << "Failed to open video: " << video << "\n"; return 1;
  }

  // Determine video start (treat creation_time as **local time**, ignoring Z)
  int64_t video_start_ns = 0;
  {
    std::string ctime = ffprobe_creation_time_str(video);
    if (ctime.empty()) {
      std::cerr << "ffprobe: creation_time not found. Cannot anchor video.\n";
      return 1;
    }
    if (!parse_local_time_to_epoch_ns(ctime, video_start_ns)) {
      std::cerr << "Failed to parse creation_time as local time: " << ctime << "\n";
      return 1;
    }
  }
  const int64_t bias_ns = static_cast<int64_t>(std::llround(bias_ms * 1e6));
  int64_t start_ns_final = video_start_ns + bias_ns;
  std::cout << "[i] Bias: " << bias_ms << " ms  → start_ns_final="
            << iso_utc_from_ns(start_ns_final) << "\n";

  // FPS, frame count, video end
  double fps = 0.0;
  // add a 1s to start time
  try { fps = get_fps_cv_or_ffprobe(video); }
  catch (const std::exception& e) { std::cerr << e.what() << "\n"; return 1; }
  if (fps <= 0.0) { std::cerr << "Invalid FPS.\n"; return 1; }
  const long double period_ns = 1e9L / static_cast<long double>(fps);

  int64_t frame_count = get_frame_count(video, fps); // may be 0 (unknown)
  int64_t video_end_ns_est = 0;
  if (frame_count > 0) {
    video_end_ns_est = video_start_ns + static_cast<int64_t>(std::llround((frame_count - 1) * period_ns));
  }

  // Reader/writer (Foxy)
  std::unordered_set<std::string> ref_set;
  if (!ref_topics_csv.empty()) {
    for (auto& t : split_csv(ref_topics_csv)) ref_set.insert(t);
  }

  struct FirstLast { int64_t first = std::numeric_limits<int64_t>::max();
                    int64_t last  = std::numeric_limits<int64_t>::min(); };
  std::unordered_map<std::string, FirstLast> ref_times;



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

  // Recreate topics, keep QoS & serialization
  std::vector<rosbag2_storage::TopicMetadata> in_topics = reader.get_all_topics_and_types();
  for (const auto& t : in_topics) {
    rosbag2_storage::TopicMetadata tm;
    tm.name = t.name;
    tm.type = t.type;
    tm.serialization_format = t.serialization_format.empty() ? std::string("cdr") : t.serialization_format;
    tm.offered_qos_profiles = t.offered_qos_profiles;
    writer.create_topic(tm);
  }
  // Create image topic
  {
    rosbag2_storage::TopicMetadata tm;
    tm.name = image_topic;
    tm.type = "sensor_msgs/msg/Image";
    tm.serialization_format = "cdr";
    writer.create_topic(tm);
  }

  // Copy original messages & get bag time window
  std::cout << "[*] Copying input bag messages...\n";
  int64_t bag_min_ns = std::numeric_limits<int64_t>::max();
  int64_t bag_max_ns = std::numeric_limits<int64_t>::min();
  size_t copied = 0;
  while (reader.has_next()) {
    auto msg = reader.read_next();
    if (msg->time_stamp < bag_min_ns) bag_min_ns = msg->time_stamp;
    if (msg->time_stamp > bag_max_ns) bag_max_ns = msg->time_stamp;

    if (!ref_set.empty() && ref_set.count(msg->topic_name)) {
      auto& fl = ref_times[msg->topic_name];
      if (msg->time_stamp < fl.first) fl.first = msg->time_stamp;
      if (msg->time_stamp > fl.last)  fl.last  = msg->time_stamp;
    }

    writer.write(msg);
    
    if (++copied % 100000 == 0) std::cout << "  copied " << copied << " messages...\n";
  }
  if (bag_min_ns == std::numeric_limits<int64_t>::max()) {
    std::cerr << "Input bag appears empty; cannot determine time range.\n"; return 1;
  }

  int64_t win_min_ns = bag_min_ns;
  int64_t win_max_ns = bag_max_ns;

  if (!ref_set.empty()) {
    // Gather first/last across provided topics that actually appeared
    std::vector<int64_t> firsts, lasts;
    for (auto& name : ref_set) {
      auto it = ref_times.find(name);
      if (it != ref_times.end() && it->second.first != std::numeric_limits<int64_t>::max()) {
        firsts.push_back(it->second.first);
        lasts.push_back(it->second.last);
      } else {
        std::cerr << "[WARN] Reference topic had no messages in bag: " << name << "\n";
      }
    }
    if (!firsts.empty()) {
      if (window_mode == "intersection") {
        // Start when ALL ref topics are “alive”, end when ALL still have messages
        win_min_ns = *std::max_element(firsts.begin(), firsts.end());
        win_max_ns = *std::min_element(lasts.begin(), lasts.end());
      } else {
        // union (default): start at the earliest ref msg, end at latest ref msg
        win_min_ns = *std::min_element(firsts.begin(), firsts.end());
        win_max_ns = *std::max_element(lasts.begin(), lasts.end());
      }
    } else {
      std::cerr << "[WARN] None of the --ref-topics were found; falling back to full bag window.\n";
    }
  }

  // Clamp to the bag’s hard bounds, just in case
  win_min_ns = std::max(win_min_ns, bag_min_ns);
  win_max_ns = std::min(win_max_ns, bag_max_ns);

  std::cout << "[i] Bag window:  " << iso_utc_from_ns(bag_min_ns)
            << " .. " << iso_utc_from_ns(bag_max_ns) << "\n";
  if (!ref_set.empty()) {
    std::cout << "[i] Ref window(" << window_mode << "): "
              << iso_utc_from_ns(win_min_ns) << " .. " << iso_utc_from_ns(win_max_ns) << "\n";
  } else {
    std::cout << "[i] Using full bag window (no --ref-topics).\n";
  }
  if (bag_min_ns == std::numeric_limits<int64_t>::max()) {
    std::cerr << "Input bag appears empty; cannot determine time range.\n"; return 1;
  }

  std::cout << "[i] Bag range UTC:      " << iso_utc_from_ns(bag_min_ns)
            << " .. " << iso_utc_from_ns(bag_max_ns) << "\n";
  std::cout << "[i] Video start (LOCAL→UTC): " << iso_utc_from_ns(video_start_ns)
            << (frame_count > 0 ? "  end≈ " + iso_utc_from_ns(video_end_ns_est) : "") << "\n";
  std::cout << "[i] FPS=" << fps << "  frame_count=" << frame_count << "\n";

  // Compute k-range to keep (frames whose timestamps are within bag window)
  auto k_from_time = [&](int64_t t_ns)->long double {
    return (static_cast<long double>(t_ns) - static_cast<long double>(video_start_ns)) / period_ns;
  };
  long double k_start_ld = std::ceil(k_from_time(win_min_ns));
  long double k_end_ld   = std::floor(k_from_time(win_max_ns));

  int64_t k_start = static_cast<int64_t>(std::max<long double>(0.0L, k_start_ld));
  int64_t k_end   = static_cast<int64_t>(std::max<long double>(-1.0L, k_end_ld));

  if (frame_count > 0) {
    if (k_start >= frame_count) k_start = frame_count - 1;
    if (k_end   >= frame_count) k_end   = frame_count - 1;
  }

  if (k_end < k_start) {
    std::cerr << "[WARN] No overlap between video timeline and bag window. Nothing to write.\n";
    return 0;
  }

  // Seek to first retained frame
  if (k_start > 0) cap.set(cv::CAP_PROP_POS_FRAMES, static_cast<double>(k_start));

  std::cout << "[*] Writing video frames as " << image_topic << " ...\n";
  std::cout << "[i] Keeping frames k=[" << k_start << ", " << k_end << "]  "
            << "first_ts=" << iso_utc_from_ns(video_start_ns + static_cast<int64_t>(std::llround(k_start * period_ns)))
            << "  last_ts≈" << iso_utc_from_ns(video_start_ns + static_cast<int64_t>(std::llround(k_end   * period_ns)))
            << "\n";

  // Write frames
  int64_t k = k_start;
  size_t written = 0;
  cv::Mat frame;

  while (true) {
    if (!cap.read(frame)) break;
    if (k > k_end) break;

    if (every_n > 1 && (k % every_n) != 0) { ++k; continue; }

    const long double offs = static_cast<long double>(k) * period_ns;
    const int64_t ts_ns = start_ns_final + static_cast<int64_t>(std::llround(offs));  

    if (ts_ns < bag_min_ns || ts_ns > bag_max_ns) { ++k; continue; } // safety guard

    sensor_msgs::msg::Image img = cv_to_image_msg(frame, ts_ns, frame_id, encoding);
    write_image(writer, image_topic, img, ts_ns);

    ++written; ++k;
    if (written % 60 == 0) {
      std::cout << "[dbg] wrote image ts=" << iso_utc_from_ns(ts_ns) << " (k=" << (k-1) << ")\n";
    }
  }

  std::cout << "[OK] Images written: " << written << "\n";
  return 0;
}
