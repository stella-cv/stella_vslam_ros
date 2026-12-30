#ifdef HAVE_PANGOLIN_VIEWER
#include "pangolin_viewer/viewer.h"
#endif
#ifdef HAVE_IRIDESCENCE_VIEWER
#include "iridescence_viewer/viewer.h"
#endif
#ifdef HAVE_SOCKET_PUBLISHER
#include "socket_publisher/publisher.h"
#endif

#include <stella_vslam/system.h>
#include <stella_vslam/config.h>
#include <stella_vslam/publish/map_publisher.h>
#include <stella_vslam/util/yaml.h>
#include <stella_vslam_ros.h>

#include <iostream>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <queue>

#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <spdlog/spdlog.h>
#include <popl.hpp>

#include <ghc/filesystem.hpp>
namespace fs = ghc::filesystem;

#ifdef USE_STACK_TRACE_LOGGER
#include <backward.hpp>
#endif

#ifdef USE_GOOGLE_PERFTOOLS
#include <gperftools/profiler.h>
#endif

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>

void tracking(const std::shared_ptr<stella_vslam_ros::system>& slam_ros,
              const std::shared_ptr<stella_vslam::config>& cfg,
              const std::string& eval_log_dir,
              const std::string& map_db_path,
              const std::string& bag_path,
              const std::string& camera_topic,
              const std::string& left_topic,
              const std::string& right_topic,
              const std::string& color_topic,
              const std::string& depth_topic,
              const std::string& bag_storage_id,
              const double start_offset,
              const double duration,
              const unsigned int frame_skip,
              const unsigned int progress_interval,
              const double max_lost_sec,
              const unsigned int checkpoint_interval,
              const bool no_sleep,
              const bool refine_at_end,
              const std::string& viewer_string) {
    auto& SLAM = slam_ros->slam_;

    // create a viewer object
    // and pass the frame_publisher and the map_publisher
#ifdef HAVE_PANGOLIN_VIEWER
    std::shared_ptr<pangolin_viewer::viewer> viewer;
    if (viewer_string == "pangolin_viewer") {
        viewer = std::make_shared<pangolin_viewer::viewer>(
            stella_vslam::util::yaml_optional_ref(cfg->yaml_node_, "PangolinViewer"),
            SLAM,
            SLAM->get_frame_publisher(),
            SLAM->get_map_publisher());
    }
#endif
#ifdef HAVE_IRIDESCENCE_VIEWER
    std::shared_ptr<iridescence_viewer::viewer> iridescence_viewer;
    if (viewer_string == "iridescence_viewer") {
        iridescence_viewer = std::make_shared<iridescence_viewer::viewer>(
            stella_vslam::util::yaml_optional_ref(cfg->yaml_node_, "IridescenceViewer"),
            SLAM->get_frame_publisher(),
            SLAM->get_map_publisher());
        iridescence_viewer->add_button("Reset", [&SLAM] {
            SLAM->request_reset();
        });
        iridescence_viewer->add_button("Save and exit", [&iridescence_viewer] {
            iridescence_viewer->request_terminate();
        });
        iridescence_viewer->add_close_callback([] {
            rclcpp::shutdown();
        });
    }
#endif
#ifdef HAVE_SOCKET_PUBLISHER
    std::shared_ptr<socket_publisher::publisher> publisher;
    if (viewer_string == "socket_publisher") {
        publisher = std::make_shared<socket_publisher::publisher>(
            stella_vslam::util::yaml_optional_ref(cfg->yaml_node_, "SocketPublisher"),
            SLAM,
            SLAM->get_frame_publisher(),
            SLAM->get_map_publisher());
    }
#endif

    std::shared_ptr<std::thread> viewer_thread;
    if (viewer_string != "none") {
        // TODO: Pangolin needs to run in the main thread on OSX
        // run the viewer in another thread
        viewer_thread = std::make_shared<std::thread>([&]() {
            if (viewer_string == "pangolin_viewer") {
#ifdef HAVE_PANGOLIN_VIEWER
                viewer->run();
#endif
            }
            if (viewer_string == "iridescence_viewer") {
#ifdef HAVE_IRIDESCENCE_VIEWER
                iridescence_viewer->run();
#endif
            }
            if (viewer_string == "socket_publisher") {
#ifdef HAVE_SOCKET_PUBLISHER
                publisher->run();
#endif
            }
            if (SLAM->terminate_is_requested()) {
                // wait until the loop BA is finished
                while (SLAM->loop_BA_is_running()) {
                    std::this_thread::sleep_for(std::chrono::microseconds(5000));
                }
                rclcpp::shutdown();
            }
        });
    }

    // read rosbag and run SLAM
    RCLCPP_INFO_STREAM(slam_ros->node_->get_logger(), "Open " << bag_path << "(storage_id=" << bag_storage_id << ")");
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = bag_path;
    storage_options.storage_id = bag_storage_id;
    rosbag2_cpp::Reader reader;
    reader.open(storage_options);
    auto metadata = reader.get_metadata();
    const auto bag_start_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  metadata.starting_time.time_since_epoch())
                                  .count();
    const auto bag_duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     metadata.duration)
                                     .count();
    const auto starting_time = bag_start_ns + static_cast<int64_t>(start_offset * 1e9);
    const bool has_end_time = (duration > 0.0);
    const int64_t end_time = has_end_time ? (starting_time + static_cast<int64_t>(duration * 1e9)) : 0;
    const double target_duration_s = has_end_time
                                         ? duration
                                         : std::max(0.0, static_cast<double>(bag_duration_ns) * 1e-9 - start_offset);

    const auto setup_type = slam_ros->slam_->get_camera()->setup_type_;
    if (setup_type == stella_vslam::camera::setup_type_t::Monocular) {
        reader.set_filter(rosbag2_storage::StorageFilter{{camera_topic}});
    }
    else if (setup_type == stella_vslam::camera::setup_type_t::Stereo) {
        reader.set_filter(rosbag2_storage::StorageFilter{{left_topic, right_topic}});
    }
    else if (setup_type == stella_vslam::camera::setup_type_t::RGBD) {
        reader.set_filter(rosbag2_storage::StorageFilter{{color_topic, depth_topic}});
    }

    if (start_offset > 0.0) {
        reader.seek(starting_time);
    }

    const unsigned int effective_skip = std::max(1u, frame_skip);
    uint64_t processed_frames = 0;
    uint64_t raw_frames = 0;
    bool has_ever_tracked = false;
    uint64_t consecutive_lost_frames = 0;
    double lost_start_stamp_s = 0.0;
    double window_track_sum_ms = 0.0;
    double window_track_max_ms = 0.0;
    uint64_t window_frames = 0;
    bool pending_checkpoint = false;

    std::string checkpoint_db_path;
    if (checkpoint_interval > 0 && !map_db_path.empty()) {
        const auto p = fs::path(map_db_path);
        checkpoint_db_path = (p.parent_path() / (p.stem().string() + ".ckpt" + p.extension().string())).string();
    }
    else if (checkpoint_interval > 0 && map_db_path.empty()) {
        spdlog::warn("--checkpoint-interval is set but --map-db-out is empty; checkpoints disabled");
    }

    auto on_frame_processed = [&](const double msg_stamp_s, const double elapsed_track_s) -> bool {
        const bool tracked = slam_ros->last_frame_tracked_;
        if (tracked) {
            has_ever_tracked = true;
            consecutive_lost_frames = 0;
        }
        else if (has_ever_tracked) {
            if (consecutive_lost_frames == 0) {
                lost_start_stamp_s = msg_stamp_s;
            }
            ++consecutive_lost_frames;
        }
        const double ms = elapsed_track_s * 1000.0;
        window_track_sum_ms += ms;
        if (ms > window_track_max_ms) {
            window_track_max_ms = ms;
        }
        ++window_frames;
        ++processed_frames;

        const double elapsed_bag_s = msg_stamp_s - static_cast<double>(starting_time) * 1e-9;

        if (progress_interval > 0 && processed_frames % progress_interval == 0) {
            const double pct = (target_duration_s > 0.0) ? (100.0 * elapsed_bag_s / target_duration_s) : 0.0;
            std::vector<std::shared_ptr<stella_vslam::data::keyframe>> kfs;
            std::vector<std::shared_ptr<stella_vslam::data::landmark>> lms;
            std::set<std::shared_ptr<stella_vslam::data::landmark>> local_lms;
            const auto map_pub = SLAM->get_map_publisher();
            const unsigned int num_kfs = map_pub ? map_pub->get_keyframes(kfs) : 0;
            const unsigned int num_lms = map_pub ? map_pub->get_landmarks(lms, local_lms) : 0;
            const double mean_ms = (window_frames > 0) ? (window_track_sum_ms / static_cast<double>(window_frames)) : 0.0;
            std::string state_str;
            if (!has_ever_tracked) {
                state_str = "INIT";
            }
            else if (tracked) {
                state_str = "TRACKING";
            }
            else {
                const double lost_sec = std::max(0.0, msg_stamp_s - lost_start_stamp_s);
                char buf[64];
                std::snprintf(buf, sizeof(buf), "LOST(%.1fs/%luf)", lost_sec, static_cast<unsigned long>(consecutive_lost_frames));
                state_str = buf;
            }
            spdlog::info("[PROGRESS] frames={} bag={:.1f}/{:.1f}s ({:.1f}%) state={} kfs={} lms={} recent_ms(mean={:.2f}, max={:.2f})",
                         processed_frames, elapsed_bag_s, target_duration_s, pct, state_str,
                         num_kfs, num_lms, mean_ms, window_track_max_ms);
            window_track_sum_ms = 0.0;
            window_track_max_ms = 0.0;
            window_frames = 0;
        }

        if (!checkpoint_db_path.empty() && processed_frames % checkpoint_interval == 0) {
            pending_checkpoint = true;
        }
        if (pending_checkpoint && has_ever_tracked && tracked) {
            const std::string tmp_path = checkpoint_db_path + ".tmp";
            std::remove(tmp_path.c_str());
            if (SLAM->save_map_database(tmp_path)) {
                if (std::rename(tmp_path.c_str(), checkpoint_db_path.c_str()) == 0) {
                    spdlog::info("[CHECKPOINT] saved {} at frames={} bag={:.1f}s",
                                 checkpoint_db_path, processed_frames, elapsed_bag_s);
                }
                else {
                    spdlog::warn("[CHECKPOINT] failed to rename {} -> {}", tmp_path, checkpoint_db_path);
                }
            }
            else {
                spdlog::warn("[CHECKPOINT] failed to save {}", tmp_path);
                std::remove(tmp_path.c_str());
            }
            pending_checkpoint = false;
        }

        if (max_lost_sec > 0.0 && has_ever_tracked && !tracked) {
            const double lost_sec = std::max(0.0, msg_stamp_s - lost_start_stamp_s);
            if (lost_sec >= max_lost_sec) {
                spdlog::warn("[EARLY_STOP] tracking lost continuously for {:.1f}s ({} frames) >= --max-lost-sec {:.1f}s; stopping early",
                             lost_sec, consecutive_lost_frames, max_lost_sec);
                return true;
            }
        }
        return false;
    };

    rclcpp::Serialization<sensor_msgs::msg::Image> serialization;
    std::queue<std::shared_ptr<sensor_msgs::msg::Image>> que;
    double track_time;
    if (setup_type == stella_vslam::camera::setup_type_t::Monocular) {
        auto mono = std::static_pointer_cast<stella_vslam_ros::mono>(slam_ros);
        bool reached_end = false;
        while (rclcpp::ok()) {
            while (!reached_end && reader.has_next() && que.size() < 2) {
                auto bag_message = reader.read_next();
                if (has_end_time && bag_message->time_stamp > end_time) {
                    reached_end = true;
                    break;
                }
                if (bag_message->topic_name == camera_topic) {
                    const uint64_t idx = raw_frames++;
                    if (idx % effective_skip != 0) {
                        continue;
                    }
                    auto msg = std::make_shared<sensor_msgs::msg::Image>();
                    rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
                    serialization.deserialize_message(&serialized_msg, msg.get());
                    que.push(msg);
                }
            }
            if (que.size() == 0) {
                break;
            }
            const auto tp_1 = std::chrono::steady_clock::now();
            mono->callback(que.front());
            const auto tp_2 = std::chrono::steady_clock::now();
            track_time = std::chrono::duration_cast<std::chrono::duration<double>>(tp_2 - tp_1).count();
            if (on_frame_processed(rclcpp::Time(que.front()->header.stamp).seconds(), track_time)) {
                break;
            }

            // wait until the timestamp of the next frame
            if (!no_sleep && que.size() == 2) {
                const auto wait_time = (rclcpp::Time(que.back()->header.stamp) - rclcpp::Time(que.front()->header.stamp)).seconds() + track_time;
                if (0.0 < wait_time) {
                    std::this_thread::sleep_for(std::chrono::microseconds(static_cast<unsigned int>(wait_time * 1e6)));
                }
            }
            que.pop();
        }
    }
    else if (setup_type == stella_vslam::camera::setup_type_t::Stereo) {
        auto stereo = std::static_pointer_cast<stella_vslam_ros::stereo>(slam_ros);
        std::queue<std::shared_ptr<sensor_msgs::msg::Image>> que_right;
        bool reached_end = false;
        while (rclcpp::ok()) {
            while (!reached_end && reader.has_next() && que.size() < 2) {
                auto bag_message = reader.read_next();
                if (has_end_time && bag_message->time_stamp > end_time) {
                    reached_end = true;
                    break;
                }
                if (bag_message->topic_name == left_topic) {
                    auto msg = std::make_shared<sensor_msgs::msg::Image>();
                    rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
                    serialization.deserialize_message(&serialized_msg, msg.get());
                    que.push(msg);
                }
                if (bag_message->topic_name == right_topic) {
                    auto msg = std::make_shared<sensor_msgs::msg::Image>();
                    rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
                    serialization.deserialize_message(&serialized_msg, msg.get());
                    que_right.push(msg);
                }
            }
            if (que.size() == 0) {
                break;
            }
            const auto tp_1 = std::chrono::steady_clock::now();
            stereo->left_sf_.cb(que.front());
            if (que_right.size() > 0) {
                stereo->right_sf_.cb(que_right.front());
                que_right.pop();
            }
            const auto tp_2 = std::chrono::steady_clock::now();
            track_time = std::chrono::duration_cast<std::chrono::duration<double>>(tp_2 - tp_1).count();
            if (on_frame_processed(rclcpp::Time(que.front()->header.stamp).seconds(), track_time)) {
                break;
            }

            // wait until the timestamp of the next frame
            if (!no_sleep && que.size() == 2) {
                const auto wait_time = (rclcpp::Time(que.back()->header.stamp) - rclcpp::Time(que.front()->header.stamp)).seconds() + track_time;
                if (0.0 < wait_time) {
                    std::this_thread::sleep_for(std::chrono::microseconds(static_cast<unsigned int>(wait_time * 1e6)));
                }
            }
            que.pop();
        }
    }
    else if (setup_type == stella_vslam::camera::setup_type_t::RGBD) {
        auto rgbd = std::static_pointer_cast<stella_vslam_ros::rgbd>(slam_ros);
        std::queue<std::shared_ptr<sensor_msgs::msg::Image>> que_depth;
        bool reached_end = false;
        while (rclcpp::ok()) {
            while (!reached_end && reader.has_next() && que.size() < 2) {
                auto bag_message = reader.read_next();
                if (has_end_time && bag_message->time_stamp > end_time) {
                    reached_end = true;
                    break;
                }
                if (bag_message->topic_name == color_topic) {
                    auto msg = std::make_shared<sensor_msgs::msg::Image>();
                    rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
                    serialization.deserialize_message(&serialized_msg, msg.get());
                    que.push(msg);
                }
                if (bag_message->topic_name == depth_topic) {
                    auto msg = std::make_shared<sensor_msgs::msg::Image>();
                    rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
                    serialization.deserialize_message(&serialized_msg, msg.get());
                    que_depth.push(msg);
                }
            }
            if (que.size() == 0) {
                break;
            }
            const auto tp_1 = std::chrono::steady_clock::now();
            rgbd->color_sf_.cb(que.front());
            if (que_depth.size() > 0) {
                rgbd->depth_sf_.cb(que_depth.front());
                que_depth.pop();
            }
            const auto tp_2 = std::chrono::steady_clock::now();
            track_time = std::chrono::duration_cast<std::chrono::duration<double>>(tp_2 - tp_1).count();
            if (on_frame_processed(rclcpp::Time(que.front()->header.stamp).seconds(), track_time)) {
                break;
            }

            // wait until the timestamp of the next frame
            if (!no_sleep && que.size() == 2) {
                const auto wait_time = (rclcpp::Time(que.back()->header.stamp) - rclcpp::Time(que.front()->header.stamp)).seconds() + track_time;
                if (0.0 < wait_time) {
                    std::this_thread::sleep_for(std::chrono::microseconds(static_cast<unsigned int>(wait_time * 1e6)));
                }
            }
            que.pop();
        }
    }
    else {
        throw std::runtime_error("Invalid setup type: " + slam_ros->slam_->get_camera()->get_setup_type_string());
    }

    // automatically close the viewer
    if (viewer_string == "pangolin_viewer") {
#ifdef HAVE_PANGOLIN_VIEWER
        viewer->request_terminate();
#endif
    }
    if (viewer_string == "iridescence_viewer") {
#ifdef HAVE_IRIDESCENCE_VIEWER
        iridescence_viewer->request_terminate();
#endif
    }
    if (viewer_string == "socket_publisher") {
#ifdef HAVE_SOCKET_PUBLISHER
        publisher->request_terminate();
#endif
    }
    if (viewer_string != "none") {
        viewer_thread->join();
    }

    // Wait for any in-flight loop closure / Global BA before shutting down
    if (SLAM->mapping_module_is_enabled()) {
        if (SLAM->is_loop_closure_running()) {
            RCLCPP_INFO(slam_ros->node_->get_logger(), "Waiting for running loop closure / Global BA to finish...");
            while (SLAM->is_loop_closure_running()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        if (refine_at_end) {
            RCLCPP_INFO(slam_ros->node_->get_logger(), "Running end-of-mapping map refinement (refine_map)...");
            SLAM->refine_map();
        }
    }

    // shutdown the SLAM process
    SLAM->shutdown();

    auto& track_times = slam_ros->track_times_;
    if (!eval_log_dir.empty()) {
        // output the trajectories for evaluation
        SLAM->save_frame_trajectory(eval_log_dir + "/frame_trajectory.txt", "TUM");
        SLAM->save_keyframe_trajectory(eval_log_dir + "/keyframe_trajectory.txt", "TUM");
        // output the tracking times for evaluation
        std::ofstream ofs(eval_log_dir + "/track_times.txt", std::ios::out);
        if (ofs.is_open()) {
            for (const auto track_time : track_times) {
                ofs << track_time << std::endl;
            }
            ofs.close();
        }
    }

    if (!map_db_path.empty()) {
        // output the map database
        SLAM->save_map_database(map_db_path);
    }

    if (track_times.size()) {
        std::sort(track_times.begin(), track_times.end());
        const auto total_track_time = std::accumulate(track_times.begin(), track_times.end(), 0.0);
        RCLCPP_DEBUG(slam_ros->node_->get_logger(), "Median tracking time: %f [s] ", track_times.at(track_times.size() / 2));
        RCLCPP_DEBUG(slam_ros->node_->get_logger(), "Mean tracking time: %f [s] ", total_track_time / track_times.size());
    }
}

int main(int argc, char* argv[]) {
#ifdef USE_STACK_TRACE_LOGGER
    backward::SignalHandling sh;
#endif
    rclcpp::init(argc, argv);

    // create options
    popl::OptionParser op("Allowed options");
    auto help = op.add<popl::Switch>("h", "help", "produce help message");
    auto bag_path = op.add<popl::Value<std::string>>("b", "bag", "rosbag2 file path");
    auto camera_topic = op.add<popl::Value<std::string>>("", "camera", "image topic name for monoculari", "camera/image_raw");
    auto left_topic = op.add<popl::Value<std::string>>("", "left", "left image topic name for stereo", "camera/left/image_raw");
    auto right_topic = op.add<popl::Value<std::string>>("", "right", "right image topic name for stereo", "camera/right/image_raw");
    auto color_topic = op.add<popl::Value<std::string>>("", "color", "color image topic name for RGBD", "camera/color/image_raw");
    auto depth_topic = op.add<popl::Value<std::string>>("", "depth", "depth image topic name for RGBD", "camera/depth/image_raw");
    auto bag_storage_id = op.add<popl::Value<std::string>>("", "storage-id", "rosbag2 storage id (default: sqlite3)", "sqlite3");
    auto start_offset = op.add<popl::Value<double>>("", "start-offset", "start offset", 0.0);
    auto duration = op.add<popl::Value<double>>("", "duration", "duration in seconds from start-offset (<0: full bag)", -1.0);
    auto frame_skip = op.add<popl::Value<unsigned int>>("", "frame-skip", "process every N-th frame (monocular)", 1);
    auto progress_interval = op.add<popl::Value<unsigned int>>("", "progress-interval", "log status every N processed frames (0: disabled)", 0);
    auto max_lost_sec = op.add<popl::Value<double>>("", "max-lost-sec", "abort early if continuously lost for this many seconds (<=0: disabled)", -1.0);
    auto checkpoint_interval = op.add<popl::Value<unsigned int>>("", "checkpoint-interval", "save intermediate map checkpoint every N processed frames (0: disabled)", 0);
    auto refine_at_end = op.add<popl::Switch>("", "refine-at-end", "run post-LC spatial map refinement (refine_map) once at end of mapping");
    auto vocab_file_path = op.add<popl::Value<std::string>>("v", "vocab", "vocabulary file path");
    auto setting_file_path = op.add<popl::Value<std::string>>("c", "config", "setting file path");
    auto mask_img_path = op.add<popl::Value<std::string>>("", "mask", "mask image path", "");
    auto no_sleep = op.add<popl::Switch>("", "no-sleep", "not wait for next frame in real time");
    auto log_level = op.add<popl::Value<std::string>>("", "log-level", "log level", "info");
    auto eval_log_dir = op.add<popl::Value<std::string>>("", "eval-log-dir", "store trajectory and tracking times at this path (Specify the directory where it exists.)", "");
    auto map_db_path_in = op.add<popl::Value<std::string>>("i", "map-db-in", "load a map from this path", "");
    auto map_db_path_out = op.add<popl::Value<std::string>>("o", "map-db-out", "store a map database at this path after slam", "");
    auto disable_mapping = op.add<popl::Switch>("", "disable-mapping", "disable mapping");
    auto temporal_mapping = op.add<popl::Switch>("", "temporal-mapping", "enable temporal mapping");
    auto rectify = op.add<popl::Switch>("r", "rectify", "rectify stereo image");
    auto viewer = op.add<popl::Value<std::string>>("", "viewer", "viewer [iridescence_viewer, pangolin_viewer, socket_publisher, none]");
    try {
        op.parse(argc, argv);
    }
    catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        std::cerr << std::endl;
        std::cerr << op << std::endl;
        return EXIT_FAILURE;
    }

    // check validness of options
    if (help->is_set()) {
        std::cerr << op << std::endl;
        return EXIT_FAILURE;
    }
    if (!vocab_file_path->is_set() || !setting_file_path->is_set()) {
        std::cerr << "invalid arguments" << std::endl;
        std::cerr << std::endl;
        std::cerr << op << std::endl;
        return EXIT_FAILURE;
    }

    // viewer
    std::string viewer_string;
    if (viewer->is_set()) {
        viewer_string = viewer->value();
        if (viewer_string != "pangolin_viewer"
            && viewer_string != "socket_publisher"
            && viewer_string != "iridescence_viewer"
            && viewer_string != "none") {
            std::cerr << "invalid arguments (--viewer)" << std::endl
                      << std::endl
                      << op << std::endl;
            return EXIT_FAILURE;
        }
#ifndef HAVE_PANGOLIN_VIEWER
        if (viewer_string == "pangolin_viewer") {
            std::cerr << "pangolin_viewer not linked" << std::endl
                      << std::endl
                      << op << std::endl;
            return EXIT_FAILURE;
        }
#endif
#ifndef HAVE_IRIDESCENCE_VIEWER
        if (viewer_string == "iridescence_viewer") {
            std::cerr << "iridescence_viewer not linked" << std::endl
                      << std::endl
                      << op << std::endl;
            return EXIT_FAILURE;
        }
#endif
#ifndef HAVE_SOCKET_PUBLISHER
        if (viewer_string == "socket_publisher") {
            std::cerr << "socket_publisher not linked" << std::endl
                      << std::endl
                      << op << std::endl;
            return EXIT_FAILURE;
        }
#endif
    }
    else {
#ifdef HAVE_IRIDESCENCE_VIEWER
        viewer_string = "iridescence_viewer";
#elif defined(HAVE_PANGOLIN_VIEWER)
        viewer_string = "pangolin_viewer";
#elif defined(HAVE_SOCKET_PUBLISHER)
        viewer_string = "socket_publisher";
#endif
    }

    // setup logger
    spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] %^[%L] %v%$");
    spdlog::set_level(spdlog::level::from_str(log_level->value()));

    // load configuration
    std::shared_ptr<stella_vslam::config> cfg;
    try {
        cfg = std::make_shared<stella_vslam::config>(setting_file_path->value());
    }
    catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }

#ifdef USE_GOOGLE_PERFTOOLS
    ProfilerStart("slam.prof");
#endif

    auto slam = std::make_shared<stella_vslam::system>(cfg, vocab_file_path->value());
    bool need_initialize = true;
    if (map_db_path_in->is_set()) {
        need_initialize = false;
        const auto path = fs::path(map_db_path_in->value());
        if (path.extension() == ".yaml") {
            YAML::Node node = YAML::LoadFile(path);
            for (const auto& map_path : node["maps"].as<std::vector<std::string>>()) {
                slam->load_map_database(path.parent_path() / map_path);
            }
        }
        else {
            // load the prebuilt map
            slam->load_map_database(path);
        }
    }
    slam->startup(need_initialize);
    if (disable_mapping->is_set()) {
        slam->disable_mapping_module();
    }
    else if (temporal_mapping->is_set()) {
        slam->enable_temporal_mapping();
        slam->disable_loop_detector();
    }

    auto node = std::make_shared<rclcpp::Node>("run_slam");
    std::shared_ptr<stella_vslam_ros::system> slam_ros;
    if (slam->get_camera()->setup_type_ == stella_vslam::camera::setup_type_t::Monocular) {
        slam_ros = std::make_shared<stella_vslam_ros::mono>(slam, node.get(), mask_img_path->value());
    }
    else if (slam->get_camera()->setup_type_ == stella_vslam::camera::setup_type_t::Stereo) {
        auto rectifier = rectify->value() ? std::make_shared<stella_vslam::util::stereo_rectifier>(cfg, slam->get_camera()) : nullptr;
        slam_ros = std::make_shared<stella_vslam_ros::stereo>(slam, node.get(), mask_img_path->value(), rectifier);
    }
    else if (slam->get_camera()->setup_type_ == stella_vslam::camera::setup_type_t::RGBD) {
        slam_ros = std::make_shared<stella_vslam_ros::rgbd>(slam, node.get(), mask_img_path->value());
    }
    else {
        throw std::runtime_error("Invalid setup type: " + slam->get_camera()->get_setup_type_string());
    }

    // run tracking
    tracking(
        slam_ros,
        cfg, eval_log_dir->value(),
        map_db_path_out->value(),
        bag_path->value(),
        camera_topic->value(),
        left_topic->value(),
        right_topic->value(),
        color_topic->value(),
        depth_topic->value(),
        bag_storage_id->value(),
        start_offset->value(),
        duration->value(),
        frame_skip->value(),
        progress_interval->value(),
        max_lost_sec->value(),
        checkpoint_interval->value(),
        no_sleep->is_set(),
        refine_at_end->is_set(),
        viewer_string);

#ifdef USE_GOOGLE_PERFTOOLS
    ProfilerStop();
#endif

    return EXIT_SUCCESS;
}
