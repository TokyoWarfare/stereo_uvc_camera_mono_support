#ifndef STEREO_CAMERA_NODE_H
#define STEREO_CAMERA_NODE_H

#include "stereo_camera_ros/ros_compat.h"
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <boost/circular_buffer.hpp>
#include <opencv2/calib3d.hpp>

#include "stereo_camera_ros/stereo_camera.hpp"

//for gnss timestamp
#include <sensor_msgs/msg/nav_sat_fix.hpp>


using namespace ros_compat;

// Frame packet structure to hold frame data and metadata
struct FramePacket {
    cv::Mat left_image;
    cv::Mat right_image;
    uint64_t timestamp;
    Time capture_time;
    Time receive_time;
};

class StereoCameraNode {
public:
    StereoCameraNode(NodePtr& main_node, NodePtr& private_node);
    ~StereoCameraNode();

private:
    // Node handles
    NodePtr node_;
    NodePtr private_node_;
    
    // Camera parameters
    int device_index_;
    int width_;
    int height_;
    int fps_;
    bool use_mjpeg_;
    float split_ratio_;
    std::string left_camera_name_;
    std::string right_camera_name_;
    std::string left_frame_id_;
    std::string right_frame_id_;
    std::string left_camera_info_url_;
    std::string right_camera_info_url_;
    std::string left_image_topic_;
    std::string right_image_topic_;
    bool monocular_ = false;

    
	// ROS publishers
	ImagePublisher left_img_pub_;
	ImagePublisher right_img_pub_;
	Publisher<CameraInfo> left_info_pub_;
	Publisher<CameraInfo> right_info_pub_;

	// MONOCULAR publisher
	ImagePublisher mono_img_pub_;

    
    // Rectified image publishers
    ImagePublisher left_rect_img_pub_;
    ImagePublisher right_rect_img_pub_;
    
    // Camera info managers
    std::shared_ptr<CameraInfoManager> left_camera_info_manager_;
    std::shared_ptr<CameraInfoManager> right_camera_info_manager_;
    
    // Stereo rectification parameters
    bool enable_rectification_;
    bool show_rectification_visual_;  // On/off switch for visualization
    cv::Mat left_map1_, left_map2_;   // Rectification maps for left camera
    cv::Mat right_map1_, right_map2_; // Rectification maps for right camera
    bool rectification_maps_initialized_; // Flag to check if maps are initialized
    
    // Camera
    std::unique_ptr<StereoCamera> camera_;
    
    // Status timer
    Timer timer_;
    
    // Threading components
    std::thread processing_thread_;
    std::atomic<bool> running_;
    std::atomic<bool> processing_thread_active_;
    std::mutex frame_mutex_;
    std::condition_variable frame_condition_;
    boost::circular_buffer<FramePacket> frame_buffer_;
    
    // Performance metrics
    std::atomic<uint64_t> dropped_frames_;
    std::atomic<uint64_t> processed_frames_;

    std::map<uint64_t, std::pair<uint64_t, uint64_t>> frame_timestamp_history_;
    
    // Statistics
    Time last_frame_time_;
    int frame_count_;
    double current_fps_;
    
    // Frame processing methods
    void frameCallback(const cv::Mat& left, const cv::Mat& right, uint64_t timestamp, void* user_data);
    void startProcessingThread();
    void processFrames();
    void publishFrame(const FramePacket& packet);
    
    // Virtual GNSS clock update
    void updateVirtualGnssClock();

    
    // Stereo rectification methods
    bool initRectificationMaps();
    void publishRectifiedImages(const cv::Mat& left, const cv::Mat& right, 
                               const Time& timestamp, const std::string& left_frame_id, 
                               const std::string& right_frame_id);
    cv::Mat createRectificationVisualization(const cv::Mat& left_rect, const cv::Mat& right_rect);
    
    // Configuration and status methods
    void timerCallback();
    
    // Logging helper
    void logInfo(const std::string& msg);
    void logWarn(const std::string& msg);
    void logError(const std::string& msg);
    void logDebug(const std::string& msg);
    
    bool gnss_log_enabled_ = false;
    
    //GNSS timestamping vars
    bool gnss_first_fix_logged_ = false;

    bool use_gnss_time_ = true;
	rclcpp::Time last_gnss_stamp_;
	bool gnss_stamp_valid_ = false;
	
	// GNSS virtual clock
	rclcpp::Time gnss_virtual_time_;        // tiempo interpolado
	rclcpp::Time gnss_last_real_time_;      // último GNSS real recibido
	rclcpp::Time gnss_last_update_system_;  // tiempo de sistema cuando llegó el último GNSS
	
	// Compressed publish
	rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr left_compressed_pub_;
	rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr right_compressed_pub_;
	rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr mono_compressed_pub_;


	int virtual_print_counter_ = 0;         // contador de frames
	int virtual_print_every_ = 30;          // imprimir cada 30 frames
	
	// GNSS MISC		
	rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr navsat_sub_;
	void navsatCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
	
	//NEW VARS MISC
	bool publish_compressed_ = false;	
	bool consider_internal_delays_ = false;



    
};

#endif // STEREO_CAMERA_NODE_H
