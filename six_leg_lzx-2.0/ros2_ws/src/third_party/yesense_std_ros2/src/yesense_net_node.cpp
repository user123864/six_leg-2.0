#include <atomic>
#include <chrono>
#include <cstring>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

// ==============linux driver===============
#include     <stdio.h>      /*标准输入输出的定义*/
#include     <stdint.h>
#include     <stdlib.h>     /*标准函数库定义*/
#include     <unistd.h>     /*UNIX 标准函数定义*/
#include     <sys/types.h>  /**/
#include     <sys/stat.h>  
#include     <fcntl.h>	    /*文件控制定义*/
#include     <errno.h>      /*错误号定义*/
#include     <sys/time.h>
#include     <getopt.h>
#include     <time.h>       /*timegm: UTC时间转换*/

// ==============network driver================
#include     <netinet/in.h>
#include     <arpa/inet.h>
#include     <sys/socket.h>
#include     <poll.h>

// ==============ros driver================

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/accel.hpp"

#include "yesense_interface/msg/imu_data.hpp"
#include "yesense_interface/msg/imu_data_ten_axis.hpp"
#include "yesense_interface/msg/euler_only.hpp"
#include "yesense_interface/msg/robot_lord.hpp"
#include "yesense_interface/msg/attitude_min_vru.hpp"
#include "yesense_interface/msg/attitude_min_ahrs.hpp"
#include "yesense_interface/msg/attitude_all_data.hpp"
#include "yesense_interface/msg/pos_only.hpp"
#include "yesense_interface/msg/nav_min.hpp"
#include "yesense_interface/msg/nav_min_utc.hpp"
#include "yesense_interface/msg/nav_all.hpp"

#include "yesense_decoder_comm.h" 
#include "yesense_decoder.h"
#include "thread_affinity.h"

// ===================================================================
#define CNT_PER_SECOND					1000u

/* 网口版本：单个 UDP 报文最大接收长度，需与 MAX_ACK_BUF_LEN 一致 */
#define NET_RX_BUF_LEN					4096u
/* 每个定时周期最多处理的 UDP 报文个数，避免数据量大时长时间占用执行器 */
#define MAX_PACKETS_PER_CYCLE			64u

#define DEG_TO_RAD_FACTOR				57.29577952383886

// ====== structure ======
typedef struct
{
	unsigned int flg;
	unsigned int timing_cnt;
	unsigned int msg_cnt;	
	unsigned int msg_rate;
}user_info_t;


// ===================================================================
using namespace std::chrono_literals;
using namespace yesense;

class YESENSE_Publisher : public rclcpp::Node
{
	public:
	YESENSE_Publisher()
	: Node("yesense_publisher"), sockfd_(-1), cpu_affinity_(-1), rt_priority_(0)
	{
    std::string imu_topic_ros,imu_topic;
    this->declare_parameter<std::string>("imu_topic_ros", "imu_data_ros");
		this->declare_parameter<std::string>("imu_topic", "imu_data");
    this->get_parameter("imu_topic_ros", imu_topic_ros);
		this->get_parameter("imu_topic", imu_topic);	
   
		pub_imu_ros 		= this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_ros.c_str(), 10);				
		pub_pose_geometry 	= this->create_publisher<geometry_msgs::msg::PoseStamped>("pose_geo", 10);		
		pub_marker 			= this->create_publisher<visualization_msgs::msg::Marker>("marker", 10);	

		// ==========================================		
		pub_imu 			= this->create_publisher<yesense_interface::msg::ImuData>(imu_topic.c_str(), 10);		
		pub_sensor_10axis	= this->create_publisher<yesense_interface::msg::ImuDataTenAxis>("sensor_10axis", 10);	
		pub_euler 			= this->create_publisher<yesense_interface::msg::EulerOnly>("euler_only", 10);
		pub_robt_lord		= this->create_publisher<yesense_interface::msg::RobotLord>("robot_lord", 10);
		pub_att_min_vru		= this->create_publisher<yesense_interface::msg::AttitudeMinVru>("att_min_vru", 10);
		pub_att_min_ahrs	= this->create_publisher<yesense_interface::msg::AttitudeMinAhrs>("att_min_ahrs", 10);		
		pub_att_all			= this->create_publisher<yesense_interface::msg::AttitudeAllData>("att_all", 10);
		pub_pos				= this->create_publisher<yesense_interface::msg::PosOnly>("pos_only", 10);
		pub_nav_min			= this->create_publisher<yesense_interface::msg::NavMin>("nav_min", 10);
		pub_nav_min_utc		= this->create_publisher<yesense_interface::msg::NavMinUtc>("nav_min_utc", 10);
		pub_nav_all			= this->create_publisher<yesense_interface::msg::NavAll>("nav_all", 10);
		
		// =================================================
		memset(&yis_out, 0, sizeof(yis_out));  // 避免类型双关 UB
		user_info.flg 		= 1u;
		user_info.timing_cnt 	= 0u;
		user_info.msg_cnt		= 0u;
		user_info.msg_rate	= 0u;

		this->declare_parameter<std::string>("frame_id", "basic_id");

		// =================================================
		// 网口（UDP）参数，与旧版网口功能包保持一致
		// device_ip      : 设备(数据源)IP，非空时只接收该 IP 发来的报文
		// device_ip_difop: 设备侧接收命令的 IP（WriteToIo 使用）
		// device_port    : 本机绑定端口（接收 IMU 数据）
		// difop_port     : 设备侧命令端口（WriteToIo 使用）
		// add_multicast  : 是否加入组播组
		this->declare_parameter<std::string>("device_ip", std::string("192.168.1.200"));
		this->declare_parameter<std::string>("device_ip_difop", std::string("192.168.1.102"));
		this->declare_parameter<bool>("add_multicast", false);
		this->declare_parameter<std::string>("group_ip", "224.1.1.2");
		this->declare_parameter<int>("difop_port", 2369);
		this->declare_parameter<int>("device_port", 2368);

		// 实时性相关参数：将驱动所有线程绑定到同一个 CPU 核心，
		// 减少跨核迁移与缓存抖动。-1 表示不绑核（兼容默认行为）。
		// rt_priority > 0 时尝试设置 SCHED_FIFO（需要 CAP_SYS_NICE / root）。
		this->declare_parameter<int>("cpu_affinity", -1);
		this->declare_parameter<int>("rt_priority", 0);

		// UTC 时间解析参数
		this->declare_parameter<bool>("pps_time", false);
		this->declare_parameter<bool>("utc_to_all_headers", false);
		this->declare_parameter<int>("utc_timezone_offset", 8);

		this->get_parameter("frame_id", frame_id);
		this->get_parameter("device_ip", devip_str_);
		this->get_parameter("device_ip_difop", devip_str_difop);
		this->get_parameter("add_multicast", add_multicast);
		this->get_parameter("group_ip", group_ip);
		this->get_parameter("difop_port", UDP_PORT_NUMBER_DIFOP);
		this->get_parameter("device_port", device_port);
		this->get_parameter("cpu_affinity", cpu_affinity_);
		this->get_parameter("rt_priority", rt_priority_);

		bool pps_time;
		this->get_parameter("pps_time", pps_time);
		this->get_parameter("utc_to_all_headers", utc_to_all_headers_);
		this->get_parameter("utc_timezone_offset", utc_timezone_offset_);
		decoder.set_pps_time(pps_time);

		RCLCPP_INFO(this->get_logger(), "frame id %s\n", frame_id.c_str());
		RCLCPP_INFO(this->get_logger(), "device ip %s, device port %d\n",
		            devip_str_.c_str(), device_port);
		RCLCPP_INFO(this->get_logger(), "device ip difop %s, difop port %d\n",
		            devip_str_difop.c_str(), UDP_PORT_NUMBER_DIFOP);
		RCLCPP_INFO(this->get_logger(), "add multicast %d, group ip %s\n",
		            static_cast<int>(add_multicast), group_ip.c_str());
		RCLCPP_INFO(this->get_logger(), "cpu_affinity %d, rt_priority %d",
		            cpu_affinity_, rt_priority_);

		// =================================================
		initSocket();

		RCLCPP_INFO(this->get_logger(), "open udp socket to decode msg!\n");

		// =================================================
		// 初始化诊断日志目录（从 __FILE__ 推算包根/log 目录）
		{
			std::string src_file = __FILE__;
			std::size_t p = src_file.rfind('/');
			if (p != std::string::npos)
				p = src_file.rfind('/', p - 1);   // src/ → 包根
			if (p != std::string::npos)
				p = src_file.rfind('/', p - 1);   // yesense_std_ros2/ → workspace src/
			std::string pkg_root = (p != std::string::npos) ? src_file.substr(0, p) : ".";
			diag_log_dir_ = pkg_root + "/log";
		}
		mkdir(diag_log_dir_.c_str(), 0755);

		// 初始化时间戳（设为当前时间，避免启动时立即触发）
		last_publish_time_         = this->get_clock()->now();
		diag_last_data_time_       = this->get_clock()->now();
		diag_last_annotation_time_ = this->get_clock()->now();

		// 启动诊断看门狗线程
		thread_should_exit_ = false;
		diag_watchdog_thread_ = std::make_shared<std::thread>(
			std::bind(&YESENSE_Publisher::diagWatchdog, this));

		RCLCPP_INFO(this->get_logger(), "Diagnostic logger initialized, log dir: %s", diag_log_dir_.c_str());

		// =================================================
		timer_ 			= this->create_wall_timer(2ms, std::bind(&YESENSE_Publisher::timer_callback, this));
		//timer_msg_rate_ = this->create_wall_timer(1ms, std::bind(&YESENSE_Publisher::callback_msg_rate_calc, this));		
	}

	~YESENSE_Publisher()
	{
		// 停止看门狗线程
		thread_should_exit_ = true;
		if (diag_watchdog_thread_ && diag_watchdog_thread_->joinable())
			diag_watchdog_thread_->join();

		// 关闭诊断日志文件
		{
			std::lock_guard<std::mutex> lk(diag_log_mutex_);
			if (diag_log_file_.is_open())
			{
				diag_log_file_ << std::fixed << std::setprecision(3)
				               << "[" << this->get_clock()->now().seconds() << "] "
				               << "=== Node shutting down, diagnostic log closed ===\n";
				diag_log_file_.close();
			}
		}

		if(sockfd_ >= 0)
		{
			RCLCPP_INFO(this->get_logger(), "Close yesense device.");
			(void)close(sockfd_);
			sockfd_ = -1;
		}
	}

	private:
	bool ReadFromIO(uint8_t *rx_buf, uint32_t rx_buf_len, uint32_t *rx_len);
	bool WriteToIo(const uint8_t *tx_buf, uint32_t tx_buf_len);
	void initSocket();

	/**
	 * @brief 生成以"问题发生时刻"命名的日志文件并写入头信息。
	 */
	void startDiagLog(const rclcpp::Time &when)
	{
		time_t raw = static_cast<time_t>(when.seconds());
		struct tm tm_info;
		localtime_r(&raw, &tm_info);
		char filename_buf[64];
		strftime(filename_buf, sizeof(filename_buf), "%Y%m%d_%H%M%S", &tm_info);

		std::string filepath = diag_log_dir_ + "/" + std::string(filename_buf) + ".log";

		std::lock_guard<std::mutex> lk(diag_log_mutex_);
		diag_log_file_.open(filepath, std::ios::out | std::ios::app);
		if (!diag_log_file_.is_open())
		{
			RCLCPP_ERROR(this->get_logger(), "Failed to open diagnostic log: %s", filepath.c_str());
			return;
		}

		// 写入头信息
		char header_time[32];
		strftime(header_time, sizeof(header_time), "%Y-%m-%d %H:%M:%S", &tm_info);
		diag_log_file_ << "===========================================================\n"
		               << "  Yesense IMU Diagnostic Log (net version)\n"
		               << "  Problem detected at: " << header_time << "\n"
		               << "  Device IP: " << devip_str_ << "  Port: " << device_port << "\n"
		               << "  Recording up to 10 seconds of raw udp data\n"
		               << "===========================================================\n";
		diag_log_file_.flush();

		diag_log_start_time_       = when;
		diag_last_annotation_time_ = when;
		diag_logging_              = true;

		RCLCPP_WARN(this->get_logger(), "IMU data timeout (>1s). Diagnostic log started: %s",
		            filepath.c_str());
	}

	/**
	 * @brief 写入尾信息并关闭日志文件。
	 */
	void stopDiagLog(const rclcpp::Time &when)
	{
		diag_logging_ = false;

		std::lock_guard<std::mutex> lk(diag_log_mutex_);
		if (diag_log_file_.is_open())
		{
			diag_log_file_ << std::fixed << std::setprecision(3)
			               << "[" << when.seconds() << "] "
			               << "=== 10s recording window complete. Log closed. ===\n";
			diag_log_file_.close();
		}
		RCLCPP_INFO(this->get_logger(), "Diagnostic log closed after 10s window.");
	}

	/**
	 * @brief 看门狗线程主循环：
	 *   - 每 100ms 检查一次 IMU 数据是否超过 1s 未发布
	 *   - 超时后开启一个 10s 的诊断记录窗口
	 *   - 窗口内若网口持续无数据，每秒写一条"无数据"注解
	 *   - 10s 后关闭日志，等待下一次超时
	 */
	void diagWatchdog()
	{
		// 将看门狗线程也绑定到同一核心，避免跨核迁移
		yesense::apply_realtime_affinity(cpu_affinity_, rt_priority_, "diag_watchdog");

		RCLCPP_INFO(this->get_logger(), "Diagnostic watchdog thread started.");

		while (!thread_should_exit_)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			if (thread_should_exit_)
				break;

			// 系统刚启动时，还未曾发布过数据，不触发
			if (!diag_ever_published_)
				continue;

			rclcpp::Time now = this->get_clock()->now();

			if (!diag_logging_)
			{
				// 检查是否超过 1s 未发布（且上一组记录已结束）
				double stale = (now - last_publish_time_).seconds();
				if (stale > 1.0)
					startDiagLog(now);
			}
			else
			{
				double elapsed = (now - diag_log_start_time_).seconds();

				// 若网口超过 1s 无数据，每秒追加一行注解
				{
					std::lock_guard<std::mutex> lk(diag_log_mutex_);
					if (diag_log_file_.is_open())
					{
						double since_data       = (now - diag_last_data_time_).seconds();
						double since_annotation = (now - diag_last_annotation_time_).seconds();
						if (since_data > 1.0 && since_annotation >= 1.0)
						{
							diag_log_file_ << std::fixed << std::setprecision(3)
							               << "[" << now.seconds() << "] "
							               << "No udp data received for "
							               << since_data << "s\n";
							diag_log_file_.flush();
							diag_last_annotation_time_ = now;
						}
					}
				}

				if (elapsed >= 10.0)
					stopDiagLog(now);
			}
		}

		RCLCPP_INFO(this->get_logger(), "Diagnostic watchdog thread exited.");
	}

	/**
	 * @brief 把一批原始字节交给 decoder，并循环取出其中所有已解析完成的帧。
	 *        len = 0 用于冲刷 decoder 内部缓冲中的残留帧。
	 */
	void decode_and_publish(unsigned int len)
	{
		bool first = true;
		int ret = analysis_ok;

		do {
			if(first)
			{
				ret = decoder.data_proc(r_buffer, len, &yis_out);
				first = false;
			}
			else
			{
				ret = decoder.data_proc(r_buffer, 0u, &yis_out);
			}
			if(analysis_ok == ret)
			{
				if(yis_out.content.valid_flg)
				{
					yis_out.content.valid_flg = 0u;
					user_info.msg_cnt++;						
					publish_msg(&yis_out);
				}
			}
		} while(analysis_ok == ret);
	}

	void timer_callback()
	{
		unsigned int packet_cnt = 0u;

		// 网口：把 socket 里已到达的报文逐个取空并送解析（受单周期上限约束），
		// 逐个送解析可避免 decoder 内部 1KB 缓冲因单批数据过大而截断帧。
		while(packet_cnt < MAX_PACKETS_PER_CYCLE)
		{
			uint32_t readed = 0u;
			if(!ReadFromIO(r_buffer, NET_RX_BUF_LEN, &readed))
			{
				break;
			}
			if(0u == readed)
			{
				break;   // 本轮无数据
			}
			packet_cnt++;
			decode_and_publish(readed);
		}

		if(0u == packet_cnt)
		{
			// 与串口版一致：即使本轮无新数据（len=0），
			// 也允许 decoder 消费其内部缓冲区中的残留帧。
			decode_and_publish(0u);
		}
	}
	
	void callback_msg_rate_calc()
	{
		if(user_info.flg)
		{
			user_info.timing_cnt++;
			if(user_info.timing_cnt >= CNT_PER_SECOND)
			{
				user_info.timing_cnt 	= 0u;
				user_info.msg_rate	= user_info.msg_cnt;
				user_info.msg_cnt		= 0u;
			}
		}
	}

	void publish_msg(yis_out_data_t *result);
	void set_header_from_utc(std_msgs::msg::Header &header, const yis_out_data_t *result);

	rclcpp::TimerBase::SharedPtr timer_;
	rclcpp::TimerBase::SharedPtr timer_msg_rate_;

	// socket
	unsigned char r_buffer[NET_RX_BUF_LEN];
	int sockfd_;

	// 网口配置
	std::string devip_str_;       // 设备(数据源)ip，非空时作为报文过滤条件
	std::string devip_str_difop;  // 设备(命令接收)ip
	in_addr devip_;
	in_addr devip_difop;
	bool add_multicast;
	std::string group_ip;
	int UDP_PORT_NUMBER_DIFOP;    // 设备命令端口
	int device_port;              // 本机绑定端口

	// configuration
	std::string frame_id;	
	int cpu_affinity_;
	int rt_priority_;

	// UTC 时间解析配置
	bool utc_to_all_headers_;
	int utc_timezone_offset_;

	public:
	int get_cpu_affinity() const { return cpu_affinity_; }
	int get_rt_priority() const { return rt_priority_; }

	private:

	// -------------------------------------------------------
	// 诊断日志 / 看门狗（参考 yesense_imu_ros 实现）
	// -------------------------------------------------------
	std::string                      diag_log_dir_;          // 日志目录（包根/log）
	std::ofstream                    diag_log_file_;         // 当前打开的日志文件
	std::mutex                       diag_log_mutex_;        // 保护 diag_log_file_
	std::atomic<bool>                diag_logging_{false};   // 是否正在记录
	std::atomic<bool>                diag_ever_published_{false}; // 是否曾成功发布
	std::atomic<bool>                thread_should_exit_{false};
	rclcpp::Time                     last_publish_time_;     // 最近一次成功发布时间
	rclcpp::Time                     diag_log_start_time_;   // 本次日志开始时间
	rclcpp::Time                     diag_last_data_time_;   // 最近一次收到网口数据时间
	rclcpp::Time                     diag_last_annotation_time_; // 最近一次写"无数据"注解时间
	std::shared_ptr<std::thread>     diag_watchdog_thread_;  // 看门狗线程

	// ===
	yis_out_data_t yis_out;
	user_info_t user_info;

	// ros2 original topic
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_ros;		
	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_geometry;	
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_marker;	

	// yesense self-defined topic
	rclcpp::Publisher<yesense_interface::msg::ImuData>::SharedPtr pub_imu;							// only inertia data: tid/acc/gyro/sensor_temp/sample_timestamp
	rclcpp::Publisher<yesense_interface::msg::ImuDataTenAxis>::SharedPtr pub_sensor_10axis;			// only inertia data: tid/acc/gyro/sensor_temp/sample_timestamp/mag/pressure(reserved)	
	rclcpp::Publisher<yesense_interface::msg::EulerOnly>::SharedPtr pub_euler;						// only euler: tid/pitch/roll/yaw
	rclcpp::Publisher<yesense_interface::msg::RobotLord>::SharedPtr pub_robt_lord;					// tid/acc/gyro/quatenion	
	rclcpp::Publisher<yesense_interface::msg::AttitudeMinVru>::SharedPtr pub_att_min_vru;			// minimum recommended data for attitude vru product: imu/euler	
	rclcpp::Publisher<yesense_interface::msg::AttitudeMinAhrs>::SharedPtr pub_att_min_ahrs;			// minimum recommended data for attitude ahrs product: imu/mag/euler		
	rclcpp::Publisher<yesense_interface::msg::AttitudeAllData>::SharedPtr pub_att_all;				// attitude all data: imu/mag/euler/quat
	rclcpp::Publisher<yesense_interface::msg::PosOnly>::SharedPtr pub_pos;							// only position: tid/latitude/longitude/altitude/nav_state	
	rclcpp::Publisher<yesense_interface::msg::NavMin>::SharedPtr pub_nav_min;						// recommended data for navigation product: tid/postion/euler/nav_state
	rclcpp::Publisher<yesense_interface::msg::NavMinUtc>::SharedPtr pub_nav_min_utc;				// recommended data for navigation product with utc: tid/postion/euler/utc/nav_state	
	rclcpp::Publisher<yesense_interface::msg::NavAll>::SharedPtr pub_nav_all;						// navigation all data: tid/acc/gyro/sensor_temp/eluer/quat/position/nav_state/vel/utc/pressure(reserved)

	yesense_decoder decoder;
};

void YESENSE_Publisher::publish_msg(yis_out_data_t *result)
{
	// -------------------------------------------------------
	// 更新最后发布时间，供看门狗线程使用
	// -------------------------------------------------------
	last_publish_time_ = this->get_clock()->now();
	if (!diag_ever_published_)
	{
		diag_ever_published_ = true;
		RCLCPP_INFO(this->get_logger(), "First IMU data received, watchdog armed.");
	}

	sensor_msgs::msg::Imu					imu_ros_data;
   	geometry_msgs::msg::PoseStamped 		pose_data;	
	visualization_msgs::msg::Marker			marker_info;

	yesense_interface::msg::ImuData 		imu_data;
	yesense_interface::msg::ImuDataTenAxis 	sensor_data_10axis;
	yesense_interface::msg::EulerOnly		euler_data;
	yesense_interface::msg::RobotLord		robot_data;
	yesense_interface::msg::AttitudeMinVru	att_min_vru_data;
	yesense_interface::msg::AttitudeMinAhrs	att_min_ahrs_data;
	yesense_interface::msg::AttitudeAllData	att_all_data;
	yesense_interface::msg::PosOnly			pos_data;
	yesense_interface::msg::NavMin			nav_min_data;
	yesense_interface::msg::NavMinUtc		nav_min_utc_data;
	yesense_interface::msg::NavAll			nav_all_data;

    // =========== publish imu message ==============
    if (utc_to_all_headers_ && result->content.utc)
    {
        set_header_from_utc(imu_ros_data.header, result);
    }
    else
    {
        imu_ros_data.header.stamp    = this->get_clock()->now();
        imu_ros_data.header.frame_id = frame_id;
    }

    imu_ros_data.orientation.x = result->quat.q1;
	imu_ros_data.orientation.y = result->quat.q2;
   	imu_ros_data.orientation.z = result->quat.q3;
   	imu_ros_data.orientation.w = result->quat.q0;      
 
    imu_ros_data.angular_velocity.x = result->gyro.x / DEG_TO_RAD_FACTOR;
    imu_ros_data.angular_velocity.y = result->gyro.y / DEG_TO_RAD_FACTOR;
    imu_ros_data.angular_velocity.z = result->gyro.z / DEG_TO_RAD_FACTOR;
    imu_ros_data.linear_acceleration.x = result->acc.x;
    imu_ros_data.linear_acceleration.y = result->acc.y;
    imu_ros_data.linear_acceleration.z = result->acc.z;
    pub_imu_ros->publish(imu_ros_data);

  	// ================ update pose =================
    pose_data.header.frame_id 	= frame_id;
    pose_data.header.stamp		= imu_ros_data.header.stamp;
    pose_data.pose.position.x 	= 0.0;
    pose_data.pose.position.y 	= 0.0;
    pose_data.pose.position.z 	= 0.0;
    pose_data.pose.orientation.w = imu_ros_data.orientation.w;
    pose_data.pose.orientation.x = imu_ros_data.orientation.x;
    pose_data.pose.orientation.y = imu_ros_data.orientation.y;
    pose_data.pose.orientation.z = imu_ros_data.orientation.z;
   	pub_pose_geometry->publish(pose_data);

    // ============ update imu marker ===============
    marker_info.header.frame_id = frame_id;
    marker_info.header.stamp 	= imu_ros_data.header.stamp;

    // set namespace and id
    marker_info.ns = "basic_shapes";
    marker_info.id = 0;

    // set marker's shape
    marker_info.type = visualization_msgs::msg::Marker::CUBE;

    // set action: ADD
    marker_info.action = visualization_msgs::msg::Marker::ADD;

    // set imu pose
    marker_info.pose.position.x 	= pose_data.pose.position.x;
    marker_info.pose.position.y 	= pose_data.pose.position.y;
    marker_info.pose.position.z 	= pose_data.pose.position.z;
    marker_info.pose.orientation.x 	= result->quat.q1;
    marker_info.pose.orientation.y 	= result->quat.q2;
    marker_info.pose.orientation.z 	= result->quat.q3;
    marker_info.pose.orientation.w 	= result->quat.q0;

    // set scale, unit: m
    marker_info.scale.x = 4.0;
    marker_info.scale.y = 4.0;
    marker_info.scale.z = 3.0;

    // set color
    marker_info.color.r = 0.2f;
    marker_info.color.g = 0.2f;
    marker_info.color.b = 0.2f;
    marker_info.color.a = 1.0;

    // ROS2 Humble使用std::chrono::nanoseconds
    marker_info.lifetime = rclcpp::Duration(std::chrono::nanoseconds(10000000000u));
    
    pub_marker->publish(marker_info);

	// ==============================================
	imu_data.tid.tid 	= result->tid;
	imu_data.acc.x 		= result->acc.x;
	imu_data.acc.y 		= result->acc.y;
	imu_data.acc.z 		= result->acc.z;
	imu_data.gyro.x		= result->gyro.x;
	imu_data.gyro.y		= result->gyro.y;
	imu_data.gyro.z		= result->gyro.z;
	imu_data.temp.temp	= result->sensor_temp;
	imu_data.sample_timestamp.timestamp = result->sample_timestamp;
	pub_imu->publish(imu_data);		

	sensor_data_10axis.imu_basic.tid.tid 	= result->tid;
	sensor_data_10axis.imu_basic.acc.x 		= result->acc.x;
	sensor_data_10axis.imu_basic.acc.y 		= result->acc.y;
	sensor_data_10axis.imu_basic.acc.z 		= result->acc.z;
	sensor_data_10axis.imu_basic.gyro.x		= result->gyro.x;
	sensor_data_10axis.imu_basic.gyro.y		= result->gyro.y;
	sensor_data_10axis.imu_basic.gyro.z		= result->gyro.z;
	sensor_data_10axis.imu_basic.temp.temp	= result->sensor_temp;
	sensor_data_10axis.mag_norm.x			= result->mag_norm.x;
	sensor_data_10axis.mag_norm.y			= result->mag_norm.y;
	sensor_data_10axis.mag_norm.z			= result->mag_norm.z;
	sensor_data_10axis.mag_raw.x			= result->mag_raw.x;
	sensor_data_10axis.mag_raw.y			= result->mag_raw.y;
	sensor_data_10axis.mag_raw.z			= result->mag_raw.z;
	sensor_data_10axis.imu_basic.sample_timestamp.timestamp = result->sample_timestamp;	
	pub_sensor_10axis->publish(sensor_data_10axis);

	euler_data.tid.tid 		= result->tid;
	euler_data.euler.pitch 	= result->euler.pitch;
	euler_data.euler.roll	= result->euler.roll;
	euler_data.euler.yaw 	= result->euler.yaw;
	pub_euler->publish(euler_data);

	robot_data.tid.tid 	= result->tid;
	robot_data.acc.x 	= result->acc.x;
	robot_data.acc.y 	= result->acc.y;
	robot_data.acc.z 	= result->acc.z;
	robot_data.gyro.x	= result->gyro.x;
	robot_data.gyro.y	= result->gyro.y;
	robot_data.gyro.z	= result->gyro.z;	
	robot_data.quat.q0	= result->quat.q0;
	robot_data.quat.q1	= result->quat.q1;
	robot_data.quat.q2	= result->quat.q2;
	robot_data.quat.q3	= result->quat.q3;			
	pub_robt_lord->publish(robot_data);

	att_min_vru_data.imu_basic.tid.tid	= result->tid;
	att_min_vru_data.imu_basic.acc.x 	= result->acc.x;
	att_min_vru_data.imu_basic.acc.y 	= result->acc.y;
	att_min_vru_data.imu_basic.acc.z 	= result->acc.z;
	att_min_vru_data.imu_basic.gyro.x	= result->gyro.x;
	att_min_vru_data.imu_basic.gyro.y	= result->gyro.y;
	att_min_vru_data.imu_basic.gyro.z	= result->gyro.z;
	att_min_vru_data.euler.pitch 		= result->euler.pitch;
	att_min_vru_data.euler.roll			= result->euler.roll;
	att_min_vru_data.euler.yaw 			= result->euler.yaw;	
	att_min_vru_data.imu_basic.temp.temp= result->sensor_temp;
	att_min_vru_data.imu_basic.sample_timestamp.timestamp = result->sample_timestamp;	
	pub_att_min_vru->publish(att_min_vru_data);

	att_min_ahrs_data.att_min_vru.imu_basic.tid.tid = result->tid;
	att_min_ahrs_data.att_min_vru.imu_basic.acc.x 	= result->acc.x;
	att_min_ahrs_data.att_min_vru.imu_basic.acc.y 	= result->acc.y;
	att_min_ahrs_data.att_min_vru.imu_basic.acc.z 	= result->acc.z;
	att_min_ahrs_data.att_min_vru.imu_basic.gyro.x	= result->gyro.x;
	att_min_ahrs_data.att_min_vru.imu_basic.gyro.y	= result->gyro.y;
	att_min_ahrs_data.att_min_vru.imu_basic.gyro.z	= result->gyro.z;
	att_min_ahrs_data.mag_norm.x					= result->mag_norm.x;
	att_min_ahrs_data.mag_norm.y					= result->mag_norm.y;
	att_min_ahrs_data.mag_norm.z					= result->mag_norm.z;
	att_min_ahrs_data.mag_raw.x						= result->mag_raw.x;
	att_min_ahrs_data.mag_raw.y						= result->mag_raw.y;
	att_min_ahrs_data.mag_raw.z						= result->mag_raw.z;	
	att_min_ahrs_data.att_min_vru.euler.pitch 		= result->euler.pitch;
	att_min_ahrs_data.att_min_vru.euler.roll		= result->euler.roll;
	att_min_ahrs_data.att_min_vru.euler.yaw 		= result->euler.yaw;	
	att_min_ahrs_data.att_min_vru.imu_basic.temp.temp					= result->sensor_temp;
	att_min_ahrs_data.att_min_vru.imu_basic.sample_timestamp.timestamp 	= result->sample_timestamp;		
	pub_att_min_ahrs->publish(att_min_ahrs_data);

	att_all_data.quat.q0 = result->quat.q0;
	att_all_data.quat.q1 = result->quat.q1;
	att_all_data.quat.q2 = result->quat.q2;
	att_all_data.quat.q3 = result->quat.q3;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.tid.tid = result->tid;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.acc.x 	= result->acc.x;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.acc.y 	= result->acc.y;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.acc.z 	= result->acc.z;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.gyro.x	= result->gyro.x;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.gyro.y	= result->gyro.y;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.gyro.z	= result->gyro.z;
	att_all_data.att_min_ahrs.mag_norm.x					= result->mag_norm.x;
	att_all_data.att_min_ahrs.mag_norm.y					= result->mag_norm.y;
	att_all_data.att_min_ahrs.mag_norm.z					= result->mag_norm.z;
	att_all_data.att_min_ahrs.mag_raw.x						= result->mag_raw.x;
	att_all_data.att_min_ahrs.mag_raw.y						= result->mag_raw.y;
	att_all_data.att_min_ahrs.mag_raw.z						= result->mag_raw.z;	
	att_all_data.att_min_ahrs.att_min_vru.euler.pitch 		= result->euler.pitch;
	att_all_data.att_min_ahrs.att_min_vru.euler.roll		= result->euler.roll;
	att_all_data.att_min_ahrs.att_min_vru.euler.yaw 		= result->euler.yaw;	
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.temp.temp					= result->sensor_temp;
	att_all_data.att_min_ahrs.att_min_vru.imu_basic.sample_timestamp.timestamp 	= result->sample_timestamp;			
	pub_att_all->publish(att_all_data);

	pos_data.tid.tid 		= result->tid;
	pos_data.pos.longitude 	= result->pos.longitude;
	pos_data.pos.latitude	= result->pos.latitude;
	pos_data.pos.altitude	= result->pos.altitude;
	pos_data.status.fusion_status	= result->status.status.bit.fusion_sta;
	pos_data.status.gnss_status		= result->status.status.bit.pos_sta;
	pub_pos->publish(pos_data);

	nav_min_data.pos.tid.tid 		= result->tid;
	nav_min_data.pos.pos.longitude 	= result->pos.longitude;
	nav_min_data.pos.pos.latitude	= result->pos.latitude;
	nav_min_data.pos.pos.altitude	= result->pos.altitude;	
	nav_min_data.euler.pitch		= result->euler.pitch;
	nav_min_data.euler.roll			= result->euler.roll;
	nav_min_data.euler.yaw			= result->euler.yaw;
	nav_min_data.pos.status.fusion_status 	= result->status.status.bit.fusion_sta;
	nav_min_data.pos.status.gnss_status		= result->status.status.bit.pos_sta;
	set_header_from_utc(nav_min_data.header, result);
	pub_nav_min->publish(nav_min_data);

	nav_min_utc_data.nav_basic.pos.tid.tid 			= result->tid;
	nav_min_utc_data.nav_basic.pos.pos.longitude 	= result->pos.longitude;
	nav_min_utc_data.nav_basic.pos.pos.latitude		= result->pos.latitude;
	nav_min_utc_data.nav_basic.pos.pos.altitude		= result->pos.altitude;	
	nav_min_utc_data.nav_basic.euler.pitch			= result->euler.pitch;
	nav_min_utc_data.nav_basic.euler.roll			= result->euler.roll;
	nav_min_utc_data.nav_basic.euler.yaw			= result->euler.yaw;
	nav_min_utc_data.nav_basic.pos.status.fusion_status = result->status.status.bit.fusion_sta;
	nav_min_utc_data.nav_basic.pos.status.gnss_status	= result->status.status.bit.pos_sta;	
	nav_min_utc_data.utc.year	= result->utc.year;
	nav_min_utc_data.utc.month	= result->utc.month;
	nav_min_utc_data.utc.day	= result->utc.day;
	nav_min_utc_data.utc.hour	= result->utc.hour;
	nav_min_utc_data.utc.min	= result->utc.min;
	nav_min_utc_data.utc.sec	= result->utc.sec;
	nav_min_utc_data.utc.ms		= result->utc.ms;
	pub_nav_min_utc->publish(nav_min_utc_data);

	nav_all_data.tid.tid 		= result->tid;
	nav_all_data.acc.x 			= result->acc.x;
	nav_all_data.acc.y 			= result->acc.y;
	nav_all_data.acc.z 			= result->acc.z;
	nav_all_data.gyro.x			= result->gyro.x;
	nav_all_data.gyro.y			= result->gyro.y;
	nav_all_data.gyro.z			= result->gyro.z;
	nav_all_data.euler.pitch 	= result->euler.pitch;
	nav_all_data.euler.roll		= result->euler.roll;
	nav_all_data.euler.yaw 		= result->euler.yaw;	
	nav_all_data.quat.q0		= result->quat.q0;
	nav_all_data.quat.q1		= result->quat.q1;
	nav_all_data.quat.q2		= result->quat.q2;
	nav_all_data.quat.q3		= result->quat.q3;			
	nav_all_data.temp.temp		= result->sensor_temp;

	nav_all_data.pos.longitude 	= result->pos.longitude;
	nav_all_data.pos.latitude	= result->pos.latitude;
	nav_all_data.pos.altitude	= result->pos.altitude;	
	nav_all_data.status.fusion_status 	= result->status.status.bit.fusion_sta;
	nav_all_data.status.gnss_status		= result->status.status.bit.pos_sta;	
	nav_all_data.vel.vel_e		= result->vel.vel_e;
	nav_all_data.vel.vel_n		= result->vel.vel_n;
	nav_all_data.vel.vel_u		= result->vel.vel_u;
	nav_all_data.utc.year		= result->utc.year;
	nav_all_data.utc.month		= result->utc.month;
	nav_all_data.utc.day		= result->utc.day;
	nav_all_data.utc.hour		= result->utc.hour;
	nav_all_data.utc.min		= result->utc.min;
	nav_all_data.utc.sec		= result->utc.sec;
	nav_all_data.utc.ms			= result->utc.ms;	
	nav_all_data.pressure.val 	= result->pressure;
	set_header_from_utc(nav_all_data.header, result);
	pub_nav_all->publish(nav_all_data);
}
void YESENSE_Publisher::set_header_from_utc(std_msgs::msg::Header &header, const yis_out_data_t *result)
{
	header.frame_id = frame_id;

	if (result->content.utc)
	{
		struct tm tm_time = {};
		tm_time.tm_year = result->utc.year - 1900;
		tm_time.tm_mon  = result->utc.month - 1;
		tm_time.tm_mday = result->utc.day;
		tm_time.tm_hour = result->utc.hour;
		tm_time.tm_min  = result->utc.min;
		tm_time.tm_sec  = result->utc.sec;

		// 将 UTC 时间转为 Unix 时间戳，再根据配置的时区偏移量转换
		time_t t = timegm(&tm_time);
		t += utc_timezone_offset_ * 3600;

		header.stamp.sec     = static_cast<int32_t>(t);
		header.stamp.nanosec = result->utc.ms * 1000000;
	}
	else
	{
		// IMU 无 UTC 数据时，使用系统时间作为兜底
		header.stamp = this->get_clock()->now();
	}
}

bool YESENSE_Publisher::ReadFromIO(uint8_t *rx_buf, uint32_t rx_buf_len,
                                   uint32_t *rx_len) 
{
	*rx_len = 0u;

	// 非阻塞（poll 超时为 0）：定时器回调中不允许阻塞，
	// 否则会拖住整个 rclcpp executor。
	struct pollfd fds[1];
	fds[0].fd = sockfd_;
	fds[0].events = POLLIN;
	fds[0].revents = 0;

	int retval = poll(fds, 1, 0);
	if (retval < 0)
	{
		if (errno != EINTR)
			RCLCPP_WARN(this->get_logger(), "poll() error: %s", std::strerror(errno));
		return false;
	}
	if (0 == retval)
	{
		return true;    // 本轮没有数据
	}
	if ((fds[0].revents & POLLERR) || (fds[0].revents & POLLNVAL))
	{
		RCLCPP_WARN(this->get_logger(), "poll() reports yesense socket error");
		return false;
	}

	sockaddr_in sender_address;
	socklen_t sender_address_len = sizeof(sender_address);

	ssize_t nbytes = recvfrom(sockfd_, rx_buf, rx_buf_len, 0,
	                          (sockaddr *)&sender_address, &sender_address_len);
	if (nbytes < 0)
	{
		if ((errno != EWOULDBLOCK) && (errno != EAGAIN))
		{
			RCLCPP_WARN(this->get_logger(), "recvfail: %s", std::strerror(errno));
			return false;
		}
		return true;    // 数据已被取空
	}

	// 若配置了设备(源)IP，则只接受该 IP 发来的报文
	if (!devip_str_.empty() && (sender_address.sin_addr.s_addr != devip_.s_addr))
	{
		return true;
	}

	*rx_len = static_cast<uint32_t>(nbytes);

	// 诊断日志：记录收到的原始报文
	{
		std::lock_guard<std::mutex> lk(diag_log_mutex_);
		diag_last_data_time_ = this->get_clock()->now();
		if (diag_logging_ && diag_log_file_.is_open())
		{
			diag_log_file_ << std::fixed << std::setprecision(3)
			               << "[" << diag_last_data_time_.seconds() << "] UDP(" << nbytes << "B): "
			               << std::hex << std::uppercase;
			uint32_t shown = (*rx_len > 128u) ? 128u : *rx_len;   // 每包最多记录 128 字节，避免日志过大
			for (uint32_t i = 0u; i < shown; i++)
				diag_log_file_ << std::setw(2) << std::setfill('0')
				               << static_cast<int>(rx_buf[i]) << " ";
			if (*rx_len > shown)
				diag_log_file_ << "...";
			diag_log_file_ << std::dec << "\n";
			diag_log_file_.flush();
		}
	}

	return true;
}

void YESENSE_Publisher::initSocket()
{
	sockfd_ = -1;

	if (!devip_str_.empty())
	{
		if (0 == inet_aton(devip_str_.c_str(), &devip_))
		{
			RCLCPP_WARN(this->get_logger(), "invalid device_ip: %s, ip filter disabled",
			            devip_str_.c_str());
			devip_str_.clear();
		}
	}
	inet_aton(devip_str_difop.c_str(), &devip_difop);

	RCLCPP_INFO_STREAM(this->get_logger(), "Opening UDP socket: port " << device_port);

	sockfd_ = socket(PF_INET, SOCK_DGRAM, 0);
	if (sockfd_ == -1)
	{
		RCLCPP_FATAL(this->get_logger(), "socket() failed: %s", std::strerror(errno));
		exit(EXIT_FAILURE);
	}

	int opt = 1;
	if (setsockopt(sockfd_, SOL_SOCKET, SO_REUSEADDR, (const void *)&opt, sizeof(opt)) < 0)
	{
		RCLCPP_WARN(this->get_logger(), "setsockopt(SO_REUSEADDR) failed: %s", std::strerror(errno));
	}

	sockaddr_in my_addr;                         // my address information
	memset(&my_addr, 0, sizeof(my_addr));        // initialize to zeros
	my_addr.sin_family = AF_INET;                // host byte order
	my_addr.sin_port = htons(device_port);       // port in network byte order
	my_addr.sin_addr.s_addr = htonl(INADDR_ANY); // automatically fill in my IP

	if (bind(sockfd_, (sockaddr *)&my_addr, sizeof(my_addr)) == -1)
	{
		RCLCPP_FATAL(this->get_logger(), "bind() port %d failed: %s", device_port, std::strerror(errno));
		exit(EXIT_FAILURE);
	}

	if (add_multicast)
	{
		struct ip_mreq group;
		group.imr_multiaddr.s_addr = inet_addr(group_ip.c_str());
		group.imr_interface.s_addr = htonl(INADDR_ANY);

		if (setsockopt(sockfd_, IPPROTO_IP, IP_ADD_MEMBERSHIP, (char *)&group, sizeof(group)) < 0)
		{
			RCLCPP_FATAL(this->get_logger(), "Adding multicast group %s failed: %s",
			             group_ip.c_str(), std::strerror(errno));
			close(sockfd_);
			sockfd_ = -1;
			exit(EXIT_FAILURE);
		}
		RCLCPP_INFO(this->get_logger(), "Adding multicast group...OK.");
	}

	// 非阻塞：ReadFromIO 使用 poll(0) + recvfrom，不阻塞定时器线程
	if (fcntl(sockfd_, F_SETFL, O_NONBLOCK) < 0)
	{
		RCLCPP_WARN(this->get_logger(), "fcntl(O_NONBLOCK) failed: %s", std::strerror(errno));
	}

	if (devip_str_.empty())
		RCLCPP_INFO(this->get_logger(), "UDP ip filter disabled, accept packets from any ip.");
	else
		RCLCPP_INFO(this->get_logger(), "UDP ip filter enabled: only accept packets from %s.",
		            devip_str_.c_str());
}

bool YESENSE_Publisher::WriteToIo(const uint8_t *tx_buf, uint32_t tx_buf_len) 
{
	sockaddr_in server_sai;
	memset(&server_sai, 0, sizeof(server_sai));
	server_sai.sin_family = AF_INET;   // IPV4 协议族
	server_sai.sin_port = htons(UDP_PORT_NUMBER_DIFOP);
	server_sai.sin_addr.s_addr = inet_addr(devip_str_difop.c_str());

	int rtn = sendto(sockfd_, tx_buf, tx_buf_len, 0,
	                 (struct sockaddr *)&server_sai, sizeof(server_sai));
	if (rtn < 0)
	{
		RCLCPP_WARN(this->get_logger(), "sendto %s:%d failed: %s",
		            devip_str_difop.c_str(), UDP_PORT_NUMBER_DIFOP, std::strerror(errno));
		return false;
	}

	usleep(3000000);
	return true;
}

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);

	auto node = std::make_shared<YESENSE_Publisher>();

	// 在主线程（即承载 rclcpp::spin / timer_callback 的线程）上设置 CPU 亲和性
	// 与实时优先级，使整个 IMU 驱动的所有线程运行在同一核心上。
	yesense::apply_realtime_affinity(node->get_cpu_affinity(),
	                                 node->get_rt_priority(),
	                                 "ros_spin");

	rclcpp::spin(node);
	rclcpp::shutdown();

	return 0;
}
