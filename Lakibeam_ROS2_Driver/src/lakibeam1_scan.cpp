#include <rclcpp/rclcpp.hpp> 
#include <sensor_msgs/msg/laser_scan.hpp>

#include <stdio.h>
#include <pthread.h>
#include <unistd.h>
#include <sched.h>

#include <sys/select.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <math.h>
#include "../include/data_type.h"
#include "../include/remote.h"

#define DEG2RAD(x) ((x)*M_PI / 180.f)
using namespace std;
class lakibeam1_scan : public rclcpp::Node
{
public:
	lakibeam1_scan():Node("laser_scan_publisher")
	{
		declare_parameters();
		get_parameters();
		scan_pub = create_publisher<sensor_msgs::msg::LaserScan>(output_topic, 1000);
		info();
		// scan_config();
		create_socket();
		scan_publish();
	}
protected:
	void get_parameters()
	{
		get_parameter<string>("frame_id",frame_id);
		get_parameter<std::string>("port",port);
		get_parameter<string>("hostip",hostip);
		get_parameter<string>("sensorip",sensorip);
		get_parameter<string>("output_topic",output_topic);
		get_parameter<string>("scanfreq",scanfreq);
		get_parameter<string>("filter",filter);
		get_parameter<string>("laser_enable",laser_enable);
		get_parameter<string>("scan_range_start",scan_range_start);
		get_parameter<string>("scan_range_stop",scan_range_stop);
		get_parameter<bool>("inverted",inverted);
		get_parameter<int>("angle_offset",angle_offset);
	};

	void declare_parameters()
	{
		declare_parameter<string>("frame_id",frame_id);
		declare_parameter<string>("port",port);
		declare_parameter<string>("hostip",hostip);
		declare_parameter<string>("sensorip",sensorip);
		declare_parameter<string>("output_topic",output_topic);
		declare_parameter<string>("scanfreq",scanfreq);
		declare_parameter<string>("filter",filter);
		declare_parameter<string>("laser_enable",laser_enable);
		declare_parameter<string>("scan_range_start",scan_range_start);
		declare_parameter<string>("scan_range_stop",scan_range_stop);
		declare_parameter<bool>("inverted",inverted);
		declare_parameter<int>("angle_offset",angle_offset);
	};
	void info()
	{
		RCLCPP_INFO(get_logger(),"frame_id:%s", frame_id.c_str());
		RCLCPP_INFO(get_logger(),"output_topic:%s", output_topic.c_str());
		RCLCPP_INFO(get_logger(),"inverted:%s", (inverted ? "True" : "False"));
		RCLCPP_INFO(get_logger(),"hostip:%s", hostip.c_str());
		RCLCPP_INFO(get_logger(),"sensorip:%s", sensorip.c_str());
		RCLCPP_INFO(get_logger(),"port:%s", port.c_str());
		RCLCPP_INFO(get_logger(),"scanfreq:%s", scanfreq.c_str());
		RCLCPP_INFO(get_logger(),"filter:%s", filter.c_str());
		RCLCPP_INFO(get_logger(),"laser_enable:%s", laser_enable.c_str());
		RCLCPP_INFO(get_logger(),"scan_range_start:%s", scan_range_start.c_str());
		RCLCPP_INFO(get_logger(),"scan_range_stop:%s", scan_range_stop.c_str());

	};
	void scan_config()
	{
		RCLCPP_INFO(get_logger(),"scan_config");
		sensor_config(sensorip, "/api/v1/sensor/scanfreq", scanfreq);
		sensor_config(sensorip, "/api/v1/sensor/laser_enable", laser_enable);
		sensor_config(sensorip, "/api/v1/sensor/scan_range/start", scan_range_start);
		sensor_config(sensorip, "/api/v1/sensor/scan_range/stop", scan_range_stop);		
		RCLCPP_INFO(get_logger(),"scan_config1");

	};
	int create_socket()
    {
		RCLCPP_INFO(get_logger(),"create_socket");
		// rclcpp::sleep_for(std::chrono::milliseconds(2000));
		// get_telemetry_data(sensorip);
        sockfd = socket(AF_INET, SOCK_DGRAM, 0);
        if(sockfd == -1)
        {
            RCLCPP_INFO(get_logger(),"Failed to create socket");
            return -1;
        }

        memset(&ser_addr, 0, sizeof(ser_addr));
        ser_addr.sin_family = AF_INET;
        ser_addr.sin_addr.s_addr = inet_addr(hostip.c_str());
        ser_addr.sin_port = htons(atoi(port.c_str()));

        if(bind(sockfd, (struct sockaddr*)&ser_addr, sizeof(ser_addr)) < 0)
        {
            RCLCPP_INFO(get_logger(),"Socket bind error!");
            return -1;
        }
        return 0;
    };
	void scan_publish()
	{
		double inf = std::numeric_limits<double>::infinity();
		RCLCPP_INFO(get_logger(),"scan_publish");
		// rclcpp::sleep_for(std::chrono::milliseconds(2000));
		// get_telemetry_data(sensorip);
		while (rclcpp::ok())
		{
			if(scan_vec_ready == 0)
			{
				while(1)
				{
					// 内层等数据的循环也必须看 rclcpp::ok()：
					// 否则雷达断连时 recvfrom 会永久阻塞，Ctrl-C 也退不出来
					if (!rclcpp::ok())
					{
						break;
					}
					if(j == 12)
					{
						unsigned int len = sizeof(clent_addr);
						recvfrom(sockfd, &MSOP_Data, sizeof(MSOP_Data), 0, (struct sockaddr*)&clent_addr, &len);
						if(MSOP_Data.BlockID[0].Azimuth == 0)
						{
							scan_end = scan_begin;
							scan_begin = rclcpp::Clock().now();
						}			
						if((MSOP_Data.BlockID[1].Azimuth - MSOP_Data.BlockID[0].Azimuth) > 0)
						{
							resolution = (MSOP_Data.BlockID[1].Azimuth - MSOP_Data.BlockID[0].Azimuth) / 16;
						}
						j = 0;
					}

					for(;j < 12; j++)
					{
						for(i = 0; i < 16; i++)
						{
							bm_response_scan_t response_ptr;
							response_ptr.angle = (MSOP_Data.BlockID[j].Azimuth + (resolution * i));
							if(MSOP_Data.BlockID[j].DataFlag == 0xEEFF)
							{
								if(response_ptr.angle == 0)
								{
									if(!scan_vec.empty() & (scan_vec_ready == 0))
									{
										scan_vec_ready = 1;
										if(scan_vec.size() < 1200)
										{
											j = 12;
										}
										break;
									}
								}
								response_ptr.dist = MSOP_Data.BlockID[j].Result[i].Dist_1;
								response_ptr.rssi = MSOP_Data.BlockID[j].Result[i].RSSI_1;
								scan_vec.push_back(response_ptr);
							}
						}
						if(scan_vec_ready == 1)
						{
							break;
						}
					}
					if(scan_vec_ready == 1)
					{
						break;
					}
				}   // 内层 while(1)

				// 内层因 rclcpp::ok() 为 false 而退出时，直接结束外层循环，
				// 好让下面的 close(sockfd) 有机会执行
				if (!rclcpp::ok())
				{
					break;
				}
			}
            

			if(scan_vec_ready == 1)
			{
				sensor_msgs::msg::LaserScan scan;
				uint16_t num_readings;
				float duration = (scan_begin - scan_end).seconds();

				num_readings = scan_vec.size();
				scan.header.stamp = scan_begin;
				scan.header.frame_id = frame_id;
				scan.angle_min = DEG2RAD(-180 + angle_offset);
				scan.angle_max = DEG2RAD(180 + angle_offset);
				scan.angle_increment = 2.0 * M_PI / num_readings;
				scan.scan_time = duration;
				scan.time_increment = duration/(float)num_readings/2;
				scan.range_min = 0.0;
				scan.range_max = 100.0;
				scan.ranges.resize(num_readings);
				scan.intensities.resize(num_readings);

				for(int i = 0;i < num_readings; i++)
				{
					if (!inverted)
					{
						scan.ranges[i] = (float)scan_vec[i].dist / 1000;
						scan.intensities[i] = scan_vec[i].rssi;
						if(scan.ranges[i] == 0)
						{
							scan.ranges[i] = inf;
							scan.intensities[i] = 0;
						}
					}
					else
					{
						scan.ranges[num_readings - i - 1] = (float)scan_vec[i].dist / 1000;
						scan.intensities[num_readings - i - 1] = scan_vec[i].rssi;
						if(scan.ranges[num_readings - i - 1] == 0)
						{
							scan.ranges[num_readings - i - 1] = inf;
							scan.intensities[num_readings - i - 1] = 0;
						}
					}
				}

				scan_pub->publish(scan);

				// 2026-11-24 修正：本条日志原本是 RCLCPP_INFO，每帧一行。
				// 雷达 30 Hz 时每秒刷 30 行（50 秒约 1500 行），把 launch 终端
				// 其余 8 个节点的日志全部冲掉，连 Ctrl-C 后是否干净都看不见。
				//
				// 改为：
				//   首帧  -> INFO，只打一次，用来确认链路通了（保留诊断价值）
				//   后续  -> DEBUG，默认不显示；排查时需要完整帧流可加：
				//            ros2 launch ... --ros-args --log-level debug
				// 不用 INFO_ONCE 是因为想保留累计帧数，便于判断是否卡顿。
				if (!first_scan_published_)
				{
					first_scan_published_ = true;
					RCLCPP_INFO(get_logger(),
						"First scan published on %s, total data points: %d "
						"(后续每帧降为 DEBUG 级别，避免 30 Hz 刷屏)",
						output_topic.c_str(), num_readings);
				}
				else
				{
					// DEBUG 里带累计帧数与扫描周期，开 debug 排障时能直接看出卡顿
					++scan_count_;
					RCLCPP_DEBUG(get_logger(),
						"New topic %s published, total data points: %d, frame #%lu, duration: %.3fs",
						output_topic.c_str(), num_readings,
						(unsigned long)scan_count_, duration);
				}
				scan_vec.clear();
				scan_vec_ready = 0;
			}
		}
		close(sockfd);
	}

private:
    string hostip, sensorip, port, frame_id, output_topic,scanfreq,filter,laser_enable,scan_range_start,scan_range_stop;
    int resolution=25, scan_vec_ready=0, angle_offset;
    bool inverted;
    // 2026-11-24 新增：首帧控制标志。首帧打 INFO 确认链路，后续降为 DEBUG。
    bool first_scan_published_ = false;
    // 累计发布帧数，仅用于 DEBUG 日志（开 debug 时能看出是否卡顿）
    unsigned long scan_count_ = 0;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub;
    rclcpp::Time scan_begin, scan_end;
    struct sockaddr_in ser_addr, clent_addr; 
	int i = 0, j = 12, points_cnt;
	int sockfd;
	unsigned int last_timestamp_;
    std::vector <bm_response_scan_t> scan_vec;
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	rclcpp::Rate rate(30); 

	// 注意：lakibeam1_scan 的构造函数里调了 scan_publish()，那是一个
	// while (rclcpp::ok()) 阻塞循环，所以 make_shared 返回时就已经跑完整个
	// 采集过程了，下面的 spin() 在正常路径下根本执行不到。
	//
	// 但收到 SIGINT 时，信号处理器会先调 rclcpp::shutdown()，context 失效，
	// 阻塞循环退出、构造函数返回，然后才轮到 spin()。此时 spin() 内部要建
	// wait set / guard condition，会抛：
	//   RCLError: failed to create guard condition:
	//   the given context is not valid ... rcl_shutdown() was called
	// 然后 abort（exit -6）。表现为「优雅退出 100% 崩溃」。
	//
	// 所以 spin 前必须判 ok()。重复调 shutdown() 本身是安全的。
	auto node = make_shared<lakibeam1_scan>();
	if (rclcpp::ok())
	{
		rclcpp::spin(node);
	}
	rclcpp::shutdown();	

	return 0;
}
