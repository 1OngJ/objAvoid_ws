#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <mavros/mavros_plugin.h>
#include <mavros/mavros.h>
#include <sensor_msgs/LaserScan.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_ros/transform_listener.h>
#include <pcl_ros/transforms.h>

class ObstacleDetector {
private:
    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher obstacle_pub_;
    ros::Publisher processed_cloud_pub_;
    
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // PCL处理参数
    double voxel_size_;
    double min_distance_;
    double max_distance_;
    double height_threshold_;
    int angle_bins_;

    double overhead_clearance_; 
    double max_overhead_height_;

    std::string cloud_topic_;
    std::string base_link_frame_;
    
public:
    ObstacleDetector() : 
    nh_("~"),
    tf_listener_(tf_buffer_)
    {

            
        // 加载参数
        nh_.param<std::string>("cloud_topic",cloud_topic_,"/livox/lidar");
        nh_.param<std::string>("base_link_frame",base_link_frame_,"base_link");
        nh_.param("overhead_clearance", overhead_clearance_, overhead_clearance_);
        nh_.param("max_overhead_height", max_overhead_height_, max_overhead_height_);
        nh_.param("voxel_size", voxel_size_, voxel_size_);
        nh_.param("min_distance", min_distance_, min_distance_);
        nh_.param("max_distance", max_distance_, max_distance_);
        nh_.param("height_threshold", height_threshold_, height_threshold_);
        nh_.param("angle_bins", angle_bins_, angle_bins_);

        // 初始化订阅和发布
        cloud_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
            cloud_topic_, 1, &ObstacleDetector::cloudCallback, this);
            
        obstacle_pub_ = nh_.advertise<sensor_msgs::LaserScan>(
            "/mavros/obstacle/send", 10);

        processed_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(
            "/prosessed_cloud",10);
    }
    
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {

        sensor_msgs::PointCloud2 transformed_cloud_msg;

        //对点云进行转换
        try
        {
            if(!tf_buffer_.canTransform(base_link_frame_, msg->header.frame_id, msg->header.stamp,ros::Duration(0.1))){
                ROS_WARN_THROTTLE(1.0, "Transform from %s to %s not available, skipping cloud.",
                                        msg->header.frame_id.c_str(),
                                        base_link_frame_.c_str());
                return;
            }
            tf_buffer_.transform(*msg, transformed_cloud_msg, base_link_frame_);
        }
        catch(tf2::TransformException &e)
        {
            ROS_ERROR("%s",e.what());
            return;
        }
        

        // 转换为PCL点云格式
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(transformed_cloud_msg, *cloud);
        
        // 处理点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr processed = processPointCloud(cloud);
        
        sensor_msgs::PointCloud2 processed_cloud;
        pcl::toROSMsg(*processed , processed_cloud);

        processed_cloud.header.frame_id = base_link_frame_;
        processed_cloud.header.stamp = msg->header.stamp;
        processed_cloud_pub_.publish(processed_cloud);

        // 生成障碍物距离数据
        std::vector<float> distances = generateObstacleDistances(processed);
        
        // 发布OBSTACLE_DISTANCE消息
        publishObstacleDistance(distances,transformed_cloud_msg.header);
    }
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr processPointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud) {
    if (cloud->points.empty()) {
        ROS_WARN_THROTTLE(5, "Input point cloud is empty.");
        return cloud;
    }

    // 初始降采样 
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.filter(*downsampled_cloud);

    // 分离水平和上方障碍物 
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(downsampled_cloud);
    pass.setFilterFieldName("z");

    // 提取水平障碍物点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr horizontal_obstacles(new pcl::PointCloud<pcl::PointXYZ>);
    pass.setFilterLimits(height_threshold_, overhead_clearance_);
    pass.filter(*horizontal_obstacles);

    // 提取上方障碍物点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr overhead_obstacles(new pcl::PointCloud<pcl::PointXYZ>);
    pass.setFilterLimits(overhead_clearance_, max_overhead_height_); 
    pass.filter(*overhead_obstacles);

    // 投影上方障碍物 
    // 遍历所有上方障碍物的点，将它们的Z坐标设置为0
    if (!overhead_obstacles->points.empty()) {
        for (auto& point : overhead_obstacles->points) {
            point.z = 0.0f;
        }
    }

    // 合并两部分点云 
    *horizontal_obstacles += *overhead_obstacles;

    return horizontal_obstacles; // 返回合并后的点云
}
    
    std::vector<float> generateObstacleDistances(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud) {
        // 初始化距离向量，所有bins的初始值为最大距离
        std::vector<float> distances(angle_bins_, max_distance_);
        
        for (const auto& point : cloud->points) {
            // 计算水平距离和角度
            float distance = sqrt(point.x * point.x + point.y * point.y);
            
            // 忽略太近或太远的点
            if (distance < min_distance_ || distance > max_distance_) {
                continue;
            }
            
            float angle = atan2(point.y, point.x); // 返回弧度 [-PI, PI]
            
            // 将角度转换到 [0, 2*PI)
            if (angle < 0) {
                angle += 2.0 * M_PI;
            }
            
            // 计算这个点属于哪个角度分区(bin)
            int bin_index = static_cast<int>(angle / (2.0 * M_PI / angle_bins_));
            
            // 确保索引在有效范围内
            if (bin_index >= 0 && bin_index < angle_bins_) {
                // 如果当前点比该分区记录的距离更近，则更新它
                if (distance < distances[bin_index]) {
                    distances[bin_index] = distance;
                }
            }
        }
        
        return distances;
    }
    
        void publishObstacleDistance(const std::vector<float>& distances, const std_msgs::Header& header) {
        sensor_msgs::LaserScan scan_msg;
        
        scan_msg.header = header;
        scan_msg.header.frame_id = "MAV_FRAME_BODY_FRD"; // 该帧是MAVROS中的坐标系,与ros中的坐标系不同,实机请使用这个
        // scan_msg.header.frame_id = base_link_frame_; // 用于可视化测试激光雷达的旋转矩阵知否正确
        
        scan_msg.angle_min = 0.0;
        scan_msg.angle_max = 2.0 * M_PI;
        scan_msg.angle_increment = (2.0 * M_PI) / angle_bins_;
        scan_msg.time_increment = 0.0;
        scan_msg.scan_time = 0.1; // 扫描频率为10Hz
        scan_msg.range_min = min_distance_;
        scan_msg.range_max = max_distance_;
        
        // 填充距离数据
        scan_msg.ranges = distances;
        
        obstacle_pub_.publish(scan_msg);
    }
};


int main(int argc, char** argv) {
    ros::init(argc, argv, "ObstacleDetector");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}